// SPDX-License-Identifier: GPL-2.0-only
/*
 * PORT(v168): MT6328 PMIC battery monitor.
 *
 * The V168 has no mainline fuel gauge yet, so this driver reports what the
 * PMIC can measure on its own: the battery voltage through the AUXADC BATSNS
 * channel and the charger-detect line, which together are enough for a usable
 * /sys/class/power_supply/battery (UPower, low battery shutdown) and for
 * verifying that charging really works.
 *
 * Register facts, all taken from the vendor's pmic_auxadc.c and upmu_hw.h
 * (MT6328 PMIC; base offsets are relative to the pwrap regmap):
 *
 *   - the AUXADC needs its clocks ungated and the input buffer enabled:
 *     TOP_CKPDN_CON0   bit  9 (SMPS_CK_PDN)
 *     TOP_CKPDN_CON1   bit 10 (AUXADC_CK_PDN)
 *     TOP_CKHWEN_CON0  bit  3 (AUXADC_CK_PDN_HWEN), bit 4 (SMPS_CK_PDN_HWEN)
 *     AUXADC_CON0      bit 15 (CK_AON)
 *     AUXADC_CON12     bit  7 (VBUF_EN)
 *     TOP_CLKSQ        bit  8 (CLKSQ_EN_AUX_AP_MODE)
 *     The vendor's pmic.c clears the four PDN bits once and
 *     PMIC_IMM_GetOneChannelValue() sets the three enable bits on every read;
 *     this driver does both at probe time.
 *   - a conversion is started by setting the channel bit in AUXADC_RQST0_SET;
 *     the sample appears in the channel's "by AP" ADC register with bit 15 as
 *     the ready flag and bits [14:0] as the 15 bit result.
 *   - AUXADC channel 0 is BATSNS (battery), channel 1 is ISENSE (charge
 *     current sense) and channel 3 is BATON (battery NTC).  The vendor maps
 *     the "by AP" channels as CH0 -> ADC23, CH1 -> ADC25, CH7 -> ADC18, so
 *     BATSNS lives in ADC23 and ISENSE in ADC25.
 *   - battery voltage = raw * r * 1800 mV / 32768 with r = 3 for this chip
 *     (vendor get_hw_ocv()/PMIC_IMM_GetOneChannelValue(): "MT6325 use 2, old
 *     chip use 4").  Cross checked against the stock Android stack, which
 *     reported BATT_VOL = 4188 mV, and against our own reading of raw 25414.
 *   - charger presence is the PMIC's CHRDET bit (CHR_CON0 bit 5); the PMIC's
 *     own charger block is unused on this board, but the detect line is wired,
 *     and the Android stack read it as 1 while charging.
 *
 * The capacity is a coarse open circuit voltage estimate: without a fuel
 * gauge it is only good to a few percent, which is fine for "is the battery
 * about to die" decisions.  Charge current and battery temperature are not
 * converted yet; the raw ISENSE/BATON samples are logged to make that
 * calibration possible later.
 *
 * ROUND 197: the state of charge is no longer a bare OCV lookup.  The pack
 * voltage moves with the load, so an OCV-only number reported 14 % and 33 %
 * for the same charge within minutes (docs/38 s2).  It is now the OCV anchor
 * plus the PMIC's hardware coulomb counter: the counter is re-anchored
 * whenever the pack is at rest, snapped to 100 % when the charger terminates,
 * rate limited to 1 %/10 s and otherwise left to follow the charge.  The
 * battery parameters (design charge, design voltages, internal resistance)
 * come from the board DT through the standard "monitored-battery" node, and
 * the FGADC sequence, chip trim and counter arithmetic follow the vendor's
 * battery_meter_hal.c (see the ROUND 197 comments below).
 */
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MT6328_TOP_CKPDN_CON0		0x023c
#define MT6328_TOP_CKPDN_CON1		0x0242
#define MT6328_TOP_CKHWEN_CON0		0x0278
#define MT6328_TOP_CLKSQ		0x028a
#define MT6328_AUXADC_CON0		0x0e94
#define MT6328_AUXADC_CON12		0x0eb0
#define MT6328_AUXADC_RQST0_SET		0x0e8a

#define MT6328_AUXADC_BATSNS		0x0e2e	/* ADC23, channel 0 "by AP" */
#define MT6328_AUXADC_ISENSE		0x0e32	/* ADC25, channel 1 "by AP" */
#define MT6328_AUXADC_BATON		0x0e06	/* ADC3,  channel 3 */

#define MT6328_CHR_CON0			0x0f48

#define AUXADC_SMPS_CK_PDN		BIT(9)
#define AUXADC_CK_PDN			BIT(10)
#define AUXADC_CK_PDN_HWEN		BIT(3)
#define AUXADC_SMPS_CK_PDN_HWEN		BIT(4)
#define AUXADC_CK_AON			BIT(15)
#define AUXADC_VBUF_EN			BIT(7)
#define CLKSQ_EN_AUX_AP_MODE		BIT(8)

#define AUXADC_READY			BIT(15)
#define AUXADC_DATA_MASK		GENMASK(14, 0)

#define AUXADC_FULL_RANGE_MV		1800
#define AUXADC_PRECISE			32768
#define BATSNS_DIVIDER			3

#define BATSNS_RQST_BIT			0
#define ISENSE_RQST_BIT			1
#define BATON_RQST_BIT			3

#define CHRDET_BIT			BIT(5)
/*
 * PORT(v168): charge limit support.  The limit is a capacity in percent
 * which is translated into the charger's constant charge voltage, so the
 * IC finishes the cycle in its normal CHARGE DONE state instead of being
 * switched off through CHG_EN (which the NCP1854 reports as FAULT).
 */
#define MT6328_CHARGE_PSY_NAME		"ncp1854"
#define MT6328_CHARGE_END_THRESHOLD_DEFAULT	100	/* 100 % = no limit */
#define MT6328_CHARGE_START_HYST		5	/* start = end - 5 % */
#define MT6328_CHARGE_CV_DEFAULT_UV		4340000	/* HV pack, charger DT */
#define MT6328_CHARGE_CV_INHIBIT_UV		3400000	/* 0 % of the OCV table */
#define MT6328_CHARGE_CV_STEP_UV		25000	/* NCP1854 VBAT_SET step */

/*
 * The vendor programs the AUXADC clock gate registers on every read, but this
 * board does not need it: measured on the V168 the AUXADC is already clocked
 * (AUXADC_CON0 = 0x8014, TOP_CKPDN_CON1 = 0xa0, TOP_CKHWEN_CON0 = 0x30e7) and a
 * read-only driver reports the pack voltage to within 15 mV of the stock
 * Android stack.  The writes stay behind this parameter because they are the
 * one part that is still unproven here (the built-in build that did them never
 * reached userspace), and because touching PMIC wide clock gates for a
 * convenience is a bad trade.
 *
 * Set init_regs=1 to reproduce the vendor's enable sequence (per read), e.g.
 *   modprobe mt6328_battery init_regs=1
 */
static bool init_regs;
module_param(init_regs, bool, 0644);
MODULE_PARM_DESC(init_regs, "program the AUXADC clock gate registers (default 0)");

/* Plausibility window for a single cell Li-ion reading, in uV. */
#define BATTERY_MIN_VALID_UV		2500000
#define BATTERY_MAX_VALID_UV		4600000

/* Coarse Li-ion open circuit voltage curve, in mV and percent. */
static const unsigned int mt6328_ocv_mv[] = {
	3400, 3420, 3500, 3600, 3661, 3671, 3676, 3680,
	3683, 3686, 3693, 3704, 3712, 3719, 3727, 3734,
	3739, 3743, 3747, 3752, 3757, 3761, 3765, 3768,
	3772, 3774, 3776, 3779, 3781, 3784, 3787, 3790,
	3793, 3797, 3800, 3804, 3809, 3813, 3817, 3822,
	3827, 3833, 3839, 3845, 3853, 3862, 3872, 3886,
	3899, 3911, 3921, 3930, 3939, 3948, 3957, 3965,
	3974, 3983, 3992, 4001, 4012, 4025, 4038, 4051,
	4063, 4073, 4084, 4096, 4109, 4121, 4134, 4147,
	4160, 4173, 4187, 4200, 4213, 4227, 4241, 4256,
	4270, 4286, 4302, 4322,
};
static const unsigned int mt6328_ocv_pc[] = {
	0, 1, 2, 3, 5, 6, 7, 8,
	9, 11, 12, 13, 14, 15, 17, 18,
	19, 20, 21, 23, 24, 25, 26, 28,
	29, 30, 31, 32, 34, 35, 36, 37,
	38, 40, 41, 42, 43, 44, 46, 47,
	48, 49, 51, 52, 53, 54, 55, 57,
	58, 59, 60, 61, 63, 64, 65, 66,
	67, 69, 70, 71, 72, 73, 75, 76,
	77, 78, 79, 81, 82, 83, 84, 86,
	87, 88, 89, 90, 92, 93, 94, 95,
	96, 98, 99, 100,
};

/*
 * PORT(v168): battery current and battery temperature.
 *
 * Both come from PMIC AUXADC channels, and both were calibrated against the
 * stock Android firmware, which exposes the very same millivolt values
 * (docs/18): BATTERYSENSEVOLTAGE = 4137 mV, ISENSEVOLTAGE = 4204 mV,
 * TEMPBATTVOLTAGE = 518 mV.
 *
 *   I     = (ISENSE - BATSNS) / R_SENSE,  R_SENSE = 68 mOhm (board cust file)
 *   R_ntc = R_pullup * V / (Vref - V),    16900 Ohm / 1800 mV (board DTS)
 *   T     = the 17 point NTC table of the board DTS, ends acting as clamps
 *
 * The vendor's own TEMPERATURER property (6773 Ohm at 515 mV) matches this
 * formula, which is what makes the resistance an honest comparison point even
 * where the vendor's own battery temperature disagrees (see docs/18).
 */
#define AUXADC_PRECISE_12BIT		4096

/*
 * The 68 mOhm sense resistor of the board cust file is kept only for the
 * record: reading AUXADC channel 0 (BATSNS) and channel 1 (ISENSE) back to back
 * returns the *same* raw value on this board (verified on hardware, docs/18),
 * so their difference is not a current and the current comes from the PMIC's
 * fuel gauge instead.
 */
#define BATTERY_SENSE_MOHM		68
#define BATTERY_NTC_PULLUP_OHM		16900
#define BATTERY_NTC_PULLUP_MV		1800

/* PMIC fuel gauge, vendor sequence and constants (docs/18). */
#define MT6328_FGADC_CON0		0x0ca4	/* command / latch status */
#define MT6328_FGADC_CON1		0x0ca6	/* FG_CAR_31_16 */
#define MT6328_FGADC_CON2		0x0ca8	/* FG_CAR_15_00 */
#define MT6328_FGADC_CON7		0x0cb2	/* FG_CURRENT_OUT */
#define MT6328_FGADC_CON10		0x0cb8	/* chip trim value */
#define MT6328_FGADC_CON11		0x0cba	/* FG_OSR */
#define MT6328_TOP_CKPDN_CON2		0x0248	/* FGADC ana/dig clock gates */
#define FG_CMD_MASK			GENMASK(15, 8)
#define FG_CMD_READ			0x0200
#define FG_CMD_CLEAR			0x0800
#define FG_CMD_IDLE			0x0000
#define FG_LATCHDATA_ST			BIT(10)
/*
 * PORT(v168): the fuel gauge LSB is 158.122 uA.  battery_meter_hal.c has
 * "UNIT_FGCURRENT (158122) // 158.122 uA", i.e. 158122 nA per LSB, and the
 * vendor expression "raw * UNIT_FGCURRENT / 100000" therefore yields
 * **0.1 mA**, not mA -- vendor-pmic.c documents the identical arithmetic as
 * "int get_real_curr(int val) //0.1mA".  Reading it as mA reported every
 * current ten times too large (docs/19).  Cross-check: the battery
 * over-current threshold macro in vendor-pmic.c implies 3.62 raw LSB per
 * mA, i.e. 0.276 mA/LSB, next to the 0.262 mA/LSB below.
 */
#define FG_UNIT_NA			158122	/* vendor UNIT_FGCURRENT: nA per LSB */
#define FG_R_FG_MOHM			10	/* board cust file, the base is 20 */
#define FG_CAR_TUNE			83	/* board cust file, percent */

/*
 * ROUND 197: the rest of the vendor's fuel-gauge constants.
 *   FG_OSR        battery_meter_hal.c:219 (CON11[3:0] = 0x8) and :712, the
 *                 counter is divided by it.
 *   chip trim     hal:59-60 reads (reg[0xCB8] >> 7) & 0x1f, hal:67-101 maps
 *                 it to a per-mille factor.
 *   clock gates   hal:206-207 clears RG_FGADC_ANA_CK_PDN / _DIG_CK_PDN, which
 *                 are TOP_CKPDN_CON2 bits 2 and 3 (vendor-upmu_hw.h:1837-1842).
 *   counter LSB   hal:701 "359.86 uAh", hal:680-687 the two "no data" values.
 */
#define FG_OSR_MASK			GENMASK(3, 0)
#define FG_OSR_VALUE			0x8
#define FG_TRIM_MASK			GENMASK(11, 7)
#define FG_TRIM_SHIFT			7
#define FGADC_ANA_CK_PDN		BIT(2)
#define FGADC_DIG_CK_PDN		BIT(3)
#define FG_CAR_LSB_NAH			35986	/* 359.86 uAh per raw LSB */
#define FG_CAR_OSR_DIV			8	/* == FG_OSR_VALUE */
#define FG_CAR_MAX			0x1ffff	/* 17 bit counter, saturates here */

/*
 * ROUND 197: state-of-charge policy.  The defaults are the vendor's 25 C Qmax
 * (cust_battery_meter_Z151.h:33) and the board's own limits: CV 4.2 V
 * (docs/08 s2.1) and the vendor shutdown voltage 3.4 V
 * (cust_battery_meter_Z151.h:88, the bottom of our OCV table).
 */
#define MT6328_DESIGN_MAH_DEFAULT	2300
#define MT6328_VMAX_DESIGN_UV_DEFAULT	4350000
#define MT6328_VMIN_DESIGN_UV_DEFAULT	3400000
#define MT6328_REST_CURRENT_UA		50000	/* |I| below this counts as rest */
#define MT6328_REST_SAMPLES		2	/* consecutive rest polls to anchor */
#define MT6328_CHARGE_TERM_UA		100000	/* vendor CHARGING_FULL_CURRENT / IEOC=6, R200 */
#define MT6328_STATUS_CHARGING_UA	20000	/* R199b: |I| that still counts as charging */
#define MT6328_TERM_WINDOW_UV		50000	/* "at CV" window for termination */
#define MT6328_TERM_MIN_PC		95	/* ROUND 197b: only a nearly full pack may terminate */
#define MT6328_TERM_SAMPLES		2	/* ROUND 197b: consecutive confirmations */
#define MT6328_SOC_STEP_PC		1	/* rate limit: 1 % per ... */
#define MT6328_SOC_STEP_MS		10000	/* ... 10 s */
#define MT6328_SOC_HYST_PC		1	/* dead band away from the ends */

static const int mt6328_ntc_dc[] = {
	-20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60,
};

static const unsigned int mt6328_ntc_ohm[] = {
	68237, 53650, 42506, 33892, 27219, 22021, 17926, 14674, 12081,
	10000, 8315, 6948, 5834, 4917, 4161, 3535, 3014,
};

/* Linear interpolation over the table above, with the ends as clamps. */
static int mt6328_battery_ntc_temp_c(unsigned int ohm)
{
	int i;

	for (i = 1; i < ARRAY_SIZE(mt6328_ntc_ohm); i++) {
		unsigned int span;

		if (ohm > mt6328_ntc_ohm[i - 1])
			break;		/* colder than the first entry */
		if (ohm < mt6328_ntc_ohm[i])
			continue;	/* still warmer than this entry */

		span = mt6328_ntc_ohm[i - 1] - mt6328_ntc_ohm[i];
		return mt6328_ntc_dc[i - 1] +
		       DIV_ROUND_CLOSEST((mt6328_ntc_dc[i] -
					  mt6328_ntc_dc[i - 1]) *
					 (int)(mt6328_ntc_ohm[i - 1] - ohm),
					 (int)span);
	}

	if (ohm > mt6328_ntc_ohm[0])
		return mt6328_ntc_dc[0];

	return mt6328_ntc_dc[ARRAY_SIZE(mt6328_ntc_dc) - 1];
}

struct mt6328_battery {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_desc desc;
	struct delayed_work work;
	struct mutex lock;

	unsigned int voltage_uv;
	unsigned int batsns_raw;
	unsigned int isense_raw;
	unsigned int baton_raw;

	/* PORT(v168): battery current and temperature state. */
	unsigned int batsns_mv;
	unsigned int isense_mv;
	unsigned int baton_mv;
	unsigned int baton_ohm;
	int current_ua;
	int temp_c;
	unsigned int fg_raw;
	unsigned int fg_trim;
	bool fg_ready;
	int capacity;
	int status;
	int level;
	int prev_voltage_uv;
	int trend;
	bool online;
	bool present;

	/* PORT(v168): charge limit state, see mt6328_battery_apply_charge_limit(). */
	unsigned int end_threshold;
	unsigned int charge_behaviour;
	unsigned int applied_cv_uv;
	bool charger_missing_logged;

	/* ROUND 197: fuel gauge / state of charge, see soc_update(). */
	struct power_supply_battery_info *batinfo;
	unsigned int design_uah;	/* DT charge-full-design, else vendor Qmax */
	unsigned int full_uah;		/* what CHARGE_FULL reports */
	unsigned int vmax_design_uv;
	unsigned int vmin_design_uv;
	int resistance_uohm;		/* -EINVAL when the DT has none */
	s64 car_uah;			/* last coulomb-counter reading */
	s64 car_anchor_uah;		/* counter value at the last anchor */
	int anchor_pc;			/* state of charge of that anchor */
	unsigned long soc_jiffies;	/* rate-limit window */
	bool car_anchored;
	bool soc_initialised;
	bool fg_valid;
	bool fg_invalid_logged;
	bool trim_logged;
	bool term_logged;
	int rest_samples;
	int term_samples;		/* ROUND 197b: termination confirmations */
	bool current_valid;		/* ROUND 197b: a real FG current sample */
	bool car_raw_logged;		/* ROUND 197b: one-time register dump */
	int ocv_pc;			/* ROUND 197b: the anchor's OCV result */
	int soc_target;			/* ROUND 197b: unfiltered target */
};

static int mt6328_auxadc_read(struct mt6328_battery *batt, unsigned int rqst_bit,
			      unsigned int adc_reg, unsigned int *out)
{
	unsigned int val = 0;
	int i, ret;

	ret = regmap_write(batt->regmap, MT6328_AUXADC_RQST0_SET,
			   BIT(rqst_bit));
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = regmap_read(batt->regmap, adc_reg, &val);
		if (ret)
			return ret;
		if (val & AUXADC_READY) {
			*out = val & AUXADC_DATA_MASK;
			return 0;
		}
		usleep_range(100, 200);
	}

	dev_warn_ratelimited(batt->dev, "AUXADC channel %u timed out\n",
			     rqst_bit);
	return -ETIMEDOUT;
}

static void mt6328_auxadc_dump(struct mt6328_battery *batt, const char *what)
{
	unsigned int con0 = 0, con12 = 0, clksq = 0, ck0 = 0, ck1 = 0, hwen = 0;

	regmap_read(batt->regmap, MT6328_AUXADC_CON0, &con0);
	regmap_read(batt->regmap, MT6328_AUXADC_CON12, &con12);
	regmap_read(batt->regmap, MT6328_TOP_CLKSQ, &clksq);
	regmap_read(batt->regmap, MT6328_TOP_CKPDN_CON0, &ck0);
	regmap_read(batt->regmap, MT6328_TOP_CKPDN_CON1, &ck1);
	regmap_read(batt->regmap, MT6328_TOP_CKHWEN_CON0, &hwen);

	dev_info(batt->dev,
		 "%s: AUXADC_CON0=%#x CON12=%#x CLKSQ=%#x CKPDN0=%#x CKPDN1=%#x CKHWEN0=%#x\n",
		 what, con0, con12, clksq, ck0, ck1, hwen);
}

/*
 * ROUND 197: the vendor's chip-difference trim (battery_meter_hal.c:51-121).
 *
 * The e-fuse code sits in FGADC_CON10 bits [11:7] and maps to a per-mille
 * factor that the vendor applies to both the current (hal:357) and the
 * coulomb counter (hal:748).  Their switch has no case for code 16, which
 * leaves the factor at zero and would zero the reading; we treat 16 (and
 * anything out of range) as "no correction" and say so once.
 */
static int mt6328_battery_trim_factor(struct mt6328_battery *batt,
				      unsigned int con10)
{
	static const unsigned int pos[] = {
		1000, 1005, 1010, 1015, 1020, 1025, 1030, 1036,
		1041, 1047, 1052, 1058, 1063, 1069, 1075, 1081,
	};
	static const unsigned int neg[] = {	/* codes 17..31 */
		930, 934, 938, 943, 947, 952, 956, 961,
		966, 970, 975, 980, 985, 990, 995,
	};
	unsigned int code = (con10 & FG_TRIM_MASK) >> FG_TRIM_SHIFT;

	if (code < ARRAY_SIZE(pos))
		return pos[code];
	if (code >= 17 && code <= 31)
		return neg[code - 17];

	if (!batt->trim_logged) {
		dev_info(batt->dev,
			 "chip trim code %u has no vendor entry, using 1000\n",
			 code);
		batt->trim_logged = true;
	}

	return 1000;
}

/*
 * ROUND 197: bring the fuel gauge up the way the vendor does
 * (battery_meter_hal.c:189-239): clock gates, current mode with auto
 * calibration on the 32 kHz RTC clock, enable, hardware reset, FG_OSR = 8.
 *
 * The two clock gates are only written with init_regs=1.  This board boots
 * with the AUXADC/FGADC clocks already enabled (docs/08 s3, docs/38 s2) and
 * the read-only path is proven on hardware, so the default keeps the previous
 * behaviour; the FGADC sits in the same clock domain as the AUXADC, which is
 * what makes the coulomb counter work without touching the gates.
 */
static int mt6328_battery_fg_init(struct mt6328_battery *batt)
{
	unsigned int con2 = 0;
	int i, ret;

	if (init_regs) {
		ret = regmap_update_bits(batt->regmap, MT6328_TOP_CKPDN_CON2,
					 FGADC_ANA_CK_PDN | FGADC_DIG_CK_PDN,
					 0);
		if (ret)
			return ret;
		dev_info(batt->dev, "fgadc: analogue/digital clocks ungated\n");
	}

	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON0,
				 GENMASK(7, 0), 0x0028);
	if (ret)
		return ret;
	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON0,
				 GENMASK(7, 0), 0x0029);
	if (ret)
		return ret;
	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
				 0x7100);
	if (ret)
		return ret;
	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON11, FG_OSR_MASK,
				 FG_OSR_VALUE);
	if (ret)
		return ret;

	usleep_range(2000, 3000);

	/*
	 * fgauge_hw_reset() (hal:777-800) polls the accumulator until the reset
	 * reads back as zero.  A counter that never settles must not stop the
	 * gauge: the anchor comes from the OCV anyway.
	 */
	for (i = 0; i < 10; i++) {
		ret = regmap_read(batt->regmap, MT6328_FGADC_CON2, &con2);
		if (ret)
			return ret;
		if (!(con2 >> 14))
			break;
		usleep_range(1000, 2000);
	}
	if (i == 10)
		dev_warn(batt->dev,
			 "coulomb counter did not reset (CON2=%#x)\n", con2);

	batt->fg_ready = true;

	return 0;
}

/*
 * ROUND 197: read the hardware coulomb counter.
 *
 * The vendor's fgauge_read_columb_internal() (battery_meter_hal.c:609-759)
 * uses the same READ / poll / CLEAR handshake as the current read but takes
 * the result from two registers: FG_CAR_15_00 bits [15:14] are the top two
 * bits, FG_CAR_31_16 bits [14:0] the rest and its bit 15 the sign
 * (hal:651-654).  Both 0 and the 17 bit saturation value mean "no data"
 * (hal:680-687), which is reported as -EAGAIN here.
 */
static int mt6328_battery_fg_car_raw(struct mt6328_battery *batt,
				     unsigned int *raw17, bool *negative)
{
	unsigned int con0 = 0, lo = 0, hi = 0;
	int i, ret;

	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
				 FG_CMD_READ);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		ret = regmap_read(batt->regmap, MT6328_FGADC_CON0, &con0);
		if (ret)
			return ret;
		if (con0 & FG_LATCHDATA_ST)
			break;
		usleep_range(500, 1000);
	}
	if (!(con0 & FG_LATCHDATA_ST)) {
		regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
				   FG_CMD_IDLE);
		return -ETIMEDOUT;
	}

	ret = regmap_read(batt->regmap, MT6328_FGADC_CON2, &lo);
	if (ret)
		return ret;
	ret = regmap_read(batt->regmap, MT6328_FGADC_CON1, &hi);
	if (ret)
		return ret;

	regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
			   FG_CMD_CLEAR);
	for (i = 0; i < 20; i++) {
		regmap_read(batt->regmap, MT6328_FGADC_CON0, &con0);
		if (!(con0 & FG_LATCHDATA_ST))
			break;
		usleep_range(500, 1000);
	}
	regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
			   FG_CMD_IDLE);

	*raw17 = (lo >> 14) | ((hi & 0x7fff) << 2);
	*negative = !!(hi & 0x8000);

	/*
	 * ROUND 197b: one line with the raw registers, so the arithmetic below
	 * can be checked against the silicon without another patch.
	 */
	if (!batt->car_raw_logged) {
		dev_info(batt->dev,
			 "coulomb counter raw: CON1(FG_CAR_31_16)=%#06x CON2(FG_CAR_15_00)=%#06x -> raw17=%u neg=%u\n",
			 hi, lo, *raw17, (unsigned int)*negative);
		batt->car_raw_logged = true;
	}

	return 0;
}

static int mt6328_battery_fg_car(struct mt6328_battery *batt, s64 *uah)
{
	unsigned int raw17 = 0;
	bool negative = false;
	s64 val;
	int ret;

	ret = mt6328_battery_fg_car_raw(batt, &raw17, &negative);
	if (ret)
		return ret;

	/*
	 * ROUND 197b: the assembler above is offset binary, not sign/magnitude.
	 * The counter sits at 0 while the pack charges (or idles) and wraps to
	 * FG_CAR_MAX, counting down, while it discharges; the vendor converts a
	 * "negative" sample as FG_CAR_MAX - value (battery_meter_hal.c:688-693)
	 * and treats both ends as the counter's zero.  Using the raw 17 bit
	 * value as a magnitude reported -9.8 Ah after a few minutes of 1.5 mA
	 * discharge (k409).
	 */
	if (!raw17 || raw17 == FG_CAR_MAX) {
		*uah = 0;
		return 0;
	}

	if (negative)
		val = -(s64)(FG_CAR_MAX - raw17);
	else
		val = (s64)raw17;

	/* vendor hal:700-722: 359.86 uAh per LSB, then divided by FG_OSR */
	val = div_s64(val * FG_CAR_LSB_NAH, FG_CAR_OSR_DIV * 100);

	/* vendor hal:737-748: the same R_FG / CAR_TUNE / trim corrections */
	val = div_s64(val * 20, FG_R_FG_MOHM);
	val = div_s64(val * FG_CAR_TUNE, 100);
	val = div_s64(val * mt6328_battery_trim_factor(batt, batt->fg_trim),
		      1000);

	/*
	 * ROUND 197b: a counter that claims more than twice the pack has
	 * wrapped or is stale; the rest anchor will re-sync it, so do not let
	 * it move the state of charge.
	 */
	if (val > (s64)batt->full_uah * 2 || val < -(s64)batt->full_uah * 2) {
		dev_dbg(batt->dev, "coulomb counter value %lld uAh implausible\n",
			(long long)val);
		return -EAGAIN;
	}

	*uah = val;

	return 0;
}

/*
 * PORT(v168): battery current from the PMIC fuel gauge.
 *
 * The vendor's sequence (battery_meter_hal.c) is: tell the FG to latch a new
 * sample (CON0[15:8] = 0x02), wait for the latch-data status bit, read
 * FG_CURRENT_OUT, clear the status (0x08) and put the command field back to
 * idle.  The vendor's own arithmetic and constants follow, including the
 * board's 10 mOhm R_FG (base 20) and the CAR_TUNE of the cust file:
 *
 *   I = raw * 158122 / 100000 -> 0.1 mA, then * 20 / R_FG, then
 *   * CAR_TUNE / 100 -> 0.1 mA, i.e. 0.26248 mA per raw LSB (docs/19)
 *
 * The value is signed: positive means charging into the battery, negative
 * means the battery is supplying the system.
 */
static int mt6328_battery_fg_current_ua(struct mt6328_battery *batt, int *ua)
{
	unsigned int con0 = 0, raw = 0, trim = 0;
	long long cur_ua;
	int i, ret;

	/*
	 * PORT(v168): the vendor brings the fuel gauge up before trusting
	 * FG_CURRENT_OUT (battery_meter_hal.c): CON0[7:0] = 0x28 then 0x29 for
	 * "current mode, auto calibration, 32 kHz clock source", and
	 * CON0[15:8] = 0x71 to enable it.  Reading the latch without this
	 * returns a value that is not a current at all.
	 */
	if (!batt->fg_ready) {
		ret = mt6328_battery_fg_init(batt);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
				 FG_CMD_READ);
	if (ret)
		return ret;

	for (i = 0; i < 20; i++) {
		ret = regmap_read(batt->regmap, MT6328_FGADC_CON0, &con0);
		if (ret)
			return ret;
		if (con0 & FG_LATCHDATA_ST)
			break;
		usleep_range(500, 1000);
	}

	if (!(con0 & FG_LATCHDATA_ST)) {
		regmap_update_bits(batt->regmap, MT6328_FGADC_CON0,
				   FG_CMD_MASK, FG_CMD_IDLE);
		return -ETIMEDOUT;
	}

	ret = regmap_read(batt->regmap, MT6328_FGADC_CON7, &raw);
	if (ret)
		return ret;

	regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
			   FG_CMD_CLEAR);
	for (i = 0; i < 20; i++) {
		regmap_read(batt->regmap, MT6328_FGADC_CON0, &con0);
		if (!(con0 & FG_LATCHDATA_ST))
			break;
		usleep_range(500, 1000);
	}
	regmap_update_bits(batt->regmap, MT6328_FGADC_CON0, FG_CMD_MASK,
			   FG_CMD_IDLE);

	regmap_read(batt->regmap, MT6328_FGADC_CON10, &trim);

	/* The raw value is signed: negative means supplying the system. */
	cur_ua = (long long)(s16)raw * FG_UNIT_NA / 1000;	/* LSB (nA) -> uA */
	cur_ua = cur_ua * 20 / FG_R_FG_MOHM;
	cur_ua = cur_ua * FG_CAR_TUNE / 100;
	/* ROUND 197: the vendor applies the e-fuse chip trim here too. */
	cur_ua = cur_ua * mt6328_battery_trim_factor(batt, trim) / 1000;

	batt->fg_raw = raw;
	batt->fg_trim = trim;

	*ua = (int)cur_ua;

	return 0;
}

static int mt6328_auxadc_init(struct mt6328_battery *batt)
{
	int ret;

	mt6328_auxadc_dump(batt, "auxadc state before init");

	if (!init_regs) {
		dev_info(batt->dev, "init_regs=0: leaving the AUXADC registers alone\n");
		return 0;
	}

	/* Ungate the AUXADC clocks (the vendor's pmic.c does the same). */
	ret = regmap_update_bits(batt->regmap, MT6328_TOP_CKPDN_CON0,
				 AUXADC_SMPS_CK_PDN, 0);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: smps clock ungated\n");

	ret = regmap_update_bits(batt->regmap, MT6328_TOP_CKPDN_CON1,
				 AUXADC_CK_PDN, 0);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: core clock ungated\n");

	ret = regmap_update_bits(batt->regmap, MT6328_TOP_CKHWEN_CON0,
				 AUXADC_CK_PDN_HWEN | AUXADC_SMPS_CK_PDN_HWEN, 0);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: hw gating disabled\n");

	/* Clock on, reference buffer on, clock squelch for AP mode. */
	ret = regmap_update_bits(batt->regmap, MT6328_AUXADC_CON0,
				 AUXADC_CK_AON, AUXADC_CK_AON);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: ck_aon set\n");

	ret = regmap_update_bits(batt->regmap, MT6328_AUXADC_CON12,
				 AUXADC_VBUF_EN, AUXADC_VBUF_EN);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: vbuf enabled\n");

	ret = regmap_update_bits(batt->regmap, MT6328_TOP_CLKSQ,
				 CLKSQ_EN_AUX_AP_MODE, CLKSQ_EN_AUX_AP_MODE);
	if (ret)
		return ret;
	dev_info(batt->dev, "auxadc: clock squelch enabled\n");

	mt6328_auxadc_dump(batt, "auxadc state after init");

	return 0;
}

static int mt6328_battery_capacity(unsigned int uv)
{
	unsigned int mv = uv / 1000;
	int i;

	if (mv <= mt6328_ocv_mv[0])
		return 0;
	if (mv >= mt6328_ocv_mv[ARRAY_SIZE(mt6328_ocv_mv) - 1])
		return 100;

	for (i = 1; i < ARRAY_SIZE(mt6328_ocv_mv); i++) {
		if (mv <= mt6328_ocv_mv[i]) {
			unsigned int span = mt6328_ocv_mv[i] - mt6328_ocv_mv[i - 1];
			unsigned int part = mv - mt6328_ocv_mv[i - 1];

			return mt6328_ocv_pc[i - 1] +
			       (mt6328_ocv_pc[i] - mt6328_ocv_pc[i - 1]) *
			       part / span;
		}
	}

	return 100;
}

/*
 * PORT(v168): capacity in percent -> constant charge voltage, the inverse of
 * mt6328_battery_capacity() on the same coarse OCV table.  The result is
 * rounded to the NCP1854 VBAT_SET step (25 mV), so the voltage that is
 * logged is the one the charger really uses (80 % -> 3950 mV).
 */
static unsigned int mt6328_battery_pc_to_cv_uv(int pc)
{
	unsigned int mv = mt6328_ocv_mv[ARRAY_SIZE(mt6328_ocv_mv) - 1];
	unsigned int uv;
	int i;

	if (pc <= (int)mt6328_ocv_pc[0]) {
		mv = mt6328_ocv_mv[0];
	} else if (pc >= (int)mt6328_ocv_pc[ARRAY_SIZE(mt6328_ocv_pc) - 1]) {
		mv = mt6328_ocv_mv[ARRAY_SIZE(mt6328_ocv_mv) - 1];
	} else {
		for (i = 1; i < ARRAY_SIZE(mt6328_ocv_pc); i++) {
			unsigned int span, part;

			if (pc > (int)mt6328_ocv_pc[i])
				continue;

			span = mt6328_ocv_pc[i] - mt6328_ocv_pc[i - 1];
			part = pc - mt6328_ocv_pc[i - 1];
			mv = mt6328_ocv_mv[i - 1] +
			     DIV_ROUND_CLOSEST((mt6328_ocv_mv[i] -
					mt6328_ocv_mv[i - 1]) * part, span);
			break;
		}
	}

	uv = DIV_ROUND_CLOSEST(mv * 1000, MT6328_CHARGE_CV_STEP_UV) *
	     MT6328_CHARGE_CV_STEP_UV;

	if (uv < MT6328_CHARGE_CV_INHIBIT_UV)
		uv = MT6328_CHARGE_CV_INHIBIT_UV;
	else if (uv > MT6328_CHARGE_CV_DEFAULT_UV)
		uv = MT6328_CHARGE_CV_DEFAULT_UV;

	return uv;
}

static int mt6328_battery_capacity_level(int capacity)
{
	if (capacity == 100)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	if (capacity >= 80)
		return POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
	if (capacity >= 20)
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
	if (capacity >= 5)
		return POWER_SUPPLY_CAPACITY_LEVEL_LOW;

	return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
}

/*
 * ROUND 197b: ask the charger whether it really finished, as a corroboration
 * for the charge-termination branch.  Called with batt->lock held; the lock
 * order battery -> charger already exists (the charge-limit path calls the
 * charger's set_property), and the charger only samples the battery from its
 * own poll work, never from get_property, so this cannot recurse.
 */
static bool mt6328_battery_charger_full(struct mt6328_battery *batt)
{
	union power_supply_propval val = { };
	struct power_supply *chg;
	int ret;

	chg = power_supply_get_by_name(MT6328_CHARGE_PSY_NAME);
	if (!chg)
		return false;

	ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(chg);
	if (ret) {
		dev_dbg(batt->dev, "charger status read failed: %d\n", ret);
		return false;
	}

	return val.intval == POWER_SUPPLY_STATUS_FULL;
}

/*
 * ROUND 197: state of charge from the hardware coulomb counter anchored on
 * the open circuit voltage.
 *
 * The vendor fuses OCV, the hardware accumulator and a ZCV correction in
 * battery_meter.c (SOC_BY_HW_FG + HW_FG_FORCE_USE_SW_OCV + INIT_SOC_BY_SW_SOC);
 * this is the small, testable part of that idea:
 *
 *   - at power on the boot OCV is the anchor (vendor: INIT_SOC_BY_SW_SOC) and
 *     the reported value may jump once (vendor: CUST_POWERON_* tolerances);
 *   - whenever the pack is at rest the anchor is re-taken from the OCV table
 *     and the counter re-referenced, which removes accumulated error;
 *   - in between the charge is the difference of the 17 bit hardware
 *     accumulator, converted with the vendor's own arithmetic;
 *   - a terminated charge needs a positive measured current, a nearly full
 *     pack and the charger's own FULL state, twice in a row; it only moves
 *     the anchor, so the reported value still walks up under the rate limit;
 *   - the reported value moves at most 1 % per 10 s, so a correction never
 *     shows up as a jump, and it ignores +-1 % flapping away from the ends.
 *
 * An unusable accumulator falls back to integrating the fuel-gauge current and
 * is logged once; if that is unavailable too the value stops moving instead of
 * jumping.
 */
static void mt6328_battery_soc_update(struct mt6328_battery *batt)
{
	unsigned long now = jiffies;
	unsigned int dt_ms;
	s64 delta_uah, soc;
	int ocv_pc, target, step, diff;
	int ret;

	dt_ms = jiffies_to_msecs(now - batt->soc_jiffies);
	if (!dt_ms)
		dt_ms = 1;
	batt->soc_jiffies = now;

	/* ROUND 197b: keep the OCV result so the log shows the anchor source. */
	ocv_pc = mt6328_battery_capacity(batt->voltage_uv);
	batt->ocv_pc = ocv_pc;

	ret = mt6328_battery_fg_car(batt, &batt->car_uah);
	if (!ret) {
		batt->fg_valid = true;
		batt->fg_invalid_logged = false;
		if (!batt->car_anchored) {
			batt->car_anchor_uah = batt->car_uah;
			batt->car_anchored = true;
		}
	} else if (ret == -EAGAIN) {
		/*
		 * The vendor's "no data" values (0 and the 17 bit saturation):
		 * keep the last known charge instead of inventing one.
		 */
		batt->fg_valid = false;
		dev_dbg(batt->dev, "coulomb counter reports no data\n");
	} else {
		batt->fg_valid = false;
		if (batt->car_anchored)
			batt->car_uah += div_s64((s64)batt->current_ua * dt_ms,
						 3600000);
		if (!batt->fg_invalid_logged) {
			dev_warn(batt->dev,
				 "coulomb counter unusable, integrating the fuel gauge current\n");
			batt->fg_invalid_logged = true;
		}
	}

	/*
	 * ROUND 197b: rest tracking needs a *measured* current - a failed read
	 * reports 0 and would otherwise look like an unloaded pack.
	 */
	if (batt->current_valid && batt->fg_valid &&
	    batt->current_ua > -MT6328_REST_CURRENT_UA &&
	    batt->current_ua < MT6328_REST_CURRENT_UA)
		batt->rest_samples++;
	else
		batt->rest_samples = 0;

	/* Power on: the boot OCV is the anchor (vendor INIT_SOC_BY_SW_SOC). */
	if (!batt->soc_initialised) {
		batt->anchor_pc = ocv_pc;
		batt->car_anchor_uah = batt->car_uah;
		batt->car_anchored = true;
	}

	/* At rest the OCV is the truth: re-anchor and drop the drift. */
	if (batt->rest_samples >= MT6328_REST_SAMPLES) {
		batt->anchor_pc = ocv_pc;
		batt->car_anchor_uah = batt->car_uah;
		batt->rest_samples = 0;
	}

	/*
	 * ROUND 197b: charge termination needs a *positive*, actually measured
	 * current, a pack that is already nearly full, and the charger itself
	 * reporting FULL; two consecutive polls must agree.  k409 showed the old
	 * test firing on a failed current read (which reports 0) and taking a
	 * 93 % pack to 100 % while it was discharging at -0.5 mA.
	 */
	if (batt->current_valid && batt->online &&
	    batt->current_ua > 0 && batt->current_ua < MT6328_CHARGE_TERM_UA &&
	    batt->voltage_uv + MT6328_TERM_WINDOW_UV >= batt->vmax_design_uv &&
	    batt->capacity >= MT6328_TERM_MIN_PC &&
	    mt6328_battery_charger_full(batt))
		batt->term_samples++;
	else
		batt->term_samples = 0;

	if (batt->term_samples >= MT6328_TERM_SAMPLES) {
		batt->anchor_pc = 100;
		batt->car_anchor_uah = batt->car_uah;
		if (!batt->term_logged) {
			dev_info(batt->dev,
				 "charge terminated at %u mV / %d mA, soc %d%% -> 100%% (rate limited)\n",
				 batt->voltage_uv / 1000, batt->current_ua / 1000,
				 batt->capacity);
			batt->term_logged = true;
		}
	} else {
		batt->term_logged = false;
	}

	delta_uah = batt->car_uah - batt->car_anchor_uah;
	soc = (s64)batt->anchor_pc + div_s64(delta_uah * 100,
					     (s64)batt->full_uah);
	if (soc < 0)
		soc = 0;
	if (soc > 100)
		soc = 100;
	target = (int)soc;
	batt->soc_target = target;

	if (!batt->soc_initialised) {
		batt->capacity = target;
		batt->soc_initialised = true;
	} else {
		step = DIV_ROUND_UP(dt_ms, MT6328_SOC_STEP_MS) *
		       MT6328_SOC_STEP_PC;
		if (step < MT6328_SOC_STEP_PC)
			step = MT6328_SOC_STEP_PC;
		diff = target - batt->capacity;
		if (diff > step)
			diff = step;
		else if (diff < -step)
			diff = -step;
		else if (diff > -MT6328_SOC_HYST_PC &&
			 diff < MT6328_SOC_HYST_PC &&
			 target > MT6328_SOC_HYST_PC &&
			 target < 100 - MT6328_SOC_HYST_PC)
			diff = 0;
		batt->capacity += diff;
	}

	if (batt->capacity < 0)
		batt->capacity = 0;
	if (batt->capacity > 100)
		batt->capacity = 100;
	batt->level = mt6328_battery_capacity_level(batt->capacity);
}

static void mt6328_battery_refresh(struct mt6328_battery *batt)
{
	unsigned int raw = 0, mc, chr = 0;
	int delta;

	if (mt6328_auxadc_read(batt, BATSNS_RQST_BIT, MT6328_AUXADC_BATSNS,
			       &raw))
		return;

	mc = DIV_ROUND_CLOSEST(raw * BATSNS_DIVIDER * AUXADC_FULL_RANGE_MV,
			       AUXADC_PRECISE);

	if (mc * 1000 < BATTERY_MIN_VALID_UV ||
	    mc * 1000 > BATTERY_MAX_VALID_UV) {
		/* A reading outside the window is not a battery. */
		dev_warn_ratelimited(batt->dev,
				     "implausible battery reading %u mV (raw %u)\n",
				     mc, raw);
		batt->present = false;
		batt->status = POWER_SUPPLY_STATUS_UNKNOWN;
		return;
	}

	batt->prev_voltage_uv = batt->voltage_uv;
	batt->voltage_uv = mc * 1000;
	batt->batsns_raw = raw;
	batt->present = true;

	/* Keep the raw current/temperature samples visible for calibration. */
	mt6328_auxadc_read(batt, ISENSE_RQST_BIT, MT6328_AUXADC_ISENSE,
			   &batt->isense_raw);
	mt6328_auxadc_read(batt, BATON_RQST_BIT, MT6328_AUXADC_BATON,
			   &batt->baton_raw);

	/* PORT(v168): convert the three samples, see the block above. */
	batt->batsns_mv = mc;
	batt->isense_mv = DIV_ROUND_CLOSEST(batt->isense_raw * BATSNS_DIVIDER *
					    AUXADC_FULL_RANGE_MV, AUXADC_PRECISE);
	batt->baton_mv = DIV_ROUND_CLOSEST(batt->baton_raw *
					   AUXADC_FULL_RANGE_MV,
					   AUXADC_PRECISE_12BIT);

	if (batt->baton_mv < BATTERY_NTC_PULLUP_MV) {
		batt->baton_ohm = DIV_ROUND_CLOSEST(BATTERY_NTC_PULLUP_OHM *
						    batt->baton_mv,
						    BATTERY_NTC_PULLUP_MV -
						    batt->baton_mv);
		batt->temp_c = mt6328_battery_ntc_temp_c(batt->baton_ohm);
	} else {
		/* A rail-to-rail reading means the NTC is not there. */
		batt->baton_ohm = 0;
		batt->temp_c = 0;
	}

	/*
	 * PORT(v168): the current comes from the fuel gauge, not from the AUXADC
	 * (channels 0 and 1 read the same value on this board).  A failed read
	 * keeps the previous sample rather than inventing a number.
	 */
	if (mt6328_battery_fg_current_ua(batt, &batt->current_ua)) {
		batt->current_ua = 0;
		/* ROUND 197b: a failed read is not a 0 A measurement. */
		batt->current_valid = false;
	} else {
		batt->current_valid = true;
	}

	if (regmap_read(batt->regmap, MT6328_CHR_CON0, &chr))
		chr = 0;
	batt->online = !!(chr & CHRDET_BIT);

	/*
	 * Without a fuel gauge the charge direction has to be inferred from the
	 * voltage trend; the online flag keeps that from being wrong when
	 * nothing is plugged in.  A flat sample clears the trend, so a pack that
	 * is being held at its CV by the charger (which is what a topped off
	 * pack looks like) keeps reading as charging instead of latching the
	 * last downward move forever.
	 */
	if (batt->prev_voltage_uv) {
		delta = batt->voltage_uv - batt->prev_voltage_uv;
		if (delta > 5000)
			batt->trend = 1;
		else if (delta < -5000)
			batt->trend = -1;
		else
			batt->trend = 0;
	}

	/*
	 * ROUND 197: the state of charge is the OCV anchor plus the hardware
	 * coulomb counter (see mt6328_battery_soc_update()); the reported value
	 * is rate limited, so it no longer follows the load.
	 */
	mt6328_battery_soc_update(batt);

	if (batt->capacity >= 100 && batt->online)
		batt->status = POWER_SUPPLY_STATUS_FULL;
	else if (batt->online && batt->current_valid)
		/*
		 * ROUND 199b: the measured current decides.  Under CV the pack
		 * voltage moves only a few mV between samples, so the trend
		 * kept flipping the status while 400 mA flowed in.
		 */
		batt->status = batt->current_ua > MT6328_STATUS_CHARGING_UA ?
			       POWER_SUPPLY_STATUS_CHARGING :
			       POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (batt->online && batt->trend >= 0)
		batt->status = POWER_SUPPLY_STATUS_CHARGING;
	else if (batt->online)
		batt->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		batt->status = POWER_SUPPLY_STATUS_DISCHARGING;
}

/*
 * PORT(v168): push the charge limit to the NCP1854 charger by moving its
 * constant charge voltage.  A reduced CV is something the IC terminates as a
 * regular CHARGE DONE, unlike clearing CHG_EN, which lands it in STATE=0xB
 * (FAULT) and is not recovered from.
 *
 *   INHIBIT_CHARGE -> 3.40 V, the bottom of the OCV table ("do not charge")
 *   end >= 100 %   -> no limit: leave the charger's DT default alone, or put
 *                     it back if an earlier limit changed it
 *   end <  100 %   -> the interpolated OCV voltage of that capacity
 *
 * The charger is a separate, possibly later loaded module, so a missing
 * "ncp1854" supply is not an error: the 30 s poll calls this again and only
 * the first miss is logged.
 */
static void mt6328_battery_apply_charge_limit(struct mt6328_battery *batt)
{
	union power_supply_propval val = { };
	struct power_supply *chg;
	unsigned int target_uv;
	bool inhibited = false;
	int ret;

	if (batt->charge_behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) {
		inhibited = true;
		target_uv = MT6328_CHARGE_CV_INHIBIT_UV;
	} else if (batt->end_threshold >= MT6328_CHARGE_END_THRESHOLD_DEFAULT) {
		/* No limit: nothing to do unless we limited charging before. */
		if (!batt->applied_cv_uv)
			return;
		target_uv = MT6328_CHARGE_CV_DEFAULT_UV;
	} else {
		target_uv = mt6328_battery_pc_to_cv_uv(batt->end_threshold);
	}

	/* Do not rewrite the register every poll for an unchanged limit. */
	if (target_uv == batt->applied_cv_uv)
		return;

	chg = power_supply_get_by_name(MT6328_CHARGE_PSY_NAME);
	if (!chg) {
		if (!batt->charger_missing_logged)
			dev_info(batt->dev,
				 "charger not ready, charge limit pending\n");
		batt->charger_missing_logged = true;
		return;
	}
	batt->charger_missing_logged = false;

	val.intval = target_uv;
	ret = power_supply_set_property(chg,
				POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
				&val);
	power_supply_put(chg);

	if (ret) {
		dev_warn_ratelimited(batt->dev,
				     "failed to set charge voltage %u uV: %d\n",
				     target_uv, ret);
		return;
	}

	batt->applied_cv_uv = target_uv;

	/* PORT(v168): acceptance logs for the charge limit feature. */
	if (inhibited)
		dev_info(batt->dev, "charge inhibited, cv %u mV (capacity %d%%)\n",
			 target_uv / 1000, batt->capacity);
	else if (target_uv == MT6328_CHARGE_CV_DEFAULT_UV)
		dev_info(batt->dev, "charge limit cleared, cv back to %u uV\n",
			 target_uv);
	else
		dev_info(batt->dev,
			 "charge limit %u%% -> cv %u mV (capacity %d%%)\n",
			 batt->end_threshold, target_uv / 1000, batt->capacity);
}

static int mt6328_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6328_battery *batt = power_supply_get_drvdata(psy);

	mutex_lock(&batt->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = batt->status;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = batt->present;
		break;
	case POWER_SUPPLY_PROP_ONLINE: {
		/*
		 * ROUND 205: re-read CHRDET here.  The NCP1854 charger polls
		 * this property every 500 ms to track VBUS, and the 30 s refresh
		 * loop would otherwise hide a cable swap shorter than that.
		 */
		unsigned int chr = 0;

		if (!regmap_read(batt->regmap, MT6328_CHR_CON0, &chr))
			batt->online = !!(chr & CHRDET_BIT);
		val->intval = batt->online;
		break;
	}
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = batt->voltage_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* PORT(v168): positive while charging, see the conversion block. */
		val->intval = batt->current_ua;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		/* ROUND 197: charge in the pack, from the reported capacity. */
		val->intval = (int)div_s64((s64)batt->full_uah * batt->capacity,
					   100);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = batt->full_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = batt->design_uah;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = batt->vmax_design_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = batt->vmin_design_uv;
		break;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		if (batt->resistance_uohm <= 0) {
			mutex_unlock(&batt->lock);
			return -ENODATA;
		}
		val->intval = batt->resistance_uohm;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* PORT(v168): tenths of a degree, from the battery NTC. */
		val->intval = batt->temp_c * 10;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = batt->capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		val->intval = batt->level;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		/* PORT(v168): capacity in percent at which charging stops. */
		val->intval = batt->end_threshold;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		/*
		 * PORT(v168): read only hysteresis for UPower: charging is
		 * allowed again below end - 5 %.
		 */
		val->intval = batt->end_threshold > MT6328_CHARGE_START_HYST ?
			      batt->end_threshold - MT6328_CHARGE_START_HYST : 0;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* PORT(v168): POWER_SUPPLY_CHARGE_BEHAVIOUR_* value. */
		val->intval = batt->charge_behaviour;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MT6328 BATSNS";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "MediaTek";
		break;
	default:
		mutex_unlock(&batt->lock);
		return -EINVAL;
	}

	mutex_unlock(&batt->lock);

	return 0;
}

static int mt6328_battery_set_property(struct power_supply *psy,
						       enum power_supply_property psp,
						       const union power_supply_propval *val)
{
	struct mt6328_battery *batt = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&batt->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		/* PORT(v168): 1..100 percent, 100 = do not limit charging. */
		if (val->intval < 1 || val->intval > 100) {
			ret = -EINVAL;
			break;
		}
		batt->end_threshold = val->intval;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/*
		 * PORT(v168): accept exactly the two behaviours this board can
		 * honour, whether written as text (auto, inhibit-charge) or as
		 * the matching enum value; anything else is -EINVAL.
		 */
		if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) {
			ret = -EINVAL;
			break;
		}
		batt->charge_behaviour = val->intval;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	/*
	 * PORT(v168): apply right away so a threshold written from userspace
	 * takes effect now instead of at the next 30 s poll.
	 */
	if (!ret)
		mt6328_battery_apply_charge_limit(batt);

	mutex_unlock(&batt->lock);

	return ret;
}

static int mt6328_battery_property_is_writeable(struct power_supply *psy,
							enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* PORT(v168): the charge limit knobs are the writable ones. */
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property mt6328_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	/* ROUND 197: the upstream charge/voltage design properties. */
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

/*
 * PORT(v168) 2026-12-20: the periodic status dump (two dev_info lines every poll) is
 * noise on the initramfs console — default off.  Enable with
 *   mt6328_battery.log_status=1   (or echo 1 > /sys/module/mt6328_battery/parameters/log_status)
 * The same numbers are always available through the power_supply sysfs attributes.
 */
static bool log_status;
module_param(log_status, bool, 0644);
MODULE_PARM_DESC(log_status, "print the periodic battery/soc status lines (default 0: silent)");

static void mt6328_battery_log(struct mt6328_battery *batt)
{
	if (!log_status)
		return;
	dev_info(batt->dev,
		 "battery %u.%03u V (raw %u), %d%%, %s, charger %s, %d mA (fg raw %u trim %u), %d C (batsns %u mV, isense %u mV, baton %u mV / %u Ohm)\n",
		 batt->voltage_uv / 1000000, batt->voltage_uv % 1000000 / 1000,
		 batt->batsns_raw,
		 batt->capacity,
		 batt->status == POWER_SUPPLY_STATUS_CHARGING ? "charging" :
		 batt->status == POWER_SUPPLY_STATUS_FULL ? "full" :
		 batt->status == POWER_SUPPLY_STATUS_DISCHARGING ? "discharging" :
		 "not charging",
		 batt->online ? "present" : "absent",
		 batt->current_ua / 1000, batt->fg_raw, batt->fg_trim,
		 batt->temp_c,
		 batt->batsns_mv, batt->isense_mv, batt->baton_mv, batt->baton_ohm);
	/*
	 * ROUND 197/197b: the gauge internals, so a field run can be judged and
	 * the anchor's provenance is visible (ocv % comes from the single coarse
	 * OCV table in this driver, evaluated on the AUXADC BATSNS voltage at
	 * the temperature shown; the vendor's temperature-segmented profiles are
	 * not adopted yet, see docs/38 s11.3).
	 */
	dev_info(batt->dev,
		 "soc %d%% (target %d%%, anchor %d%%, ocv %d%% @ %u mV / %d C, car %lld uAh, rest %d/%d, fg %s, current %s, trim %u/1000, full %u uAh, design %u uAh)\n",
		 batt->capacity, batt->soc_target, batt->anchor_pc, batt->ocv_pc,
		 batt->voltage_uv / 1000, batt->temp_c,
		 (long long)batt->car_uah, batt->rest_samples, batt->term_samples,
		 batt->fg_valid ? "ok" : "invalid",
		 batt->current_valid ? "ok" : "invalid",
		 (unsigned int)mt6328_battery_trim_factor(batt, batt->fg_trim),
		 batt->full_uah, batt->design_uah);
}

static void mt6328_battery_work(struct work_struct *work)
{
	struct mt6328_battery *batt = container_of(to_delayed_work(work),
						   struct mt6328_battery,
						   work);

	mutex_lock(&batt->lock);
	mt6328_battery_refresh(batt);
	mt6328_battery_log(batt);

	/*
	 * PORT(v168): keep the charge limit applied.  Doing it here makes the
	 * feature self healing: the charger module may probe after us (or be
	 * reloaded) and would otherwise never be programmed.
	 */
	mt6328_battery_apply_charge_limit(batt);
	mutex_unlock(&batt->lock);

	power_supply_changed(batt->psy);
	schedule_delayed_work(&batt->work, msecs_to_jiffies(30000));
}

static int mt6328_battery_probe(struct platform_device *pdev)
{
	struct mt6328_battery *batt;
	struct mt6397_chip *pmic;
	struct power_supply_config psy_cfg = {};
	int ret;

	batt = devm_kzalloc(&pdev->dev, sizeof(*batt), GFP_KERNEL);
	if (!batt)
		return -ENOMEM;

	batt->dev = &pdev->dev;
	batt->status = POWER_SUPPLY_STATUS_UNKNOWN;
	batt->level = POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;
	mutex_init(&batt->lock);
	INIT_DELAYED_WORK(&batt->work, mt6328_battery_work);
	/* PORT(v168): 100 % = no limit, i.e. the historical behaviour. */
	batt->end_threshold = MT6328_CHARGE_END_THRESHOLD_DEFAULT;
	batt->charge_behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;

	/*
	 * ROUND 197: fuel-gauge defaults.  The DT "monitored-battery" node
	 * overrides them after the supply is registered; the defaults are the
	 * vendor's 25 C Qmax and the board's CV/UV limits.
	 */
	batt->design_uah = MT6328_DESIGN_MAH_DEFAULT * 1000;
	batt->full_uah = batt->design_uah;
	batt->vmax_design_uv = MT6328_VMAX_DESIGN_UV_DEFAULT;
	batt->vmin_design_uv = MT6328_VMIN_DESIGN_UV_DEFAULT;
	batt->resistance_uohm = -EINVAL;

	/*
	 * The PMIC is an MFD: its core (mt6397-core.c) keeps the pwrap regmap
	 * that all of its children share, exactly like the regulator driver.
	 */
	pmic = dev_get_drvdata(pdev->dev.parent);
	if (!pmic || !pmic->regmap)
		return dev_err_probe(batt->dev, -ENODEV,
				     "no parent PMIC regmap\n");

	batt->regmap = pmic->regmap;

	ret = mt6328_auxadc_init(batt);
	if (ret)
		return dev_err_probe(batt->dev, ret, "failed to init AUXADC\n");

	mutex_lock(&batt->lock);
	mt6328_battery_refresh(batt);
	mutex_unlock(&batt->lock);

	if (!batt->present)
		return dev_err_probe(batt->dev, -ENODEV,
				     "battery voltage read failed (try init_regs=1 if the AUXADC is unclocked)\n");

	batt->desc.name = "battery";
	batt->desc.type = POWER_SUPPLY_TYPE_BATTERY;
	batt->desc.properties = mt6328_battery_props;
	batt->desc.num_properties = ARRAY_SIZE(mt6328_battery_props);
	batt->desc.get_property = mt6328_battery_get_property;
	batt->desc.set_property = mt6328_battery_set_property;
	batt->desc.property_is_writeable = mt6328_battery_property_is_writeable;
	/* PORT(v168): what UPower may choose from the charge_behaviour file. */
	batt->desc.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
					       BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);

	psy_cfg.drv_data = batt;

	batt->psy = devm_power_supply_register(batt->dev, &batt->desc,
					       &psy_cfg);
	if (IS_ERR(batt->psy))
		return dev_err_probe(batt->dev, PTR_ERR(batt->psy),
				     "failed to register battery\n");

	/*
	 * ROUND 197: the standard battery description comes from the board DT
	 * through the power supply class ("monitored-battery" pointing at a
	 * "simple-battery" node), so the numbers live in the DTS instead of
	 * being hard coded here.  Without the node the defaults above stand.
	 */
	ret = power_supply_get_battery_info(batt->psy, &batt->batinfo);
	if (ret) {
		batt->batinfo = NULL;
		dev_info(batt->dev,
			 "no monitored-battery node (%d), using defaults: %u mAh, %u-%u mV\n",
			 ret, batt->design_uah / 1000, batt->vmin_design_uv / 1000,
			 batt->vmax_design_uv / 1000);
	} else {
		if (batt->batinfo->charge_full_design_uah > 0)
			batt->design_uah = batt->batinfo->charge_full_design_uah;
		if (batt->batinfo->voltage_max_design_uv > 0)
			batt->vmax_design_uv =
				batt->batinfo->voltage_max_design_uv;
		if (batt->batinfo->voltage_min_design_uv > 0)
			batt->vmin_design_uv =
				batt->batinfo->voltage_min_design_uv;
		batt->resistance_uohm =
			batt->batinfo->factory_internal_resistance_uohm;
		batt->full_uah = batt->design_uah;
		dev_info(batt->dev,
			 "battery info: %u mAh design, %u-%u mV, %d uOhm\n",
			 batt->design_uah / 1000, batt->vmin_design_uv / 1000,
			 batt->vmax_design_uv / 1000, batt->resistance_uohm);
	}

	/* Re-read once so the first sysfs values use the DT numbers. */
	mutex_lock(&batt->lock);
	mt6328_battery_refresh(batt);
	mutex_unlock(&batt->lock);

	mt6328_battery_log(batt);

	platform_set_drvdata(pdev, batt);

	schedule_delayed_work(&batt->work, msecs_to_jiffies(30000));

	return 0;
}

static void mt6328_battery_remove(struct platform_device *pdev)
{
	struct mt6328_battery *batt = platform_get_drvdata(pdev);

	if (!batt)
		return;

	cancel_delayed_work_sync(&batt->work);

	/* ROUND 197: give the battery description back to the class. */
	if (batt->batinfo)
		power_supply_put_battery_info(batt->psy, batt->batinfo);
}

static const struct of_device_id mt6328_battery_of_match[] = {
	{ .compatible = "mediatek,mt6328-battery" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6328_battery_of_match);

static struct platform_driver mt6328_battery_driver = {
	.probe = mt6328_battery_probe,
	.remove = mt6328_battery_remove,
	.driver = {
		.name = "mt6328-battery",
		.of_match_table = mt6328_battery_of_match,
	},
};
module_platform_driver(mt6328_battery_driver);

MODULE_AUTHOR("V168 port");
MODULE_DESCRIPTION("MT6328 PMIC battery monitor");
MODULE_LICENSE("GPL");
