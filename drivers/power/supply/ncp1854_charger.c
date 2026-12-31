// SPDX-License-Identifier: GPL-2.0-only
/*
 * PORT(v168): ON Semiconductor NCP1854 switching battery charger.
 *
 * The V168 (MT6735 / Q5C62Q) does not charge from the MT6328 PMIC charger
 * block: it has an external NCP1854 on I2C1 at 7-bit address 0x36 (the vendor
 * device tree node is called "mediatek,swithing_charger") which is programmed
 * entirely over I2C.  The PMIC is only used to know that VBUS is present.
 *
 * Register map (0x00-0x12, NCP1854 datasheet):
 *   0x00 STATUS     STATE[7:4] BATFET[3] STATINT[1] FAULTINT[0]
 *   0x01 CTRL1      REG_RST[7] CHG_EN[6] OTG_EN[5] FCTRY_MOD[4]
 *                   TJ_WARN_OPT[3] JEITA_OPT[2] TCHG_RST[1] INT_MASK[0]
 *   0x02 CTRL2      WDTO_DIS[7] CHGTO_DIS[6] PWR_PATH[5] TRANS_EN[4]
 *                   IINSET_PIN_EN[2] IINLIM_EN[1] AICL_EN[0]
 *   0x03 STAT_INT   TSD[3] TM2[2] TM1[1] TWARN[0]
 *   0x04 CH1_INT    VINLO[6] VINHI[5] BUCKOVP[3] CHINT2[0]
 *   0x05 CH2_INT    WDTO[3] USBTO[2] CHGTO[1] CHINT1[0]
 *   0x06 BST_INT    VOBSTOL2[3] VOBSTOL1[2] VBUSOV[1] VBAT_NOK[0]
 *   0x07 VIN_SNS    VINOVLO[7] VBUSOV[5] VBUSUV[4] VINDET[3] VCHGDET[2]
 *   0x08 VBAT_SNS   NTC_RMV[7] VBAT_OV[6] VRECHG_OK[5] VFET_OK[4]
 *                   VPRE_OK[3] VSAFE_OK[2] IEOC_OK[1]
 *   0x09 TEMP_SNS   TSD[3] TM2[2] TM1[1] TWARN[0]
 *   0x0a..0x0d      interrupt masks
 *   0x0e VBAT_SET   CTRL_VBAT[5:0]   3.3 V + 25 mV * n
 *   0x0f IBAT_SET   ICHG_HIGH[7] IEOC[6:4] ICHG[3:0]
 *   0x10 MISC_SET   IWEAK[6:5] CTRL_VFET[4:2] IINLIM[1:0]
 *   0x11 IINLIM_SET IINLIM_TA[7:4]
 *
 * Charge current: ICHG code n is 450 mA for n = 0, else 400 + 100 * n mA, and
 * ICHG_HIGH adds 1600 mA.  Input limit: IINLIM 0..3 -> 100/500/900/1500 mA,
 * IINLIM_TA code n >= 1 -> 500 + 100 * n mA (0 means "use IINLIM").
 *
 * The vendor driver (charging_hw_ncp1854.c) turns both timers off
 * (CHGTO_DIS, and we also set WDTO_DIS) so the chip keeps charging without
 * anyone kicking a watchdog, keeps the input current limit under I2C control
 * (IINSET_PIN_EN = 0) and enables AICL.  We do the same, but every limit comes
 * from device tree instead of being hardcoded.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/usb/ch9.h>
#include <linux/workqueue.h>

#define NCP1854_STATUS		0x00
#define NCP1854_CTRL1		0x01
#define NCP1854_CTRL2		0x02
#define NCP1854_STAT_INT	0x03
#define NCP1854_CH1_INT		0x04
#define NCP1854_CH2_INT		0x05
#define NCP1854_BST_INT		0x06
#define NCP1854_VIN_SNS		0x07
#define NCP1854_VBAT_SNS	0x08
#define NCP1854_TEMP_SNS	0x09
#define NCP1854_VBAT_SET	0x0e
#define NCP1854_IBAT_SET	0x0f
#define NCP1854_MISC_SET	0x10
#define NCP1854_IINLIM_SET	0x11
#define NCP1854_MAX_REG		0x12

#define STATUS_STATE_MASK	GENMASK(7, 4)
#define STATUS_STATE_SHIFT	4
#define STATUS_BATFET		BIT(3)
#define STATUS_STATINT		BIT(1)
#define STATUS_FAULTINT		BIT(0)

#define CTRL1_CHG_EN		BIT(6)
#define CTRL1_OTG_EN		BIT(5)
#define CTRL1_TCHG_RST		BIT(1)
#define CTRL1_REG_RST		BIT(7)	/* register reset, self-clearing */

#define CTRL2_WDTO_DIS		BIT(7)
#define CTRL2_CHGTO_DIS		BIT(6)
#define CTRL2_TRANS_EN		BIT(4)
#define CTRL2_IINSET_PIN_EN	BIT(2)
#define CTRL2_IINLIM_EN		BIT(1)
#define CTRL2_AICL_EN		BIT(0)

#define VIN_SNS_VINOVLO		BIT(7)
#define VIN_SNS_VBUSOV		BIT(5)
#define VIN_SNS_VBUSUV		BIT(4)
#define VIN_SNS_VINDET		BIT(3)
#define VIN_SNS_VCHGDET		BIT(2)

#define VBAT_SNS_NTC_RMV	BIT(7)
#define VBAT_SNS_VBAT_OV	BIT(6)

#define TEMP_SNS_TSD		BIT(3)
#define TEMP_SNS_TM2		BIT(2)
#define TEMP_SNS_TM1		BIT(1)
#define TEMP_SNS_TWARN		BIT(0)

#define BST_INT_VBUSOV		BIT(1)
#define BST_INT_VBAT_NOK	BIT(0)

#define VBAT_SET_CTRL_VBAT_MASK	GENMASK(5, 0)
#define VBAT_SET_BASE_UV	3300000
#define VBAT_SET_STEP_UV	25000

#define IBAT_SET_ICHG_HIGH	BIT(7)
#define IBAT_SET_IEOC_MASK	GENMASK(6, 4)
#define IBAT_SET_IEOC_SHIFT	4
#define IBAT_SET_ICHG_MASK	GENMASK(3, 0)
#define IBAT_SET_ICHG_HIGH_UA	1600000

#define MISC_SET_IWEAK_MASK	GENMASK(6, 5)
#define MISC_SET_CTRL_VFET_MASK	GENMASK(4, 2)
#define MISC_SET_IINLIM_MASK	GENMASK(1, 0)

#define IINLIM_SET_TA_MASK	GENMASK(7, 4)
#define IINLIM_SET_TA_SHIFT	4

/*
 * ROUND 197: USB port classification and the charge temperature window.
 *
 * The NCP1854 cannot tell a PC from a wall charger: BC1.2 detection lives in
 * the MT6328 PMIC block that this driver does not own (the vendor stack ran
 * hw_charging_get_charger_type() there).  What *is* observable is the USB
 * device controller: a real host issues SET_ADDRESS within a few hundred ms
 * of VBUS, while a dumb charger never does.  That separates a PC (SDP) from a
 * wall charger or power bank (DCP); a CDP port therefore ends up classified as
 * SDP, which is the safe direction (500 mA instead of 1.5 A).
 */
#define NCP1854_INPUT_UNCONFIGURED_UA	100000	/* USB 2.0: 100 mA before set_config */
#define NCP1854_ENUM_TIMEOUT_MS		1500	/* a host gets this long to enumerate */
#define NCP1854_WEAK_CV_UV		4000000	/* vendor: CTRL_VBAT = 0x1c in weak states */

/*
 * ROUND 200: vendor cust_charging_Z151.h / DTB full-charge parameters.
 *   CHARGING_FULL_CURRENT = 100 mA  -> full when the current stays at or
 *                                      below it for 6 x BAT_TASK_PERIOD;
 *   RECHARGING_VOLTAGE    = 4220 mV (DTB) -> latch clears below this;
 *   MAX_CV_CHARGING_TIME  = 3 h     -> top-off safety cap.
 */
#define NCP1854_FULL_CURRENT_UA		100000
#define NCP1854_FULL_HOLD_MS		60000
#define NCP1854_MAX_TOPOFF_MS		(3 * 60 * 60 * 1000)

/* Vendor cust_charging.h: stop at 0/50 C, resume at 6/47 C. */
#define NCP1854_TEMP_COLD_RESUME_C	6
#define NCP1854_TEMP_HOT_RESUME_C	3

/*
 * ROUND 197: provided by the MediaTek musb glue (drivers/usb/musb/mediatek.c).
 * It is looked up with symbol_get() so the charger stays loadable on kernels
 * built without that controller.
 */
extern bool v168_usb_host_enumerated(void);


/* STATE[3:0] of the status register, NCP1854 datasheet. */
enum ncp1854_state {
	NCP1854_STATE_OFF = 0x0,
	NCP1854_STATE_WAIT = 0x1,
	NCP1854_STATE_SAFE_CHARGE = 0x2,
	NCP1854_STATE_PRE_CHARGE = 0x3,
	NCP1854_STATE_FULL_CHARGE = 0x4,
	NCP1854_STATE_VOLTAGE_CHARGE = 0x5,
	NCP1854_STATE_CHARGE_DONE = 0x6,
	NCP1854_STATE_DPP = 0x7,
	NCP1854_STATE_WEAK_WAIT = 0x8,
	NCP1854_STATE_WEAK_SAFE = 0x9,
	NCP1854_STATE_WEAK_CHARGE = 0xa,
	NCP1854_STATE_FAULT = 0xb,
	NCP1854_STATE_OTG_SETUP = 0xc,
	NCP1854_STATE_OTG_UNCONF = 0xd,
	NCP1854_STATE_OTG_CONF = 0xe,
	NCP1854_STATE_OTG_FAULT = 0xf,
};

static const char * const ncp1854_state_names[] = {
	"off", "wait/standby", "safe charge", "pre charge", "full charge",
	"voltage charge", "charge done", "dpp", "weak wait", "weak safe",
	"weak charge", "fault", "otg setup", "otg unconfigured",
	"otg configured", "otg fault",
};

/* ROUND 197: what kind of port is feeding us (see NCP1854_INPUT_* above). */
enum ncp1854_port_type {
	NCP1854_PORT_UNKNOWN,
	NCP1854_PORT_SDP,
	NCP1854_PORT_CDP,
	NCP1854_PORT_DCP,
};

static const char * const ncp1854_port_names[] = {
	"unknown", "sdp", "cdp", "dcp",
};

static const unsigned int ncp1854_state_to_psy[] = {
	[NCP1854_STATE_FULL_CHARGE] = POWER_SUPPLY_STATUS_CHARGING,
	[NCP1854_STATE_VOLTAGE_CHARGE] = POWER_SUPPLY_STATUS_CHARGING,
	[NCP1854_STATE_SAFE_CHARGE] = POWER_SUPPLY_STATUS_CHARGING,
	[NCP1854_STATE_PRE_CHARGE] = POWER_SUPPLY_STATUS_CHARGING,
	[NCP1854_STATE_WEAK_CHARGE] = POWER_SUPPLY_STATUS_CHARGING,
	[NCP1854_STATE_CHARGE_DONE] = POWER_SUPPLY_STATUS_FULL,
	[NCP1854_STATE_DPP] = POWER_SUPPLY_STATUS_NOT_CHARGING,
	[NCP1854_STATE_WAIT] = POWER_SUPPLY_STATUS_NOT_CHARGING,
	[NCP1854_STATE_WEAK_WAIT] = POWER_SUPPLY_STATUS_NOT_CHARGING,
	[NCP1854_STATE_WEAK_SAFE] = POWER_SUPPLY_STATUS_NOT_CHARGING,
	[NCP1854_STATE_FAULT] = POWER_SUPPLY_STATUS_NOT_CHARGING,
	[NCP1854_STATE_OFF] = POWER_SUPPLY_STATUS_NOT_CHARGING,
};

struct ncp1854_charger {
	struct device *dev;
	struct regmap *regmap;

	struct power_supply *psy;
	struct power_supply_desc psy_desc;

	struct delayed_work poll_work;
	struct mutex lock;	/* serialises register access + cached state */

	unsigned int state;
	unsigned int ichg_ua;
	unsigned int input_ua;
	unsigned int cv_uv;
	bool charge_enabled;
	unsigned long last_converge;	/* R181: post-OTG converge rate limit */
	bool present;

	/* ROUND 196: fault recovery + battery state cross-check */
	struct power_supply *batt_psy;
	int soc;			/* -1 = unknown; sampled outside chg->lock */
	unsigned int recover_attempts;
	unsigned int recover_delay_ms;
	bool fault_logged;

	/* ROUND 197: port type, temperature window, weak-source derating */
	enum ncp1854_port_type port_type;
	bool vbus;
	unsigned long vbus_since;
	int batt_temp;			/* deci-degrees C, -1 = unknown */
	bool temp_ok;
	bool otg_active;
	bool otg_used;			/* R199: a boost session actually ran */
	int pmic_chrdet;		/* R199: -1 = unknown, else PMIC CHRDET */
	int vin_mismatch;		/* R199: last logged CHRDET/VIN_SNS disagreement */
	bool enum_trusted;		/* R202: the glue's verdict belongs to this plug */
	unsigned int cv_weak_uv;	/* 0 = not derated */
	unsigned int input_sdp_ua;
	unsigned int input_cdp_ua;
	unsigned int input_dcp_ua;
	int temp_min_c;
	int temp_max_c;
	int batt_uv;			/* pack voltage, 0 = unknown */
	unsigned int recharge_uv;	/* vendor RECHARGING_VOLTAGE */
	bool full_latched;		/* R200: vendor BAT_BatteryFullAction() */
	unsigned long full_since;	/* R200: current has been <= 100 mA since */
	unsigned long topoff_since;	/* R200: entered CV (3 h top-off cap) */
	unsigned long last_reinit;	/* R206: last configuration re-apply */
	bool (*usb_enumerated)(void);	/* USB controller's "a host talked to us" */
};

static int ncp1854_set_bits(struct ncp1854_charger *chg, unsigned int reg,
			    unsigned int mask, unsigned int val)
{
	return regmap_update_bits(chg->regmap, reg, mask, val);
}

/* Charge current: code n is either 450 mA (n = 0) or 400 + 100 * n mA. */
static unsigned int ncp1854_ichg_to_ua(unsigned int code, bool high)
{
	unsigned int ua;

	if (!code)
		ua = 450000;
	else
		ua = (400 + 100 * code) * 1000;

	if (high)
		ua += IBAT_SET_ICHG_HIGH_UA;

	return ua;
}

static unsigned int ncp1854_ua_to_ichg(unsigned int ua, unsigned int *code)
{
	unsigned int n;
	bool high = false;

	if (ua > 1900000) {
		high = true;
		if (ua > 1900000 + IBAT_SET_ICHG_HIGH_UA)
			ua = 1900000 + IBAT_SET_ICHG_HIGH_UA;
		ua -= IBAT_SET_ICHG_HIGH_UA;
	}

	if (ua <= 450000) {
		n = 0;
	} else {
		n = (ua - 400000) / 100000;
		if (n > 15)
			n = 15;
	}
	*code = n;

	return high ? IBAT_SET_ICHG_HIGH : 0;
}

/* Input limit: IINLIM 100/500/900/1500 mA, or IINLIM_TA 600..2000 mA. */
static unsigned int ncp1854_iinlim_to_ua(unsigned int iinlim, unsigned int ta)
{
	static const unsigned int table[] = { 100000, 500000, 900000, 1500000 };

	if (ta)
		return (500 + 100 * ta) * 1000;

	return table[iinlim & 3];
}

static void ncp1854_ua_to_iinlim(unsigned int ua, unsigned int *iinlim,
				 unsigned int *ta)
{
	if (ua >= 600000) {
		unsigned int n = (ua - 500000) / 100000;

		if (n > 15)
			n = 15;
		if (n < 1)
			n = 1;
		*ta = n;
		*iinlim = 3;	/* keep a sane fallback in IINLIM as well */
	} else if (ua > 100000) {
		*iinlim = 1;
		*ta = 0;
	} else {
		*iinlim = 0;
		*ta = 0;
	}
}

static int ncp1854_set_ichg(struct ncp1854_charger *chg, unsigned int ua)
{
	unsigned int code, high;
	int ret;

	high = ncp1854_ua_to_ichg(ua, &code);
	chg->ichg_ua = ncp1854_ichg_to_ua(code, high);

	ret = ncp1854_set_bits(chg, NCP1854_IBAT_SET,
			       IBAT_SET_ICHG_MASK | IBAT_SET_ICHG_HIGH,
			       code | high);
	dev_dbg(chg->dev, "charge current %u uA (code %u, high %u)\n",
		chg->ichg_ua, code, high ? 1 : 0);

	return ret;
}

static int ncp1854_set_iinlim(struct ncp1854_charger *chg, unsigned int ua)
{
	unsigned int iinlim, ta;
	int ret;

	ncp1854_ua_to_iinlim(ua, &iinlim, &ta);
	chg->input_ua = ncp1854_iinlim_to_ua(iinlim, ta);

	ret = ncp1854_set_bits(chg, NCP1854_MISC_SET, MISC_SET_IINLIM_MASK,
			       iinlim);
	if (ret)
		return ret;

	ret = ncp1854_set_bits(chg, NCP1854_IINLIM_SET, IINLIM_SET_TA_MASK,
			       ta << IINLIM_SET_TA_SHIFT);
	if (ret)
		return ret;

	/* The input limit is under I2C control, not the IINSET pin. */
	ret = ncp1854_set_bits(chg, NCP1854_CTRL2, CTRL2_IINLIM_EN,
			       CTRL2_IINLIM_EN);
	dev_dbg(chg->dev, "input current limit %u uA (iinlim %u, ta %u)\n",
		chg->input_ua, iinlim, ta);

	return ret;
}

static unsigned int ncp1854_cv_sel(unsigned int uv)
{
	if (uv < VBAT_SET_BASE_UV)
		uv = VBAT_SET_BASE_UV;
	if (uv > VBAT_SET_BASE_UV + VBAT_SET_CTRL_VBAT_MASK * VBAT_SET_STEP_UV)
		uv = VBAT_SET_BASE_UV + VBAT_SET_CTRL_VBAT_MASK * VBAT_SET_STEP_UV;

	return (uv - VBAT_SET_BASE_UV) / VBAT_SET_STEP_UV;
}

/* Program the regulation point without touching the cached target. */
static int ncp1854_program_cv(struct ncp1854_charger *chg, unsigned int uv)
{
	unsigned int sel = ncp1854_cv_sel(uv);
	int ret;

	ret = ncp1854_set_bits(chg, NCP1854_VBAT_SET,
			       VBAT_SET_CTRL_VBAT_MASK, sel);
	dev_dbg(chg->dev, "regulation point %u uV (sel %u)\n",
		VBAT_SET_BASE_UV + sel * VBAT_SET_STEP_UV, sel);

	return ret;
}

static int ncp1854_set_cv(struct ncp1854_charger *chg, unsigned int uv)
{
	chg->cv_uv = VBAT_SET_BASE_UV + ncp1854_cv_sel(uv) * VBAT_SET_STEP_UV;
	chg->cv_weak_uv = 0;

	return ncp1854_program_cv(chg, uv);
}

/* Input current limit that the current port classification asks for. */
static unsigned int ncp1854_port_input_ua(struct ncp1854_charger *chg)
{
	switch (chg->port_type) {
	case NCP1854_PORT_SDP:
		return chg->input_sdp_ua;
	case NCP1854_PORT_CDP:
		return chg->input_cdp_ua;
	case NCP1854_PORT_DCP:
		return chg->input_dcp_ua;
	default:
		/* Unclassified: stay inside the USB 2.0 pre-configuration budget
		 * until we know what we are plugged into.
		 */
		return NCP1854_INPUT_UNCONFIGURED_UA;
	}
}

static int ncp1854_charge_enable(struct ncp1854_charger *chg, bool enable)
{
	int ret;

	if (chg->charge_enabled == enable)
		return 0;

	ret = ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_CHG_EN,
			       enable ? CTRL1_CHG_EN : 0);
	if (ret)
		return ret;

	chg->charge_enabled = enable;
	dev_info(chg->dev, "charging %s\n", enable ? "enabled" : "disabled");

	return 0;
}

/*
 * The chip's reverse boost is the only 5 V source for a downstream device, so
 * expose CTRL1.OTG_EN as a regulator.  usb-conn-gpio enables it through the
 * regulator API while the port is in host mode; the boost and the charger are
 * mutually exclusive, hence charging is parked while the boost runs.
 */
static int ncp1854_hw_init(struct ncp1854_charger *chg);
static int ncp1854_otg_enable(struct regulator_dev *rdev)
{
	struct ncp1854_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	chg->otg_active = true;
	chg->otg_used = true;
	/*
	 * ROUND 207: from now on VBUS is the 5 V we generate ourselves, so
	 * drop whatever charger state was latched before and make the next
	 * rising edge classify a real cable again.  Without this the PMIC
	 * CHRDET pin and the chip's VIN_SNS saw our own boost as a charger
	 * ("charger plugged in" / port dcp mid host session).
	 */
	chg->vbus = false;
	chg->vbus_since = 0;
	chg->port_type = NCP1854_PORT_UNKNOWN;
	chg->enum_trusted = false;
	ret = ncp1854_charge_enable(chg, false);
	if (ret) {
		chg->otg_active = false;
		goto out;
	}
	ret = ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, CTRL1_OTG_EN);
	if (ret) {
		chg->otg_active = false;
		ncp1854_charge_enable(chg, true);
		goto out;
	}
	dev_info(chg->dev, "OTG boost enabled\n");
out:
	mutex_unlock(&chg->lock);

	return ret;
}

static int ncp1854_otg_disable(struct regulator_dev *rdev)
{
	struct ncp1854_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	chg->otg_active = false;
	ret = ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, 0);
	if (!ret) {
		dev_info(chg->dev, "OTG boost disabled\n");
		ret = ncp1854_charge_enable(chg, chg->vbus && chg->temp_ok);
	}

	/*
	 * ROUND 180: the charger state machine stays in "off" after the boost
	 * (measured on k387: state otg configured -> off, ncp1854/online=0 and
	 * the battery reports "Not charging" for minutes while VBUS is there,
	 * i.e. the phone discharges on a data cable).  The chip does not
	 * re-detect VBUS by itself once it was in OTG mode, so reset its
	 * registers and program the limits again - the vendor's battery thread
	 * effectively did the same by re-running init every 10 s.
	 */
	if (!ret) {
		ret = regmap_write(chg->regmap, NCP1854_CTRL1, CTRL1_REG_RST);
		if (!ret) {
			usleep_range(2000, 3000);
			chg->charge_enabled = false;
			ret = ncp1854_hw_init(chg);
		}
		if (!ret)
			ret = ncp1854_charge_enable(chg, chg->vbus && chg->temp_ok);
		if (!ret) {
			unsigned int st = 0;

			regmap_read(chg->regmap, NCP1854_STATUS, &st);
			dev_info(chg->dev,
				 "charger re-armed after OTG (status=%#x state=%u)\n",
				 st, (st >> 4) & 0xf);
		}
	}
	mutex_unlock(&chg->lock);

	return ret;
}

static int ncp1854_otg_is_enabled(struct regulator_dev *rdev)
{
	struct ncp1854_charger *chg = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	mutex_lock(&chg->lock);
	ret = regmap_read(chg->regmap, NCP1854_CTRL1, &val);
	mutex_unlock(&chg->lock);
	if (ret)
		return ret;

	return !!(val & CTRL1_OTG_EN);
}

static const struct regulator_ops ncp1854_otg_ops = {
	.enable = ncp1854_otg_enable,
	.disable = ncp1854_otg_disable,
	.is_enabled = ncp1854_otg_is_enabled,
};

static const struct regulator_desc ncp1854_otg_desc = {
	.name = "ncp1854_otg",
	.of_match = "otg",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &ncp1854_otg_ops,
	.n_voltages = 1,
	.fixed_uV = 5000000,
};

static int ncp1854_hw_init(struct ncp1854_charger *chg)
{
	int ret;

	/* Configure with charging off, the caller arms it afterwards. */
	ret = ncp1854_charge_enable(chg, false);
	if (ret)
		return ret;

	/*
	 * Both timers off: with CHGTO_DIS and WDTO_DIS set the chip keeps
	 * charging until the battery is full without anyone having to kick a
	 * watchdog, which is what the vendor's battery thread effectively did
	 * (it re-ran the whole init every ten seconds).
	 */
	ret = ncp1854_set_bits(chg, NCP1854_CTRL2,
			       CTRL2_WDTO_DIS | CTRL2_CHGTO_DIS |
			       CTRL2_TRANS_EN | CTRL2_IINSET_PIN_EN |
			       CTRL2_AICL_EN,
			       CTRL2_WDTO_DIS | CTRL2_CHGTO_DIS |
			       CTRL2_AICL_EN);
	if (ret)
		return ret;

	/* Weak charge current 300 mA (code 3) and VFET 3.4 V (code 3). */
	ret = ncp1854_set_bits(chg, NCP1854_MISC_SET,
			       MISC_SET_IWEAK_MASK | MISC_SET_CTRL_VFET_MASK,
			       (3 << 5) | (3 << 2));
	if (ret)
		return ret;

	/* End of charge current 100 mA (code 6): vendor CHARGING_FULL_CURRENT and
	 * the threshold R200's full latch uses - see docs/39 section 8. */
	ret = ncp1854_set_bits(chg, NCP1854_IBAT_SET, IBAT_SET_IEOC_MASK,
			       6 << IBAT_SET_IEOC_SHIFT);
	if (ret)
		return ret;

	ret = ncp1854_set_cv(chg, chg->cv_uv);
	if (ret)
		return ret;

	ret = ncp1854_set_ichg(chg, chg->ichg_ua);
	if (ret)
		return ret;

	/* ROUND 197: the input budget belongs to the port classification. */
	return ncp1854_set_iinlim(chg, ncp1854_port_input_ua(chg));
}

/*
 * ROUND 196: the battery's state of charge, used to decide whether a charge-done
 * / full state is believable.  Must be called without chg->lock held: the
 * battery driver calls back into our set_property(), so taking its lock from
 * inside ours would invert the order.
 */
static int ncp1854_read_soc(struct ncp1854_charger *chg)
{
	union power_supply_propval val;

	if (!chg->batt_psy)
		chg->batt_psy = power_supply_get_by_name("battery");
	if (!chg->batt_psy)
		return -1;

	if (power_supply_get_property(chg->batt_psy,
				      POWER_SUPPLY_PROP_CAPACITY, &val))
		return -1;

	return val.intval;
}

/* Battery temperature in deci-degrees C, -1 when the gauge cannot tell. */
static int ncp1854_read_batt_temp(struct ncp1854_charger *chg)
{
	union power_supply_propval val;

	if (!chg->batt_psy)
		chg->batt_psy = power_supply_get_by_name("battery");
	if (!chg->batt_psy)
		return -1;

	if (power_supply_get_property(chg->batt_psy, POWER_SUPPLY_PROP_TEMP,
				      &val))
		return -1;

	return val.intval;
}

/* Pack voltage in uV, 0 when the gauge cannot tell. */
static int ncp1854_read_batt_uv(struct ncp1854_charger *chg)
{
	union power_supply_propval val;

	if (!chg->batt_psy)
		chg->batt_psy = power_supply_get_by_name("battery");
	if (!chg->batt_psy)
		return 0;

	if (power_supply_get_property(chg->batt_psy,
				      POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		return 0;

	return val.intval;
}

/* ROUND 200: measured pack current, or -1 when the gauge cannot read it. */
static int ncp1854_read_batt_current(struct ncp1854_charger *chg)
{
	union power_supply_propval val;

	if (!chg->batt_psy)
		chg->batt_psy = power_supply_get_by_name("battery");
	if (!chg->batt_psy)
		return -1;

	if (power_supply_get_property(chg->batt_psy,
				      POWER_SUPPLY_PROP_CURRENT_NOW, &val))
		return -1;

	return val.intval;
}

static unsigned int ncp1854_read_state(struct ncp1854_charger *chg)
{
	unsigned int status;

	if (regmap_read(chg->regmap, NCP1854_STATUS, &status))
		return chg->state;

	chg->state = (status & STATUS_STATE_MASK) >> STATUS_STATE_SHIFT;
	chg->present = !!(status & STATUS_BATFET);

	return chg->state;
}

static int ncp1854_get_health(struct ncp1854_charger *chg)
{
	unsigned int vin, vbat, temp, bst;

	if (regmap_read(chg->regmap, NCP1854_VIN_SNS, &vin) ||
	    regmap_read(chg->regmap, NCP1854_VBAT_SNS, &vbat) ||
	    regmap_read(chg->regmap, NCP1854_TEMP_SNS, &temp) ||
	    regmap_read(chg->regmap, NCP1854_BST_INT, &bst))
		return POWER_SUPPLY_HEALTH_UNKNOWN;

	if (temp & TEMP_SNS_TSD)
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	if (vin & (VIN_SNS_VINOVLO | VIN_SNS_VBUSOV) || bst & BST_INT_VBUSOV)
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	if (vbat & VBAT_SNS_VBAT_OV)
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	if (temp & (TEMP_SNS_TM1 | TEMP_SNS_TM2))
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	if (vbat & VBAT_SNS_NTC_RMV)
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	if (bst & BST_INT_VBAT_NOK)
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;

	return POWER_SUPPLY_HEALTH_GOOD;
}

static int ncp1854_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct ncp1854_charger *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ncp1854_read_state(chg);
		/* ROUND 200: the latch is the vendor's bat_full. */
		if (chg->full_latched) {
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		}
		val->intval = ncp1854_state_to_psy[chg->state];
		/* ROUND 196: STATE 6 only means "charge terminated".  Reporting
		 * FULL at 5 % SOC (seen on the bench) hides a not-charging fault
		 * from every userspace battery monitor, so cross-check the SOC.
		 */
		if (val->intval == POWER_SUPPLY_STATUS_FULL &&
		    chg->soc >= 0 && chg->soc < 95)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		/* ROUND 197: charging may be gated by the port or the pack
		 * temperature even though the chip still reports a live state.
		 */
		if (!chg->charge_enabled)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		/* ROUND 199: cached poll result (PMIC CHRDET); reading the
		 * battery supply here would nest two driver locks. */
		val->intval = chg->vbus;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ncp1854_read_state(chg);
		val->intval = chg->present;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ncp1854_read_state(chg);
		if (!chg->temp_ok) {
			val->intval = chg->batt_temp > chg->temp_max_c * 10 ?
				      POWER_SUPPLY_HEALTH_OVERHEAT :
				      POWER_SUPPLY_HEALTH_COLD;
			break;
		}
		if (chg->state == NCP1854_STATE_FAULT ||
		    chg->state == NCP1854_STATE_OTG_FAULT)
			val->intval = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		else
			val->intval = ncp1854_get_health(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ncp1854_read_state(chg);
		if (!chg->temp_ok) {
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		switch (chg->state) {
		case NCP1854_STATE_FULL_CHARGE:
		case NCP1854_STATE_VOLTAGE_CHARGE:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case NCP1854_STATE_SAFE_CHARGE:
		case NCP1854_STATE_PRE_CHARGE:
		case NCP1854_STATE_WEAK_CHARGE:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		switch (chg->port_type) {
		case NCP1854_PORT_SDP:
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
			break;
		case NCP1854_PORT_CDP:
			val->intval = POWER_SUPPLY_USB_TYPE_CDP;
			break;
		case NCP1854_PORT_DCP:
			val->intval = POWER_SUPPLY_USB_TYPE_DCP;
			break;
		default:
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			break;
		}
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->charge_enabled ? chg->ichg_ua : 0;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = chg->input_ua;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->cv_uv;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "NCP1854";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "ON Semiconductor";
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&chg->lock);

	return ret;
}

static int ncp1854_set_property(struct power_supply *psy,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct ncp1854_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	mutex_lock(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		if (!val->intval) {
			ret = ncp1854_charge_enable(chg, false);
			break;
		}
		ret = ncp1854_set_ichg(chg, val->intval);
		if (!ret)
			ret = ncp1854_charge_enable(chg, true);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = ncp1854_set_iinlim(chg, val->intval);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = ncp1854_set_cv(chg, val->intval);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&chg->lock);

	return ret;
}

static int ncp1854_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property ncp1854_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

/*
 * ROUND 181: leave the OTG latch the way the vendor's charger thread does.
 *
 * The NCP1854 keeps reporting "OTG configured"/"off" after a boost session and
 * never re-detects VBUS by itself; Android gets away with it because its
 * battery thread re-runs the whole init continuously.  Re-run the documented
 * exit sequence plus the init whenever the chip is stuck off while it should be
 * charging.
 */
/*
 * ROUND 196: repair a latched charger state.
 *
 * The chip can sit in STATE_FAULT (or stay OFF with VBUS present, or claim
 * charge-done at a low SOC) and it never leaves those states on its own.  The
 * vendor's battery thread solved this by re-running ChargerHwInit() and
 * charging_enable() every few seconds; we do it here, but only while the chip is
 * actually unhealthy and with a bounded retry budget so a real hardware fault
 * cannot turn into an I2C/log storm.
 */
#define NCP1854_RECOVER_MAX_ATTEMPTS	8

/*
 * ROUND 207: bring the reverse boost back without leaving host mode.
 *
 * The chip latches OTG_FAULT when its 5 V output glitches (typically: the
 * downstream device is unplugged, or is plugged and pulls the rail down) and
 * stays there until OTG_EN sees a new edge.  The repair path below cannot be
 * used for this: it clears OTG_EN and arms the charger instead, which is the
 * opposite of what a host-mode port needs.  First try the documented OTG_EN
 * 0 -> 1 edge; if the latch survives it, reset the chip like the exit path in
 * ncp1854_otg_disable() does and re-enter OTG mode.
 */
static void ncp1854_rearm_otg_boost(struct ncp1854_charger *chg, unsigned int attempt)
{
	unsigned int status = 0;

	mutex_lock(&chg->lock);
	ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, 0);
	usleep_range(2000, 3000);
	if (attempt > 1) {
		regmap_write(chg->regmap, NCP1854_CTRL1, CTRL1_REG_RST);
		usleep_range(2000, 3000);
		chg->charge_enabled = false;
		chg->vbus = false;
		chg->port_type = NCP1854_PORT_UNKNOWN;
		chg->enum_trusted = false;
		ncp1854_hw_init(chg);
		usleep_range(2000, 3000);
	}
	ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, CTRL1_OTG_EN);
	regmap_read(chg->regmap, NCP1854_STATUS, &status);
	chg->state = (status & STATUS_STATE_MASK) >> STATUS_STATE_SHIFT;
	mutex_unlock(&chg->lock);

	dev_info(chg->dev, "OTG boost re-armed (attempt %u): state %s (status %#x)\n",
		 attempt, ncp1854_state_names[chg->state], status);
}

static void ncp1854_check_and_recover(struct ncp1854_charger *chg)
{
	unsigned int status = 0, ch1 = 0, ch2 = 0, bst = 0, vin = 0;
	unsigned int state;
	bool vbus, unhealthy;

	mutex_lock(&chg->lock);
	ncp1854_read_state(chg);
	state = chg->state;
	if (regmap_read(chg->regmap, NCP1854_VIN_SNS, &vin))
		vin = 0;
	mutex_unlock(&chg->lock);

	vbus = chg->vbus;	/* ROUND 199: PMIC CHRDET, refreshed by update_port() */

	/*
	 * ROUND 207: while the reverse boost is on, the boost is the only 5 V
	 * source for the downstream device, and the charger state machine is
	 * not running.  Measured on k419: unplugging a device made the chip
	 * latch OTG_FAULT, "charger unplugged" fired on the phantom CHRDET
	 * drop, and 8 "repairs" cleared OTG_EN while the regulator core still
	 * believed the boost was enabled - the next device could not even
	 * enumerate until the role was cycled.  So while boosting, the only
	 * "repair" is to keep the boost running.
	 */
	if (chg->otg_active) {
		if (state == NCP1854_STATE_OTG_SETUP ||
		    state == NCP1854_STATE_OTG_UNCONF ||
		    state == NCP1854_STATE_OTG_CONF) {
			if (chg->recover_attempts) {
				dev_info(chg->dev,
					 "OTG boost healthy again after %u re-arm(s)\n",
					 chg->recover_attempts);
				chg->recover_attempts = 0;
				chg->recover_delay_ms = 0;
			}
			chg->fault_logged = false;
			return;
		}

		if (chg->recover_attempts >= NCP1854_RECOVER_MAX_ATTEMPTS) {
			if (!chg->fault_logged) {
				chg->fault_logged = true;
				dev_err(chg->dev,
					"OTG boost still not running (%s) after %u re-arms, leaving it alone until the next plug event\n",
					ncp1854_state_names[state],
					NCP1854_RECOVER_MAX_ATTEMPTS);
			}
			return;
		}

		if (!chg->recover_attempts)
			dev_warn(chg->dev,
				 "OTG boost not running (state %s, vin %#x) -> re-arming\n",
				 ncp1854_state_names[state], vin);
		chg->recover_attempts++;
		ncp1854_rearm_otg_boost(chg, chg->recover_attempts);
		return;
	}

	/*
	 * ROUND 200b: a latched "full" keeps the chip off on purpose (vendor
	 * BAT_BatteryFullAction), so "OFF with VBUS" is not a fault then.
	 */
	if (chg->full_latched) {
		chg->recover_attempts = 0;
		return;
	}

	/* ROUND 202: a fault means the input glitched (typically a cable
	 * swap); the enumeration verdict from before it cannot be reused. */
	if ((state == NCP1854_STATE_FAULT ||
	     state == NCP1854_STATE_OTG_FAULT) && chg->enum_trusted) {
		chg->enum_trusted = false;
		if (chg->port_type != NCP1854_PORT_UNKNOWN) {
			chg->port_type = NCP1854_PORT_UNKNOWN;
			dev_info(chg->dev,
				 "input fault: re-classifying the port\n");
		}
	}

	unhealthy = (state == NCP1854_STATE_FAULT) ||
		    (state == NCP1854_STATE_OTG_FAULT) ||
		    (state == NCP1854_STATE_OFF && vbus) ||
		    (state == NCP1854_STATE_CHARGE_DONE &&
		     chg->soc >= 0 && chg->soc < 95);

	if (!unhealthy) {
		if (chg->recover_attempts) {
			dev_info(chg->dev, "charger healthy again after %u attempt(s)\n",
				 chg->recover_attempts);
			chg->recover_attempts = 0;
			chg->recover_delay_ms = 0;
		}
		chg->fault_logged = false;
		return;
	}

	if (chg->recover_attempts >= NCP1854_RECOVER_MAX_ATTEMPTS) {
		if (!chg->fault_logged) {
			chg->fault_logged = true;
			dev_err(chg->dev,
				"charger still unhealthy (%s) after %u repairs, leaving it alone until the next plug event\n",
				ncp1854_state_names[state],
				NCP1854_RECOVER_MAX_ATTEMPTS);
		}
		return;
	}

	if (!chg->recover_attempts) {
		regmap_read(chg->regmap, NCP1854_CH1_INT, &ch1);
		regmap_read(chg->regmap, NCP1854_CH2_INT, &ch2);
		regmap_read(chg->regmap, NCP1854_BST_INT, &bst);
		/* The chip latches the cause in its interrupt registers; print it
		 * once per episode so a real fault can be told apart from a
		 * latched state after e.g. an OTG session.
		 */
		dev_warn(chg->dev,
			 "charger unhealthy: state %s, soc %d%%, vin %#x, ch1 %#x, ch2 %#x, bst %#x -> re-initialising\n",
			 ncp1854_state_names[state], chg->soc, vin, ch1, ch2, bst);
	}

	chg->recover_attempts++;

	mutex_lock(&chg->lock);
	chg->charge_enabled = false;	/* force the write in hw_init/enable */
	chg->otg_active = false;
	ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, 0);
	ncp1854_hw_init(chg);
	ncp1854_charge_enable(chg, chg->vbus && chg->temp_ok);
	regmap_read(chg->regmap, NCP1854_STATUS, &status);
	chg->state = (status & STATUS_STATE_MASK) >> STATUS_STATE_SHIFT;
	mutex_unlock(&chg->lock);

	dev_info(chg->dev, "charger repair %u/%u: state %s (status %#x)\n",
		 chg->recover_attempts, NCP1854_RECOVER_MAX_ATTEMPTS,
		 ncp1854_state_names[chg->state], status);
}

static void ncp1854_converge_after_otg(struct ncp1854_charger *chg)
{
	unsigned int status = 0;
	u8 state;

	if (!chg->otg_used || chg->otg_active)
		return;

	if (regmap_read(chg->regmap, NCP1854_STATUS, &status))
		return;

	state = (status >> 4) & 0xf;
	if (state != NCP1854_STATE_OFF &&
	    state != NCP1854_STATE_OTG_SETUP &&
	    state != NCP1854_STATE_OTG_UNCONF)
		return;

	mutex_lock(&chg->lock);

	/* vendor exit: OTG_EN = 0 (and make sure charging is not gated) */
	ncp1854_set_bits(chg, NCP1854_CTRL1, CTRL1_OTG_EN, 0);
	chg->otg_active = false;
	chg->charge_enabled = false;
	ncp1854_hw_init(chg);
	ncp1854_charge_enable(chg, chg->vbus && chg->temp_ok);

	regmap_read(chg->regmap, NCP1854_STATUS, &status);

	chg->otg_used = false;	/* R199: one converge per boost session */
	mutex_unlock(&chg->lock);

	dev_info(chg->dev,
		 "post-OTG converge: state %u -> %u (status=%#x)\n",
		 state, (status >> 4) & 0xf, status);
}

/*
 * ROUND 199: where "VBUS is here" really comes from.
 *
 * The vendor HAL never asks the NCP1854: hw_charging_get_charger_det_status()
 * returns pmic_get_register_value(PMIC_RGS_CHRDET), i.e. bit 5 of the MT6328
 * CHR_CON0 register.  Measured on this phone: with a cable the USB device
 * controller happily enumerates on, the NCP1854 can report VIN_SNS=0x13
 * (VBUSUV without VINDET/VCHGDET) while CHRDET stays 1; gating charge enable
 * on the chip's own detector then parks charging and drains the pack.
 *
 * The gauge owns the PMIC register window and exports CHRDET as the battery
 * supply's ONLINE property.  It is read in the poll work, outside chg->lock,
 * because the gauge calls back into this driver's STATUS property - the two
 * driver locks must never nest.
 */
static int ncp1854_read_batt_online(struct ncp1854_charger *chg)
{
	union power_supply_propval val;

	if (!chg->batt_psy)
		chg->batt_psy = power_supply_get_by_name("battery");
	if (!chg->batt_psy)
		return -1;

	if (power_supply_get_property(chg->batt_psy,
				      POWER_SUPPLY_PROP_ONLINE, &val))
		return -1;

	return !!val.intval;
}

/* PMIC CHRDET first, the chip's own VIN detector only as a fallback. */
static bool ncp1854_vbus_present(struct ncp1854_charger *chg, unsigned int *vin)
{
	bool det;

	if (regmap_read(chg->regmap, NCP1854_VIN_SNS, vin))
		return chg->pmic_chrdet > 0;

	det = (*vin & VIN_SNS_VINDET) && (*vin & VIN_SNS_VCHGDET);

	if (chg->pmic_chrdet < 0)
		return det;

	if (det != !!chg->pmic_chrdet && chg->vin_mismatch != chg->pmic_chrdet) {
		chg->vin_mismatch = chg->pmic_chrdet;
		dev_warn(chg->dev,
			 "VBUS: PMIC CHRDET=%d but NCP1854 VIN_SNS=%#x, following CHRDET\n",
			 chg->pmic_chrdet, *vin);
	}

	return chg->pmic_chrdet > 0;
}

/*
 * ROUND 197: classify the port and keep the input budget in sync with it.
 *
 * VBUS comes from the charger's own VIN_SNS (VINDET + VCHGDET), the "a host
 * answered us" bit from the USB device controller: it only becomes true once
 * SET_ADDRESS arrived, which a dumb charger never sends.  Until then we stay
 * inside the USB 2.0 pre-configuration budget (100 mA).
 */
static void ncp1854_update_port(struct ncp1854_charger *chg)
{
	enum ncp1854_port_type type = chg->port_type;
	unsigned int vin = 0;
	bool vbus, enumerated = false;
	int ret;

	/*
	 * ROUND 207: while the reverse boost is on, VBUS is our own 5 V.
	 * CHRDET (and the chip's VIN_SNS) see it, which used to be latched as
	 * "charger plugged in" and classified as a DCP in the middle of a host
	 * session; when the downstream device was removed CHRDET dropped and
	 * "charger unplugged" fired on a port that was never charging.  A
	 * boosting port has no charger, so leave the charger state alone.
	 */
	if (chg->otg_active) {
		if (chg->vbus) {
			chg->vbus = false;
			chg->vbus_since = 0;
			chg->port_type = NCP1854_PORT_UNKNOWN;
			chg->enum_trusted = false;
			power_supply_changed(chg->psy);
		}
		return;
	}

	/* ROUND 199: PMIC CHRDET is authoritative (vendor parity). */
	vbus = ncp1854_vbus_present(chg, &vin);

	if (!vbus) {
		if (!chg->vbus)
			return;
		chg->vbus = false;
		chg->vbus_since = 0;
		chg->port_type = NCP1854_PORT_UNKNOWN;
		mutex_lock(&chg->lock);
		ncp1854_charge_enable(chg, false);
		ncp1854_set_iinlim(chg, NCP1854_INPUT_UNCONFIGURED_UA);
		mutex_unlock(&chg->lock);
		dev_info(chg->dev, "charger unplugged\n");

		power_supply_changed(chg->psy);
		return;
	}

	if (!chg->vbus) {
		chg->vbus = true;
		chg->vbus_since = jiffies;
		chg->port_type = NCP1854_PORT_UNKNOWN;
		/*
		 * ROUND 205: at a rising edge an honest verdict is "not
		 * enumerated" (there was no VBUS a moment ago).  If the glue
		 * still claims it enumerated, that is the previous session's
		 * state - no CHRDET interrupt in this port - and trusting it
		 * would classify a wall charger as a PC again.
		 */
		chg->enum_trusted = !(chg->usb_enumerated &&
				      chg->usb_enumerated());
		dev_info(chg->dev, "charger plugged in, classifying the port\n");
	}

	/* ROUND 202: an enumeration seen before the last input glitch says
	 * nothing about what is attached now. */
	if (chg->usb_enumerated && chg->enum_trusted)
		enumerated = chg->usb_enumerated();

	if (enumerated) {
		type = NCP1854_PORT_SDP;
	} else if (chg->port_type == NCP1854_PORT_UNKNOWN &&
		   time_after(jiffies, chg->vbus_since +
			      msecs_to_jiffies(NCP1854_ENUM_TIMEOUT_MS))) {
		type = NCP1854_PORT_DCP;
	}

	if (type == chg->port_type)
		return;

	chg->port_type = type;
	mutex_lock(&chg->lock);
	ret = ncp1854_set_iinlim(chg, ncp1854_port_input_ua(chg));
	mutex_unlock(&chg->lock);
	dev_info(chg->dev, "port %s: input limit %u uA%s\n",
		 ncp1854_port_names[type], ncp1854_port_input_ua(chg),
		 ret ? " (write failed)" : "");
	power_supply_changed(chg->psy);
}

/* Vendor cust_charging.h: charge window 0..50 C, resume at 6 C / 47 C. */
static void ncp1854_update_thermal(struct ncp1854_charger *chg)
{
	bool ok = chg->temp_ok;

	if (chg->batt_temp < 0) {
		chg->temp_ok = true;	/* no gauge data: never block charging */
		return;
	}

	if (ok) {
		if (chg->batt_temp < chg->temp_min_c * 10 ||
		    chg->batt_temp > chg->temp_max_c * 10)
			ok = false;
	} else if (chg->batt_temp >= (chg->temp_min_c + NCP1854_TEMP_COLD_RESUME_C) * 10 &&
		   chg->batt_temp <= (chg->temp_max_c - NCP1854_TEMP_HOT_RESUME_C) * 10) {
		ok = true;
	}

	if (ok == chg->temp_ok)
		return;

	chg->temp_ok = ok;
	dev_info(chg->dev, "battery temp %d deci-C: charging %s\n",
		 chg->batt_temp, ok ? "resumed" : "suspended");
	power_supply_changed(chg->psy);
}

/*
 * ROUND 206: a VBUS transient can reset the NCP1854 to its power-on defaults,
 * where CTRL2=0x16 (watchdog and charge timer armed, AICL off), CTRL_VBAT=0x0c
 * (3.6 V) and IBAT_SET=0x26 (1 A, IEOC code 2).  The driver only configured the
 * chip at probe time, so that state stuck: measured on k419 the chip bounced
 * between "safe charge" and "wait/standby" and the pack discharged.
 *
 * Our init sets WDTO_DIS, which defaults to 0, so it doubles as a "my settings
 * are still there" marker - re-apply the whole configuration when it reads 0.
 */
static void ncp1854_check_config(struct ncp1854_charger *chg)
{
	unsigned int ctrl2;

	if (!chg->vbus || chg->otg_active || chg->full_latched)
		return;
	if (regmap_read(chg->regmap, NCP1854_CTRL2, &ctrl2))
		return;
	if (ctrl2 & CTRL2_WDTO_DIS)
		return;
	if (time_before(jiffies, chg->last_reinit + msecs_to_jiffies(2000)))
		return;

	chg->last_reinit = jiffies;
	mutex_lock(&chg->lock);
	dev_info(chg->dev,
		 "chip lost its configuration (CTRL2=%#x), re-initialising\n",
		 ctrl2);
	ncp1854_hw_init(chg);
	ncp1854_charge_enable(chg, chg->temp_ok && !chg->otg_active);
	mutex_unlock(&chg->lock);
}

static void ncp1854_update_charging(struct ncp1854_charger *chg)
{
	/* ROUND 200: vendor BAT_BatteryFullAction() keeps CHG_EN off. */
	bool enable = chg->vbus && chg->temp_ok && !chg->otg_active &&
		      !chg->full_latched;

	mutex_lock(&chg->lock);
	ncp1854_charge_enable(chg, enable);
	mutex_unlock(&chg->lock);
}

/*
 * The vendor HAL pulls the regulation point down to 4.0 V while the chip
 * reports a weak-source state (CTRL_VBAT = 0x1c) so a sagging adapter can
 * recover; restore the configured CV as soon as it leaves those states.
 */
static void ncp1854_update_weak_cv(struct ncp1854_charger *chg)
{
	bool weak = chg->state == NCP1854_STATE_WEAK_WAIT ||
		    chg->state == NCP1854_STATE_WEAK_SAFE ||
		    chg->state == NCP1854_STATE_WEAK_CHARGE;
	int ret;

	if (weak && !chg->cv_weak_uv) {
		mutex_lock(&chg->lock);
		ret = ncp1854_program_cv(chg, NCP1854_WEAK_CV_UV);
		if (!ret)
			chg->cv_weak_uv = NCP1854_WEAK_CV_UV;
		mutex_unlock(&chg->lock);
		if (!ret)
			dev_info(chg->dev, "weak source: regulation point 4.0 V\n");
	} else if (!weak && chg->cv_weak_uv) {
		chg->cv_weak_uv = 0;
		mutex_lock(&chg->lock);
		ncp1854_program_cv(chg, chg->cv_uv);
		mutex_unlock(&chg->lock);
	}
}

/*
 * ROUND 200: vendor full / top-off / recharge state machine.
 *
 * Android's authority is the MTK battery thread, not the charger chip:
 *
 *   BAT_TopOffModeAction() keeps CV until charging_full_check() is true, i.e.
 *   the measured charge current stays at or below CHARGING_FULL_CURRENT
 *   (100 mA, cust_charging_Z151.h) for six BAT_TASK_PERIOD (10 s) periods, or
 *   MAX_CV_CHARGING_TIME (3 h) expires;
 *   BAT_BatteryFullAction() then latches bat_full and disables charging, and
 *   the latch only clears when the pack relaxes below RECHARGING_VOLTAGE
 *   (this phone's vendor DTB: 4220 mV), which is also when the next CC cycle
 *   starts.
 *
 * The chip's own IEOC (IBAT_SET[6:4] = 6 -> 100 mA) is what produces the
 * CHARGE_DONE/DPP state, so the state is the hint and the measured current is
 * the confirmation.  Keeping CHG_EN off while latched is what lets the pack
 * relax like Android's, instead of being held at CV by the chip's DPP pulses.
 */
static void ncp1854_update_full(struct ncp1854_charger *chg)
{
	int cur = ncp1854_read_batt_current(chg);
	bool at_cv, done;

	/* ROUND 207: boosting is not charging; keep the full latch as it was. */
	if (chg->otg_active)
		return;

	if (!chg->vbus) {
		if (chg->full_latched)
			dev_info(chg->dev, "charger unplugged, full latch cleared\n");
		chg->full_latched = false;
		chg->full_since = 0;
		chg->topoff_since = 0;
		return;
	}

	at_cv = chg->state == NCP1854_STATE_VOLTAGE_CHARGE ||
		chg->state == NCP1854_STATE_FULL_CHARGE;
	done = chg->state == NCP1854_STATE_CHARGE_DONE ||
	       chg->state == NCP1854_STATE_DPP;

	if (chg->full_latched) {
		if (chg->batt_uv > 0 && chg->batt_uv < (int)chg->recharge_uv) {
			chg->full_latched = false;
			chg->full_since = 0;
			chg->topoff_since = 0;
			dev_info(chg->dev,
				 "recharge at %d uV (threshold %u uV)\n",
				 chg->batt_uv, chg->recharge_uv);
		}
		return;
	}

	if (at_cv && !chg->topoff_since)
		chg->topoff_since = jiffies;

	if ((at_cv || done) && cur >= 0 && cur <= NCP1854_FULL_CURRENT_UA) {
		if (!chg->full_since)
			chg->full_since = jiffies;
		if (time_after(jiffies, chg->full_since +
			       msecs_to_jiffies(NCP1854_FULL_HOLD_MS))) {
			chg->full_latched = true;
			chg->full_since = 0;
			dev_info(chg->dev,
				 "battery full: %d mA held for %u s, charging disabled\n",
				 cur / 1000, NCP1854_FULL_HOLD_MS / 1000);
			return;
		}
	} else {
		chg->full_since = 0;
	}

	if (chg->topoff_since &&
	    time_after(jiffies, chg->topoff_since +
		       msecs_to_jiffies(NCP1854_MAX_TOPOFF_MS))) {
		chg->full_latched = true;
		chg->topoff_since = 0;
		dev_info(chg->dev,
			 "top-off time limit (%u h) reached, charging disabled\n",
			 NCP1854_MAX_TOPOFF_MS / 3600000);
	}
}

static void ncp1854_poll_work(struct work_struct *work)
{
	struct ncp1854_charger *chg = container_of(to_delayed_work(work),
						   struct ncp1854_charger,
						   poll_work);
	unsigned int prev;
	unsigned int interval_ms;

	/* SOC/voltage/temperature first: outside the charger lock. */
	chg->soc = ncp1854_read_soc(chg);
	chg->batt_temp = ncp1854_read_batt_temp(chg);
	chg->batt_uv = ncp1854_read_batt_uv(chg);
	chg->pmic_chrdet = ncp1854_read_batt_online(chg);

	/* ROUND 197: port classification, thermal window, charge enable. */
	ncp1854_update_port(chg);
	ncp1854_update_thermal(chg);

	mutex_lock(&chg->lock);
	prev = chg->state;
	ncp1854_read_state(chg);
	mutex_unlock(&chg->lock);

	if (prev != chg->state)
		dev_info(chg->dev, "state %s -> %s\n",
			 ncp1854_state_names[prev],
			 ncp1854_state_names[chg->state]);

	/* ROUND 200: the full latch needs the fresh state and the current. */
	ncp1854_update_full(chg);
	/* ROUND 206: recover from a chip reset before re-arming charging. */
	ncp1854_check_config(chg);
	ncp1854_update_charging(chg);

	power_supply_changed(chg->psy);

	/*
	 * ROUND 181: converge back to charging after an OTG boost session
	 * (rate limited: at most one attempt every 30 s).
	 */
	if (chg->otg_used &&
	    time_after(jiffies, chg->last_converge + msecs_to_jiffies(30000))) {
		chg->last_converge = jiffies;
		ncp1854_converge_after_otg(chg);
	}

	/* ROUND 196: repair latched FAULT / OFF / premature charge-done. */
	ncp1854_check_and_recover(chg);

	/* ROUND 197: derate the regulation point on a weak adapter. */
	ncp1854_update_weak_cv(chg);

	/* Poll quickly while classifying or repairing, slowly when all is well. */
	if (chg->otg_active)
		/* ROUND 207: watch the boost latch while the port is host. */
		interval_ms = 1000;
	else if (chg->vbus && chg->port_type == NCP1854_PORT_UNKNOWN)
		interval_ms = 250;
	else if (chg->vbus)
		/* ROUND 202: 500 ms so a quick cable swap is actually seen. */
		interval_ms = 500;
	else
		interval_ms = chg->recover_attempts ? 1000 : 5000;

	schedule_delayed_work(&chg->poll_work, msecs_to_jiffies(interval_ms));
}

/*
 * ROUND 197: advertised USB port types.  struct power_supply_desc carries them
 * as a bitmap of BIT(POWER_SUPPLY_USB_TYPE_*).  A CDP is never detected by this
 * driver (that needs the PMIC BC1.1 block) but is listed so the value is
 * meaningful if a future detector starts reporting it.
 */
static const u32 ncp1854_usb_types =
	/* ROUND 199: UNKNOWN is reported before the port is classified, and
	 * the core warns (and fails the read) when the value is not in this
	 * bitmap, so it has to be listed. */
	BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
	BIT(POWER_SUPPLY_USB_TYPE_SDP) |
	BIT(POWER_SUPPLY_USB_TYPE_DCP) |
	BIT(POWER_SUPPLY_USB_TYPE_CDP);

static const struct regmap_config ncp1854_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = NCP1854_MAX_REG,
};

static int ncp1854_parse_dt(struct ncp1854_charger *chg)
{
	struct device_node *np = chg->dev->of_node;
	unsigned int val;
	int ret;

	chg->ichg_ua = 500000;
	chg->input_ua = 500000;
	chg->cv_uv = 4200000;
	/* ROUND 197: per-port input budgets (vendor: SDP 550, CDP 650, DCP 1050;
	 * the DCP default is raised because this phone draws more than the
	 * vendor's PMIC-charger board did while the modem/display are up).
	 */
	chg->input_sdp_ua = 500000;
	chg->input_cdp_ua = 1000000;
	chg->input_dcp_ua = 1500000;
	chg->temp_min_c = 0;
	chg->temp_max_c = 50;
	chg->recharge_uv = 4220000;

	ret = of_property_read_u32(np, "constant-charge-current-max-microamp",
				   &chg->ichg_ua);
	if (ret && ret != -EINVAL)
		return ret;

	ret = of_property_read_u32(np, "input-current-limit-microamp",
				   &chg->input_ua);
	if (ret && ret != -EINVAL)
		return ret;
	/* Legacy single limit: it describes a dedicated charger, i.e. DCP. */
	if (chg->input_ua != 500000)
		chg->input_dcp_ua = chg->input_ua;

	ret = of_property_read_u32(np, "input-current-limit-sdp-microamp",
				   &chg->input_sdp_ua);
	if (ret && ret != -EINVAL)
		return ret;

	ret = of_property_read_u32(np, "input-current-limit-cdp-microamp",
				   &chg->input_cdp_ua);
	if (ret && ret != -EINVAL)
		return ret;

	ret = of_property_read_u32(np, "input-current-limit-dcp-microamp",
				   &chg->input_dcp_ua);
	if (ret && ret != -EINVAL)
		return ret;

	ret = of_property_read_u32(np, "min-charge-temperature-celsius", &val);
	if (!ret)
		chg->temp_min_c = val;

	ret = of_property_read_u32(np, "max-charge-temperature-celsius", &val);
	if (!ret)
		chg->temp_max_c = val;

	ret = of_property_read_u32(np, "recharge-voltage-microvolt", &val);
	if (!ret)
		chg->recharge_uv = val;

	ret = of_property_read_u32(np, "constant-charge-voltage-max-microvolt",
				   &chg->cv_uv);
	if (ret && ret != -EINVAL)
		return ret;

	return 0;
}

static int ncp1854_probe(struct i2c_client *client)
{
	struct ncp1854_charger *chg;
	struct power_supply_config psy_cfg = {};
	struct regulator_config rcfg = { };
	struct regulator_dev *rdev;
	unsigned int id;
	int ret;

	chg = devm_kzalloc(&client->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = &client->dev;
	mutex_init(&chg->lock);
	INIT_DELAYED_WORK(&chg->poll_work, ncp1854_poll_work);

	/* ROUND 197: no plug before the first poll has looked at VIN_SNS. */
	chg->port_type = NCP1854_PORT_UNKNOWN;
	chg->batt_temp = -1;
	chg->temp_ok = true;

	chg->regmap = devm_regmap_init_i2c(client, &ncp1854_regmap_config);
	if (IS_ERR(chg->regmap))
		return dev_err_probe(chg->dev, PTR_ERR(chg->regmap),
				     "failed to init regmap\n");

	ret = regmap_read(chg->regmap, NCP1854_STATUS, &id);
	if (ret)
		return dev_err_probe(chg->dev, ret, "chip does not answer\n");

	ret = ncp1854_parse_dt(chg);
	if (ret)
		return dev_err_probe(chg->dev, ret, "bad device tree\n");

	/*
	 * ROUND 197: the USB controller knows when a host has really addressed
	 * us (SET_ADDRESS); symbol_get() keeps this module loadable on kernels
	 * without the musb glue.  Without the hint every port is classified by
	 * the 1.5 s timeout, i.e. a PC is charged like a DCP.
	 */
	chg->usb_enumerated = symbol_get(v168_usb_host_enumerated);
	if (!chg->usb_enumerated)
		dev_info(chg->dev,
			 "no USB enumeration source, ports are classified by timeout\n");

	ret = ncp1854_hw_init(chg);
	if (ret)
		return dev_err_probe(chg->dev, ret, "failed to init charger\n");

	/*
	 * ROUND 197: only arm charging when a source is actually present; the
	 * port is still unclassified, so ncp1854_hw_init() left the input
	 * budget at the USB pre-configuration level (100 mA).
	 */
	{
		unsigned int vin = 0;

		/* ROUND 199: no gauge sample yet - use the chip's detector. */
		chg->pmic_chrdet = -1;
		/* ROUND 202: boot on a PC is the normal case; a fault or a fresh
		 * VBUS rise re-arms the verdict. */
		chg->enum_trusted = true;
		regmap_read(chg->regmap, NCP1854_VIN_SNS, &vin);
		chg->vbus = (vin & VIN_SNS_VINDET) && (vin & VIN_SNS_VCHGDET);
		if (chg->vbus)
			chg->vbus_since = jiffies;
	}
	ncp1854_update_charging(chg);

	/* Optional: the board may route VBUS through the chip's reverse boost. */
	rcfg.dev = chg->dev;
	rcfg.driver_data = chg;
	rcfg.of_node = of_get_child_by_name(chg->dev->of_node, "otg");
	if (rcfg.of_node) {
		rdev = devm_regulator_register(chg->dev, &ncp1854_otg_desc, &rcfg);
		if (IS_ERR(rdev))
			return dev_err_probe(chg->dev, PTR_ERR(rdev),
					     "failed to register the OTG boost\n");
	}

	chg->psy_desc.name = "ncp1854";
	chg->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	chg->psy_desc.usb_types = ncp1854_usb_types;
	chg->psy_desc.properties = ncp1854_props;
	chg->psy_desc.num_properties = ARRAY_SIZE(ncp1854_props);
	chg->psy_desc.get_property = ncp1854_get_property;
	chg->psy_desc.set_property = ncp1854_set_property;
	chg->psy_desc.property_is_writeable = ncp1854_property_is_writeable;

	psy_cfg.drv_data = chg;

	chg->psy = devm_power_supply_register(chg->dev, &chg->psy_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(chg->dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	i2c_set_clientdata(client, chg);

	ncp1854_read_state(chg);
	dev_info(chg->dev,
		 "ready: state %s, %u uA charge, %u uA input, %u uV cv\n",
		 ncp1854_state_names[chg->state], chg->ichg_ua,
		 chg->input_ua, chg->cv_uv);

	/* ROUND 196: 2 s first look so a latched fault at boot is repaired
	 * before the user notices a discharging pack.
	 */
	schedule_delayed_work(&chg->poll_work, msecs_to_jiffies(2000));

	return 0;
}

static void ncp1854_remove(struct i2c_client *client)
{
	struct ncp1854_charger *chg = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chg->poll_work);
	if (chg->usb_enumerated) {
		symbol_put(v168_usb_host_enumerated);
		chg->usb_enumerated = NULL;
	}
	mutex_lock(&chg->lock);
	ncp1854_charge_enable(chg, false);
	mutex_unlock(&chg->lock);
}

static const struct of_device_id ncp1854_of_match[] = {
	{ .compatible = "onnn,ncp1854" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ncp1854_of_match);

static const struct i2c_device_id ncp1854_i2c_id[] = {
	{ "ncp1854", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, ncp1854_i2c_id);

static struct i2c_driver ncp1854_driver = {
	.driver = {
		.name = "ncp1854",
		.of_match_table = ncp1854_of_match,
	},
	.probe = ncp1854_probe,
	.remove = ncp1854_remove,
	.id_table = ncp1854_i2c_id,
};
module_i2c_driver(ncp1854_driver);

MODULE_AUTHOR("V168 port");
MODULE_DESCRIPTION("ON Semiconductor NCP1854 battery charger");
MODULE_LICENSE("GPL");
