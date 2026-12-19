// SPDX-License-Identifier: GPL-2.0-only
/*
 * PORT(v168): MT6735 + MT6328 audio path probe.
 *
 * Why this exists
 * ===============
 * Mainline has no audio support at all for the MT6735 (postmarketOS' SoC
 * matrix still lists Audio = N, and the mt6735-mainline tree has no audio
 * branch).  Before writing a real ASoC platform/codec/machine driver it has
 * to be settled - cheaply and reversibly - which hardware blocks are really
 * involved on *this* board and in which order they come up.
 *
 * This driver is that probe.  It is deliberately a module with a sysfs
 * trigger instead of a proper ALSA driver for two reasons:
 *
 *   1. the kernel has no sound subsystem enabled yet (`# CONFIG_SOUND is not
 *      set`), so ALSA cannot be used without a full rebuild; and
 *   2. a module can be reloaded/poked many times per boot, so the analogue
 *      bring-up can be bisected live instead of one register sequence per
 *      reboot.
 *
 * What it drives
 * ==============
 * SoC side (AFE/audsys at 0x11220000):
 *   - the ten audio clock gates live in ONE register at audsys + 0x0000,
 *     i.e. AFE_AUDIO_TOP_CON0.  The bit assignment is taken from the vendor
 *     CCF (android_kernel_cyanogen_mt6735, drivers/clk/mediatek/clk-mt6735.c,
 *     `audio_clks[]`):
 *
 *        bit 2  AUDIO_AFE          bit 19 AUDIO_APLL_TUNER
 *        bit 6  AUDIO_I2S          bit 24 AUDIO_ADC
 *        bit 8  AUDIO_22M          bit 25 AUDIO_DAC
 *        bit 9  AUDIO_24M          bit 26 AUDIO_DAC_PREDIS
 *        bit 18 AUDIO_APLL2_TUNER  bit 27 AUDIO_TML
 *
 *     Those are power-DOWN bits protected by mtk_clk_gate_ops_no_setclr
 *     (is_enabled == bit is clear), so clearing a bit turns that gate on.
 *     Bit 14 ("audio bus clock") has the opposite polarity: the vendor's
 *     Auddrv_Bus_Init() writes it to 1 with the comment that the system
 *     leaves it 0.
 *
 *   - the MTKAIF pads are GPIO143/144/145 in function 1:
 *     AUD_CLK_MOSI / AUD_DAT_MISO / AUD_DAT_MOSI.  The board DTS states it
 *     (`audclk-gpio = <143>`, `audmiso-gpio = <144>`, `audmosi-gpio = <145>`)
 *     and this driver selects the pinctrl states "audpmicclk-mode1"/"...-0"
 *     exactly like the vendor's AudDrv_GPIO_PMIC_Select() does.  SoC->PMIC is
 *     AUD_DAT_MOSI, PMIC->SoC is AUD_DAT_MISO, and AUD_CLK_MOSI is the clock
 *     that feeds the PMIC's CLKSQ (the PMIC has no audio crystal of its own).
 *
 * PMIC side (MT6328, reached through the pwrap regmap of the MFD):
 *   - the PMIC contains its own small "PMIC AFE" at 0x2000.. plus the whole
 *     analogue codec (AUDDEC/AUDENC), the charge pump (AUDNCP) and the
 *     loudspeaker amplifier (the SPK_CON and SPK_ANA_CON registers).  The board
 *     declares an external amp pin (`extspkamp-gpio = <117>`) but the vendor
 *     build sets CONFIG_MTK_SPEAKER=y, which compiles the external-amp code
 *     out and uses the internal amplifier; the `extamp` parameter below exists
 *     so that this can be checked rather than assumed.
 *
 *   - the PMIC AFE has its OWN sine generator: PMIC_AFE_TOP_CON0 bit 0 makes
 *     the DAC take its data from the internal sine table instead of from the
 *     MTKAIF link (the vendor uses exactly this for headphone impedance
 *     measurement).  That gives a tone with no DMA, no AFE memory interface,
 *     no IRQ and no ASoC - i.e. the smallest possible end-to-end test of
 *     "SoC clock -> PMIC DAC -> internal speaker amp -> audible sound".
 *
 * Register values come from the vendor MT6735 tree, sound/soc/mediatek/
 * mt_soc_audio_v3/ (the platform this phone actually builds: CONFIG_MT_SND_SOC_V3
 * with CONFIG_MTK_PLATFORM="mt6735"; mt_soc_audio_6755 is the MT6351 variant
 * and must not be used as MT6328 truth).  Functions referenced below:
 *   mt_soc_codec_63xx.c          TurnOnDacPower()/Speaker_Amp_Change()
 *   mt_soc_codec_speaker_63xx.c  Speaker_ClassD_Open()/Apply_Speaker_Gain()
 *
 * Everything here is idempotent and reversible: `off` mutes the amplifier and
 * puts the analogue blocks back to sleep, and unloading the module restores
 * the pads to GPIO mode.
 */
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <dt-bindings/clock/mediatek,mt6735-infracfg.h>
#include <dt-bindings/clock/mediatek,mt6735-topckgen.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

/* ------------------------------------------------------------------ */
/* SoC AFE / audsys (phys 0x11220000)                                  */
/* ------------------------------------------------------------------ */
#define AFE_PHYS_BASE		0x11220000
#define AFE_SIZE		0x10000

#define AFE_AUDIO_TOP_CON0	0x0000
#define AFE_AUDIO_TOP_CON1	0x0004
#define AFE_DAC_CON0		0x0010
#define AFE_DAC_CON0_ENABLE	BIT(0)	/* AFE enable */
#define AFE_DAC_CON1		0x0014
#define AFE_ADDA_TOP_CON0	0x0120
#define AFE_ADDA_UL_DL_CON0	0x0124
#define AFE_ADDA_NEWIF_CFG0	0x0138
#define AFE_ADDA_NEWIF_CFG1	0x013c
#define AFE_SGEN_CON0		0x01f0
#define AFE_IRQ_MCU_CON		0x03a0
#define AFE_CLK_AUDDIV_0	0x05a0
#define AFE_CLK_AUDDIV_1	0x05a4
#define AFE_I2S_CON1		0x0034	/* "I2S DAC out" word format + enable.
					 * This is the port that feeds the
					 * TFA9890 loudspeaker amplifier. */
#define AFE_I2S_CON3		0x004c	/* second I2S DAC port, same layout */
#define AFE_CONN0		0x0020
#define AFE_CONN_24BIT		0x006c
#define AFE_ADDA_DL_SRC2_CON0	0x0108	/* 48 kHz sample-rate converter */
#define AFE_ADDA_DL_SRC2_CON1	0x010c
#define AFE_ADDA_PREDIS_CON0	0x0260
#define AFE_ADDA_PREDIS_CON1	0x0264
#define AFE_CONN1		0x0024	/* matrix: DL1 L (I05) -> O03 */
#define AFE_CONN2		0x0028	/* matrix: DL1 R (I06) -> O04 */
#define AFE_DL1_BASE		0x0040
#define AFE_DL1_CUR		0x0044
#define AFE_DL1_END		0x0048
#define AFE_MEMIF_MSB		0x00cc
#define AFE_MEMIF_PBUF_SIZE	0x03d8
/* matrix bits, from the vendor's mConnectionReg/mConnectionbits tables */
#define AFE_CONN1_DL1_L	BIT(21)
#define AFE_CONN2_DL1_R	BIT(6)

/* audsys clock gates in AFE_AUDIO_TOP_CON0 */
#define AUD_GATE(b)		BIT(b)
#define AUD_GATE_ALL		(AUD_GATE(2) | AUD_GATE(6) | AUD_GATE(8) | \
				 AUD_GATE(9) | AUD_GATE(18) | AUD_GATE(19) | \
				 AUD_GATE(24) | AUD_GATE(25) | AUD_GATE(26) | \
				 AUD_GATE(27))
#define AUD_BUS_CLK		BIT(14)

/* ------------------------------------------------------------------ */
/* MT6328 PMIC: audio top / clock / reset (0x0200-0x0302)               */
/* ------------------------------------------------------------------ */
#define PMIC_TOP_CKPDN_CON0	0x023c
#define PMIC_TOP_CKPDN_CON0_SET	0x023e
#define PMIC_TOP_CKPDN_CON0_CLR	0x0240
#define PMIC_TOP_CKPDN_CON2	0x0248
#define PMIC_TOP_CKPDN_CON2_SET	0x024a
#define PMIC_TOP_CKPDN_CON2_CLR	0x024c
#define PMIC_TOP_CLKSQ		0x028a
#define PMIC_TOP_CLKSQ_SET	0x028c
#define PMIC_TOP_CLKSQ_CLR	0x028e
#define PMIC_TOP_CKPDN_AUD_MASK	0x7000	/* AUDNCP_CLKDIV engine + AUD 26M */

/* MT6328 PMIC: LDO used by the analogue audio blocks */
#define PMIC_LDO_VAUD28_CON0	0x0a04
#define PMIC_LDO_VAUD28_ON	0x8102

/* MT6328 PMIC AFE (codec digital part), 0x2000+ */
#define PMIC_AFE_UL_DL_CON0	0x2000
#define PMIC_AFE_DL_SRC2_CON0_H	0x2002
#define PMIC_AFE_DL_SRC2_CON0_L	0x2004
#define PMIC_AFE_DL_SDM_CON0	0x2006
#define PMIC_AFE_DL_SDM_CON1	0x2008
#define PMIC_AFE_DL_SRC_MON0	0x2016	/* DL path monitors: non-zero means
					 * the PMIC sees its own audio clock */
#define PMIC_AFE_DL_SDM_TEST0	0x2018
#define PMIC_AFE_MON_DEBUG0	0x201a
#define PMIC_AFUNC_AUD_MON0	0x2026
#define PMIC_AFUNC_AUD_MON1	0x2028
#define PMIC_AFE_UP8X_FIFO_LOG_MON0 0x202e
#define PMIC_AFE_UP8X_FIFO_LOG_MON1 0x2030
#define PMIC_AFE_DL_DC_COMP_CFG0 0x2032
#define PMIC_AFE_DL_DC_COMP_CFG1 0x2034
#define PMIC_AFE_DL_DC_COMP_CFG2 0x2036
#define PMIC_AFE_TOP_CON0	0x2012
#define PMIC_AFE_AUDIO_TOP_CON0	0x2014
#define PMIC_AFUNC_AUD_CON0	0x201c
#define PMIC_AFUNC_AUD_CON2	0x2020
#define PMIC_AFE_PMIC_NEWIF_CFG0 0x2038
#define PMIC_AFE_PMIC_NEWIF_CFG2 0x203c
#define PMIC_AFE_SGEN_CFG0	0x2040
#define PMIC_AFE_SGEN_CFG1	0x2042
#define PMIC_AFE_TOP_DL_SINETAB	BIT(0)	/* DL from the internal sine table */

/* MT6328 PMIC analogue: USB/ZCD (0x0800+), speaker (0x0a90+), DAC (0x0cdc+) */
#define PMIC_ZCD_CON0		0x0800
#define PMIC_ZCD_CON4		0x0808
#define PMIC_SPK_CON0		0x0a90
#define PMIC_SPK_CON1		0x0a92
#define PMIC_SPK_CON2		0x0a94
#define PMIC_SPK_CON7		0x0a9e
#define PMIC_SPK_CON9		0x0aa2
#define PMIC_SPK_CON13		0x0aaa
#define PMIC_SPK_ANA_CON0	0x0ab2
#define PMIC_SPK_ANA_CON3	0x0ab6
#define PMIC_AUDNCP_CLKDIV_CON0	0x0d04
#define PMIC_AUDNCP_CLKDIV_CON1	0x0d06
#define PMIC_AUDNCP_CLKDIV_CON2	0x0d08
#define PMIC_AUDNCP_CLKDIV_CON3	0x0d0a
#define PMIC_AUDNCP_CLKDIV_CON4	0x0d0c
#define PMIC_AUDDEC_ANA_CON0	0x0cdc
#define PMIC_AUDDEC_ANA_CON4	0x0ce4
#define PMIC_AUDDEC_ANA_CON5	0x0ce6
#define PMIC_AUDDEC_ANA_CON6	0x0ce8
#define PMIC_AUDDEC_ANA_CON7	0x0cea
#define PMIC_AUDDEC_ANA_CON8	0x0cec

#define SPK_CON0_TRIM		0x3008
#define SPK_CON0_AMP_ON		0x3009
#define SPK_CON0_AMP_OFF	0x3000
#define SPK_CON0_TRIM_OFF	0x3001	/* trim off, class D, 0 dB amp gain */

/* speaker PGA gain field: SPK_ANA_CON0[14:11] */
#define SPK_PGA_GAIN_SHIFT	11
#define SPK_PGA_GAIN_MASK	0x7800

/* external amplifier pin, as declared by the board DTS */
#define V168_EXT_SPK_AMP_GPIO	117

/*
 * ---------------------------------------------------------------------------
 * The loudspeaker is NOT on the PMIC.  It is driven by a discrete NXP/Goodix
 * TFA9890 smart amplifier on I2C2 address 0x34, fed from the SoC's I2S port.
 * The PMIC (MT6328) analogue audio block - the MTKAIF path this probe was
 * originally written for - serves the *earpiece and headset*, which is why
 * making every PMIC register match the vendor byte for byte produced no sound
 * from the loudspeaker at all.
 *
 * Everything below is taken from the phone's own Android side:
 *   - /sys/bus/i2c/devices/2-0034/name == "tfa9890l"
 *   - the vendor kernel's dmesg while the loudspeaker was playing:
 *         W 03 -> R 00 80      revision 0x80 (TFA9890)
 *         R 06 = 000F          AUDIO_CTR
 *         R 09 = 827C          SYS_CTRL
 *         W 06 = 000F
 *         W 09 = 8264, poll reg 00, W 09 = 8265
 *         W 04 = 709B          I2SREG: bits[15:12] = 7 (44.1 kHz),
 *                                     bits[7:6] = 0b10 -> I2S input
 *   - the PMIC analogue register dump taken *while the loudspeaker played* is
 *     identical to the idle dump (SPK_CON0 = 0, AUDDEC_ANA_CON6 = 1,
 *     ZCD_CON0 = 0): the PMIC codec is never powered for loudspeaker playback
 *   - the vendor DL1 platform driver (mt_soc_pcm_dl1.c) routes the memory
 *     interface to the AFE's I2S output
 *     (SetMemoryPathEnable(I2S_OUT_DAC), SetI2SDacOut(), SetI2SDacEnable())
 *     and makes the connection I05->O03 / I06->O04, which this port already
 *     had as AFE_CONN1 bit 21 / AFE_CONN2 bit 6.
 *
 * The register walk replayed here is the one from mainline's
 * sound/soc/codecs/tfa989x.c (Stephan Gerhold): it drives the same part with
 * no firmware at all by bypassing the CoolFlux DSP, which is what makes the
 * loudspeaker reachable without the vendor's binary blob.
 * ---------------------------------------------------------------------------
 */
#define V168_TFA_I2C_BUS	2
#define V168_TFA_I2C_ADDR	0x34
#define V168_TFA_REVISION	0x80

#define TFA_REG_STATUS		0x00
#define TFA_REG_TEMPERATURE	0x02
#define TFA_REG_REVISION	0x03
#define TFA_REG_I2SREG		0x04
#define TFA_REG_AUDIO_CTR	0x06
#define TFA_REG_DCDCBOOST	0x07
#define TFA_REG_SPKR_CAL	0x08
#define TFA_REG_SYS_CTRL	0x09
#define TFA_REG_I2S_SEL		0x0a
#define TFA_REG_HIDE_KEY	0x40
#define TFA_REG_CURRENTSENSE2	0x47
#define TFA_REG_PLL		0x59

/* TFA989X_SYS_CTRL bits */
#define TFA_SYS_CTRL_PWDN	BIT(0)
#define TFA_SYS_CTRL_I2CR	BIT(1)
#define TFA_SYS_CTRL_CFE	BIT(2)
#define TFA_SYS_CTRL_AMPE	BIT(3)
#define TFA_SYS_CTRL_DCA	BIT(4)
#define TFA_SYS_CTRL_SBSL	BIT(5)
#define TFA_SYS_CTRL_AMPC	BIT(6)

#define TFA_I2SREG_CHSA_MSK	GENMASK(7, 6)	/* 0 = DSP bypassed, I2S left */
#define TFA_I2SREG_I2SSR_MSK	GENMASK(15, 12)	/* sample-rate index */
#define TFA_I2S_SEL_SPKR_MSK	GENMASK(10, 9)	/* speaker impedance */
#define TFA_I2S_SEL_DCFG_MSK	GENMASK(14, 11)	/* DCDC compensation */

/*
 * AFE_I2S_CON1 / _CON3, exactly as the vendor's SetI2SDacOut() builds it:
 *   (LR_SWAP << 31) | (rateIdx << 8) | (invLRCK << 5) | (format << 3) |
 *   (wlen << 1) | (lowjitter << 12)
 * with SetI2SDacEnable() then ORing in bit 0.  Android was seen driving the
 * loudspeaker with 0x190B at 44.1 kHz - that is I2S format, 32-bit words,
 * low-jitter mode and enable, which decodes exactly into this layout, so
 * 48 kHz gives 0x180B.  The mapping 48000 -> index 8 is the vendor's own
 * GetDLNewIFFrequency() table.
 */
#define V168_I2S_RATE_IDX_48K	8
#define I2S_FMT_I2S		(1 << 3)
#define I2S_WLEN_32BITS		(1 << 1)
#define I2S_LOWJITTER		(1 << 12)
#define I2S_DAC_ENABLE		BIT(0)
#define AFE_CONN_24BIT_O03O04	0x00000003	/* OUTPUT_DATA_FORMAT_24BIT */

static bool v168_auto_up;
module_param_named(auto_up, v168_auto_up, bool, 0644);
MODULE_PARM_DESC(auto_up, "run the bring-up sequence at load time (default: wait for the sysfs trigger)");

/*
 * The board DTS declares an external speaker amplifier (extspkamp-gpio = 117),
 * but the vendor build compiles the external-amp code out and uses the PMIC's
 * own amplifier, so pin 117 is never driven on a stock boot.  Driving an
 * unknown pin is exactly the kind of "it probably does nothing" that this port
 * avoids, so the module only touches it when explicitly asked to.
 */
static bool v168_extamp_on;
module_param_named(extamp, v168_extamp_on, bool, 0644);
MODULE_PARM_DESC(extamp, "drive the declared external speaker amp pin (GPIO117) high while up");

static bool v168_force_vaud28;
module_param_named(vaud28, v168_force_vaud28, bool, 0644);
MODULE_PARM_DESC(vaud28, "force the vendor's VAUD28 write (0x8102); default: leave the LDO untouched");

/*
 * The 26 MHz that the PMIC's CLKSQ squares (and that the MTKAIF bit clock is
 * derived from) is produced by the SoC and leaves it on the AUD_CLK_MOSI pad.
 * Getting it out needs the whole topckgen chain, which the port had never
 * touched - this is why the first attempt produced no sound at all:
 *
 *   topckgen CLK_CFG_6 bit 7  pdn_aud_1        <- "MT_MUX_AUD1" in the vendor
 *   topckgen CLK_CFG_6 bit 0  aud_1_sel        (parent 0 = clk26m)
 *   topckgen CLK_CFG_4 bit 15 pdn_aud_intbus
 *   topckgen CLK_CFG_4 [10:8] aud_intbus_sel   (parent 0 = clk26m)
 *   infracfg bit 5            CLK_INFRA_AUDIO  (the "aud" busy clock)
 *
 * All of those are ordinary CCF clocks in this kernel, so the driver just
 * enables them by name and reads the resulting rate back (26000000 is the
 * proof that the mux really points at the 26 MHz crystal).
 */
#define V168_NCLK	5

static const char * const v168_clk_names[V168_NCLK] = {
	"aud_1_sel", "aud_2_sel", "audio_sel", "aud_intbus_sel", "aud_intbus",
};

struct v168_audio {
	struct device *dev;
	struct regmap *regmap;		/* MT6328 PMIC, pwrap */
	struct mt6397_chip *pmic;
	void __iomem *afe;		/* 0x11220000 */
	void __iomem *top;		/* 0x10210000 (topckgen) */
	struct pinctrl *pctl;
	struct pinctrl_state *st_mode1;
	struct pinctrl_state *st_mode0;
	struct pinctrl_state *st_i2s1a;	/* I2S1 on GPIO78/79/80, mode 4 */
	struct pinctrl_state *st_i2s3a;	/* same pads, mode 3 (as Android) */
	struct pinctrl_state *st_i2s1b;	/* I2S1 on GPIO5/6/7, mode 6 */
	struct pinctrl_state *st_i2soff;
	struct i2c_adapter *tfa;	/* I2C2, for the TFA9890 only */
	bool tfa_ready;
	struct gpio_desc *extamp;
	struct clk *clks[V168_NCLK];
	u32 *sine;			/* DL1 tone buffer, coherent */
	dma_addr_t sine_phys;
	size_t sine_size;
	int nclk;
	bool up;
};

/* ------------------------------------------------------------------ */
/* small helpers                                                       */
/* ------------------------------------------------------------------ */

static int pwrite(struct v168_audio *a, u32 reg, u32 val)
{
	return regmap_write(a->regmap, reg, val);
}

static int pmask(struct v168_audio *a, u32 reg, u32 val, u32 mask)
{
	return regmap_update_bits(a->regmap, reg, mask, val);
}

static void plog(struct v168_audio *a, const char *what, u32 reg)
{
	u32 v = 0;
	int ret = regmap_read(a->regmap, reg, &v);

	dev_info(a->dev, "PMIC %-24s 0x%04x = 0x%08x%s\n", what, reg, v,
		 ret ? " (read failed)" : "");
}

static void areg_write(struct v168_audio *a, u32 off, u32 val)
{
	writel(val, a->afe + off);
}

static u32 areg_read(struct v168_audio *a, u32 off)
{
	return readl(a->afe + off);
}

/* read-modify-write an AFE register */
static void amask(struct v168_audio *a, u32 off, u32 val, u32 mask)
{
	u32 v = areg_read(a, off);

	areg_write(a, off, (v & ~mask) | (val & mask));
}

/* ---- topckgen (0x10210000): where the audio clock dividers live ------ */
#define V168_TOPCK_PHYS	0x10210000
#define V168_TOPCK_SIZE	0x1000
#define TOPCK_AUDDIV_0	0x0120

static u32 treg_read(struct v168_audio *a, u32 off)
{
	return readl(a->top + off);
}

static void treg_write(struct v168_audio *a, u32 off, u32 val)
{
	writel(val, a->top + off);
}

/* ------------------------------------------------------------------ */
/* SoC side: clock gates + MTKAIF pads                                 */
/* ------------------------------------------------------------------ */

/*
 * Fetch one clock from a provider node by its clock ID.  of_clk_get() expects
 * a *consumer* node (it reads that node's "clocks" property), so a provider's
 * clock has to be asked for through of_clk_get_from_provider().
 */
static struct clk *v168_of_clk(struct device_node *provider, int id)
{
	struct of_phandle_args spec = {
		.np = provider,
		.args_count = 1,
		.args = { id },
	};

	return of_clk_get_from_provider(&spec);
}

/*
 * Find one of a mux's parents by the name the CCF knows it under.
 *
 * aud_1_sel selects between clk26m and apll1.  The vendor only moves it onto
 * apll1 while audio is actually running and leaves it on clk26m otherwise -
 * stock Android reports aud_1_sel = 26 MHz whenever nothing is playing - but
 * the mux on this board comes out of the bootloader already parked on apll1,
 * and the rate apll1 happens to be at is 98.304 MHz rather than the vendor's
 * 90.3168 MHz.  Since the PMIC's clock squarer expects 26 MHz, that mismatch
 * is a prime suspect for the silence, so the bring-up puts the mux back where
 * the vendor keeps it.
 */
static struct clk *v168_parent_by_name(struct clk *clk, const char *name)
{
	struct clk_hw *hw = __clk_get_hw(clk);
	int i, n;

	if (!hw)
		return NULL;

	n = clk_hw_get_num_parents(hw);
	for (i = 0; i < n; i++) {
		struct clk_hw *p = clk_hw_get_parent_by_index(hw, i);

		if (p && !strcmp(clk_hw_get_name(p), name))
			return p->clk;
	}

	return NULL;
}

/*
 * Switch on the divider that turns APLL1 into the AFE's own audio clock, and
 * put aud_1_sel back on APLL1 at 98.304 MHz.
 *
 * This is the vendor's 48 kHz "24M" clock, AudDrv_APLL24M_Clk_On() in
 * AudDrv_Clk.c: set_parent(CLOCK_TOP_AUD_MUX1, CLOCK_TOP_AD_APLL1_CK),
 * clk_set_rate(APLL1, 98304000), then enable the AUDIO_24M and APLL_TUNER
 * gates - both of which the audsys gate block already clears.
 *
 * The missing piece is AUDIO_CLK_AUDDIV_0 in *topckgen* (0x10210000 offset
 * 0x120), which is where the divider feeding the AFE's audio domain lives.
 * Nothing in mainline manages it (the CCF only knows CLK_CFG_0..7) and this
 * boot's bootloader never wrote it, so the AFE's digital audio clock had no
 * source at all - in which case no AFE or PMIC register setting can produce
 * sound.  Stock Android runs with it at 0x33000fbf:
 *   bits[1:0]   = 3  apll1_div0 and apll2_div0 powered
 *   bit 7       = 1  hf_faud_apll1_ck comes from hf_faud_1_ck (= aud_1_sel)
 *   bits[25:24] = 3  divide by 4, so 98.304 MHz / 4 = 24.576 MHz
 */
static void v168_auddiv(struct v168_audio *a)
{
	u32 before = treg_read(a, TOPCK_AUDDIV_0);

	treg_write(a, TOPCK_AUDDIV_0, 0x33000fbf);
	dev_info(a->dev, "topckgen AUDDIV_0: 0x%08x -> 0x%08x\n", before,
		 treg_read(a, TOPCK_AUDDIV_0));
}

static int v168_mux_apll1(struct v168_audio *a)
{
	struct clk *p = v168_parent_by_name(a->clks[0], "apll1");
	int ret;

	if (!p) {
		dev_warn(a->dev, "aud_1_sel has no apll1 parent\n");
		return -EINVAL;
	}

	ret = clk_set_rate(p, 98304000);
	dev_info(a->dev, "apll1 = %lu Hz (set_rate ret %d)\n",
		 clk_get_rate(p), ret);

	ret = clk_set_parent(a->clks[0], p);
	dev_info(a->dev, "aud_1_sel -> apll1 (ret %d), rate now %lu Hz\n",
		 ret, clk_get_rate(a->clks[0]));

	return ret;
}

/*
 * Enable (or release) the topckgen/infracfg audio clock chain.  The rates are
 * logged because they are the digital proof of what the AUD pads are actually
 * clocked from.
 */
static int v168_clocks(struct v168_audio *a, bool on)
{
	int i, ret = 0;

	for (i = 0; i < V168_NCLK; i++) {
		int r;

		if (!a->clks[i])
			continue;

		if (!on) {
			clk_disable_unprepare(a->clks[i]);
			continue;
		}

		r = clk_prepare_enable(a->clks[i]);
		if (r) {
			dev_warn(a->dev, "clk %s enable failed: %d\n",
				 v168_clk_names[i], r);
			ret = r;
			continue;
		}
		dev_info(a->dev, "clk %-16s enabled, rate %lu Hz\n",
			 v168_clk_names[i], clk_get_rate(a->clks[i]));
	}

	return ret;
}

static void v168_aud_gates(struct v168_audio *a, bool on)
{
	u32 top = areg_read(a, AFE_AUDIO_TOP_CON0);
	u32 dac = areg_read(a, AFE_DAC_CON0);
	u32 new = on ? ((top & ~AUD_GATE_ALL) | AUD_BUS_CLK)
		     : ((top | AUD_GATE_ALL) & ~AUD_BUS_CLK);
	u32 new_dac = on ? (dac | AFE_DAC_CON0_ENABLE)
			 : (dac & ~(u32)AFE_DAC_CON0_ENABLE);

	dev_info(a->dev, "AFE_AUDIO_TOP_CON0: 0x%08x -> 0x%08x (%s)\n",
		 top, new, on ? "gates on, bus clock on" : "gates off");
	areg_write(a, AFE_AUDIO_TOP_CON0, new);

	/* 0x10 bit 0 = AFE enable, as written by the vendor's EnableAfe() */
	dev_info(a->dev, "AFE_DAC_CON0:      0x%08x -> 0x%08x\n", dac, new_dac);
	areg_write(a, AFE_DAC_CON0, new_dac);
}

static int v168_pads(struct v168_audio *a, bool on)
{
	struct pinctrl_state *st = on ? a->st_mode1 : a->st_mode0;
	int ret;

	if (IS_ERR_OR_NULL(st)) {
		dev_warn(a->dev, "no pinctrl state for AUD pads (%s)\n",
			 on ? "mode1" : "mode0");
		return -EINVAL;
	}

	ret = pinctrl_select_state(a->pctl, st);
	dev_info(a->dev, "AUD pads -> %s: %d\n", on ? "AUD_* (mux 1)" : "GPIO (mux 0)", ret);

	return ret;
}

/* ------------------------------------------------------------------ */
/* PMIC side: analogue bring-up, mirroring the vendor sequence          */
/* ------------------------------------------------------------------ */

/*
 * TurnOnDacPower(), vendor mt_soc_codec_63xx.c:1331.
 * Brings up the 26 MHz CLKSQ, the audio top clock, the NV regulator and the
 * DAC/SDM chain.  `sine` selects the PMIC's internal sine table as the DAC
 * data source (vendor uses 0x0001 for that, 0x0000 for the normal path).
 */
static int v168_dac_power(struct v168_audio *a, bool sine)
{
	u32 idx = 8;	/* GetDLNewIFFrequency(48000) == 8 */
	int ret;

	/*
	 * ClsqEnable(): the PMIC squares the 26 MHz coming in on AUD_CLK_MOSI.
	 * The vendor writes bit 0 under a mask - stock Android sits at
	 * TOP_CLKSQ = 0x8102 and bit 8 has to survive - and then sets bit 0 of
	 * the *_SET register, which is the "turn on 26MHz source clock" step.
	 * A plain 32 bit write of 0x1 wipes bits 8 and 15, which is what the
	 * first version did by accident.
	 */
	ret = pmask(a, PMIC_TOP_CLKSQ, 0x0001, 0x0001);
	if (ret)
		return ret;
	pmask(a, PMIC_TOP_CLKSQ_SET, 0x0001, 0x0001);
	plog(a, "TOP_CLKSQ", PMIC_TOP_CLKSQ);

	/* Topck_Enable(): release AUD 26M and the AUDNCP clock divider */
	pmask(a, PMIC_TOP_CKPDN_CON0_CLR, PMIC_TOP_CKPDN_AUD_MASK,
	      PMIC_TOP_CKPDN_AUD_MASK);
	udelay(250);

	/* NvregEnable() */
	pmask(a, PMIC_AUDDEC_ANA_CON8, 0x0000, 0x0002);

	/* DAC / SDM / audio-top clocks */
	pmask(a, PMIC_AFE_AUDIO_TOP_CON0, 0x003a, 0x003a);
	pmask(a, PMIC_AFUNC_AUD_CON2, 0x0006, 0xffff);
	pmask(a, PMIC_AFUNC_AUD_CON0, 0xc3a1, 0xffff);
	pmask(a, PMIC_AFUNC_AUD_CON2, 0x0003, 0xffff);
	pmask(a, PMIC_AFUNC_AUD_CON2, 0x000b, 0xffff);
	pmask(a, PMIC_AFE_DL_SDM_CON1, 0x001e, 0xffff);
	pmask(a, PMIC_AFE_UL_DL_CON0, 0x0001, 0x0001);

	/* MTKAIF words (both directions), matching the SoC AFE settings */
	pmask(a, PMIC_AFE_PMIC_NEWIF_CFG0, (idx << 12) | 0x330, 0xffff);
	pmask(a, PMIC_AFE_DL_SRC2_CON0_H, (idx << 12) | 0x300, 0xffff);
	pmask(a, PMIC_AFE_DL_SRC2_CON0_L, 0x0001, 0x0001);

	/* data source: internal sine table, or the normal MTKAIF path */
	pmask(a, PMIC_AFE_TOP_CON0, sine ? PMIC_AFE_TOP_DL_SINETAB : 0x0000,
	      0x0001);

	/*
	 * The codec's own init (vendor mt_soc_codec_63xx.c mt6331_codec_init_reg())
	 * permanently sets the "reverse the PMIC clock" bit; the SoC has no twin
	 * for it, so it has to be set here.
	 */
	pmask(a, PMIC_AFE_PMIC_NEWIF_CFG2, 0x8000, 0x8000);

	dev_info(a->dev, "PMIC DAC power up (sine table: %s)\n",
		 sine ? "yes" : "no");
	return 0;
}

/* Speaker analogue block, vendor Speaker_Amp_Change() :1734-1775 */
static int v168_spk_analog(struct v168_audio *a, bool on)
{
	if (!on) {
		pmask(a, PMIC_SPK_CON9, 0x2a00, 0xffff);
		pmask(a, PMIC_SPK_ANA_CON0, 0x0000, SPK_PGA_GAIN_MASK);
		pmask(a, PMIC_SPK_CON0, SPK_CON0_AMP_OFF, 0xffff);
		pmask(a, PMIC_TOP_CKPDN_CON2_SET, 0x0003, 0x0003);
		pmask(a, PMIC_SPK_ANA_CON3, 0x0000, 0xffff);
		pmask(a, PMIC_ZCD_CON4, 0x0707, 0xffff);
		pmask(a, PMIC_AUDDEC_ANA_CON4, 0x0000, 0xffff);
		pmask(a, PMIC_AUDDEC_ANA_CON0, 0x0000, 0xffff);
		pmask(a, PMIC_AUDDEC_ANA_CON6, 0x01, 0xfeeb);
		return 0;
	}

	/* charge pump for the loudspeaker/headphone rails */
	pmask(a, PMIC_AUDNCP_CLKDIV_CON1, 0x1, 0xffff);
	pmask(a, PMIC_AUDNCP_CLKDIV_CON2, 0x002b, 0xffff);
	pmask(a, PMIC_AUDNCP_CLKDIV_CON0, 0x1, 0xffff);
	pmask(a, PMIC_AUDNCP_CLKDIV_CON4, 0x0, 0xffff);
	pmask(a, PMIC_AUDNCP_CLKDIV_CON3, 0x0, 0xffff);

	/* Enable NCP */
	pmask(a, PMIC_AUDDEC_ANA_CON6, 0x0a41, 0xfeeb);
	/* Enable cap-less HC LDO (1.5V) & LDO VA33REFGEN */
	pmask(a, PMIC_AUDDEC_ANA_CON6, 0x2ac1, 0xfeeb);
	pmask(a, PMIC_AUDDEC_ANA_CON7, 0x8000, 0x8000);
	pmask(a, PMIC_ZCD_CON0, 0x0000, 0xffff);
	pmask(a, PMIC_AUDDEC_ANA_CON6, 0x2ac0, 0xfeeb);
	pmask(a, PMIC_AUDDEC_ANA_CON6, 0x2ac2, 0xfeeb);
	pmask(a, PMIC_AUDDEC_ANA_CON0, 0x0009, 0x0009);
	pmask(a, PMIC_ZCD_CON0, 0x0400, 0xffff);
	pmask(a, PMIC_ZCD_CON4, 0x0705, 0xffff);
	pmask(a, PMIC_SPK_ANA_CON3, 0x0100, 0xffff);
	pmask(a, PMIC_SPK_ANA_CON3, 0x0110, 0xffff);
	pmask(a, PMIC_TOP_CKPDN_CON2_CLR, 0x0003, 0x0003);

	dev_info(a->dev, "PMIC speaker analogue up\n");
	return 0;
}

/*
 * Speaker_ClassD_Open(), vendor mt_soc_codec_speaker_63xx.c:73.
 * The trim run takes ~10 ms and the result must show up in SPK_CON1 bit 15;
 * it is logged (not enforced) so that a board where the trim never completes
 * still gets a chance to make noise.
 */
static int v168_spk_amp(struct v168_audio *a, u32 gain_sel)
{
	u32 con1 = 0;
	int i, ret;

	pmask(a, PMIC_SPK_CON7, 0x4531, 0xffff);
	pmask(a, PMIC_SPK_CON0, SPK_CON0_TRIM, 0xffff);
	pmask(a, PMIC_SPK_CON13, 0x1800, 0xffff);
	pmask(a, PMIC_SPK_CON2, 0x04a4, 0xffff);
	pmask(a, PMIC_SPK_ANA_CON0, 0x5000, SPK_PGA_GAIN_MASK);
	pmask(a, PMIC_SPK_CON9, 0x2000, 0xffff);
	pmask(a, PMIC_SPK_CON0, SPK_CON0_AMP_ON, 0xffff);
	pmask(a, PMIC_SPK_CON9, 0x0a00, 0xffff);

	/* the trim takes about 10 ms; poll bit 15 instead of trusting one delay */
	for (i = 0; i < 60; i++) {
		udelay(1000);
		ret = regmap_read(a->regmap, PMIC_SPK_CON1, &con1);
		if (!ret && (con1 & BIT(15)))
			break;
	}
	dev_info(a->dev, "SPK trim looked at after ~%d ms\n", i + 1);

	/* turn the trim off again: class D, 0 dB amp gain, speaker still on */
	pmask(a, PMIC_SPK_CON0, SPK_CON0_TRIM_OFF, 0xffff);
	pmask(a, PMIC_SPK_CON13, 0x0000, 0xffff);
	pmask(a, PMIC_SPK_CON0, SPK_CON0_TRIM_OFF, 0xffff);

	ret = regmap_read(a->regmap, PMIC_SPK_CON1, &con1);
	dev_info(a->dev, "SPK trim: SPK_CON1 = 0x%08x, trim %s\n", con1,
		 (con1 & BIT(15)) ? "done" : "DID NOT finish (continuing anyway)");

	/* Apply_Speaker_Gain() */
	pmask(a, PMIC_SPK_ANA_CON0,
	      (gain_sel << SPK_PGA_GAIN_SHIFT) & SPK_PGA_GAIN_MASK,
	      SPK_PGA_GAIN_MASK);
	plog(a, "SPK_ANA_CON0 (gain)", PMIC_SPK_ANA_CON0);

	return ret;
}

/*
 * The SoC side of the playback path.
 *
 * The PMIC has no audio clock of its own: it squares the 26 MHz that arrives
 * on AUD_CLK_MOSI and frames it over MTKAIF, and both of those come from the
 * AFE's ADDA transmitter on the SoC.  Turning the analogue blocks on without
 * it leaves the PMIC's DAC with no clock at all, which is exactly why the
 * PMIC-only bring-up stayed silent.
 *
 * Even the PMIC's internal sine table (the vendor's loopback test source) is
 * clocked through this block, so this sequence is needed for the first beep.
 *
 * Values are the vendor's for 48 kHz / 16 bit, from
 * mt_soc_afe_control.c: CleanPreDistortion() :1573, SetDLSrc2() :1583,
 * SetI2SDacOut() :1628 and SetI2SDacEnable() :2001.
 */
static void v168_soc_dl(struct v168_audio *a, bool on)
{
	u32 uldl;

	if (!on) {
		areg_write(a, AFE_ADDA_DL_SRC2_CON0, 0);
		areg_write(a, AFE_I2S_CON1, 0);
		uldl = areg_read(a, AFE_ADDA_UL_DL_CON0);
		areg_write(a, AFE_ADDA_UL_DL_CON0, uldl & ~(u32)0x0001);
		dev_info(a->dev, "SoC ADDA DL off (UL_DL_CON0 = 0x%08x)\n",
			 areg_read(a, AFE_ADDA_UL_DL_CON0));
		return;
	}

	/* CleanPreDistortion() */
	areg_write(a, AFE_ADDA_PREDIS_CON0, 0);
	areg_write(a, AFE_ADDA_PREDIS_CON1, 0);

	/* SetDLSrc2(48000): index 8, plus the vendor's -0.3 dB trim */
	areg_write(a, AFE_ADDA_DL_SRC2_CON0, 0x83001802);
	areg_write(a, AFE_ADDA_DL_SRC2_CON1, 0xf74f0000);

	/* SetI2SDacOut(48000, lowjitter=0, 16 bit): MTKAIF word format */
	areg_write(a, AFE_I2S_CON1, 0x00000a08);

	/* SetI2SDacEnable(true) */
	areg_write(a, AFE_ADDA_DL_SRC2_CON0, 0x83001802 | 0x1);
	areg_write(a, AFE_I2S_CON1, 0x00000a08 | 0x1);
	uldl = areg_read(a, AFE_ADDA_UL_DL_CON0);
	areg_write(a, AFE_ADDA_UL_DL_CON0, uldl | 0x0001);

	dev_info(a->dev, "SoC ADDA DL on: SRC2_CON0 0x%08x SRC2_CON1 0x%08x I2S_CON1 0x%08x UL_DL_CON0 0x%08x\n",
		 areg_read(a, AFE_ADDA_DL_SRC2_CON0),
		 areg_read(a, AFE_ADDA_DL_SRC2_CON1),
		 areg_read(a, AFE_I2S_CON1),
		 areg_read(a, AFE_ADDA_UL_DL_CON0));
}

/*
 * The vendor only parks aud_1_sel on APLL1 while audio is running, and always
 * programs APLL1 to 90.3168 MHz (AudDrv_APLL22M_Clk_On(), AudDrv_Clk.c:739).
 * On this board the mux already points at APLL1, but the PLL comes up at
 * 98.304 MHz, so this command exists to try the vendor's rate.  Nothing else
 * in the device tree consumes APLL1, so moving it cannot disturb anything but
 * audio.
 */
static int v168_apll_fix(struct v168_audio *a)
{
	struct clk *p = clk_get_parent(a->clks[0]);
	unsigned long before, after;
	int ret;

	if (IS_ERR_OR_NULL(p)) {
		dev_warn(a->dev, "aud_1_sel has no parent clock\n");
		return -EINVAL;
	}

	before = clk_get_rate(p);
	ret = clk_set_rate(p, 90316800);
	after = clk_get_rate(p);
	dev_info(a->dev, "APLL1: %lu Hz -> %lu Hz (wanted 90316800, ret %d)\n",
		 before, after, ret);

	return ret;
}

/*
 * The vendor's sine-table recipe for MT6328, verbatim from the block the
 * vendor itself labels "test 6328 sgen" (mt_soc_codec_63xx.c:735-745, inside
 * OpenHeadPhoneImpedanceSetting()).  The boot-time value of AFE_SGEN_CFG0 is
 * only 0x0008; the vendor raises it to 0x0080 for the test, i.e. the sine is
 * sixteen times louder - at 0x0008 the tone is there but far too quiet to
 * hear, which is why leaving it alone produced silence.
 */
static void v168_sine_cfg(struct v168_audio *a)
{
	pmask(a, PMIC_AFE_SGEN_CFG0, 0x0080, 0xffff);
	pmask(a, PMIC_AFE_SGEN_CFG1, 0x0101, 0xffff);

	/* DL source = the PMIC's own sine table */
	pmask(a, PMIC_AFE_TOP_CON0, PMIC_AFE_TOP_DL_SINETAB, 0x0001);

	/* DC compensation: f000 -> 7f00 on both channels, then enable */
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG0, 0xf000, 0xffff);
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG1, 0xf000, 0xffff);
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG2, 0x0001, 0x0001);
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG0, 0x7f00, 0xffff);
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG1, 0x7f00, 0xffff);
	pmask(a, PMIC_AFE_DL_DC_COMP_CFG2, 0x0001, 0x0001);

	plog(a, "AFE_SGEN_CFG0", PMIC_AFE_SGEN_CFG0);
	plog(a, "AFE_SGEN_CFG1", PMIC_AFE_SGEN_CFG1);
	plog(a, "AFE_TOP_CON0", PMIC_AFE_TOP_CON0);
	plog(a, "AFE_DL_DC_COMP_CFG0", PMIC_AFE_DL_DC_COMP_CFG0);
}

/*
 * Test-tone amplitude, in percent of full scale.  Tests must be quiet: a
 * full-scale 750 Hz sine through the speaker is loud enough to bother other
 * people in the room, so the default is deliberately low (5 %).
 * Change it with:  echo "vol 2" > /sys/devices/platform/audio-probe/run
 */
static unsigned int v168_amp_pct = 5;

/* one period of a 750 Hz tone at 48 kHz (48000 = 64 * 750), +/-12000 */
static const s16 v168_sine64[64] = {
	     0,   1176,   2341,   3483,   4592,   5657,   6667,   7613,
	  8485,   9276,   9978,  10583,  11087,  11483,  11769,  11942,
	 12000,  11942,  11769,  11483,  11087,  10583,   9978,   9276,
	  8485,   7613,   6667,   5657,   4592,   3483,   2341,   1176,
	     0,  -1176,  -2341,  -3483,  -4592,  -5657,  -6667,  -7613,
	 -8485,  -9276,  -9978, -10583, -11087, -11483, -11769, -11942,
	-12000, -11942, -11769, -11483, -11087, -10583,  -9978,  -9276,
	 -8485,  -7613,  -6667,  -5657,  -4592,  -3483,  -2341,  -1176,
};

/*
 * The real playback path, and the smallest version of it that needs neither a
 * DMA engine nor ASoC: the AFE's DL1 memory interface walks its own buffer
 * from BASE to END and wraps, so a buffer that already contains a tone is
 * played forever.  That drives
 *
 *   DL1 -> matrix I05/I06 -> O03/O04 -> ADDA DL -> MTKAIF -> PMIC DAC -> amp
 *
 * BASE/END and the two matrix connections are the vendor's own values
 * (mt_soc_pcm_dl1.c:249-250 and :434-436, with the bit numbers read out of
 * mt_soc_afe_connection.c's mConnectionReg/mConnectionbits tables).  Stock
 * Android is found with AFE_CONN1 bit 21 and AFE_CONN2 bit 6 already set,
 * which is exactly those two connections - so this is the path that real
 * playback uses, not a test mode.
 *
 * Each 16 bit sample is written into both halves of its 32 bit word: whichever
 * half AFE_MEMIF_MSB tells the AFE to look at, the tone comes out.
 */
static int v168_dl1(struct v168_audio *a, bool on)
{
	u32 frames, i;

	if (!on) {
		amask(a, AFE_DAC_CON0, 0, BIT(1));	/* stop the fetch */
		dev_info(a->dev, "DL1 off (AFE_DAC_CON0 = 0x%08x)\n",
			 areg_read(a, AFE_DAC_CON0));
		return 0;
	}

	if (!a->sine) {
		a->sine_size = 64 * 1024;
		a->sine = dma_alloc_coherent(a->dev, a->sine_size,
					     &a->sine_phys, GFP_KERNEL);
		if (!a->sine) {
			dev_err(a->dev, "no coherent buffer for the DL1 tone\n");
			return -ENOMEM;
		}

		dev_info(a->dev, "DL1 tone buffer: %u frames, phys 0x%llx\n",
			 a->sine_size / 8, (unsigned long long)a->sine_phys);
	}

	/*
	 * (Re)fill on every start, so "vol <pct>" takes effect without having to
	 * reload the module.  Each 16 bit sample goes into both halves of its
	 * 32 bit word (AFE_MEMIF_MSB decides which half is looked at).
	 */
	frames = a->sine_size / 8;	/* stereo, u32 per sample */
	for (i = 0; i < frames; i++) {
		u32 s = (u16)((v168_sine64[i % 64] * (int)v168_amp_pct) / 100);

		a->sine[i * 2] = (s << 16) | s;
		a->sine[i * 2 + 1] = (s << 16) | s;
	}
	dev_dbg(a->dev, "DL1 tone refilled at %u%% of full scale\n",
		v168_amp_pct);

	/* DL1 fetches 16 bit samples; the MSB bit is what Android has set */
	amask(a, AFE_MEMIF_PBUF_SIZE, 0, 0x3 << 16);
	amask(a, AFE_MEMIF_MSB, BIT(16), BIT(16));

	areg_write(a, AFE_DL1_BASE, (u32)a->sine_phys);
	areg_write(a, AFE_DL1_CUR, (u32)a->sine_phys);
	areg_write(a, AFE_DL1_END, (u32)(a->sine_phys + a->sine_size - 1));

	/* MEM_DL1 sample rate field = 48 kHz (I2S samplerate enum: 48k = 10) */
	amask(a, AFE_DAC_CON1, 10, 0x0000000f);

	/* the two matrix connections that carry DL1 to the ADDA */
	amask(a, AFE_CONN1, AFE_CONN1_DL1_L, AFE_CONN1_DL1_L);
	amask(a, AFE_CONN2, AFE_CONN2_DL1_R, AFE_CONN2_DL1_R);

	/* bit 1 = DL1 memory interface enable, bit 0 = AFE enable */
	amask(a, AFE_DAC_CON0, BIT(1) | BIT(0), BIT(1) | BIT(0));

	dev_info(a->dev, "DL1 on: BASE 0x%08x CUR 0x%08x END 0x%08x\n",
		 areg_read(a, AFE_DL1_BASE), areg_read(a, AFE_DL1_CUR),
		 areg_read(a, AFE_DL1_END));
	dev_info(a->dev, "       DAC_CON0 0x%08x DAC_CON1 0x%08x CONN1 0x%08x CONN2 0x%08x\n",
		 areg_read(a, AFE_DAC_CON0), areg_read(a, AFE_DAC_CON1),
		 areg_read(a, AFE_CONN1), areg_read(a, AFE_CONN2));

	return 0;
}

/* ------------------------------------------------------------------ */
/* the two "scenarios"                                                 */
/* ------------------------------------------------------------------ */

static int v168_audio_up(struct v168_audio *a)
{
	int ret;

	dev_info(a->dev, "=== bring-up start ===\n");

	/*
	 * VAUD28 feeds the analogue blocks.  Stock leaves it at 0xc102 while the
	 * vendor's *capture* path writes 0x8102 - the two differ in bit 14 and
	 * nothing in the vendor tree documents what that bit does, so this driver
	 * only logs the value unless explicitly told to force the vendor write.
	 */
	plog(a, "VAUD28_CON0 (untouched)", PMIC_LDO_VAUD28_CON0);
	if (v168_force_vaud28)
		pmask(a, PMIC_LDO_VAUD28_CON0, PMIC_LDO_VAUD28_ON, 0xffff);

	v168_clocks(a, true);
	v168_mux_apll1(a);
	v168_auddiv(a);
	v168_aud_gates(a, true);
	ret = v168_pads(a, true);
	if (ret)
		dev_warn(a->dev, "AUD pads could not be muxed\n");

	v168_soc_dl(a, true);

	ret = v168_dac_power(a, false);	/* normal path: data over MTKAIF */
	if (ret)
		return ret;

	v168_dl1(a, true);		/* ... and we are the DL1 source */

	if (v168_extamp_on) {
		if (a->extamp) {
			gpiod_set_value_cansleep(a->extamp, 1);
			dev_info(a->dev, "external speaker amp GPIO%d -> high\n",
				 V168_EXT_SPK_AMP_GPIO);
			msleep(25);
		} else {
			dev_warn(a->dev, "extamp=1 but the DT has no usable extamp-gpios\n");
		}
	}

	ret = v168_spk_analog(a, true);
	if (ret)
		return ret;

	ret = v168_spk_amp(a, 4);	/* 12 dB, loud enough to hear across a desk */

	dev_info(a->dev, "=== bring-up done: PMIC sine table -> DAC -> internal amp ===\n");
	dev_info(a->dev, "AFE_AUDIO_TOP_CON0 = 0x%08x, SGEN_CFG0/1 (PMIC defaults) below\n",
		 areg_read(a, AFE_AUDIO_TOP_CON0));
	plog(a, "AFE_SGEN_CFG0", PMIC_AFE_SGEN_CFG0);
	plog(a, "AFE_SGEN_CFG1", PMIC_AFE_SGEN_CFG1);
	plog(a, "AFE_TOP_CON0", PMIC_AFE_TOP_CON0);
	plog(a, "SPK_CON0", PMIC_SPK_CON0);
	plog(a, "TOP_CKPDN_CON0", PMIC_TOP_CKPDN_CON0);
	plog(a, "TOP_CKPDN_CON2", PMIC_TOP_CKPDN_CON2);
	plog(a, "TOP_CLKSQ", PMIC_TOP_CLKSQ);

	a->up = true;
	dev_info(a->dev, "=== bring-up done: DL1 tone -> DAC -> internal amp ===\n");
	return ret;
}

static int v168_audio_down(struct v168_audio *a)
{
	v168_dl1(a, false);
	v168_soc_dl(a, false);
	v168_spk_analog(a, false);
	pmask(a, PMIC_AFE_UL_DL_CON0, 0x0000, 0x0001);
	pmask(a, PMIC_AFE_TOP_CON0, 0x0000, 0x0001);
	v168_aud_gates(a, false);
	v168_pads(a, false);
	v168_clocks(a, false);
	if (v168_extamp_on && a->extamp)
		gpiod_set_value_cansleep(a->extamp, 0);
	a->up = false;
	dev_info(a->dev, "=== brought down (muted, analogue asleep) ===\n");
	return 0;
}

static void v168_dump(struct v168_audio *a)
{
	static const u32 codec_regs[] = {
		PMIC_TOP_CLKSQ, PMIC_TOP_CKPDN_CON0, PMIC_TOP_CKPDN_CON2,
		PMIC_LDO_VAUD28_CON0, PMIC_AFE_UL_DL_CON0,
		PMIC_AFE_DL_SRC2_CON0_H, PMIC_AFE_TOP_CON0,
		PMIC_AFE_AUDIO_TOP_CON0, PMIC_AFUNC_AUD_CON0, PMIC_AFUNC_AUD_CON2,
		PMIC_AFE_PMIC_NEWIF_CFG0, PMIC_AFE_PMIC_NEWIF_CFG2,
		PMIC_AFE_SGEN_CFG0, PMIC_AFE_SGEN_CFG1, PMIC_ZCD_CON0,
		PMIC_AFE_DL_SRC_MON0, PMIC_AFE_DL_SDM_TEST0, PMIC_AFE_MON_DEBUG0,
		PMIC_AFUNC_AUD_MON0, PMIC_AFUNC_AUD_MON1,
		PMIC_AFE_UP8X_FIFO_LOG_MON0, PMIC_AFE_UP8X_FIFO_LOG_MON1,
		PMIC_AFE_DL_DC_COMP_CFG0, PMIC_AFE_DL_DC_COMP_CFG1,
		PMIC_AFE_DL_DC_COMP_CFG2,
		PMIC_AUDDEC_ANA_CON0, PMIC_AUDDEC_ANA_CON6, PMIC_AUDDEC_ANA_CON7,
		PMIC_AUDDEC_ANA_CON8, PMIC_SPK_CON0, PMIC_SPK_CON1, PMIC_SPK_CON2,
		PMIC_SPK_CON7, PMIC_SPK_CON9, PMIC_SPK_CON13,
		PMIC_SPK_ANA_CON0, PMIC_SPK_ANA_CON3,
	};
	int i;

	dev_info(a->dev, "--- SoC AFE registers (0x11220000) ---\n");
	dev_info(a->dev, "AUDIO_TOP_CON0  0x%08x   AUDIO_TOP_CON1 0x%08x\n",
		 areg_read(a, AFE_AUDIO_TOP_CON0), areg_read(a, AFE_AUDIO_TOP_CON1));
	dev_info(a->dev, "AFE_DAC_CON0    0x%08x   AFE_DAC_CON1   0x%08x\n",
		 areg_read(a, AFE_DAC_CON0), areg_read(a, AFE_DAC_CON1));
	dev_info(a->dev, "ADDA_TOP_CON0   0x%08x   ADDA_UL_DL_CON0 0x%08x\n",
		 areg_read(a, AFE_ADDA_TOP_CON0), areg_read(a, AFE_ADDA_UL_DL_CON0));
	dev_info(a->dev, "ADDA_NEWIF_CFG0 0x%08x   NEWIF_CFG1     0x%08x\n",
		 areg_read(a, AFE_ADDA_NEWIF_CFG0), areg_read(a, AFE_ADDA_NEWIF_CFG1));
	dev_info(a->dev, "AFE_SGEN_CON0   0x%08x   CLK_AUDDIV_0   0x%08x\n",
		 areg_read(a, AFE_SGEN_CON0), areg_read(a, AFE_CLK_AUDDIV_0));
	dev_info(a->dev, "AFE_IRQ_MCU_CON 0x%08x   CLK_AUDDIV_1   0x%08x\n",
		 areg_read(a, AFE_IRQ_MCU_CON), areg_read(a, AFE_CLK_AUDDIV_1));
	dev_info(a->dev, "AFE_DL1_BASE    0x%08x   AFE_DL1_CUR    0x%08x\n",
		 areg_read(a, AFE_DL1_BASE), areg_read(a, AFE_DL1_CUR));
	dev_info(a->dev, "AFE_DL1_END     0x%08x   MEMIF_PBUF_SZ  0x%08x\n",
		 areg_read(a, AFE_DL1_END), areg_read(a, AFE_MEMIF_PBUF_SIZE));
	dev_info(a->dev, "AFE_CONN1       0x%08x   AFE_CONN2      0x%08x\n",
		 areg_read(a, AFE_CONN1), areg_read(a, AFE_CONN2));
	dev_info(a->dev, "AFE_MEMIF_MSB   0x%08x   AFE_SGEN_CON0  0x%08x\n",
		 areg_read(a, AFE_MEMIF_MSB), areg_read(a, AFE_SGEN_CON0));
	dev_info(a->dev, "AFE_I2S_CON1    0x%08x   AFE_I2S_CON3   0x%08x  (loudspeaker)\n",
		 areg_read(a, AFE_I2S_CON1), areg_read(a, AFE_I2S_CON3));
	dev_info(a->dev, "AFE_CONN_24BIT  0x%08x   AFE_CONN0      0x%08x\n",
		 areg_read(a, AFE_CONN_24BIT), areg_read(a, AFE_CONN0));

	dev_info(a->dev, "--- MT6328 PMIC audio registers ---\n");
	for (i = 0; i < ARRAY_SIZE(codec_regs); i++)
		plog(a, "codec", codec_regs[i]);
}

/* ------------------------------------------------------------------ */
/* loudspeaker: TFA9890 on I2C2 @ 0x34                                 */
/* ------------------------------------------------------------------ */

/*
 * The part speaks a 16-bit register space: a write is <reg> <hi> <lo>, a read
 * is <reg>, a repeated start, then two bytes back.  That is exactly what the
 * vendor kernel logged and what mainline's regmap (8-bit register, 16-bit
 * value, big-endian) puts on the wire.
 */
static int tfa_xfer(struct v168_audio *a, u8 reg, u16 *val, bool write)
{
	struct i2c_msg msg[2];
	u8 wbuf[3], rbuf[2];
	int ret;

	if (!a->tfa)
		return -ENODEV;

	wbuf[0] = reg;

	if (write) {
		wbuf[1] = *val >> 8;
		wbuf[2] = *val & 0xff;
		msg[0].addr = V168_TFA_I2C_ADDR;
		msg[0].flags = 0;
		msg[0].len = 3;
		msg[0].buf = wbuf;
		ret = i2c_transfer(a->tfa, msg, 1);
		return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
	}

	msg[0].addr = V168_TFA_I2C_ADDR;
	msg[0].flags = 0;
	msg[0].len = 1;
	msg[0].buf = wbuf;
	msg[1].addr = V168_TFA_I2C_ADDR;
	msg[1].flags = I2C_M_RD;
	msg[1].len = 2;
	msg[1].buf = rbuf;

	ret = i2c_transfer(a->tfa, msg, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	*val = (rbuf[0] << 8) | rbuf[1];
	return 0;
}

static int tfa_wr(struct v168_audio *a, u8 reg, u16 val)
{
	u16 v = val;
	int ret = tfa_xfer(a, reg, &v, true);

	if (ret)
		dev_warn(a->dev, "TFA9890 write 0x%02x failed: %d\n", reg, ret);
	return ret;
}

static int tfa_rd(struct v168_audio *a, u8 reg, u16 *val)
{
	int ret = tfa_xfer(a, reg, val, false);

	if (ret)
		dev_warn(a->dev, "TFA9890 read 0x%02x failed: %d\n", reg, ret);
	return ret;
}

static int tfa_rmw(struct v168_audio *a, u8 reg, u16 mask, u16 val)
{
	u16 v;
	int ret = tfa_rd(a, reg, &v);

	if (ret)
		return ret;

	return tfa_wr(a, reg, (v & ~mask) | (val & mask));
}

/*
 * Bring the amplifier up the way mainline's tfa989x driver does: reset the
 * register interface, apply the TFA9890 revision init, bypass the CoolFlux
 * DSP (which is what removes the need for the vendor's firmware), select the
 * I2S input at 48 kHz and enable the Class-D stage.
 */
static int v168_tfa_on(struct v168_audio *a)
{
	u16 rev = 0, v = 0, st = 0;
	int ret = 0;

	/* the first read is also what clocks a cold part into life */
	tfa_rd(a, TFA_REG_REVISION, &rev);
	ret = tfa_rd(a, TFA_REG_REVISION, &rev);
	if (ret)
		return ret;

	dev_info(a->dev, "TFA9890 revision 0x%02x (expect 0x%02x)%s\n",
		 rev & 0xff, V168_TFA_REVISION,
		 ((rev & 0xff) == V168_TFA_REVISION) ? "" : "  <-- UNEXPECTED");

	/* reset the I2C register map */
	tfa_wr(a, TFA_REG_SYS_CTRL, TFA_SYS_CTRL_I2CR);

	/* TFA9890 revision init: patch the PLL registers (tfa9890_init) */
	tfa_wr(a, TFA_REG_HIDE_KEY, 0x5a6b);
	if (!tfa_rd(a, TFA_REG_PLL, &v))
		tfa_wr(a, TFA_REG_PLL, v | 0x3);
	tfa_wr(a, TFA_REG_HIDE_KEY, 0x0000);
	tfa_wr(a, TFA_REG_CURRENTSENSE2, 0x7be1);

	/*
	 * DSP bypass (tfa989x_dsp_bypass): input from the I2S left channel,
	 * DCDC compensation off, speaker impedance 8 ohm.
	 */
	tfa_rmw(a, TFA_REG_I2SREG, TFA_I2SREG_CHSA_MSK | TFA_I2SREG_I2SSR_MSK,
		V168_I2S_RATE_IDX_48K << 12);
	tfa_rmw(a, TFA_REG_I2S_SEL, TFA_I2S_SEL_SPKR_MSK | TFA_I2S_SEL_DCFG_MSK,
		TFA_I2S_SEL_SPKR_MSK);

	/* DCDC in follower mode, CoolFlux DSP off, amplifier not DSP-driven */
	if (!tfa_rd(a, TFA_REG_SYS_CTRL, &v))
		tfa_wr(a, TFA_REG_SYS_CTRL,
		       v & ~(TFA_SYS_CTRL_DCA | TFA_SYS_CTRL_CFE |
			     TFA_SYS_CTRL_AMPC));

	/* the audio-control value the phone's own kernel uses */
	tfa_wr(a, TFA_REG_AUDIO_CTR, 0x000f);

	/* power up: PWDN is active low, AMPE enables the Class-D stage */
	if (!tfa_rd(a, TFA_REG_SYS_CTRL, &v)) {
		v &= ~TFA_SYS_CTRL_PWDN;
		v |= TFA_SYS_CTRL_AMPE;
		ret = tfa_wr(a, TFA_REG_SYS_CTRL, v);
	}

	if (!tfa_rd(a, TFA_REG_SYS_CTRL, &v)) {
		tfa_rd(a, TFA_REG_STATUS, &st);
		dev_info(a->dev, "TFA9890 up: SYS_CTRL=0x%04x STATUS=0x%04x\n",
			 v, st);
	}

	a->tfa_ready = !ret;
	return ret;
}

static int v168_tfa_off(struct v168_audio *a)
{
	u16 v = 0;

	if (tfa_rd(a, TFA_REG_SYS_CTRL, &v))
		return -EIO;

	v &= ~TFA_SYS_CTRL_AMPE;
	v |= TFA_SYS_CTRL_PWDN;
	a->tfa_ready = false;
	dev_info(a->dev, "TFA9890 powered down\n");
	return tfa_wr(a, TFA_REG_SYS_CTRL, v);
}

/*
 * Route the DL1 memory interface to the AFE's I2S output, which is what the
 * vendor's DL1 hw_params does for this board:
 *
 *   SetI2SDacOut(rate, lowjitter, WLEN_32BITS)  -> AFE_I2S_CON1/_CON3
 *   SetI2SDacEnable(true)                       -> SRC2_CON0 | I2S_CON1 |
 *                                                  ADDA_UL_DL_CON0 bit 0
 *
 * The connection itself (I05->O03, I06->O04) and AFE_DAC_CON0 bits 0/1 are
 * set up by v168_dl1(); what was missing here is everything to do with the
 * I2S port, plus the 24-bit connection format of those two outputs.
 */
static int v168_i2s_out(struct v168_audio *a, bool on)
{
	u32 con = (V168_I2S_RATE_IDX_48K << 8) | I2S_FMT_I2S |
		  I2S_WLEN_32BITS | I2S_LOWJITTER;

	if (on) {
		areg_write(a, AFE_I2S_CON1, con | I2S_DAC_ENABLE);
		areg_write(a, AFE_I2S_CON3, con | I2S_DAC_ENABLE);
		areg_write(a, AFE_CONN_24BIT,
			   areg_read(a, AFE_CONN_24BIT) | AFE_CONN_24BIT_O03O04);
		/* 32-bit fetch, aligned like the vendor's
		 * AFE_WLEN_32_BIT_ALIGN_8BIT_0_24BIT_DATA
		 */
		areg_write(a, AFE_MEMIF_MSB, areg_read(a, AFE_MEMIF_MSB) | BIT(16));
		/* SetI2SDacEnable(true) */
		areg_write(a, AFE_ADDA_DL_SRC2_CON0,
			   areg_read(a, AFE_ADDA_DL_SRC2_CON0) | 1);
		areg_write(a, AFE_ADDA_UL_DL_CON0,
			   areg_read(a, AFE_ADDA_UL_DL_CON0) | 1);
	} else {
		areg_write(a, AFE_I2S_CON1, 0);
		areg_write(a, AFE_I2S_CON3, 0);
		areg_write(a, AFE_ADDA_DL_SRC2_CON0,
			   areg_read(a, AFE_ADDA_DL_SRC2_CON0) & ~1u);
	}

	dev_info(a->dev, "I2S out %s: CON1=0x%08x CON3=0x%08x 24BIT=0x%08x MSB=0x%08x\n",
		 on ? "on" : "off", areg_read(a, AFE_I2S_CON1),
		 areg_read(a, AFE_I2S_CON3), areg_read(a, AFE_CONN_24BIT),
		 areg_read(a, AFE_MEMIF_MSB));
	return 0;
}

/*
 * Pick one of the candidate I2S pad groups.  Which of them carries the AFE's
 * I2S output is the one thing about this board that has to be settled on the
 * hardware: the device DT calls the GPIO78/79/80 group "i2s1", mainline calls
 * mode 4 on those pads I2S1 and mode 3 I2S3, and Android is seen leaving them
 * in mode 3 while the vendor's own mt_soc_routing_pcm node points at the
 * GPIO5/6/7 group in mode 6.
 */
static int v168_i2s_mux(struct v168_audio *a, int which)
{
	static const char * const names[4] = {
		"i2s1-a (GPIO78/79/80 mode 4)",
		"i2s3-a (GPIO78/79/80 mode 3, as Android leaves them)",
		"i2s1-b (GPIO5/6/7 mode 6)",
		"off (plain GPIOs)",
	};
	struct pinctrl_state *st;
	int ret;

	switch (which) {
	case 0: st = a->st_i2s1a; break;
	case 1: st = a->st_i2s3a; break;
	case 2: st = a->st_i2s1b; break;
	case 3: st = a->st_i2soff; break;
	default: return -EINVAL;
	}

	if (IS_ERR_OR_NULL(st)) {
		dev_warn(a->dev, "I2S pad state \"%s\" not available\n",
			 names[which]);
		return -EINVAL;
	}

	ret = pinctrl_select_state(a->pctl, st);
	dev_info(a->dev, "I2S pads -> %s (ret %d)\n", names[which], ret);
	return ret;
}

/* ------------------------------------------------------------------ */
/* sysfs trigger                                                       */
/* ------------------------------------------------------------------ */

static ssize_t run_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct v168_audio *a = dev_get_drvdata(dev);

	if (sysfs_streq(buf, "up") || sysfs_streq(buf, "1"))
		v168_audio_up(a);
	else if (sysfs_streq(buf, "down") || sysfs_streq(buf, "0"))
		v168_audio_down(a);
	else if (sysfs_streq(buf, "dump"))
		v168_dump(a);
	else if (sysfs_streq(buf, "gain0"))
		pmask(a, PMIC_SPK_ANA_CON0, 0x0000, SPK_PGA_GAIN_MASK);
	else if (sysfs_streq(buf, "gain3"))
		pmask(a, PMIC_SPK_ANA_CON0, 0x2000, SPK_PGA_GAIN_MASK);
	else if (sysfs_streq(buf, "gain4"))
		pmask(a, PMIC_SPK_ANA_CON0, 0x5000, SPK_PGA_GAIN_MASK);
	else if (sysfs_streq(buf, "sine"))
		pmask(a, PMIC_AFE_TOP_CON0, PMIC_AFE_TOP_DL_SINETAB, 0x0001);
	else if (sysfs_streq(buf, "nosine"))
		pmask(a, PMIC_AFE_TOP_CON0, 0x0000, 0x0001);
	else if (sysfs_streq(buf, "apll"))
		v168_apll_fix(a);
	else if (sysfs_streq(buf, "socdl"))
		v168_soc_dl(a, true);
	else if (sysfs_streq(buf, "sgen"))
		v168_sine_cfg(a);
	else if (sysfs_streq(buf, "nsgen")) {
		pmask(a, PMIC_AFE_SGEN_CFG0, 0x0000, 0xffff);
		pmask(a, PMIC_AFE_TOP_CON0, 0x0000, 0x0001);
	} else if (sysfs_streq(buf, "atop0")) {
		/* the vendor's sine test powers *all* audio-top clocks on */
		pmask(a, PMIC_AFE_AUDIO_TOP_CON0, 0x0000, 0xffff);
		plog(a, "AFE_AUDIO_TOP_CON0", PMIC_AFE_AUDIO_TOP_CON0);
	} else if (!strncmp(buf, "preg ", 5)) {
		/* live PMIC poke: echo "preg <reg-hex> <val-hex>" */
		unsigned int r = 0, v = 0;

		if (sscanf(buf + 5, "%x %x", &r, &v) == 2)
			pmask(a, r, v, 0xffff);
		plog(a, "preg", r);
	} else if (!strncmp(buf, "pregr ", 6)) {
		unsigned int r = 0;

		if (sscanf(buf + 6, "%x", &r) == 1)
			plog(a, "pregr", r);
	} else if (!strncmp(buf, "aregw ", 6)) {
		/* live AFE poke: echo "aregw <offset-hex> <val-hex>" */
		unsigned int o = 0, v = 0;

		if (sscanf(buf + 6, "%x %x", &o, &v) == 2) {
			areg_write(a, o, v);
			dev_info(a->dev, "AFE[0x%x] = 0x%08x\n", o,
				 areg_read(a, o));
		}
	} else if (!strncmp(buf, "vol ", 4)) {
		/* test-tone amplitude: echo "vol <percent>" (0-100) */
		unsigned int v = 0;

		if (sscanf(buf + 4, "%u", &v) == 1 && v <= 100)
			v168_amp_pct = v;
		dev_info(a->dev, "DL1 tone amplitude = %u%% of full scale\n",
			 v168_amp_pct);
	} else if (sysfs_streq(buf, "dl1"))
		v168_dl1(a, true);
	else if (sysfs_streq(buf, "dl1stop"))
		v168_dl1(a, false);
	else if (!strncmp(buf, "treg ", 5)) {
		/* live topckgen poke: echo "treg <offset-hex> <val-hex>" */
		unsigned int o = 0, v = 0;

		if (sscanf(buf + 5, "%x %x", &o, &v) == 2) {
			treg_write(a, o, v);
			dev_info(a->dev, "topckgen[0x%x] = 0x%08x\n", o,
				 treg_read(a, o));
		}
	} else if (!strncmp(buf, "tregr ", 6)) {
		unsigned int o = 0;

		if (sscanf(buf + 6, "%x", &o) == 1)
			dev_info(a->dev, "topckgen[0x%x] = 0x%08x\n", o,
				 treg_read(a, o));
	} else if (sysfs_streq(buf, "i2sout")) {
		v168_i2s_out(a, true);
	} else if (sysfs_streq(buf, "i2sstop")) {
		v168_i2s_out(a, false);
	} else if (!strncmp(buf, "i2smux ", 7)) {
		/* echo "i2smux 0|1|2|3" - candidate I2S pad group */
		unsigned int n = 9;

		if (sscanf(buf + 7, "%u", &n) == 1)
			v168_i2s_mux(a, n);
	} else if (sysfs_streq(buf, "tfaver")) {
		u16 r = 0;

		if (!tfa_rd(a, TFA_REG_REVISION, &r))
			dev_info(a->dev,
				 "TFA9890 reg 0x03 = 0x%04x (revision 0x%02x)\n",
				 r, r & 0xff);
	} else if (sysfs_streq(buf, "tfaon")) {
		v168_tfa_on(a);
	} else if (sysfs_streq(buf, "tfaoff")) {
		v168_tfa_off(a);
	} else if (!strncmp(buf, "tfaread ", 8)) {
		/* echo "tfaread <reg-hex>" */
		unsigned int r = 0;
		u16 v = 0;

		if (sscanf(buf + 8, "%x", &r) == 1 &&
		    !tfa_rd(a, r & 0xff, &v))
			dev_info(a->dev, "TFA9890[0x%02x] = 0x%04x\n",
				 r & 0xff, v);
	} else if (!strncmp(buf, "tfawrite ", 9)) {
		/* echo "tfawrite <reg-hex> <val-hex>" */
		unsigned int r = 0, v = 0;

		if (sscanf(buf + 9, "%x %x", &r, &v) == 2 &&
		    !tfa_wr(a, r & 0xff, v & 0xffff))
			dev_info(a->dev, "TFA9890[0x%02x] <- 0x%04x\n",
				 r & 0xff, v & 0xffff);
	}
	else
		return -EINVAL;

	return count;
}

static ssize_t run_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct v168_audio *a = dev_get_drvdata(dev);

	return sysfs_emit(buf, "state=%s tfa=%s\ncommands: up down dump sine nosine gain0 gain3 gain4 apll socdl sgen nsgen atop0 dl1 dl1stop preg pregr aregw i2sout i2sstop i2smux tfaver tfaon tfaoff tfaread tfawrite\n",
			  a->up ? "up" : "down", a->tfa_ready ? "on" : "off");
}

static DEVICE_ATTR_RW(run);

static struct attribute *v168_audio_attrs[] = {
	&dev_attr_run.attr,
	NULL,
};
ATTRIBUTE_GROUPS(v168_audio);

/* ------------------------------------------------------------------ */
/* probe / remove                                                      */
/* ------------------------------------------------------------------ */

static int v168_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *pmic_np;
	struct platform_device *pmic_pdev;
	struct v168_audio *a;
	struct device_node *topckgen_np, *infracfg_np;
	int i, ret;

	a = devm_kzalloc(dev, sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	a->dev = dev;

	a->afe = devm_ioremap(dev, AFE_PHYS_BASE, AFE_SIZE);
	if (!a->afe)
		return dev_err_probe(dev, -ENOMEM, "cannot map AFE 0x%x\n",
				     AFE_PHYS_BASE);

	a->top = devm_ioremap(dev, V168_TOPCK_PHYS, V168_TOPCK_SIZE);
	if (!a->top)
		return dev_err_probe(dev, -ENOMEM, "cannot map topckgen 0x%x\n",
				     V168_TOPCK_PHYS);

	/* The MT6328 is an MFD; its pwrap regmap is what the codec needs. */
	pmic_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6328");
	if (!pmic_np)
		return dev_err_probe(dev, -ENODEV, "no mediatek,mt6328 node\n");

	pmic_pdev = of_find_device_by_node(pmic_np);
	of_node_put(pmic_np);
	if (!pmic_pdev)
		return dev_err_probe(dev, -EPROBE_DEFER, "MT6328 device not ready\n");

	a->pmic = dev_get_drvdata(&pmic_pdev->dev);
	if (!a->pmic || !a->pmic->regmap)
		return dev_err_probe(dev, -EPROBE_DEFER, "no MT6328 regmap yet\n");
	a->regmap = a->pmic->regmap;

	/*
	 * The audio clock chain (see the comment above v168_clk_names).  All five
	 * are ordinary CCF clocks in this kernel; they are fetched straight from
	 * their providers by index (of_clk_get with the provider's own node), so
	 * no phandles - and therefore no device-tree rebuild - are needed just to
	 * exercise the path.  The ASoC driver that replaces this probe will carry
	 * proper clocks/clock-names in its node instead.
	 */
	topckgen_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6735-topckgen");
	infracfg_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6735-infracfg");
	if (!topckgen_np || !infracfg_np) {
		dev_warn(dev, "clock providers not found\n");
	} else {
		static const int top_ids[4] = {
			CLK_TOP_AUD1_SEL, CLK_TOP_AUD2_SEL,
			CLK_TOP_AUDIO_SEL, CLK_TOP_AUDINTBUS_SEL,
		};

		for (i = 0; i < ARRAY_SIZE(top_ids); i++)
			a->clks[i] = v168_of_clk(topckgen_np, top_ids[i]);
		a->clks[4] = v168_of_clk(infracfg_np, CLK_INFRA_AUDIO);

		for (i = 0; i < V168_NCLK; i++) {
			if (IS_ERR(a->clks[i])) {
				dev_warn(dev, "clock %s unavailable (%ld)\n",
					 v168_clk_names[i], PTR_ERR(a->clks[i]));
				a->clks[i] = NULL;
			} else {
				a->nclk++;
			}
		}
	}
	of_node_put(topckgen_np);
	of_node_put(infracfg_np);
	dev_info(dev, "%d/%d audio clocks resolved\n", a->nclk, V168_NCLK);

	a->pctl = devm_pinctrl_get(dev);
	if (IS_ERR(a->pctl))
		return dev_err_probe(dev, PTR_ERR(a->pctl), "no pinctrl\n");

	a->st_mode1 = pinctrl_lookup_state(a->pctl, "audpmicclk-mode1");
	if (IS_ERR(a->st_mode1))
		dev_warn(dev, "state audpmicclk-mode1 missing (%ld)\n",
			 PTR_ERR(a->st_mode1));
	a->st_mode0 = pinctrl_lookup_state(a->pctl, "audpmicclk-mode0");
	if (IS_ERR(a->st_mode0))
		dev_warn(dev, "state audpmicclk-mode0 missing (%ld)\n",
			 PTR_ERR(a->st_mode0));

	/*
	 * Candidate I2S pad groups for the loudspeaker amplifier.  All are
	 * optional: a missing one only rules out that candidate.
	 */
	a->st_i2s1a = pinctrl_lookup_state(a->pctl, "i2s1-a");
	a->st_i2s3a = pinctrl_lookup_state(a->pctl, "i2s3-a");
	a->st_i2s1b = pinctrl_lookup_state(a->pctl, "i2s1-b");
	a->st_i2soff = pinctrl_lookup_state(a->pctl, "i2s-off");
	if (IS_ERR(a->st_i2s1a) || IS_ERR(a->st_i2s3a) ||
	    IS_ERR(a->st_i2s1b) || IS_ERR(a->st_i2soff))
		dev_warn(dev, "some I2S pad states are missing from the DTS\n");

	/*
	 * The loudspeaker amplifier hangs off I2C2.  Getting the adapter is
	 * optional: without it only the PMIC paths are available.
	 */
	a->tfa = i2c_get_adapter(V168_TFA_I2C_BUS);
	if (!a->tfa) {
		dev_warn(dev, "I2C bus %d unavailable, TFA9890 unreachable\n",
			 V168_TFA_I2C_BUS);
	} else {
		u16 rev = 0;

		/* a harmless single read, to report the amp's presence early */
		if (!tfa_rd(a, TFA_REG_REVISION, &rev))
			dev_info(dev, "TFA9890 on i2c-%d@0x%02x, revision 0x%02x\n",
				 V168_TFA_I2C_BUS, V168_TFA_I2C_ADDR, rev & 0xff);
		else
			dev_warn(dev, "no answer from TFA9890 at 0x%02x\n",
				 V168_TFA_I2C_ADDR);
	}

	/*
	 * Optional and non-fatal: an unusable external-amp pin must not stop the
	 * internal-amplifier path from being tested.
	 */
	a->extamp = devm_gpiod_get_optional(dev, "extamp", GPIOD_OUT_LOW);
	if (IS_ERR(a->extamp)) {
		dev_warn(dev, "extamp gpio unusable (%ld), continuing\n",
			 PTR_ERR(a->extamp));
		a->extamp = NULL;
	}

	platform_set_drvdata(pdev, a);
	dev_set_drvdata(dev, a);

	dev_info(dev, "MT6735/MT6328 audio probe ready (AFE %u Hz clock domain)\n",
		 areg_read(a, AFE_AUDIO_TOP_CON0));

	if (v168_auto_up) {
		ret = v168_audio_up(a);
		if (ret)
			dev_err(dev, "auto bring-up failed: %d\n", ret);
	}

	return 0;
}

static void v168_audio_remove(struct platform_device *pdev)
{
	struct v168_audio *a = platform_get_drvdata(pdev);

	if (a->up)
		v168_audio_down(a);

	if (a->tfa)
		i2c_put_adapter(a->tfa);
}

static const struct of_device_id v168_audio_of_match[] = {
	{ .compatible = "v168,audio-probe" },
	{ }
};
MODULE_DEVICE_TABLE(of, v168_audio_of_match);

static struct platform_driver v168_audio_driver = {
	.probe = v168_audio_probe,
	.remove = v168_audio_remove,
	.driver = {
		.name = "v168-audio-probe",
		.of_match_table = v168_audio_of_match,
		.dev_groups = v168_audio_groups,
	},
};
module_platform_driver(v168_audio_driver);

MODULE_DESCRIPTION("V168 MT6735/MT6328 audio path bring-up probe");
MODULE_LICENSE("GPL");
