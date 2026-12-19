// SPDX-License-Identifier: GPL-2.0
//
// mt6328.c  --  MT6328 ALSA SoC audio codec driver
//
// The MT6328 is the PMIC of the MT6735/v168 board.  Its audio block is close to
// MT6351/MT6357/MT6358, so this driver follows the structure of
// sound/soc/codecs/mt6358.c (MFD parent regmap, DAPM output MUXes with event
// callbacks, SOC_*_EXT_TLV mixer controls).
//
// Two things are specific to this part:
//   1. There is a single audio DAC shared by the handset ("voice") driver and
//      the headphone drivers (HPL/HPR).  The two end states are mutually
//      exclusive: AUDDEC_ANA_CON0 = 0xE119 (earpiece) or 0xF46F (headphone).
//      The DAPM event callbacks below enforce that.
//   2. The analog/DL register sequences are not copied from MT6358: they are
//      sequences that were verified on this hardware with the userspace recipes
//      in v168-linux-port/userspace/audio/ (audio-earpiece-on.sh,
//      audio-headphone-on.sh, audio-off.sh), which in turn quote the vendor BSP
//      mt_soc_audio_v3/mt_soc_codec_63xx.c line by line.
//      See docs/23-音频-三条输出通路与音量控制.md and
//      notes/round38-audio/mt6328_receiver_headphone_regs.md.
//
// Every value/mask below carries the script line (or vendor line) it came from.
// Do not "optimise" them.
//
// Copyright (c) 2025 The v168-linux-port contributors.

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6328/registers.h>

#include <sound/soc.h>
#include <sound/tlv.h>

#include "../../../sound/soc/mediatek/mt6735/mt6735-afe-common.h"

enum {
	AUDIO_ANALOG_VOLUME_HSOUTL,
	AUDIO_ANALOG_VOLUME_HSOUTR,
	AUDIO_ANALOG_VOLUME_HPOUTL,
	AUDIO_ANALOG_VOLUME_HPOUTR,
	AUDIO_ANALOG_VOLUME_LINEOUTL,
	AUDIO_ANALOG_VOLUME_LINEOUTR,
	AUDIO_ANALOG_VOLUME_TYPE_MAX,
};

enum {
	MUX_HP_L,
	MUX_HP_R,
	MUX_RCV,
	MUX_NUM,
};

enum {
	DEVICE_HP,
	DEVICE_RCV,
	DEVICE_NUM,
};

/* Output MUX values.  Same names and numbering as mt6358.c so that a UCM file
 * can do: cset name='HPL Mux' 2
 */
enum {
	HP_MUX_OPEN = 0,
	HP_MUX_HPSPK,
	HP_MUX_HP,
	HP_MUX_TEST_MODE,
	HP_MUX_MASK = 0x3,
};

enum {
	RCV_MUX_OPEN = 0,
	RCV_MUX_MUTE,
	RCV_MUX_VOICE_PLAYBACK,
	RCV_MUX_TEST_MODE,
	RCV_MUX_MASK = 0x3,
};

/* Supply widget subseq: the PMIC audio clock must be on before the AFE block,
 * and the AFE block before the down-link.  Same idea as mt6358.c.
 */
enum {
	SUPPLY_SEQ_PMIC_AUDIO_TOP,
	SUPPLY_SEQ_AFE,
	SUPPLY_SEQ_DL,
	SUPPLY_SEQ_DAC,
};
/*
 * MT6328 audio registers that live in the PMIC AFE block (0x2000+) are missing
 * from <linux/mfd/mt6328/registers.h>, while the ZCD, AUDDEC_ANA,
 * AUDNCP_CLKDIV, TOP_CLKSQ and TOP_CKPDN ones are already there.
 * The offsets below are transcribed from the vendor BSP AudDrv_Ana.h
 * by the verified recipes.  Source: notes/round38-audio/
 * mt6328_receiver_headphone_regs.md "寄存器绝对偏移" + section C.3.
 */
#define MT6328_AFE_UL_DL_CON0		0x2000
#define MT6328_AFE_UL_SRC0_CON0_H	0x200a
#define MT6328_AFE_UL_SRC0_CON0_L	0x200c
#define MT6328_AFE_DL_SRC2_CON0_H	0x2002
#define MT6328_AFE_DL_SRC2_CON0_L	0x2004
#define MT6328_AFE_DL_SDM_CON1		0x2008
#define MT6328_PMIC_AFE_TOP_CON0	0x2012
#define MT6328_AFE_AUDIO_TOP_CON0	0x2014
#define MT6328_AFUNC_AUD_CON0		0x201c
#define MT6328_AFUNC_AUD_CON2		0x2020
#define MT6328_AFE_DL_DC_COMP_CFG0	0x2032
#define MT6328_AFE_DL_DC_COMP_CFG1	0x2034
#define MT6328_AFE_DL_DC_COMP_CFG2	0x2036
#define MT6328_AFE_PMIC_NEWIF_CFG0	0x2038
#define MT6328_AFE_SGEN_CFG0		0x2040
#define MT6328_AFE_SGEN_CFG1		0x2042

/* DL PGA (ZCD_CON2 = HPL/HPR, ZCD_CON3 = handset/voice) ----------------------
 *
 * The vendor table has 20 entries: index 0 = +8 dB, 8 = 0 dB, 18 = -10 dB and
 * index 19 = -40 dB.  19 is a 30 dB cliff and 20..31 are undefined, so the
 * controls clamp to 0..18 and the power on/off sequences use 0x1f as "mute".
 * (userspace: audio-earpiece-on.sh:75, audio-headphone-on.sh:71, docs/23 §7.1)
 *
 * ZCD_CON2 holds both headphone gains: HPL in bits[4:0], HPR in bits[10:7];
 * ZCD_CON3 holds the handset gain in bits[4:0].  Both registers share the field
 * with other bits, so they must always be read-modify-written with these masks
 * (task fact #2).
 */
#define MT6328_DL_GAIN_8DB		0
#define MT6328_DL_GAIN_0DB		8
#define MT6328_DL_GAIN_N_10DB		18
#define MT6328_DL_GAIN_N_40DB		0x1f
/*
 * MT6328_DL_GAIN_MAX is the *register* index bound: 0x1f is the real bottom
 * step (-40 dB) of the vendor's 20-entry table (mt_soc_codec_63xx.c:2486
 * DAC_DL_PGA_Headset_GAIN[], identical for handset/speaker).  The ALSA control
 * bound is separate: 20 steps, see mt6328_playback_tlv.
 */
#define MT6328_DL_GAIN_MAX		MT6328_DL_GAIN_N_40DB
#define MT6328_VOLUME_MAX		19
#define MT6328_ZCD_CON2_HP_MASK		0x0f9f
#define MT6328_ZCD_CON3_HS_MASK		0x001f
/* TODO: MT6328 ZCD_CON1 (lineout) is assumed to have the MT6351/MT6358 field
 * layout (LOL bits[4:0], LOR bits[10:7], same 20-step table).  There is no
 * register evidence for it on this board, and there is no DAPM path using it -
 * the control exists for UCM/PipeWire only.
 */
#define MT6328_ZCD_CON1_LO_MASK		0x0f9f

/* Vendor end states that the verified scripts leave behind, used as the mixer
 * defaults: ZCD_CON2 = 0x0408 (index 8) / ZCD_CON3 = 0x000c (index 12).
 */
/*
 * Start every output at the quietest real step (-40 dB), the way mainline
 * mtk_hp_enable() does (regmap_write(ZCD_CON2, DL_GAIN_N_40DB_REG)): the
 * control's value is applied by userspace (UCM/PipeWire) or by the first
 * pga_put, and a stream that starts before anyone sets a volume must not come
 * out at 0 dB.
 */
#define MT6328_HP_DEFAULT_IDX		MT6328_DL_GAIN_N_40DB
#define MT6328_HS_DEFAULT_IDX		MT6328_DL_GAIN_N_40DB
#define MT6328_LO_DEFAULT_IDX		MT6328_DL_GAIN_N_40DB

struct mt6328_priv {
	struct device *dev;
	struct regmap *regmap;
	unsigned int dl_rate;
	unsigned int ana_gain[AUDIO_ANALOG_VOLUME_TYPE_MAX];
	unsigned int dev_counter[DEVICE_NUM];
	unsigned int mux_select[MUX_NUM];
	bool hp_on;
	bool rcv_on;
	bool hp_mute;
	bool hs_mute;
	bool lo_mute;
};

/* A register write: val is applied under mask (0xffff == plain write). */
struct mt6328_reg_seq {
	unsigned int reg;
	unsigned int mask;
	unsigned int val;
	unsigned int delay_us;
};

#define MT6328_W(reg, val)	{ reg, 0xffff, val, 0 }
#define MT6328_DELAY(us)	{ 0, 0, 0, us }

static void mt6328_pga_ramp(struct mt6328_priv *priv, unsigned int reg,
			    unsigned int mask, unsigned int from,
			    unsigned int to);

/* ---------------------------------------------------------------------------
 * Register sequences
 * ---------------------------------------------------------------------------
 */

/* PMIC audio clock + global bias: audio-*-on.sh:34-38, audio-off.sh:35-38,
 * vendor ClsqEnable/Topck_Enable/NvregEnable (mt_soc_codec_63xx.c:304-374).
 * Note: the scripts sleep 0.35 s here; the vendor code this encodes is
 * udelay(250), which is what is used below.
 */
static const struct mt6328_reg_seq mt6328_pmic_top_on_seq[] = {
	{ MT6328_TOP_CLKSQ, 0x0001, 0x0001, 0 },	   /* :34 CLKSQ 26 MHz on */
	{ MT6328_TOP_CLKSQ_SET, 0x0001, 0x0001, 0 },	   /* :35 26 MHz src on */
	{ MT6328_TOP_CKPDN_CON0_CLR, 0x7000, 0x7000, 0 },  /* :36 AUDNCP + AUD 26M */
	MT6328_DELAY(250),				   /* vendor udelay(250) */
	{ MT6328_AUDDEC_ANA_CON8, 0x0002, 0x0000, 0 },	   /* :38 Enable AUDGLB */
};

static const struct mt6328_reg_seq mt6328_pmic_top_off_seq[] = {
	{ MT6328_AUDDEC_ANA_CON8, 0x0002, 0x0002, 0 },	   /* :35 NvregEnable(false) */
	{ MT6328_TOP_CLKSQ_CLR, 0x0001, 0x0001, 0 },	   /* :36 */
	{ MT6328_TOP_CLKSQ, 0x0001, 0x0000, 0 },	   /* :37 */
	{ MT6328_TOP_CKPDN_CON0_SET, 0x7000, 0x7000, 0 },  /* :38 audio 26M/NCP off */
};

/* Down-link (PMIC AFE digital block).  The sample rate dependent writes are
 * done in mt6328_dac_on() so that the sample-rate index can be computed.
 * MT6328_AFE_DL_SRC2_CON0_L / MT6328_AFE_UL_DL_CON0 are written here (and not
 * through regmap-backed widgets) to keep the verified write order.
 */
static const struct mt6328_reg_seq mt6328_dac_on_head_seq[] = {
	MT6328_W(MT6328_AFE_AUDIO_TOP_CON0, 0x003a),	/* audio-*-on.sh:39 */
	MT6328_W(MT6328_AFUNC_AUD_CON2, 0x0006),	/* :40 sdm fifo clk on */
	MT6328_W(MT6328_AFUNC_AUD_CON0, 0xc3a1),	/* :41 scrambler clk on */
	MT6328_W(MT6328_AFUNC_AUD_CON2, 0x0003),	/* :42 sdm power on */
	MT6328_W(MT6328_AFUNC_AUD_CON2, 0x000b),	/* :43 sdm fifo enable */
	MT6328_W(MT6328_AFE_DL_SDM_CON1, 0x001e),	/* :44 attenuation gain */
	MT6328_W(MT6328_AFE_UL_DL_CON0, 0x0001),	/* :45 afe enable */
};

static const struct mt6328_reg_seq mt6328_dac_on_tail_seq[] = {
	MT6328_W(MT6328_AFE_DL_SRC2_CON0_L, 0x0001),	/* :48 turn on dl */
	MT6328_W(MT6328_PMIC_AFE_TOP_CON0, 0x0000),	/* :49 normal path */
	MT6328_W(MT6328_AFE_SGEN_CFG0, 0x0008),		/* :50 idle value */
	MT6328_W(MT6328_AFE_SGEN_CFG1, 0x0101),		/* :51 */
};

static const struct mt6328_reg_seq mt6328_dac_off_seq[] = {
	MT6328_W(MT6328_AFE_DL_SRC2_CON0_L, 0x0000),	/* audio-off.sh:28 */
	MT6328_W(MT6328_AFE_UL_DL_CON0, 0x0000),	/* :29 afe off */
	{ MT6328_AFE_AUDIO_TOP_CON0, 0x0040, 0x0040, 250 }, /* :31 dl power down */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON0, 0x0000),	/* :32 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON1, 0x0000),	/* :33 DA_600K_NCP off */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON3, 0x0001),	/* :34 disable NCP */
};

/* Headphone, analog side: audio-headphone-on.sh:37-70 (vendor
 * Audio_Amp_Change(LEFT1, true), mt_soc_codec_63xx.c:1462-1527).
 * End state AUDDEC_ANA_CON0 = 0xF46F with ZCD_CON2 = 0x0408.
 */
static const struct mt6328_reg_seq mt6328_hp_on_seq[] = {
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON1, 0x0001),	/* :37 DA_600K_NCP_VA18 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON2, 0x002b),	/* :38 NCP clk 604 kHz */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON0, 0x0001),	/* :39 toggle DIVCKS_CHG */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON4, 0x0000),	/* :40 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON3, 0x0000),	/* :41 enable NCP */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x0a41, 0 },	/* :42 HC LDO + VA33REFGEN */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac1, 0 },	/* :43 LC LDO */
	{ MT6328_AUDDEC_ANA_CON7, 0x8000, 0x8000, 0 },	/* :44 NV regulator -1.5V */
	MT6328_W(MT6328_ZCD_CON0, 0x0000),		/* :45 disable AUD_ZCD */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe080),	/* :46 HP mux open, voice mute */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac0, 0 },	/* :47 IBIST */
	MT6328_W(MT6328_AUDDEC_ANA_CON4, 0x0700),	/* :48 HP & HS bias on */
	MT6328_W(MT6328_AUDDEC_ANA_CON5, 0x5490),	/* :49 */
	MT6328_DELAY(100000),				/* :50 sleep 0.1 */
	{ MT6328_ZCD_CON2, MT6328_ZCD_CON2_HP_MASK,
	  MT6328_ZCD_CON2_HP_MASK, 0 },			/* :51 HPR/HPL gain min */
	{ MT6328_ZCD_CON3, MT6328_ZCD_CON3_HS_MASK,
	  MT6328_ZCD_CON3_HS_MASK, 0 },			/* :52 voice gain min */
	MT6328_W(MT6328_AUDDEC_ANA_CON1, 0x0480),	/* :53 HP de-OSC + STBENH */
	MT6328_W(MT6328_AUDDEC_ANA_CON1, 0x1480),	/* :54 voice de-OSC */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe090),	/* :55 enable voice driver */
	{ MT6328_AUDDEC_ANA_CON1, 0xffff, 0x14a0, 0 },	/* :56 pre-charge buffer */
	MT6328_DELAY(100000),				/* :57 sleep 0.1 */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac2, 0 },	/* :58 enable AUD_CLK */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe09f),	/* :59 enable audio DAC */
	/*
	 * Keep the gain at the quietest step here, like mainline mtk_hp_enable()
	 * (which writes DL_GAIN_N_40DB_REG before enabling the drivers), and let
	 * hp_pga_apply() ramp to the value the control holds once the output is
	 * up.  The vendor's -1 dB (index 9) pre-mux value made the first ~150 ms
	 * of every stream louder than the volume the user had set.
	 */
	{ MT6328_ZCD_CON2, MT6328_ZCD_CON2_HP_MASK,
	  MT6328_ZCD_CON2_HP_MASK, 0 },			/* :60 gain = -40 dB */
	/*
	 * DC compensation of the down link.  The vendor computes it from the
	 * headphone offset trim: SetHplOffset()/SetHprOffset() turn
	 * (mHplTrimOffset - TrimOffset) into the register value, and with the
	 * vendor's own defaults (TrimOffset = mHplTrimOffset = mHprTrimOffset =
	 * 2048, mt_soc_codec_63xx.c:130/:533/:534) that is 0.  The pair of
	 * 0xf000/0x7f00 writes this table used to make here comes from
	 * mt_soc_codec_63xx.c:735-745, which is inside a "#if 0" (disabled
	 * "test 6328 sgen") block - the vendor never runs it, and a non-zero
	 * offset rides on every sample and fights the analogue side.
	 */
	MT6328_W(MT6328_AFE_DL_DC_COMP_CFG0, 0x0000),	/* :61 HPL offset 0 */
	MT6328_W(MT6328_AFE_DL_DC_COMP_CFG1, 0x0000),	/* :61 HPR offset 0 */
	MT6328_W(MT6328_AFE_DL_DC_COMP_CFG2, 0x0001),	/* :61 enable DC comp */
	MT6328_DELAY(150000),				/* :63 sleep 0.15 */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xf49f),	/* :64 HP mux -> audio DAC */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xf4ff),	/* :65 enable HPR/HPL (出声点) */
	MT6328_DELAY(100000),				/* :66 sleep 0.1 */
	MT6328_W(MT6328_AUDDEC_ANA_CON1, 0x1480),	/* :67 */
	MT6328_W(MT6328_AUDDEC_ANA_CON1, 0x0480),	/* :68 pre-charge buffer off */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xf46f),	/* :69 */
	MT6328_W(MT6328_AUDDEC_ANA_CON4, 0x0300),	/* :70 HS bias off */
};

/* Handset / earpiece, analog side: audio-earpiece-on.sh:54-73 (vendor
 * Voice_Amp_Change(true), mt_soc_codec_63xx.c:1632-1671).
 * End state AUDDEC_ANA_CON0 = 0xE119 with ZCD_CON3 = 0x000c.
 */
static const struct mt6328_reg_seq mt6328_rcv_on_seq[] = {
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON1, 0x0001),	/* :54 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON2, 0x002b),	/* :55 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON0, 0x0001),	/* :56 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON4, 0x0000),	/* :57 */
	MT6328_W(MT6328_AUDNCP_CLKDIV_CON3, 0x0000),	/* :58 enable NCP */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x0a40, 0 },	/* :59 HC LDO 1.5V */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac0, 0 },	/* :60 LC LDO 1.5V */
	{ MT6328_AUDDEC_ANA_CON7, 0x8000, 0x8000, 0 },	/* :61 NV regulator */
	MT6328_W(MT6328_ZCD_CON0, 0x0000),		/* :62 disable AUD_ZCD */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe080),	/* :63 */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac0, 0 },	/* :64 IBIST */
	MT6328_W(MT6328_AUDDEC_ANA_CON4, 0x0400),	/* :65 HS (voice) bias on */
	MT6328_W(MT6328_AUDDEC_ANA_CON5, 0x5490),	/* :66 */
	MT6328_DELAY(100000),				/* :67 sleep 0.1 */
	{ MT6328_ZCD_CON3, MT6328_ZCD_CON3_HS_MASK,
	  MT6328_ZCD_CON3_HS_MASK, 0 },			/* :68 voice gain min */
	MT6328_W(MT6328_AUDDEC_ANA_CON1, 0x1000),	/* :69 voice de-OSC + STBENH */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac2, 0 },	/* :70 enable AUD_CLK */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe089),	/* :71 enable audio DAC */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe109),	/* :72 HS mux -> audio DAC */
	{ MT6328_AUDDEC_ANA_CON0, 0xffff, 0xe119, 100000 }, /* :73/74 voice driver
							     * on (出声点) + sleep 0.1
							     */
};

/* Shared analog teardown: audio-off.sh:21-25 and the "voice also closed" end
 * state of audio-off.sh:41-43.  Only run when no output is left active.
 */
static const struct mt6328_reg_seq mt6328_analog_off_seq[] = {
	/* EnableDcCompensation(false), mt_soc_codec_63xx.c:1557: the block is
	 * only used by the headphone path, drop the offset before the DAC goes
	 * away so that the step cannot be heard.
	 */
	MT6328_W(MT6328_AFE_DL_DC_COMP_CFG2, 0x0000),	/* DC comp off */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0x0000),	/* :21 disable audio DAC */
	MT6328_W(MT6328_AUDDEC_ANA_CON4, 0x0000),	/* :22 drivers bias off */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x2ac0, 0 },	/* :23 disable AUD_CLK */
	{ MT6328_AUDDEC_ANA_CON7, 0x8000, 0x0000, 0 },	/* :24 NV regulator off */
	{ MT6328_AUDDEC_ANA_CON6, 0xfeeb, 0x0001, 0 },	/* :25 cap-less LDOs off */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe100),	/* :41 */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0xe000),	/* :42 */
	MT6328_W(MT6328_AUDDEC_ANA_CON0, 0x0000),	/* :43 */
};

static void mt6328_run_seq(struct mt6328_priv *priv,
			   const struct mt6328_reg_seq *seq, unsigned int num)
{
	unsigned int i;

	for (i = 0; i < num; i++) {
		if (seq[i].reg)
			regmap_update_bits(priv->regmap, seq[i].reg,
					   seq[i].mask, seq[i].val);
		if (seq[i].delay_us)
			usleep_range(seq[i].delay_us, seq[i].delay_us + 60);
	}
}

/*
 * MTK PMIC "new IF" sample rate index used in AFE_PMIC_NEWIF_CFG0 /
 * AFE_DL_SRC2_CON0_H: value = (index << 12) | 0x330 / 0x300.
 * Verified on this board: 44.1 kHz -> 7 (0x7330) and 48 kHz -> 8 (0x8330),
 * see docs/23 §2.2.  TODO: the lower rates follow the SoC AFE table but are
 * unverified on the MT6328.
 */
static const struct {
	unsigned int rate;
	unsigned int index;
} mt6328_newif_rate[] = {
	{ 8000, 0 }, { 11025, 1 }, { 12000, 2 }, { 16000, 3 },
	{ 22050, 4 }, { 24000, 5 }, { 32000, 6 }, { 44100, 7 }, { 48000, 8 },
};

static unsigned int mt6328_newif_index(struct mt6328_priv *priv,
				       unsigned int rate)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6328_newif_rate); i++)
		if (mt6328_newif_rate[i].rate == rate)
			return mt6328_newif_rate[i].index;

	/* never programmed unless the DAI was opened with an unknown rate */
	dev_warn(priv->dev, "unsupported rate %u, using the 48 kHz index\n",
		 rate);
	return 8;
}

/* Down-link digital block, vendor TurnOnDacPower() PMIC part. */
static void mt6328_dac_on(struct mt6328_priv *priv)
{
	unsigned int rate = priv->dl_rate ? priv->dl_rate : 48000;
	unsigned int freq = mt6328_newif_index(priv, rate);

	mt6328_run_seq(priv, mt6328_dac_on_head_seq,
		       ARRAY_SIZE(mt6328_dac_on_head_seq));

	/* user's recipe order: NEWIF_CFG0 then DL_SRC2_CON0_H (:46-47) */
	regmap_update_bits(priv->regmap, MT6328_AFE_PMIC_NEWIF_CFG0,
			   0xffff, (freq << 12) | 0x330);
	regmap_update_bits(priv->regmap, MT6328_AFE_DL_SRC2_CON0_H,
			   0xffff, (freq << 12) | 0x300);

	mt6328_run_seq(priv, mt6328_dac_on_tail_seq,
		       ARRAY_SIZE(mt6328_dac_on_tail_seq));
}

/* ---------------------------------------------------------------------------
 * PGA helpers
 * ---------------------------------------------------------------------------
 */

/*
 * The register field has exactly 20 defined codes: 0..18 are +8 dB .. -10 dB
 * in 1 dB steps and 0x1f is the -40 dB bottom step (mt_soc_codec_63xx.c:2486
 * DAC_DL_PGA_Headset_GAIN[]).  19..30 are undefined, and mainline's
 * is_valid_hp_pga_idx() (mt6358.c:279) rejects them as well.  Never write
 * one: a ramp that walks them puts an undefined gain on a live output, which
 * is what the round-76 "loud burst while changing the volume" report was.
 */
static bool mt6328_valid_gain_idx(unsigned int idx)
{
	return idx <= MT6328_DL_GAIN_N_10DB ||
	       idx == MT6328_DL_GAIN_N_40DB;
}

/*
 * Vendor HeadsetVoloumeSet()/HeadsetVoloumeRestore() walk the table one index
 * at a time (udelay(200) per step, mt_soc_codec_63xx.c:1388-1445) to avoid a
 * pop.  Do the same, but skip every code the table does not define - exactly
 * like mainline's headset_volume_ramp(), which only writes the indices
 * is_valid_hp_pga_idx() accepts.
 */
static void mt6328_pga_ramp(struct mt6328_priv *priv, unsigned int reg,
				unsigned int mask, unsigned int from,
				unsigned int to)
{
	int step = (to >= from) ? 1 : -1;
	int idx;

	for (idx = (int)from;; idx += step) {
		if (mt6328_valid_gain_idx((unsigned int)idx)) {
			regmap_update_bits(priv->regmap, reg, mask,
				(((unsigned int)idx << 7) |
				 (unsigned int)idx) & mask);
			usleep_range(200, 260);
		}
		if (idx == (int)to)
			break;
	}
}

static void mt6328_pga_write(struct mt6328_priv *priv, unsigned int reg,
			     unsigned int mask, unsigned int idx)
{
	/* always read-modify-write: both ZCD registers are shared with other
	 * fields (task fact #2)
	 */
	regmap_update_bits(priv->regmap, reg, mask, ((idx << 7) | idx) & mask);
}

/*
 * Vendor HeadsetVoloumeSet()/HeadsetVoloumeRestore() never jump: they walk the
 * 20-entry table one index at a time, udelay(200) per step (63xx.c:1385-1445),
 * because a gain step on a live output is audible - which is what the round-65
 * listening test heard (+6 dB right after the HP driver was enabled, and
 * -26 dB at power-down).  Walk from whatever the sequence left in the register
 * to the target, then write it.
 */
static void mt6328_pga_apply_ramp(struct mt6328_priv *priv, unsigned int reg,
				  unsigned int mask, unsigned int idx)
{
	unsigned int cur = 0;
	unsigned int from = MT6328_DL_GAIN_MAX;

	if (idx > MT6328_DL_GAIN_MAX)
		idx = MT6328_DL_GAIN_MAX;

	if (regmap_read(priv->regmap, reg, &cur) == 0)
		from = cur & MT6328_ZCD_CON3_HS_MASK;   /* low 5 bits = the index */

	/*
	 * 0x1f is a real step (the -40 dB bottom) and is what the power-up
	 * sequence leaves here, so it may be ramped away from.  19..30 are not
	 * defined by the table: if the register holds one of those, do not walk
	 * away from it, jump straight to the target.
	 */
	if (!mt6328_valid_gain_idx(from))
		from = idx;

	if (from != idx)
		mt6328_pga_ramp(priv, reg, mask, from, idx);
	mt6328_pga_write(priv, reg, mask, idx);
}

static void mt6328_hp_pga_apply(struct mt6328_priv *priv)
{
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON2, MT6328_ZCD_CON2_HP_MASK,
			      priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL]);
}

static void mt6328_hs_pga_apply(struct mt6328_priv *priv)
{
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON3, MT6328_ZCD_CON3_HS_MASK,
			      priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL]);
}

/* ---------------------------------------------------------------------------
 * DAPM events
 * ---------------------------------------------------------------------------
 */

static int mt6328_pmic_audio_top_event(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		mt6328_run_seq(priv, mt6328_pmic_top_on_seq,
			       ARRAY_SIZE(mt6328_pmic_top_on_seq));
		break;
	case SND_SOC_DAPM_PRE_PMD:
		mt6328_run_seq(priv, mt6328_pmic_top_off_seq,
			       ARRAY_SIZE(mt6328_pmic_top_off_seq));
		break;
	default:
		break;
	}

	return 0;
}

static int mt6328_aif_rx_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		mt6328_dac_on(priv);
		break;
	case SND_SOC_DAPM_POST_PMD:
		mt6328_run_seq(priv, mt6328_dac_off_seq,
			       ARRAY_SIZE(mt6328_dac_off_seq));
		break;
	default:
		break;
	}

	return 0;
}

/* Analog headphone off: vendor Audio_Amp_Change(false) plus
 * HeadsetVoloumeRestore() (mt_soc_codec_63xx.c:1534-1557), carried out by
 * audio-off.sh:17-20.
 */
static void mt6328_hp_analog_off(struct mt6328_priv *priv)
{
	/* Ramp the gains down before muting: the vendor's
	 * HeadsetVoloumeRestore() walks the table (63xx.c:1385-1412) and jumping
	 * straight to 0x1f is a -26 dB step, audible on the headphone output.
	 */
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON2, MT6328_ZCD_CON2_HP_MASK,
			      MT6328_DL_GAIN_MAX);
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON3, MT6328_ZCD_CON3_HS_MASK,
			      MT6328_DL_GAIN_MAX);
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON2,
			   MT6328_ZCD_CON2_HP_MASK, MT6328_ZCD_CON2_HP_MASK);
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON3,
			   MT6328_ZCD_CON3_HS_MASK, MT6328_ZCD_CON3_HS_MASK);
	/* disable HPR/HPL (audio-off.sh:20) */
	regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON0, 0xffff, 0xf40f);

	if (!priv->rcv_on)
		mt6328_run_seq(priv, mt6328_analog_off_seq,
			       ARRAY_SIZE(mt6328_analog_off_seq));
}

/* Analog earpiece off, vendor Voice_Amp_Change(false)
 * (mt_soc_codec_63xx.c:1677-1695).
 */
static void mt6328_rcv_analog_off(struct mt6328_priv *priv)
{
	/* ramp the gains down first, see the headphone site */
	/* Ramp the gains down before muting: the vendor's
	 * HeadsetVoloumeRestore() walks the table (63xx.c:1385-1412) and jumping
	 * straight to 0x1f is a -26 dB step, audible on the headphone output.
	 */
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON2, MT6328_ZCD_CON2_HP_MASK,
			      MT6328_DL_GAIN_MAX);
	mt6328_pga_apply_ramp(priv, MT6328_ZCD_CON3, MT6328_ZCD_CON3_HS_MASK,
			      MT6328_DL_GAIN_MAX);
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON2,
			   MT6328_ZCD_CON2_HP_MASK, MT6328_ZCD_CON2_HP_MASK);
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON3,
			   MT6328_ZCD_CON3_HS_MASK, MT6328_ZCD_CON3_HS_MASK);
	/* AUDDEC_ANA_CON0 = 0xE109 (disable voice driver), then 0x0000 */
	regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON0, 0xffff, 0xe109);
	regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON0, 0xffff, 0x0000);

	if (!priv->hp_on)
		mt6328_run_seq(priv, mt6328_analog_off_seq,
			       ARRAY_SIZE(mt6328_analog_off_seq));
}

static int mt6328_hp_event(struct snd_soc_dapm_widget *w,
			   struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int mux = snd_soc_dapm_kcontrol_get_value(w->kcontrols[0]);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		priv->dev_counter[DEVICE_HP]++;
		if (priv->dev_counter[DEVICE_HP] > 1)
			break;	/* already enabled, do nothing */

		priv->mux_select[MUX_HP_L] = mux;
		if (mux != HP_MUX_HP) {
			dev_dbg(priv->dev, "%s() HPL/HPR mux %u not supported\n",
				__func__, mux);
			break;
		}

		/* The earpiece shares the PMIC DAC, so the two end states are
		 * mutually exclusive: turn the receiver path off first.
		 */
		if (priv->rcv_on)
			mt6328_rcv_analog_off(priv);

		mt6328_run_seq(priv, mt6328_hp_on_seq,
			       ARRAY_SIZE(mt6328_hp_on_seq));
		mt6328_hp_pga_apply(priv);	/* audio-headphone-on.sh:71 */
		priv->hp_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->dev_counter[DEVICE_HP]--;
		if (priv->dev_counter[DEVICE_HP] > 0)
			break;	/* still in use */
		if ((int)priv->dev_counter[DEVICE_HP] < 0)
			priv->dev_counter[DEVICE_HP] = 0;

		if (!priv->hp_on)
			break;

		mt6328_hp_analog_off(priv);
		priv->hp_on = false;
		break;
	default:
		break;
	}

	return 0;
}

static int mt6328_rcv_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	unsigned int mux = snd_soc_dapm_kcontrol_get_value(w->kcontrols[0]);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		priv->dev_counter[DEVICE_RCV]++;
		if (priv->dev_counter[DEVICE_RCV] > 1)
			break;

		priv->mux_select[MUX_RCV] = mux;
		if (mux != RCV_MUX_VOICE_PLAYBACK) {
			dev_dbg(priv->dev, "%s() RCV mux %u not supported\n",
				__func__, mux);
			break;
		}

		/* headphone and earpiece share the PMIC DAC (task fact #1) */
		if (priv->hp_on)
			mt6328_hp_analog_off(priv);

		mt6328_run_seq(priv, mt6328_rcv_on_seq,
			       ARRAY_SIZE(mt6328_rcv_on_seq));
		mt6328_hs_pga_apply(priv);	/* audio-earpiece-on.sh:75 */
		priv->rcv_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->dev_counter[DEVICE_RCV]--;
		if (priv->dev_counter[DEVICE_RCV] > 0)
			break;
		if ((int)priv->dev_counter[DEVICE_RCV] < 0)
			priv->dev_counter[DEVICE_RCV] = 0;

		if (!priv->rcv_on)
			break;

		mt6328_rcv_analog_off(priv);
		priv->rcv_on = false;
		break;
	default:
		break;
	}

	return 0;
}

/* ---------------------------------------------------------------------------
 * Mixer controls
 * ---------------------------------------------------------------------------
 */

/*
 * Exactly the vendor's table (mt_soc_codec_63xx.c:2486 DAC_DL_PGA_Headset_GAIN[]
 * / :2492 DAC_DL_PGA_Handset_GAIN[], identical): 20 steps where 0..18 are
 * "8Db" .. "-10Db" in 1 dB steps and the last step is "-40Db", which
 * Headset_PGAL_Set() writes as register index 0x1f.  Keeping that shape is what
 * makes the bottom of a GNOME/PipeWire slider (near) silence, as on stock
 * Android.
 */
static const SNDRV_CTL_TLVD_DECLARE_DB_RANGE(mt6328_playback_tlv,
	0, 0, TLV_DB_SCALE_ITEM(-4000, 0, 0),
	1, 19, TLV_DB_SCALE_ITEM(-1000, 100, 0),
);

/* Uplink PGA: 6 dB per step from 0 dB, mute flag 0 (the control owns the
 * field, so the bottom step is a real gain, not silence).
 */
static const SNDRV_CTL_TLVD_DECLARE_DB_SCALE(mt6328_ul_pga_tlv, 0, 600, 0);

/* Same field layout as ALSA's soc_ops: mask = GENMASK(fls(max) - 1, 0). */
static unsigned int mt6328_pga_field_mask(struct soc_mixer_control *mc)
{
	if (mc->sign_bit)
		return GENMASK(mc->sign_bit, 0);

	return GENMASK(fls(mc->max - mc->min) - 1, 0);
}

static unsigned int mt6328_pga_ctl_to_reg(struct soc_mixer_control *mc,
					  unsigned int ctl)
{
	/* the vendor table: ctl 0 is the -40 dB bottom step (register 0x1f),
	 * ctl 1..19 are -10 dB .. +8 dB (register 18..0)
	 */
	if (!mc->invert)
		return ctl;
	if (ctl == 0)
		return MT6328_DL_GAIN_N_40DB;
	if (ctl > MT6328_VOLUME_MAX)
		ctl = MT6328_VOLUME_MAX;

	return MT6328_VOLUME_MAX - ctl;
}

/* the inverse of mt6328_pga_ctl_to_reg(), for the control's get() */
static unsigned int mt6328_pga_reg_to_ctl(struct soc_mixer_control *mc,
					  unsigned int idx)
{
	if (!mc->invert)
		return idx;
	if (idx >= MT6328_DL_GAIN_N_40DB)
		return 0;
	if (idx > MT6328_VOLUME_MAX - 1)
		return 0;   /* 19..30 are not defined by the vendor table */

	return MT6328_VOLUME_MAX - idx;
}

/*
 * The vendor table only defines register indices 0..18 (19 is -40 dB, 20..31
 * undefined), so clamp, then walk the table when the output already sits inside
 * it, and finally let ALSA do the exact write (which is a read-modify-write of
 * 0x001f | 0x0f80 << 0 for ZCD_CON2).
 */
static int mt6328_pga_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct snd_ctl_elem_value uctl = *ucontrol;
	unsigned int fmask = mt6328_pga_field_mask(mc);
	unsigned int total_mask = fmask << mc->shift;
	unsigned int reg_idx, reg_idx_r = 0, cur_idx, cur_idx_r;
	bool stereo = (mc->reg != mc->rreg || mc->shift != mc->rshift);
	unsigned int reg_val;
	bool changed = false;
	int ret;

	/* clamp into the vendor's 20-entry table (ALSA bound, not the register
	 * bound: the two differ because step 0 is the -40 dB register 0x1f)
	 */
	if (uctl.value.integer.value[0] > (int)MT6328_VOLUME_MAX)
		uctl.value.integer.value[0] = MT6328_VOLUME_MAX;
	if (uctl.value.integer.value[0] < 0)
		uctl.value.integer.value[0] = 0;
	if (uctl.value.integer.value[1] > (int)MT6328_VOLUME_MAX)
		uctl.value.integer.value[1] = MT6328_VOLUME_MAX;
	if (uctl.value.integer.value[1] < 0)
		uctl.value.integer.value[1] = 0;

	reg_idx = mt6328_pga_ctl_to_reg(mc, uctl.value.integer.value[0]);
	if (stereo) {
		reg_idx_r = mt6328_pga_ctl_to_reg(mc,
					uctl.value.integer.value[1]);
		total_mask |= fmask << mc->rshift;
	}

	ret = regmap_read(priv->regmap, mc->reg, &reg_val);
	if (ret < 0)
		return ret;
	cur_idx = (reg_val >> mc->shift) & fmask;
	cur_idx_r = stereo ? ((reg_val >> mc->rshift) & fmask) : cur_idx;

	if (mt6328_valid_gain_idx(cur_idx) &&
	    mt6328_valid_gain_idx(cur_idx_r)) {
		/* both fields sit on real gain steps: walk the table */
		if (reg_idx != cur_idx || reg_idx_r != cur_idx_r) {
			mt6328_pga_ramp(priv, mc->reg, total_mask,
					cur_idx, reg_idx);
			changed = true;
		}
	} else {
		/* an undefined register code: jump, do not ramp */
		changed = true;
	}

	/*
	 * Write the two fields ourselves: snd_soc_put_volsw() applies the plain
	 * (max - val) invert formula, which cannot express step 0 of the vendor
	 * table - it would write register 19 instead of the -40 dB step 0x1f.
	 */
	ret = regmap_update_bits(priv->regmap, mc->reg,
				 (fmask << mc->shift) | (fmask << mc->rshift),
				 (reg_idx << mc->shift) |
				 (reg_idx_r << mc->rshift));
	if (ret < 0)
		return ret;
	if (changed)
		ret = 1;

	switch (mc->reg) {
	case MT6328_ZCD_CON2:
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL] = reg_idx;
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTR] = reg_idx_r;
		break;
	case MT6328_ZCD_CON1:
		priv->ana_gain[AUDIO_ANALOG_VOLUME_LINEOUTL] = reg_idx;
		priv->ana_gain[AUDIO_ANALOG_VOLUME_LINEOUTR] = reg_idx_r;
		break;
	case MT6328_ZCD_CON3:
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL] = reg_idx;
		priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTR] = reg_idx;
		break;
	default:
		break;
	}

	dev_dbg(priv->dev, "%s() idx %u (reg 0x%04x field 0x%x)\n",
		__func__, reg_idx, mc->reg, cur_idx);

	return ret;
}

/*
 * Playback Switch, one per output.  alsa-lib joins "X Volume"
 * with "X Switch" into the simple element X, which is what the
 * desktop mute key toggles.  All three outputs share the one
 * down-link DAC, so muting any of them mutes that gain; it is
 * restored only when none of them is muted.
 */
static bool *mt6328_sw_flag(struct mt6328_priv *priv,
			    struct snd_kcontrol *kcontrol)
{
	if (kcontrol->private_value == 0)
		return &priv->hp_mute;
	if (kcontrol->private_value == 1)
		return &priv->hs_mute;
	return &priv->lo_mute;
}

static int mt6328_sw_get(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	/* ALSA switch value 1 means unmuted */
	ucontrol->value.integer.value[0] =
		!*mt6328_sw_flag(priv, kcontrol);
	return 0;
}

static int mt6328_sw_put(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	bool *flag = mt6328_sw_flag(priv, kcontrol);
	bool mute = !ucontrol->value.integer.value[0];

	if (*flag == mute)
		return 0;
	*flag = mute;
	mt6735_adda_dl_vol_mute(priv->hp_mute || priv->hs_mute ||
				priv->lo_mute);
	return 1;
}

/*
 * get() for the three output PGAs.  snd_soc_get_volsw() cannot be used any
 * more: the register index and the control value are no longer a plain
 * (max - val) pair, see mt6328_pga_reg_to_ctl().
 */
static int mt6328_pga_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int fmask = mt6328_pga_field_mask(mc);
	unsigned int reg_val = 0, idx, idx_r;
	bool stereo = (mc->reg != mc->rreg || mc->shift != mc->rshift);

	if (regmap_read(priv->regmap, mc->reg, &reg_val))
		return -EIO;

	idx = (reg_val >> mc->shift) & fmask;
	idx_r = stereo ? ((reg_val >> mc->rshift) & fmask) : idx;

	ucontrol->value.integer.value[0] = mt6328_pga_reg_to_ctl(mc, idx);
	if (stereo)
		ucontrol->value.integer.value[1] =
			mt6328_pga_reg_to_ctl(mc, idx_r);

	return 0;
}

static const struct snd_kcontrol_new mt6328_snd_controls[] = {
	/* dl pga gain; the vendor's 20-step table, ALSA 0 == -40 dB (near silence) */
	SOC_DOUBLE_EXT_TLV("Headphone Volume",
			   MT6328_ZCD_CON2, 0, 7, MT6328_VOLUME_MAX, 1,
			   mt6328_pga_get, mt6328_pga_put, mt6328_playback_tlv),
	/* ZCD_CON1 = lineout; no board-verified register evidence, see the
	 * MT6328_ZCD_CON1_LO_MASK TODO above.
	 */
	SOC_DOUBLE_EXT_TLV("Lineout Volume",
			   MT6328_ZCD_CON1, 0, 7, MT6328_VOLUME_MAX, 1,
			   mt6328_pga_get, mt6328_pga_put, mt6328_playback_tlv),
	SOC_SINGLE_EXT_TLV("Handset Volume",
			   MT6328_ZCD_CON3, 0, MT6328_VOLUME_MAX, 1,
			   mt6328_pga_get, mt6328_pga_put, mt6328_playback_tlv),
	/* private_value selects which output the switch belongs to */
	SOC_SINGLE_BOOL_EXT("Headphone Switch", 0,
			    mt6328_sw_get, mt6328_sw_put),
	SOC_SINGLE_BOOL_EXT("Handset Switch", 1,
			    mt6328_sw_get, mt6328_sw_put),
	SOC_SINGLE_BOOL_EXT("Lineout Switch", 2,
			    mt6328_sw_get, mt6328_sw_put),

	/* Uplink PGA (internal microphone).  AUDENC_ANA_CON10[2:0] is the left
	 * PGA that AIN0 feeds, [6:4] the right one.  Named "PGA Volume" like
	 * mainline mt6358 so the same UCM/slider wiring applies.
	 */
	SOC_DOUBLE_TLV("PGA Volume", MT6328_AUDENC_ANA_CON10, 0, 4, 5, 0,
		       mt6328_ul_pga_tlv),
};

/* Output muxes: the kcontrols are NOPM (the register bits are written by the
 * event callbacks above), see mt6358.c.
 */

static const char * const hp_in_mux_map[] = {
	"Open", "LoudSPK Playback", "Audio Playback", "Test Mode",
};

static int hp_in_mux_map_value[] = {
	HP_MUX_OPEN, HP_MUX_HPSPK, HP_MUX_HP, HP_MUX_TEST_MODE,
};

static SOC_VALUE_ENUM_SINGLE_DECL(hpl_in_mux_map_enum, SND_SOC_NOPM, 0,
				  HP_MUX_MASK, hp_in_mux_map,
				  hp_in_mux_map_value);

static const struct snd_kcontrol_new hpl_in_mux_control =
	SOC_DAPM_ENUM("HPL Select", hpl_in_mux_map_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(hpr_in_mux_map_enum, SND_SOC_NOPM, 0,
				  HP_MUX_MASK, hp_in_mux_map,
				  hp_in_mux_map_value);

static const struct snd_kcontrol_new hpr_in_mux_control =
	SOC_DAPM_ENUM("HPR Select", hpr_in_mux_map_enum);

static const char * const rcv_in_mux_map[] = {
	"Open", "Mute", "Voice Playback", "Test Mode",
};

static int rcv_in_mux_map_value[] = {
	RCV_MUX_OPEN, RCV_MUX_MUTE, RCV_MUX_VOICE_PLAYBACK, RCV_MUX_TEST_MODE,
};

static SOC_VALUE_ENUM_SINGLE_DECL(rcv_in_mux_map_enum, SND_SOC_NOPM, 0,
				  RCV_MUX_MASK, rcv_in_mux_map,
				  rcv_in_mux_map_value);

static const struct snd_kcontrol_new rcv_in_mux_control =
	SOC_DAPM_ENUM("RCV Select", rcv_in_mux_map_enum);

/* ---------------------------------------------------------------------------
 * DAPM
 * ---------------------------------------------------------------------------
 */


/* Internal microphone, vendor TurnOnADcPowerACC() main-mic branch.
 * AUDENC_ANA_CON0 = 0x0541 selects AIN0, enables the left PGA and the
 * left ADC.  AUDENC_ANA_CON9 = 0x0711 enables mic bias 0 at 1.9 V and
 * also bias 1, which is what the vendor does to avoid the bias transient.
 * The headset input (AIN1) is intentionally not selected.
 */
static int mt6328_mic_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON6,
				   0x0004, 0x0004);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON3, 0x0000);
		regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON6,
				   0x0104, 0x0104);
		regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON7,
				   0x0006, 0x0006);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON6, 0x0555);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON4, 0x0800);
		regmap_update_bits(priv->regmap, MT6328_AUDENC_ANA_CON9,
				   0xff19, 0x0711);
		regmap_update_bits(priv->regmap, MT6328_AUDENC_ANA_CON3,
				   0xf900, 0x0800);
		regmap_update_bits(priv->regmap, MT6328_AUDENC_ANA_CON0,
				   0x00c1, 0x0041);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON0, 0x0541);
		/* The PGA gain is owned by the "PGA Volume" control; the power
		 * sequence must not touch AUDENC_ANA_CON10.
		 */
		/* Vendor TurnOnADcPowerACC() writes the whole word here
		 * (Ana_Set_Reg(AFE_AUDIO_TOP_CON0, 0x005a, 0xffff), "power
		 * on clock"), not just one bit.  On this phone the PMIC
		 * reads back 0xc000 while a capture is open, and stock
		 * Android reads 0x5a in the same state.
		 */
		regmap_write(priv->regmap, MT6328_AFE_AUDIO_TOP_CON0, 0x005a);
		regmap_write(priv->regmap, MT6328_PMIC_AFE_TOP_CON0, 0x0000);
		/* ULSampleRateTransform(16000) is 1, so the field is
		 * (1 << 3) | (1 << 1) = 0x000a.  Index 2 is 32 kHz.
		 */
		regmap_update_bits(priv->regmap, MT6328_AFE_UL_SRC0_CON0_H,
				   0x001f, (1 << 3) | (1 << 1));
		regmap_write(priv->regmap, MT6328_AFE_UL_SRC0_CON0_L, 0x0001);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		regmap_write(priv->regmap, MT6328_AFE_UL_SRC0_CON0_L, 0x0000);
		regmap_update_bits(priv->regmap, MT6328_AFE_AUDIO_TOP_CON0,
				   0x0020, 0x0020);
		/* Vendor turns the ADC off before the PGA.  CON4 and CON6 are
		 * restored to the idle values read from this phone (0 and
		 * 0x2020).  AUDENC_ANA_CON10 is left to the "PGA Volume"
		 * control, so the gain survives a capture.
		 */
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON0, 0x0041);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON3, 0x0000);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON0, 0x0000);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON4, 0x0000);
		regmap_write(priv->regmap, MT6328_AUDENC_ANA_CON6, 0x2020);
		regmap_update_bits(priv->regmap, MT6328_AUDENC_ANA_CON9,
				   0xff19, 0x0000);
		regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON7,
				   0x0006, 0x0000);
		regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON6,
				   0x0104, 0x0000);
		break;
	default:
		break;
	}
	return 0;
}

static const struct snd_soc_dapm_widget mt6328_dapm_widgets[] = {
	/* PMIC side supplies: audio-*-on.sh:34-38 / audio-off.sh:35-38 */
	SND_SOC_DAPM_SUPPLY_S("PMIC Audio Top", SUPPLY_SEQ_PMIC_AUDIO_TOP,
			      SND_SOC_NOPM, 0, 0,
			      mt6328_pmic_audio_top_event,
			      SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_SUPPLY_S("AFE_ON", SUPPLY_SEQ_AFE,
			      MT6328_AFE_UL_DL_CON0, 0, 0, NULL, 0),

	/* Down-link (PMIC AFE) */
	SND_SOC_DAPM_SUPPLY_S("DL Digital Clock", SUPPLY_SEQ_DL,
			      SND_SOC_NOPM, 0, 0, NULL, 0),

	SND_SOC_DAPM_AIF_IN_E("AIF_RX", "AIF1 Playback", 0,
			      SND_SOC_NOPM, 0, 0,
			      mt6328_aif_rx_event,
			      SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),

	/* The audio DAC bits live in AUDDEC_ANA_CON0 and are written by the
	 * output sequences, exactly like the vendor does it.
	 */
	SND_SOC_DAPM_DAC("DACL", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_DAC("DACR", NULL, SND_SOC_NOPM, 0, 0),

	/* Headphone (HPL/HPR) */
	SND_SOC_DAPM_MUX_E("HPL Mux", SND_SOC_NOPM, 0, 0,
			   &hpl_in_mux_control,
			   mt6328_hp_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_MUX_E("HPR Mux", SND_SOC_NOPM, 0, 0,
			   &hpr_in_mux_control,
			   mt6328_hp_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	/* Earpiece / receiver ("voice" driver) */
	SND_SOC_DAPM_MUX_E("RCV Mux", SND_SOC_NOPM, 0, 0,
			   &rcv_in_mux_control,
			   mt6328_rcv_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),

	/* Outputs */
	SND_SOC_DAPM_OUTPUT("Headphone L"),
	SND_SOC_DAPM_OUTPUT("Headphone R"),
	SND_SOC_DAPM_OUTPUT("Receiver"),

	SND_SOC_DAPM_AIF_OUT_E("AIF1TX", "ADDA Capture", 0,
			       SND_SOC_NOPM, 0, 0,
			       mt6328_mic_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_INPUT("AIN0"),
};

static const struct snd_soc_dapm_route mt6328_dapm_routes[] = {
	/* Down-link supplies */
	{"DL Digital Clock", NULL, "PMIC Audio Top"},
	{"DL Digital Clock", NULL, "AFE_ON"},

	{"AIF_RX", NULL, "DL Digital Clock"},

	{"DACL", NULL, "AIF_RX"},
	{"DACL", NULL, "PMIC Audio Top"},
	{"DACR", NULL, "AIF_RX"},
	{"DACR", NULL, "PMIC Audio Top"},

	/* Headphone path.  "LoudSPK Playback" / "Test Mode" are kept for
	 * numbering compatibility with mt6358.c/UCM but have no route: this
	 * board's speaker is the external TFA9890 on the SoC I2S, not the PMIC
	 * speaker amp.
	 */
	{"HPL Mux", "Audio Playback", "DACL"},
	{"HPR Mux", "Audio Playback", "DACR"},
	{"Headphone L", NULL, "HPL Mux"},
	{"Headphone R", NULL, "HPR Mux"},

	/* Receiver / earpiece path (vendor "voice" driver, fed by DACL) */
	{"RCV Mux", "Voice Playback", "DACL"},
	{"Receiver", NULL, "RCV Mux"},

	{"AIF1TX", NULL, "AIN0"},
	{"AIF1TX", NULL, "AFE_ON"},
	/* The PMIC audio clock (CLKSQ 26 MHz + AUD 26M + AUDGLB) is
	 * turned on by the "PMIC Audio Top" supply.  Without this
	 * route the ADC is clocked by nothing and the uplink DMA
	 * delivers an endless run of zero samples.
	 */
	{"AIF1TX", NULL, "PMIC Audio Top"},
};

/* ---------------------------------------------------------------------------
 * DAI
 * ---------------------------------------------------------------------------
 */

static int mt6328_codec_dai_hw_params(struct snd_pcm_substream *substream,
				      struct snd_pcm_hw_params *params,
				      struct snd_soc_dai *dai)
{
	struct snd_soc_component *cmpnt = dai->component;
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		priv->dl_rate = params_rate(params);

	dev_dbg(priv->dev, "%s() stream %d rate %u\n", __func__,
		substream->stream, params_rate(params));

	return 0;
}

static const struct snd_soc_dai_ops mt6328_codec_dai_ops = {
	.hw_params = mt6328_codec_dai_hw_params,
};

#define MT6328_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_U16_LE | \
			SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_U24_LE | \
			SNDRV_PCM_FMTBIT_S32_LE | SNDRV_PCM_FMTBIT_U32_LE)

static struct snd_soc_dai_driver mt6328_dai_driver[] = {
	{
		.name = "mt6328-snd-codec-aif1",
		.playback = {
			.stream_name = "AIF1 Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = MT6328_FORMATS,
		},
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_8000_48000,
			.formats = MT6328_FORMATS,
		},
		.ops = &mt6328_codec_dai_ops,
	},
};

/* ---------------------------------------------------------------------------
 * Component / driver
 * ---------------------------------------------------------------------------
 */

static int mt6328_codec_init_reg(struct mt6328_priv *priv)
{
	int i;

	priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTL] = MT6328_HP_DEFAULT_IDX;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_HPOUTR] = MT6328_HP_DEFAULT_IDX;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTL] = MT6328_HS_DEFAULT_IDX;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_HSOUTR] = MT6328_HS_DEFAULT_IDX;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_LINEOUTL] = MT6328_LO_DEFAULT_IDX;
	priv->ana_gain[AUDIO_ANALOG_VOLUME_LINEOUTR] = MT6328_LO_DEFAULT_IDX;

	for (i = 0; i < DEVICE_NUM; i++)
		priv->dev_counter[i] = 0;

	/* Vendor InitCodecDefault(): disable HeadphoneL/HeadphoneR/voice short
	 * circuit protection (mt_soc_codec_63xx.c:4526).
	 */
	regmap_update_bits(priv->regmap, MT6328_AUDDEC_ANA_CON0, 0xe000, 0xe000);

	/* Both uplink PGAs at index 3 = 18 dB, the vendor's own default
	 * (mt_soc_codec_63xx.c:4537-4540 + SetMicPGAGain()).  Written once
	 * here; the "PGA Volume" control owns the field afterwards.
	 */
	regmap_update_bits(priv->regmap, MT6328_AUDENC_ANA_CON10,
			   0x0077, 0x0033);

	/* Mute both outputs until an output mux is selected.  This is what the
	 * verified recipes do first (ZCD_CON2 = 0x0f9f / ZCD_CON3 = 0x001f).
	 */
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON2,
			   MT6328_ZCD_CON2_HP_MASK, MT6328_ZCD_CON2_HP_MASK);
	regmap_update_bits(priv->regmap, MT6328_ZCD_CON3,
			   MT6328_ZCD_CON3_HS_MASK, MT6328_ZCD_CON3_HS_MASK);

	return 0;
}

static int mt6328_codec_probe(struct snd_soc_component *cmpnt)
{
	struct mt6328_priv *priv = snd_soc_component_get_drvdata(cmpnt);

	snd_soc_component_init_regmap(cmpnt, priv->regmap);

	/* No regulator lookup here: on this board the MT6328 audio supplies
	 * (aud28/vaud18/...) are PMIC internal LDOs which the bootloader and the
	 * hardware-verified sequences above already keep on, unlike MT6358 where
	 * an external "Avdd" is required.
	 */

	return mt6328_codec_init_reg(priv);
}

static const struct snd_soc_component_driver mt6328_soc_component_driver = {
	.probe = mt6328_codec_probe,
	.controls = mt6328_snd_controls,
	.num_controls = ARRAY_SIZE(mt6328_snd_controls),
	.dapm_widgets = mt6328_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6328_dapm_widgets),
	.dapm_routes = mt6328_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6328_dapm_routes),
	.endianness = 1,
};

static int mt6328_platform_driver_probe(struct platform_device *pdev)
{
	struct mt6328_priv *priv;
	struct mt6397_chip *mt6397 = dev_get_drvdata(pdev->dev.parent);

	if (!mt6397) {
		dev_err(&pdev->dev, "%s() no parent MFD data\n", __func__);
		return -ENODEV;
	}

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;
	priv->regmap = mt6397->regmap;
	if (IS_ERR_OR_NULL(priv->regmap)) {
		dev_err(priv->dev, "%s() no parent regmap\n", __func__);
		return -ENODEV;
	}

	dev_set_drvdata(&pdev->dev, priv);

	dev_info(priv->dev, "%s(), dev name %s\n",
		 __func__, dev_name(&pdev->dev));

	return devm_snd_soc_register_component(&pdev->dev,
					       &mt6328_soc_component_driver,
					       mt6328_dai_driver,
					       ARRAY_SIZE(mt6328_dai_driver));
}

static const struct of_device_id mt6328_of_match[] = {
	{ .compatible = "mediatek,mt6328-sound" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6328_of_match);

static struct platform_driver mt6328_platform_driver = {
	.driver = {
		.name = "mt6328-sound",
		.of_match_table = mt6328_of_match,
	},
	.probe = mt6328_platform_driver_probe,
};
module_platform_driver(mt6328_platform_driver);

MODULE_DESCRIPTION("MT6328 ALSA SoC codec driver");
MODULE_LICENSE("GPL v2");
