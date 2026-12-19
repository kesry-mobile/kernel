// SPDX-License-Identifier: GPL-2.0
//
// MediaTek ALSA SoC Audio DAI ADDA Control
//
// Copyright (c) 2018 MediaTek Inc.
// Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>

#include <linux/regmap.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include "mt6735-afe-common.h"
#include "mt6735-interconnection.h"
#include "mt6735-reg.h"
#include "mt6735-afe-clk.h"
#include "../common/mtk-dai-adda-common.h"

/*
 * The down-link gain to restore when ASoC unmutes the DAI; hw_params() fills
 * this in and leaves the hardware muted (see mtk_dai_adda_mute_stream()).
 */
unsigned int mt6735_adda_dl_gain_unmute = 0xf74f0000;
/* set by the codec Playback Switch; survives the DAI unmute */
static bool mt6735_adda_sw_mute;

/* dai component */
/*
 * ADDA down-link matrix taps, from the vendor MT6735 tables
 * (mt_soc_afe_connection.c: mConnectionReg/mConnectionbits, and
 * OpenAfeDigitaldl1()'s SetConnection(I05, O03) / SetConnection(I06, O04)).
 *
 * MT6735 packs two interconnect outputs into each 32 bit register, 16 inputs
 * each, so the destination's output number does not select the register:
 *   O03 (ADDA DL CH1) = AFE_CONN1 bits[31:16] -> DL1_CH1 (I05) = bit 21,
 *                                               DL2_CH1 (I07) = bit 23
 *   O04 (ADDA DL CH2) = AFE_CONN2 bits[15:0]  -> DL1_CH2 (I06) = bit  6,
 *                                               DL2_CH2 (I08) = bit  8
 * The ported mt6797 table wrote AFE_CONN3 (0x2c) bit5 and AFE_CONN4 (0x30)
 * bit6, which the vendor table decodes as I08 -> O10 (validity 0, "test
 * only") and I15 -> O05 (AWB) - the ADDA DAI never received DL1 data.
 *
 * MT6735 has no DL3 (no MEM_DL3, no I_DL3) and the ADDA UL/capture taps belong
 * to the UL mixers (I03 -> VUL1/O09 = AFE_CONN3 bit0, I04 -> O10 = bit3, for
 * the capture round), so neither appears here any more.
 */
static const struct snd_kcontrol_new mtk_adda_dl_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH1", AFE_CONN1, 21, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL2_CH1", AFE_CONN1, 23, 1, 0),
};

/* ADDA DL CH2: O04 = AFE_CONN2 bits[15:0], see above. */
static const struct snd_kcontrol_new mtk_adda_dl_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("DL1_CH2", AFE_CONN2, 6, 1, 0),
	SOC_DAPM_SINGLE_AUTODISABLE("DL2_CH2", AFE_CONN2, 8, 1, 0),
};

static int mtk_adda_ul_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol,
			     int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	dev_dbg(afe->dev, "%s(), name %s, event 0x%x\n",
		__func__, w->name, event);

	switch (event) {
	case SND_SOC_DAPM_POST_PMD:
		/* should delayed 1/fs(smallest is 8k) = 125us before afe off */
		usleep_range(125, 135);
		break;
	default:
		break;
	}

	return 0;
}

enum {
	SUPPLY_SEQ_AUD_TOP_PDN,
	SUPPLY_SEQ_ADDA_AFE_ON,
	SUPPLY_SEQ_ADDA_DL_ON,
	SUPPLY_SEQ_ADDA_UL_ON,
};

static const struct snd_soc_dapm_widget mtk_dai_adda_widgets[] = {
	/* adda */
	SND_SOC_DAPM_MIXER("ADDA_DL_CH1", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch1_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch1_mix)),
	SND_SOC_DAPM_MIXER("ADDA_DL_CH2", SND_SOC_NOPM, 0, 0,
			   mtk_adda_dl_ch2_mix,
			   ARRAY_SIZE(mtk_adda_dl_ch2_mix)),

	SND_SOC_DAPM_SUPPLY_S("ADDA Enable", SUPPLY_SEQ_ADDA_AFE_ON,
			      AFE_ADDA_UL_DL_CON0, ADDA_AFE_ON_SFT, 0,
			      NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("ADDA Playback Enable", SUPPLY_SEQ_ADDA_DL_ON,
			      AFE_ADDA_DL_SRC2_CON0,
			      DL_2_SRC_ON_TMP_CTL_PRE_SFT, 0,
			      NULL, 0),
	/*
	 * AFE_I2S_CON1 is the vendor's "I2S DAC out": the serial port that
	 * carries the down-link to the MT6328 over MTKAIF.  The vendor enables it
	 * from OpenAfeDigitaldl1() (SetI2SDacOut()/SetI2SDacEnable(true),
	 * mt_soc_afe_control.c:1628/:2001) - the same function that makes the
	 * DL1 -> O03/O04 connections.  Without bit 0 the PMIC never receives DL
	 * data: measured on hardware, the earpiece only plays once this port is
	 * enabled (round 54: 1500/3000 Hz audible with it, 300 Hz silent without).
	 */
	SND_SOC_DAPM_SUPPLY_S("MTKAIF DAC Out", SUPPLY_SEQ_ADDA_DL_ON,
			      AFE_I2S_CON1, I2S_EN_SFT, 0,
			      NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("ADDA Capture Enable", SUPPLY_SEQ_ADDA_UL_ON,
			      AFE_ADDA_UL_SRC_CON0,
			      UL_SRC_ON_TMP_CTL_SFT, 0,
			      mtk_adda_ul_event,
			      SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_SUPPLY_S("aud_dac_clk", SUPPLY_SEQ_AUD_TOP_PDN,
			      AUDIO_TOP_CON0, PDN_DAC_SFT, 1,
			      NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("aud_dac_predis_clk", SUPPLY_SEQ_AUD_TOP_PDN,
			      AUDIO_TOP_CON0, PDN_DAC_PREDIS_SFT, 1,
			      NULL, 0),

	SND_SOC_DAPM_SUPPLY_S("aud_adc_clk", SUPPLY_SEQ_AUD_TOP_PDN,
			      AUDIO_TOP_CON0, PDN_ADC_SFT, 1,
			      NULL, 0),

	SND_SOC_DAPM_CLOCK_SUPPLY("mtkaif_26m_clk"),
};

static const struct snd_soc_dapm_route mtk_dai_adda_routes[] = {
	/* playback */
	{"ADDA_DL_CH1", "DL1_CH1", "DL1"},
	{"ADDA_DL_CH2", "DL1_CH1", "DL1"},
	{"ADDA_DL_CH2", "DL1_CH2", "DL1"},

	{"ADDA_DL_CH1", "DL2_CH1", "DL2"},
	{"ADDA_DL_CH2", "DL2_CH1", "DL2"},
	{"ADDA_DL_CH2", "DL2_CH2", "DL2"},

	/* MT6735 has no DL3: no MEM_DL3 and no I_DL3 input */

	{"ADDA Playback", NULL, "ADDA_DL_CH1"},
	{"ADDA Playback", NULL, "ADDA_DL_CH2"},

	/* adda enable */
	{"ADDA Playback", NULL, "ADDA Enable"},
	{"ADDA Playback", NULL, "ADDA Playback Enable"},
	{"ADDA Playback", NULL, "MTKAIF DAC Out"},
	{"ADDA Capture", NULL, "ADDA Enable"},
	{"ADDA Capture", NULL, "ADDA Capture Enable"},

	/* clk */
	{"ADDA Playback", NULL, "mtkaif_26m_clk"},
	{"ADDA Playback", NULL, "aud_dac_clk"},
	{"ADDA Playback", NULL, "aud_dac_predis_clk"},

	{"ADDA Capture", NULL, "mtkaif_26m_clk"},
	{"ADDA Capture", NULL, "aud_adc_clk"},
};

/* dai ops */
static int mtk_dai_adda_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);

	dev_dbg(afe->dev, "%s(), id %d, stream %d, rate %d\n",
		__func__, dai->id, substream->stream, rate);

	/* the ADDA (PMIC/MTKAIF) path needs the audio digital clock domain up */
	mt6735_afe_enable_apll_clock(afe, rate);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		unsigned int dl_src2_con0 = 0;
		unsigned int dl_src2_con1 = 0;
		unsigned int port_con = 0;

		/* clean predistortion */
		regmap_write(afe->regmap, AFE_ADDA_PREDIS_CON0, 0);
		regmap_write(afe->regmap, AFE_ADDA_PREDIS_CON1, 0);

		/* set input sampling rate */
		dl_src2_con0 = mtk_adda_dl_rate_transform(afe, rate) << 28;

		/* set output mode */
		switch (rate) {
		case 192000:
			dl_src2_con0 |= (0x1 << 24); /* UP_SAMPLING_RATE_X2 */
			dl_src2_con0 |= 1 << 14;
			break;
		case 96000:
			dl_src2_con0 |= (0x2 << 24); /* UP_SAMPLING_RATE_X4 */
			dl_src2_con0 |= 1 << 14;
			break;
		default:
			dl_src2_con0 |= (0x3 << 24); /* UP_SAMPLING_RATE_X8 */
			break;
		}

		/*
		 * The MTKAIF port to the PMIC: rate index, I2S format, 16 bit word
		 * length - the vendor's SetI2SDacOut() fields.  The PMIC link is
		 * always 16 bit, whatever the host format is (the AFE converts),
		 * and bit 0 (the enable) is owned by the "MTKAIF DAC Out" widget.
		 */
		port_con = mt6735_rate_transform(afe->dev, rate, MT6735_DAI_ADDA);
		port_con = (port_con << I2S2_OUT_MODE_SFT) |
			   (1 << I2S_FMT_SFT);	/* Soc_Aud_I2S_FORMAT_I2S */
		regmap_update_bits(afe->regmap, AFE_I2S_CON1,
				   I2S2_OUT_MODE_MASK_SFT | I2S_FMT_MASK_SFT |
				   I2S_WLEN_MASK_SFT, port_con);

		/*
		 * The MTKAIF link to the PMIC is 16 bit, and the vendor marks
		 * exactly these two interconnect outputs 16 bit in
		 * OpenAfeDigitaldl1() (SetoutputConnectionFormat(16BIT, O03/O04),
		 * mt_soc_afe_control.c:396-399).  AFE_CONN_24BIT bit N selects
		 * 24 bit for output N; the ported probe sets *all* outputs to 24
		 * bit (mt6797 heritage), which hands the PMIC DAC 24 bit words
		 * over a 16 bit serial link - level errors and clipping.
		 */
		regmap_update_bits(afe->regmap, AFE_CONN_24BIT,
				   BIT(3) | BIT(4), 0);

		/* turn off mute function */
		dl_src2_con0 |= (0x03 << 11);

		/* set voice input data if input sample rate is 8k or 16k */
		if (rate == 8000 || rate == 16000)
			dl_src2_con0 |= 0x01 << 5;

		if (rate < 96000) {
			/* SA suggest apply -0.3db to audio/speech path */
			dl_src2_con1 = 0xf74f0000;
		} else {
			/* SA suggest apply -0.3db to audio/speech path
			 * with DL gain set to half,
			 * 0xFFFF = 0dB -> 0x8000 = 0dB when 96k, 192k
			 */
			dl_src2_con1 = 0x7ba70000;
		}

		/* turn on down-link gain */
		dl_src2_con0 = dl_src2_con0 | (0x01 << 1);

		regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON0, dl_src2_con0);
		/*
		 * Start the down-link *muted* and let .mute_stream() restore the
		 * gain once the DMA is running: the DAPM power-up of the analogue
		 * path (prepare) must not happen while the PMIC DAC is being fed
		 * whatever the AFE FIFO happens to hold (round 64 trace).
		 */
		mt6735_adda_dl_gain_unmute = dl_src2_con1;
		regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON1, 0);
	} else {
		unsigned int voice_mode = 0;
		unsigned int ul_src_con0 = 0;	/* default value */

		/* Using Internal ADC */
		regmap_update_bits(afe->regmap,
				   AFE_ADDA_TOP_CON0,
				   0x1 << 0,
				   0x0 << 0);

		voice_mode = mtk_adda_ul_rate_transform(afe, rate);

		/* Vendor SetI2SAdcIn(): the same voice mode goes in bits 17
		 * and 19.  A read-modify-write leaves bit 20 set on this
		 * silicon, so write the whole field.  Bit 0 is the enable and
		 * belongs to the capture widget.
		 */
		ul_src_con0 = ((voice_mode << 19) | (voice_mode << 17)) & 0x001e0000;

		/* up8x txif sat on */
		regmap_write(afe->regmap, AFE_ADDA_NEWIF_CFG0, 0x03F87201);
		regmap_update_bits(afe->regmap, AFE_ADDA_NEWIF_CFG1,
				   0x00000c00, ((voice_mode < 3) ? 1 : 3) << 10);

		regmap_write(afe->regmap, AFE_ADDA_UL_SRC_CON0, ul_src_con0);
	}

	return 0;
}

/*
 * Digital down-link gain as a mute.  AFE_ADDA_DL_SRC2_CON1 bits[31:16] hold the
 * down-link gain: 0 = mute (mainline's MTK_AFE_ADDA_DL_GAIN_MUTE), 0xf74f =
 * -0.3 dB at <= 48 kHz.  hw_params() writes the mute value and remembers the
 * real one; this callback turns it back on.
 *
 * .mute_unmute_on_trigger is set below, so the pair happens around the *DMA*
 * start/stop rather than around prepare/hw_free:
 *
 *   hw_params : DL gain = 0
 *   prepare   : DAPM power-up (MT6328 analogue sequence) on digital silence
 *   trigger   : unmute - the stream's data reaches the PMIC right after the
 *               DMA has started, so the first sample is not a step
 *   stop      : mute   - the analogue power-down in hw_free runs on silence
 */
static int mtk_dai_adda_mute_stream(struct snd_soc_dai *dai, int mute,
				    int stream)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	regmap_write(afe->regmap, AFE_ADDA_DL_SRC2_CON1,
		     (mute || mt6735_adda_sw_mute) ? 0
		     : mt6735_adda_dl_gain_unmute);
	dev_info(afe->dev, "V168-ADDA down-link %s (DL gain 0x%08x)\n",
		 mute ? "muted" : "unmuted",
		 mute ? 0 : mt6735_adda_dl_gain_unmute);

	return 0;
}

/*
 * Playback Switch.  Writes the same digital gain the DAI mutes
 * with around DMA start/stop, and keeps it muted afterwards.
 */
void mt6735_adda_dl_vol_mute(bool mute)
{
	struct regmap *regmap = mt6735_afe_regmap();

	mt6735_adda_sw_mute = mute;
	
	if (!regmap)
		return;
	regmap_update_bits(regmap, AFE_ADDA_DL_SRC2_CON1, 0xffff0000,
			   mute ? 0 : (mt6735_adda_dl_gain_unmute & 0xffff0000));
}
EXPORT_SYMBOL_GPL(mt6735_adda_dl_vol_mute);

static const struct snd_soc_dai_ops mtk_dai_adda_ops = {
	.hw_params = mtk_dai_adda_hw_params,
	.mute_stream = mtk_dai_adda_mute_stream,
	.mute_unmute_on_trigger = true,
};

/* dai driver */
#define MTK_ADDA_PLAYBACK_RATES (SNDRV_PCM_RATE_8000_48000 |\
				 SNDRV_PCM_RATE_96000 |\
				 SNDRV_PCM_RATE_192000)

#define MTK_ADDA_CAPTURE_RATES (SNDRV_PCM_RATE_8000 |\
				SNDRV_PCM_RATE_16000 |\
				SNDRV_PCM_RATE_32000 |\
				SNDRV_PCM_RATE_48000 |\
				SNDRV_PCM_RATE_96000 |\
				SNDRV_PCM_RATE_192000)

#define MTK_ADDA_FORMATS (SNDRV_PCM_FMTBIT_S16_LE |\
			  SNDRV_PCM_FMTBIT_S24_LE |\
			  SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_adda_driver[] = {
	{
		.name = "ADDA",
		.id = MT6735_DAI_ADDA,
		.playback = {
			.stream_name = "ADDA Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_PLAYBACK_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_CAPTURE_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.ops = &mtk_dai_adda_ops,
	},
};

int mt6735_dai_adda_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_adda_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_adda_driver);

	dai->dapm_widgets = mtk_dai_adda_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_adda_widgets);
	dai->dapm_routes = mtk_dai_adda_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_adda_routes);
	return 0;
}
