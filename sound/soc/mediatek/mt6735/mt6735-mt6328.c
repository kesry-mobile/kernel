// SPDX-License-Identifier: GPL-2.0
//
// mt6735-mt6328.c  --  MT6735 MT6328 / TFA9890 ALSA SoC machine driver
//
// Copyright (c) 2025 V168 mainline port
//
// The V168 (MT6735) drives its two analogue outputs from two completely
// different chips, so this card has two back ends:
//
//   ADDA <-> mt6328-snd-codec-aif1   the PMIC codec, reached over MediaTek's
//                                    MTKAIF link: headset and earpiece
//   I2S3 <-> tfa989x-hifi            the TFA9890 smart amplifier on I2C2:
//                                    loudspeaker.  I2S1 (AFE_I2S_CON1) is
//                                    the MTKAIF port the PMIC codec uses.
//
// The front ends are the AFE memory interfaces of sound/soc/mediatek/mt6735/.
// This is a DPCM card: a front end only reaches a codec when userspace (or a
// UCM profile) enables the DAPM path between the two, and those paths live in
// the AFE's own DAI drivers (mt6735-dai-adda.c, mt6735-dai-i2s.c), not here.
//
// No card level DAPM routes are needed.  The ASoC core links the CPU DAI
// widget of every non-dynamic link with the codec DAI widget of the same link
// (snd_soc_dapm_connect_dai_link_widgets()), and every codec links its own DAI
// widget to its AIF widget (snd_soc_dapm_link_dai_widgets()).

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/soc.h>

/* DAI names of the two codecs this card drives. */
#define MT6735_MT6328_CODEC_DAI		"mt6328-snd-codec-aif1"
#define MT6735_TFA9890_CODEC_DAI	"tfa989x-hifi"

/*
 * I2S3 provides the bit clock and the frame clock for the TFA9890, so the
 * codec is a clock and frame consumer (CBC_CFC; this is what older kernels
 * called CBS_CFS).  The MT6328 back end is left without a format: the MTKAIF
 * interface behind it has no I2S format and neither of those two DAIs
 * implements set_fmt().
 */
#define MT6735_I2S_DAIFMT	(SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | \
				 SND_SOC_DAIFMT_CBC_CFC)

SND_SOC_DAILINK_DEFS(playback_1,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback_2,
	DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback_3,
	DAILINK_COMP_ARRAY(COMP_CPU("DL3")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_2,
	DAILINK_COMP_ARRAY(COMP_CPU("UL2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_3,
	DAILINK_COMP_ARRAY(COMP_CPU("UL3")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_mono_1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL_MONO_1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* PMIC codec: headset and earpiece. */
SND_SOC_DAILINK_DEFS(primary_codec,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, MT6735_MT6328_CODEC_DAI)),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* Speaker amplifier: TFA9890 on the SoC's I2S3 output (AFE_I2S_CON3). */
SND_SOC_DAILINK_DEFS(speaker_codec,
	DAILINK_COMP_ARRAY(COMP_CPU("I2S3")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, MT6735_TFA9890_CODEC_DAI)),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link mt6735_mt6328_dai_links[] = {
	/* FE */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_1),
	},
	{
		.name = "Playback_2",
		.stream_name = "Playback_2",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_2),
	},
	{
		.name = "Playback_3",
		.stream_name = "Playback_3",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_3),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_1),
	},
	{
		.name = "Capture_2",
		.stream_name = "Capture_2",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_2),
	},
	{
		.name = "Capture_3",
		.stream_name = "Capture_3",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_3),
	},
	{
		.name = "Capture_Mono_1",
		.stream_name = "Capture_Mono_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_mono_1),
	},
	/* BE */
	{
		.name = "Primary Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(primary_codec),
	},
	{
		.name = "Speaker Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		.dai_fmt = MT6735_I2S_DAIFMT,
		SND_SOC_DAILINK_REG(speaker_codec),
	},
};

static struct snd_soc_card mt6735_mt6328_card = {
	.name = "mt6735-mt6328",
	.owner = THIS_MODULE,
	.dai_link = mt6735_mt6328_dai_links,
	.num_links = ARRAY_SIZE(mt6735_mt6328_dai_links),
};

/*
 * Which codec node belongs to which back end.  The PMIC codec is a child of
 * the PMIC MFD and the amplifier sits on an I2C bus, so both are referenced by
 * phandle; the back end is picked by the DAI name its codec component
 * registers.
 */
static const struct mt6735_codec_of {
	const char *dai_name;
	const char *prop_name;
	bool optional;
} mt6735_mt6328_codecs[] = {
	{ MT6735_MT6328_CODEC_DAI, "mediatek,audio-codec", false },
	{ MT6735_TFA9890_CODEC_DAI, "mediatek,audio-codec-amplifier", true },
};

static int mt6735_mt6328_dev_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt6735_mt6328_card;
	struct device_node *platform_node, *codec_node;
	struct snd_soc_dai_link *dai_link;
	int ret, i, j;

	card->dev = &pdev->dev;

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret) {
		dev_err(&pdev->dev, "Property 'model' missing or invalid\n");
		return ret;
	}

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node) {
		dev_err(&pdev->dev,
			"Property 'mediatek,platform' missing or invalid\n");
		return -EINVAL;
	}
	for_each_card_prelinks(card, i, dai_link) {
		if (dai_link->platforms->name)
			continue;
		dai_link->platforms->of_node = platform_node;
	}

	for (i = 0; i < ARRAY_SIZE(mt6735_mt6328_codecs); i++) {
		bool linked = false;

		codec_node = of_parse_phandle(pdev->dev.of_node,
					      mt6735_mt6328_codecs[i].prop_name,
					      0);
		if (!codec_node) {
			/* An optional codec (the amplifier) that is not wired up
			 * only costs us its back end, not the whole card: the
			 * PMIC codec keeps the earpiece and the headphone alive.
			 */
			if (!mt6735_mt6328_codecs[i].optional) {
				dev_err(&pdev->dev,
					"Property '%s' missing or invalid\n",
					mt6735_mt6328_codecs[i].prop_name);
				ret = -EINVAL;
				goto put_platform_node;
			}

			for_each_card_prelinks(card, j, dai_link) {
				if (dai_link->num_codecs != 1)
					continue;
				if (!dai_link->codecs->dai_name)
					continue;
				if (strcmp(dai_link->codecs->dai_name,
					   mt6735_mt6328_codecs[i].dai_name))
					continue;
				dai_link->ignore = 1;
				dev_info(&pdev->dev,
					 "codec %s absent, DAI link %s disabled\n",
					 mt6735_mt6328_codecs[i].dai_name,
					 dai_link->name);
			}

			continue;
		}

		for_each_card_prelinks(card, j, dai_link) {
			/*
			 * Front end links use COMP_DUMMY(), which leaves a zero
			 * sized codec array behind; only the single codec back
			 * end links may be touched here.
			 */
			if (dai_link->num_codecs != 1)
				continue;
			if (dai_link->codecs->name)
				continue;
			if (!dai_link->codecs->dai_name)
				continue;
			if (strcmp(dai_link->codecs->dai_name,
				   mt6735_mt6328_codecs[i].dai_name))
				continue;
			dai_link->codecs->of_node = codec_node;
			linked = true;
		}

		dev_dbg(&pdev->dev, "codec %s -> %s\n",
			mt6735_mt6328_codecs[i].dai_name,
			codec_node->full_name);

		of_node_put(codec_node);

		if (!linked) {
			dev_err(&pdev->dev, "no DAI link for codec %s\n",
				mt6735_mt6328_codecs[i].dai_name);
			ret = -EINVAL;
			goto put_platform_node;
		}
	}

	ret = devm_snd_soc_register_card(&pdev->dev, card);
	if (ret)
		dev_err(&pdev->dev, "%s snd_soc_register_card fail %d\n",
			__func__, ret);

put_platform_node:
	of_node_put(platform_node);
	return ret;
}

#ifdef CONFIG_OF
static const struct of_device_id mt6735_mt6328_dt_match[] = {
	{.compatible = "mediatek,mt6735-mt6328",},
	{}
};
MODULE_DEVICE_TABLE(of, mt6735_mt6328_dt_match);
#endif

static struct platform_driver mt6735_mt6328_driver = {
	.driver = {
		.name = "mt6735-mt6328",
#ifdef CONFIG_OF
		.of_match_table = mt6735_mt6328_dt_match,
#endif
	},
	.probe = mt6735_mt6328_dev_probe,
};

module_platform_driver(mt6735_mt6328_driver);

/* Module information */
MODULE_DESCRIPTION("MT6735 MT6328 / TFA9890 ALSA SoC machine driver");
MODULE_AUTHOR("V168 mainline port");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("mt6735 mt6328 tfa9890 soc card");
