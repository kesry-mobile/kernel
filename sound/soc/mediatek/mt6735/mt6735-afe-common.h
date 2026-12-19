/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6735-afe-common.h  --  Mediatek 6735 audio driver definitions
 *
 * Copyright (c) 2018 MediaTek Inc.
 * Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>
 */

#ifndef _MT_6735_AFE_COMMON_H_
#define _MT_6735_AFE_COMMON_H_

#include <sound/soc.h>
#include <linux/list.h>
#include <linux/regmap.h>
#include "../common/mtk-base-afe.h"

enum {
	MT6735_MEMIF_DL1,
	MT6735_MEMIF_DL2,
	MT6735_MEMIF_DL3,
	MT6735_MEMIF_VUL,
	MT6735_MEMIF_AWB,
	MT6735_MEMIF_VUL12,
	MT6735_MEMIF_DAI,
	MT6735_MEMIF_MOD_DAI,
	MT6735_MEMIF_NUM,
	MT6735_DAI_ADDA = MT6735_MEMIF_NUM,
	MT6735_DAI_PCM_1,
	MT6735_DAI_PCM_2,
	MT6735_DAI_HOSTLESS_LPBK,
	MT6735_DAI_HOSTLESS_SPEECH,
	MT6735_DAI_I2S_1,
	MT6735_DAI_I2S_3,
	MT6735_DAI_NUM,
};

enum {
	MT6735_IRQ_1,
	MT6735_IRQ_2,
	MT6735_IRQ_3,
	MT6735_IRQ_4,
	MT6735_IRQ_7,
	MT6735_IRQ_NUM,
};

struct clk;

struct mt6735_afe_private {
	struct clk **clk;

	/*
	 * MT6735 has no audsys: the audio clock *dividers* (AUDDIV_0/AUDDIV_1)
	 * live in topckgen (syscon@0x10210000) and the mainline CCF for this
	 * SoC only models the muxes (audio_sel / aud_1_sel / aud_2_sel), so the
	 * dividers have to be written directly.  Without AUDDIV_0 programming
	 * the I2S ports get no usable clock at all - which is exactly why the
	 * speaker (TFA9890 on I2S) stayed silent for so long.
	 */
	struct regmap *topckgen;

	/* dai private data, indexed by dai id */
	void *dai_priv[MT6735_DAI_NUM];
};

unsigned int mt6735_general_rate_transform(struct device *dev,
					   unsigned int rate);
unsigned int mt6735_rate_transform(struct device *dev,
				   unsigned int rate, int aud_blk);

/* dai register */
int mt6735_dai_adda_register(struct mtk_base_afe *afe);
void mt6735_adda_dl_vol_mute(bool mute);
struct regmap *mt6735_afe_regmap(void);
int mt6735_dai_pcm_register(struct mtk_base_afe *afe);
int mt6735_dai_hostless_register(struct mtk_base_afe *afe);
int mt6735_dai_i2s_register(struct mtk_base_afe *afe);

#endif
