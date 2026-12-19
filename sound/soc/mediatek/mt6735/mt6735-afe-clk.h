/* SPDX-License-Identifier: GPL-2.0 */
/*
 * mt6735-afe-clk.h  --  Mediatek 6735 afe clock ctrl definition
 *
 * Copyright (c) 2018 MediaTek Inc.
 * Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>
 */

#ifndef _MT6735_AFE_CLK_H_
#define _MT6735_AFE_CLK_H_

struct mtk_base_afe;

int mt6735_init_clock(struct mtk_base_afe *afe);
int mt6735_afe_enable_clock(struct mtk_base_afe *afe);
int mt6735_afe_disable_clock(struct mtk_base_afe *afe);

/*
 * Program the topckgen audio dividers (AUDDIV_0/AUDDIV_1) for a sample rate.
 * i2s_num is the vendor's I2S index (Soc_Aud_I2S0..3), which is what the
 * AUDDIV_0 source-select and the AUDDIV_1 MCLK divider are indexed by.
 */
int mt6735_afe_set_clk_for_rate(struct mtk_base_afe *afe, unsigned int rate,
				int i2s_num);

int mt6735_afe_enable_apll_clock(struct mtk_base_afe *afe,
				 unsigned int rate);
#endif
