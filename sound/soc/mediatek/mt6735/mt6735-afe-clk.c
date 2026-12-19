// SPDX-License-Identifier: GPL-2.0
//
// mt6735-afe-clk.c  --  Mediatek 6735 afe clock ctrl
//
// Copyright (c) 2018 MediaTek Inc.
// Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>

#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#include "mt6735-afe-common.h"
#include "mt6735-afe-clk.h"
#include "mt6735-reg.h"

/* topckgen (syscon@0x10210000) - see the comment in mt6735-afe-common.h */
#define TOPCK_AUDDIV_0			0x0120
#define TOPCK_AUDDIV_1			0x0124

/*
 * AUDDIV_0 fields, from the vendor audio driver (mt_soc_audio_v3/mt_soc_afe_control.c):
 *   EnableI2SDivPower()  AUDIO_APLL1_DIV0 = bit0, AUDIO_APLL2_DIV0 = bit1, active low
 *   EnableApll1()/2()    bit6 = apll_ck_div0 (0 = /4), bit7 = hf_faud_apll1_ck
 *                        from hf_faud_1_ck
 *   SetckSel()           bits 8..11 = per I2S0..3 APLL select (0 = APLL1, 1 = APLL2)
 *
 * Checked against stock Android's "playing" dump: 0x330005b4 has bit0/bit1
 * clear (both dividers running), bit6 clear, bit7 set and bits 8+10 set,
 * i.e. I2S0/I2S2 clocked from APLL2 (98.304 MHz, the 48 kHz family) - which
 * is also why that configuration actually plays at 48 kHz despite the
 * "44.1 kHz" labels in the rate fields.
 */
#define AUDDIV0_DIV_PDN			(BIT(0) | BIT(1))
#define AUDDIV0_CK_DIV0			BIT(6)
#define AUDDIV0_CK_SEL			BIT(7)
#define AUDDIV0_I2S_SRC_SHIFT		8

/*
 * AUDDIV_0 bits[1:0] were documented below as "APLL divider power down, active
 * low", but the hardware says the opposite: with bits[1:0] clear (0x33000f3c,
 * the boot value) the AFE's digital audio clock has no source and the PMIC
 * down-link plays silence; with them set (0x33000fbf) the earpiece plays.
 * Measured in rounds 49/50 on the V168.
 */
#define AUDDIV0_APLL_DIV_ON		(BIT(0) | BIT(1))

/* AUDDIV_1: one 7 bit MCLK divider per I2S port */
#define AUDDIV1_MCLK_DIV_MASK		0x7f
#define AUDDIV1_MCLK_DIV_SHIFT(i2s)	(8 * (i2s))

/*
 * SetCLkMclk() divides the APLL by this before the per-port MCLK divider.
 * The vendor header that defines MCLKFS is not in the BSP copy we have;
 * 256 is the usual MediaTek value.  It only affects the *external* MCLK on
 * the I2S MCK pad (a wrong value shows up as a wrong MCK frequency, not as
 * silence), and needs checking on hardware.
 */
#define MT6735_MCLKFS			256

/* APLL rates the vendor picks per sample-rate family (GetApllbySampleRate) */
#define MT6735_APLL1_RATE		(22579200 * 4)	/* 90.3168 MHz, 44.1k family */
#define MT6735_APLL2_RATE		(24576000 * 4)	/* 98.304  MHz, 48k family */

/*
 * MT6735 has no audio subsystem (audsys): the audio gate is part of
 * infracfg, the audio muxes are part of topckgen and the audio PLLs are
 * part of apmixedsys.
 */
enum {
	CLK_INFRA_SYS_AUD,
	CLK_TOP_MUX_AUD,
	CLK_TOP_MUX_AUD_BUS,
	CLK_TOP_MUX_AUD1,
	CLK_TOP_MUX_AUD2,
	CLK_APMIXED_APLL1,
	CLK_APMIXED_APLL2,
	CLK_CLK26M,
	CLK_NUM
};

static const char *aud_clks[CLK_NUM] = {
	[CLK_INFRA_SYS_AUD] = "infra_sys_audio_clk",
	[CLK_TOP_MUX_AUD] = "top_mux_audio",
	[CLK_TOP_MUX_AUD_BUS] = "top_mux_aud_intbus",
	[CLK_TOP_MUX_AUD1] = "top_mux_aud1",
	[CLK_TOP_MUX_AUD2] = "top_mux_aud2",
	[CLK_APMIXED_APLL1] = "apll1",
	[CLK_APMIXED_APLL2] = "apll2",
	[CLK_CLK26M] = "top_clk26m_clk",
};

/*
 * The audio gate, the audio mux and its parent are mandatory, everything
 * else (the base clock, the aud1/aud2 muxes and the APLLs used by the I2S
 * ports) is optional so that the driver still probes on boards which do
 * not wire them up.
 */
static const bool aud_clks_optional[CLK_NUM] = {
	[CLK_TOP_MUX_AUD_BUS] = true,
	[CLK_TOP_MUX_AUD1] = true,
	[CLK_TOP_MUX_AUD2] = true,
	[CLK_APMIXED_APLL1] = true,
	[CLK_APMIXED_APLL2] = true,
	[CLK_CLK26M] = true,
};

static int mt6735_afe_clk_prepare(struct mtk_base_afe *afe, int clk_id)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;

	if (!afe_priv->clk[clk_id])
		return 0;

	return clk_prepare_enable(afe_priv->clk[clk_id]);
}

static void mt6735_afe_clk_unprepare(struct mtk_base_afe *afe, int clk_id)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;

	if (!afe_priv->clk[clk_id])
		return;

	clk_disable_unprepare(afe_priv->clk[clk_id]);
}

int mt6735_init_clock(struct mtk_base_afe *afe)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;
	int i;

	afe_priv->clk = devm_kcalloc(afe->dev, CLK_NUM, sizeof(*afe_priv->clk),
				     GFP_KERNEL);
	if (!afe_priv->clk)
		return -ENOMEM;

	for (i = 0; i < CLK_NUM; i++) {
		afe_priv->clk[i] = devm_clk_get_optional(afe->dev, aud_clks[i]);
		if (IS_ERR(afe_priv->clk[i])) {
			dev_err(afe->dev,
				"%s(), devm_clk_get_optional %s fail, ret %ld\n",
				__func__, aud_clks[i],
				PTR_ERR(afe_priv->clk[i]));
			return PTR_ERR(afe_priv->clk[i]);
		}

		if (!afe_priv->clk[i] && !aud_clks_optional[i]) {
			dev_err(afe->dev, "%s(), %s not found in DT\n",
				__func__, aud_clks[i]);
			return -ENODEV;
		}
	}

	/*
	 * The audio clock dividers are not modelled by the MT6735 CCF (there is
	 * no audsys), so grab topckgen directly.  Not fatal at probe time: the
	 * dividers are programmed when a stream starts, by
	 * mt6735_afe_enable_apll_clock() (ADDA/PMIC path) and
	 * mt6735_afe_set_clk_for_rate() (I2S ports).
	 */
	afe_priv->topckgen =
		syscon_regmap_lookup_by_compatible("mediatek,mt6735-topckgen");
	if (IS_ERR(afe_priv->topckgen)) {
		dev_warn(afe->dev, "no topckgen syscon, the I2S audio dividers cannot be programmed\n");
		afe_priv->topckgen = NULL;
	}

	return 0;
}

int mt6735_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = mt6735_afe_clk_prepare(afe, CLK_INFRA_SYS_AUD);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_INFRA_SYS_AUD], ret);
		goto CLK_INFRA_SYS_AUDIO_ERR;
	}

	ret = mt6735_afe_clk_prepare(afe, CLK_TOP_MUX_AUD);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_TOP_MUX_AUD], ret);
		goto CLK_MUX_AUDIO_ERR;
	}

	/*
	 * Run the audio clock from the 26MHz base clock until an I2S port
	 * asks for an APLL based rate, see TODO in mt6735-dai-i2s.c.
	 */
	if (afe_priv->clk[CLK_CLK26M]) {
		ret = clk_set_parent(afe_priv->clk[CLK_TOP_MUX_AUD],
				     afe_priv->clk[CLK_CLK26M]);
		if (ret) {
			dev_err(afe->dev, "%s(), clk_set_parent %s-%s fail %d\n",
				__func__, aud_clks[CLK_TOP_MUX_AUD],
				aud_clks[CLK_CLK26M], ret);
			goto CLK_MUX_AUDIO_ERR;
		}
	}

	ret = mt6735_afe_clk_prepare(afe, CLK_TOP_MUX_AUD_BUS);
	if (ret) {
		dev_err(afe->dev, "%s(), clk_prepare_enable %s fail %d\n",
			__func__, aud_clks[CLK_TOP_MUX_AUD_BUS], ret);
		goto CLK_MUX_AUDIO_INTBUS_ERR;
	}

	return ret;

CLK_MUX_AUDIO_INTBUS_ERR:
	mt6735_afe_clk_unprepare(afe, CLK_TOP_MUX_AUD_BUS);
CLK_MUX_AUDIO_ERR:
	mt6735_afe_clk_unprepare(afe, CLK_TOP_MUX_AUD);
CLK_INFRA_SYS_AUDIO_ERR:
	mt6735_afe_clk_unprepare(afe, CLK_INFRA_SYS_AUD);

	return ret;
}

int mt6735_afe_disable_clock(struct mtk_base_afe *afe)
{
	mt6735_afe_clk_unprepare(afe, CLK_TOP_MUX_AUD_BUS);
	mt6735_afe_clk_unprepare(afe, CLK_TOP_MUX_AUD);
	mt6735_afe_clk_unprepare(afe, CLK_INFRA_SYS_AUD);

	return 0;
}

/*
 * Power up the APLL of one sample rate family, program it for that family and
 * hand back the rate it really runs at (0 if the APLL clock is not there).
 *
 * GetApllbySampleRate() (mt_soc_afe_control.c:642) picks APLL1 for the 44.1 kHz
 * family (176.4/88.2/44.1/22.05/11.025 kHz) and APLL2 for everything else, and
 * each APLL has exactly one rate:
 *
 *   APLL1  90.3168 MHz  AudDrv_APLL22M_Clk_On(): clk_set_rate(apll1, 90316800)
 *                       (CLKMGR variant: pll_fsel(APLL1, 0xb7945ea6))
 *   APLL2  98.304  MHz  AudDrv_APLL24M_Clk_On(): clk_set_rate(apll2, 98304000)
 *
 * Two things have to happen, in the vendor's order, and both were missing on
 * the ADDA path until round 68:
 *
 *  - aud_1_sel has to be switched to the APLL *and enabled* first: enabling the
 *    mux is what powers the PLL through the clock tree.  Setting a rate on a
 *    powered down PLL only fills in the register.
 *  - AUDIO_TOP_CON0 bit 19 (PDN_APLL_TUNER) has to be released.  The vendor does
 *    that in AudDrv_APLL1Tuner_Clk_On(), called from EnableALLbySampleRate() for
 *    the APLL1 *and* the APLL2 case (the APLL2 tuner call is commented out in
 *    the BSP), and that gate clocks the logic which latches a PCW change
 *    (APLL1_CON1 bit 31, PCW_CHG, clk-pll.c:27).  Measured before the fix: APLL1
 *    sat at 98.304 MHz - the 48 kHz family rate - while we played 44.1 kHz,
 *    i.e. 8.8 % fast.
 */
static unsigned int mt6735_afe_apll_clock_on(struct mtk_base_afe *afe,
					     bool apll1_family)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;
	struct clk *apll = afe_priv->clk[apll1_family ? CLK_APMIXED_APLL1 :
						       CLK_APMIXED_APLL2];
	struct clk *mux = afe_priv->clk[CLK_TOP_MUX_AUD1];
	unsigned int apll_rate;
	int ret;

	if (!apll) {
		dev_err(afe->dev, "%s(), no APLL%d clock\n", __func__,
			apll1_family ? 1 : 2);
		return 0;
	}

	/* the mux has to be on the APLL before the divider selects it */
	if (mux) {
		ret = clk_set_parent(mux, apll);
		if (ret)
			dev_warn(afe->dev, "clk_set_parent(aud_1_sel) failed %d\n",
				 ret);

		ret = clk_prepare_enable(mux);
		if (ret)
			dev_warn(afe->dev, "clk_prepare_enable(aud_1_sel) failed %d\n",
				 ret);
	}

	/* APLL tuner clock, see above */
	regmap_update_bits(afe->regmap, AUDIO_TOP_CON0,
			   PDN_APLL_TUNER_MASK_SFT, 0);

	apll_rate = apll1_family ? MT6735_APLL1_RATE : MT6735_APLL2_RATE;
	ret = clk_set_rate(apll, apll_rate);
	if (ret)
		dev_warn(afe->dev, "clk_set_rate(%u) for APLL%d failed %d\n",
			 apll_rate, apll1_family ? 1 : 2, ret);

	return clk_get_rate(apll);
}

/*
 * Program the topckgen audio dividers for one I2S port.  Call this from the
 * DAI's hw_params() before the port is enabled.
 *
 * Fields that are not understood are left exactly as they were (stock Android
 * keeps bits 2/4/5, 24/25 and 28/29 of AUDDIV_0 set, and so do we).
 *
 * i2s_num is the vendor I2S index (Soc_Aud_I2S0..3), because that is what
 * both the AUDDIV_0 source select and the AUDDIV_1 MCLK divider are indexed
 * by.  Note that it is *not* the AFE's "AFE_I2S_CONn" number: the amp on this
 * board hangs off AFE_I2S_CON1, which the vendor calls I2S0.
 */
int mt6735_afe_set_clk_for_rate(struct mtk_base_afe *afe, unsigned int rate,
				int i2s_num)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;
	unsigned int apll_rate;
	bool apll1_family;
	u32 div0, div1, mclk_div;
	int ret;

	if (!afe_priv->topckgen) {
		dev_err(afe->dev, "%s(), no topckgen syscon\n", __func__);
		return -ENODEV;
	}
	if (i2s_num < 0 || i2s_num > 3)
		return -EINVAL;

	/* GetApllbySampleRate() */
	switch (rate) {
	case 176400:
	case 88200:
	case 44100:
	case 22050:
	case 11025:
		apll1_family = true;
		break;
	default:
		apll1_family = false;
		break;
	}

	/*
	 * The I2S ports take their clock through aud_1_sel; the boot path leaves
	 * it on the 26M base clock, so point it at the APLL of this sample rate
	 * family and program that APLL.
	 */
	apll_rate = mt6735_afe_apll_clock_on(afe, apll1_family);
	if (!apll_rate) {
		dev_err(afe->dev, "%s(), no APLL for %u Hz\n", __func__, rate);
		return -ENODEV;
	}

	/* AUDDIV_0: dividers running, /4 clock divider, source for our port */
	ret = regmap_read(afe_priv->topckgen, TOPCK_AUDDIV_0, &div0);
	if (ret)
		return ret;

	div0 &= ~(AUDDIV0_DIV_PDN | AUDDIV0_CK_DIV0);
	div0 |= AUDDIV0_CK_SEL;
	if (apll1_family)
		div0 &= ~(1 << (AUDDIV0_I2S_SRC_SHIFT + i2s_num));
	else
		div0 |= 1 << (AUDDIV0_I2S_SRC_SHIFT + i2s_num);

	ret = regmap_write(afe_priv->topckgen, TOPCK_AUDDIV_0, div0);
	if (ret)
		return ret;

	/* AUDDIV_1 MCLK divider: SetCLkMclk()'s (APLL / MCLKFS / rate) - 1 */
	mclk_div = (apll_rate / MT6735_MCLKFS) / rate;
	if (!mclk_div)
		mclk_div = 1;
	mclk_div--;

	ret = regmap_read(afe_priv->topckgen, TOPCK_AUDDIV_1, &div1);
	if (ret)
		return ret;

	div1 &= ~(AUDDIV1_MCLK_DIV_MASK << AUDDIV1_MCLK_DIV_SHIFT(i2s_num));
	div1 |= (mclk_div & AUDDIV1_MCLK_DIV_MASK) <<
		AUDDIV1_MCLK_DIV_SHIFT(i2s_num);

	ret = regmap_write(afe_priv->topckgen, TOPCK_AUDDIV_1, div1);
	if (ret)
		return ret;

	dev_dbg(afe->dev,
		"%s: %u Hz on I2S%d, APLL%d @%u Hz, AUDDIV_0 0x%08x AUDDIV_1 0x%08x\n",
		__func__, rate, i2s_num, apll1_family ? 1 : 2, apll_rate,
		div0, div1);

	return 0;
}


/*
 * Power the audio digital clock domain for the ADDA (PMIC/MTKAIF) path.
 *
 * Called from the ADDA DAI's hw_params(): that path used to run with AUDDIV_0
 * left at the bootloader's 0x33000f3c, i.e. with AUDDIV0_CK_SEL clear, so the
 * AFE's digital audio clock had no source.  The down-link then serialises
 * silence while the DMA advances in real time and every ADDA/PMIC register
 * reads back like the vendor's playing state - which is exactly how this hid
 * for several rounds (see notes/round49-audio-silence.md).
 *
 * AUDDIV_0 = 0x33000fbf is the value the vendor's own bring-up sequence uses
 * (drivers/soc/mediatek/v168-audio-probe.c, v168_auddiv()) and the value that
 * was audibly verified on hardware.
 *
 * Round 68: this path never programmed the APLL either - it only read the rate
 * back (98.304 MHz, what the bootloader leaves in APLL1) and left it there, so a
 * 44.1 kHz stream ran 8.8 % fast.  It now goes through
 * mt6735_afe_apll_clock_on(), which is what the vendor does in
 * EnableALLbySampleRate() -> AudDrv_APLL22M_Clk_On().
 */
int mt6735_afe_enable_apll_clock(struct mtk_base_afe *afe, unsigned int rate)
{
	struct mt6735_afe_private *afe_priv = afe->platform_priv;
	unsigned int apll_rate;
	bool apll1_family;
	u32 div0;
	int ret;

	switch (rate) {
	case 176400:
	case 88200:
	case 44100:
	case 22050:
	case 11025:
		apll1_family = true;
		break;
	default:
		apll1_family = false;
		break;
	}

	/*
	 * Point aud_1_sel at the APLL of this sample rate family and program that
	 * APLL.  apll_rate comes back as the rate the APLL really runs at, because
	 * AUDDIV_0 selects its divider.
	 */
	apll_rate = mt6735_afe_apll_clock_on(afe, apll1_family);

	if (!afe_priv->topckgen) {
		dev_err(afe->dev, "%s(), no topckgen syscon\n", __func__);
		return -ENODEV;
	}

	ret = regmap_read(afe_priv->topckgen, TOPCK_AUDDIV_0, &div0);
	if (ret)
		return ret;

	div0 |= AUDDIV0_APLL_DIV_ON | AUDDIV0_CK_SEL;
	div0 &= ~AUDDIV0_CK_DIV0;

	ret = regmap_write(afe_priv->topckgen, TOPCK_AUDDIV_0, div0);
	if (ret)
		return ret;

	dev_info(afe->dev,
		 "V168-AFE audio clock: %u Hz on the ADDA path, APLL%d @%u Hz, AUDDIV_0 -> 0x%08x\n",
		 rate, apll1_family ? 1 : 2, apll_rate, div0);

	return 0;
}
