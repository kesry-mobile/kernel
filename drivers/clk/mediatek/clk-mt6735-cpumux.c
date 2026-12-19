// SPDX-License-Identifier: GPL-2.0-only
/*
 * PORT(v168): MT6735 CPU clock source mux.
 *
 * The CPU clock of the MT6735/MT6737/MT6737T is selected by INFRA_AO + 0x00
 * bits [3:2]:
 *
 *	0 = clock squelch (CPU clock stopped)
 *	1 = ARMPLL
 *	2 = MAINPLL
 *
 * The upstream MT6735 clock drivers model neither this mux nor the divider in
 * INFRA_AO + 0x08, so cpufreq had no CPU clock at all.  A mux is needed
 * because ARMPLL cannot be reprogrammed while the cores run from it: cpufreq
 * re-parents the cluster to MAINPLL (1092 MHz), writes the new ARMPLL
 * settings and re-parents back.
 *
 * MAINPLL only reaches the CPU cores while its clock gate in APMIXEDSYS
 * (AP_PLL_CON2 bit 5) is open; the vendor driver opens it for the duration of
 * a transition.  We open it whenever MAINPLL is selected and leave it open
 * (it only costs a little power).
 *
 * The divider in INFRA_AO + 0x08 is deliberately not modelled: it resets to
 * divide-by-1 and ARMPLL's own post divider covers the lower OPPs.
 */
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#define TOP_CKMUXSEL		0x000
#define TOP_CKMUXSEL_SHIFT	2
#define TOP_CKMUXSEL_WIDTH	2
#define TOP_CKMUXSEL_MASK	GENMASK(TOP_CKMUXSEL_WIDTH - 1, 0)

#define AP_PLL_CON2		0x008
#define MAINPLL_CORE_CK_CG_EN	BIT(5)

/* Selector values as they appear in the register. */
#define CPU_SEL_ARMPLL		1
#define CPU_SEL_MAINPLL		2

struct mt6735_cpumux {
	struct clk_hw hw;
	struct regmap *infra;
	struct regmap *apmixed;
	spinlock_t lock;
};

static const char * const cpu_sel_parents[] = {
	"clksq",
	"armpll",
	"mainpll",
};

static struct mt6735_cpumux *to_cpumux(struct clk_hw *hw)
{
	return container_of(hw, struct mt6735_cpumux, hw);
}

static u8 mt6735_cpumux_get_parent(struct clk_hw *hw)
{
	struct mt6735_cpumux *mux = to_cpumux(hw);
	u32 val;

	if (regmap_read(mux->infra, TOP_CKMUXSEL, &val)) {
		/*
		 * Never report selector 0 on a failure: it stops the CPU
		 * clock, and this value ends up in the clock framework's
		 * idea of where the CPU is running from.
		 */
		WARN_ONCE(1, "cpu_sel: cannot read the CPU clock source\n");
		return CPU_SEL_ARMPLL;
	}

	return (val >> TOP_CKMUXSEL_SHIFT) & TOP_CKMUXSEL_MASK;
}

static int mt6735_cpumux_set_parent(struct clk_hw *hw, u8 index)
{
	struct mt6735_cpumux *mux = to_cpumux(hw);
	unsigned long flags;
	u32 val;
	int ret;

	/*
	 * Refuse selector value 0: it stops the CPU clock, which is only ever
	 * useful when the cluster is being powered down, something this clock
	 * driver is not involved in.
	 */
	if (index != CPU_SEL_ARMPLL && index != CPU_SEL_MAINPLL)
		return -EINVAL;

	spin_lock_irqsave(&mux->lock, flags);

	if (index == CPU_SEL_MAINPLL) {
		ret = regmap_read(mux->apmixed, AP_PLL_CON2, &val);
		if (ret)
			goto out;
		if (!(val & MAINPLL_CORE_CK_CG_EN)) {
			ret = regmap_write(mux->apmixed, AP_PLL_CON2,
					   val | MAINPLL_CORE_CK_CG_EN);
			if (ret)
				goto out;
			/* Let the gate settle before the mux switches. */
			udelay(3);
		}
	}

	ret = regmap_read(mux->infra, TOP_CKMUXSEL, &val);
	if (ret)
		goto out;

	val &= ~(TOP_CKMUXSEL_MASK << TOP_CKMUXSEL_SHIFT);
	val |= index << TOP_CKMUXSEL_SHIFT;

	ret = regmap_write(mux->infra, TOP_CKMUXSEL, val);
out:
	spin_unlock_irqrestore(&mux->lock, flags);

	return ret;
}

static unsigned long mt6735_cpumux_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	return parent_rate;
}

static int mt6735_cpumux_determine_rate(struct clk_hw *hw,
					struct clk_rate_request *req)
{
	/* The mux only picks a parent; the rate is whatever it runs at. */
	req->rate = req->best_parent_rate;

	return 0;
}

static const struct clk_ops mt6735_cpumux_ops = {
	.get_parent = mt6735_cpumux_get_parent,
	.set_parent = mt6735_cpumux_set_parent,
	.determine_rate = mt6735_cpumux_determine_rate,
	.recalc_rate = mt6735_cpumux_recalc_rate,
};

static int mt6735_cpumux_probe(struct platform_device *pdev)
{
	struct mt6735_cpumux *mux;
	struct clk_hw *clksq;
	int ret;

	mux = devm_kzalloc(&pdev->dev, sizeof(*mux), GFP_KERNEL);
	if (!mux)
		return -ENOMEM;

	mux->infra = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						     "mediatek,infracfg");
	if (IS_ERR(mux->infra))
		return dev_err_probe(&pdev->dev, PTR_ERR(mux->infra),
				     "failed to get INFRA_AO regmap\n");

	mux->apmixed = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
						       "mediatek,apmixedsys");
	if (IS_ERR(mux->apmixed))
		return dev_err_probe(&pdev->dev, PTR_ERR(mux->apmixed),
				     "failed to get APMIXEDSYS regmap\n");

	spin_lock_init(&mux->lock);
	mux->hw.init = &(struct clk_init_data) {
		.name = "cpu_sel",
		.ops = &mt6735_cpumux_ops,
		.parent_names = cpu_sel_parents,
		.num_parents = ARRAY_SIZE(cpu_sel_parents),
		/*
		 * Nothing may re-parent or disable this clock: re-parenting the
		 * CPU runs through mediatek-cpufreq, and a disable would write
		 * selector 0, which stops the CPU clock.
		 */
		.flags = CLK_SET_RATE_NO_REPARENT | CLK_IS_CRITICAL,
	};

	/*
	 * Selector value 0 stops the CPU clock; it is only modelled so that
	 * the mux has a complete parent list (nothing selects it).
	 */
	clksq = devm_clk_hw_register_fixed_rate(&pdev->dev, "clksq", NULL, 0,
						26000000);
	if (IS_ERR(clksq))
		return dev_err_probe(&pdev->dev, PTR_ERR(clksq),
				     "failed to register clksq\n");

	ret = devm_clk_hw_register(&pdev->dev, &mux->hw);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to register cpu_sel\n");

	return devm_of_clk_add_hw_provider(&pdev->dev, of_clk_hw_simple_get,
					   &mux->hw);
}

static const struct of_device_id mt6735_cpumux_of_match[] = {
	{ .compatible = "mediatek,mt6735-cpu-clock" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6735_cpumux_of_match);

static struct platform_driver mt6735_cpumux_driver = {
	.probe = mt6735_cpumux_probe,
	.driver = {
		.name = "clk-mt6735-cpumux",
		.of_match_table = mt6735_cpumux_of_match,
	},
};
module_platform_driver(mt6735_cpumux_driver);

MODULE_AUTHOR("V168 port");
MODULE_DESCRIPTION("MediaTek MT6735 CPU clock source mux");
MODULE_LICENSE("GPL");
