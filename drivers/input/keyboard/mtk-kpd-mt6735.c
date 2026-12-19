// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek legacy keypad controller driver (MT6735 and friends).
 *
 * PORT(v168): this board's volume keys are wired to the *legacy* KPD block at
 * 0x10003000, not to the MT6328 PMIC.  Upstream only ever merged the newer
 * "mt6779-keypad" variant, and that one cannot drive this hardware:
 *
 *   * it uses one 32-bit register per key group and computes row/column from
 *     a matrix keymap;
 *   * this block has 16-bit status words (KP_MEM1..5 at 0x04/0x08/0x0c/0x10/
 *     0x14), so a 32-bit read returns MEM1 in bits[15:0] and MEM2 in
 *     bits[31:16] and every key would decode wrongly.
 *
 * The mapping follows the vendor kernel exactly, so the numbers already in
 * the board DTS can be reused verbatim:
 *
 *   hw index      = <MEM index> * 16 + <bit>          (0..71 on this board)
 *   linux keycode = mediatek,kpd-hw-init-map[hw index]
 *
 * A zero entry means "no keycode".  Such a press is still logged and counted
 * (debugfs "unmapped"), because that is exactly how a key that no vendor map
 * mentions - a "custom" key - reveals itself.
 *
 * Register layout (all 16-bit accesses):
 *   KP_STA      0x00  status (unused: the firmware leaves the block up)
 *   KP_MEM1..5  0x04,0x08,0x0c,0x10,0x14   key state, 1 = released
 *   KP_DEBOUNCE 0x18  bits[13:0], unit = 1/32 kHz  (value = us * 32 / 1000)
 *   KP_SEL      0x20  row/column selection (left as the firmware set it)
 *   KP_EN       0x24  block enable (left as the firmware set it)
 *
 * Nothing here is written at probe time except the debounce, so a driver bug
 * cannot leave the controller in a state the next boot would trip over.
 */
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define MTK_KPD_DRV_NAME	"mtk-kpd-mt6735"

#define KP_MEM_BASE		0x04
#define KP_DEBOUNCE		0x18
#define KP_DEBOUNCE_MASK	GENMASK(13, 0)
#define KP_DEBOUNCE_MAX_US	256000	/* 256 ms */
#define KP_MEM_STRIDE		0x04

#define KPD_NUM_MEMS		5
#define KPD_MEM_BITS		16
#define KPD_NUM_KEYS		72	/* 4 * 16 + 8 */

struct mtk_kpd {
	void __iomem *base;
	struct clk *clk;
	struct input_dev *input_dev;
	unsigned int hw_map_num;
	unsigned int hw_init_map[KPD_NUM_KEYS];
	u16 state[KPD_NUM_MEMS];
	/* discovery aids */
	unsigned int unmapped_last_index;
	unsigned int unmapped_count;
	unsigned int events_count;
	struct dentry *debugfs_dir;
};

static void mtk_kpd_read_state(struct mtk_kpd *kpd, u16 state[KPD_NUM_MEMS])
{
	int i;

	for (i = 0; i < KPD_NUM_MEMS; i++)
		state[i] = readw(kpd->base + KP_MEM_BASE + i * KP_MEM_STRIDE);
}

static irqreturn_t mtk_kpd_irq(int irq, void *dev_id)
{
	struct mtk_kpd *kpd = dev_id;
	u16 new_state[KPD_NUM_MEMS];
	unsigned int mem, bit, index, code;
	bool pressed;
	mtk_kpd_read_state(kpd, new_state);

	for (mem = 0; mem < KPD_NUM_MEMS; mem++) {
		u16 change = new_state[mem] ^ kpd->state[mem];

		for (bit = 0; change && bit < KPD_MEM_BITS; bit++) {
			if (!(change & BIT(bit)))
				continue;

			index = mem * KPD_MEM_BITS + bit;
			/* 1 = released, 0 = pressed */
			pressed = !(new_state[mem] & BIT(bit));

			if (index >= kpd->hw_map_num) {
				kpd->unmapped_last_index = index;
				kpd->unmapped_count++;
				dev_dbg(&kpd->input_dev->dev,
					"hw index %u %s but no map entry (hw-map-num=%u)\n",
					index, pressed ? "pressed" : "released",
					kpd->hw_map_num);
				continue;
			}

			code = kpd->hw_init_map[index];
			if (!code) {
				kpd->unmapped_last_index = index;
				kpd->unmapped_count++;
				dev_dbg(&kpd->input_dev->dev,
					"hw index %u %s unmapped (map value 0)\n",
					index, pressed ? "pressed" : "released");
				continue;
			}

			kpd->events_count++;
			dev_dbg(&kpd->input_dev->dev,
				"hw index %u -> keycode %u %s\n",
				index, code, pressed ? "pressed" : "released");
			input_event(kpd->input_dev, EV_MSC, MSC_SCAN, index);
			input_report_key(kpd->input_dev, code, pressed);
			input_sync(kpd->input_dev);
		}
	}

	memcpy(kpd->state, new_state, sizeof(kpd->state));

	return IRQ_HANDLED;
}

/* --- debugfs: raw state and unmapped-key discovery ---------------------- */

static int mtk_kpd_state_show(struct seq_file *s, void *unused)
{
	struct mtk_kpd *kpd = s->private;
	u16 now[KPD_NUM_MEMS];
	unsigned int mem, bit;

	mtk_kpd_read_state(kpd, now);

	for (mem = 0; mem < KPD_NUM_MEMS; mem++)
		seq_printf(s, "KP_MEM%d = 0x%04x\n", mem + 1, now[mem]);

	seq_puts(s, "pressed hw indices: ");
	for (mem = 0; mem < KPD_NUM_MEMS; mem++)
		for (bit = 0; bit < KPD_MEM_BITS; bit++) {
			unsigned int index = mem * KPD_MEM_BITS + bit;

			if (index >= kpd->hw_map_num)
				continue;
			if (!(now[mem] & BIT(bit)))
				seq_printf(s, "%u(keycode %u) ", index,
					   kpd->hw_init_map[index]);
		}
	seq_puts(s, "\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_kpd_state);

static int mtk_kpd_map_show(struct seq_file *s, void *unused)
{
	struct mtk_kpd *kpd = s->private;
	unsigned int index;

	for (index = 0; index < kpd->hw_map_num; index++)
		if (kpd->hw_init_map[index])
			seq_printf(s, "hw %u -> keycode %u\n", index,
				   kpd->hw_init_map[index]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_kpd_map);

static void mtk_kpd_debugfs_init(struct mtk_kpd *kpd)
{
	kpd->debugfs_dir = debugfs_create_dir(MTK_KPD_DRV_NAME, NULL);
	debugfs_create_file("state", 0444, kpd->debugfs_dir, kpd,
			    &mtk_kpd_state_fops);
	debugfs_create_file("map", 0444, kpd->debugfs_dir, kpd,
			    &mtk_kpd_map_fops);
	debugfs_create_u32("unmapped_last_index", 0444, kpd->debugfs_dir,
			   &kpd->unmapped_last_index);
	debugfs_create_u32("unmapped_count", 0444, kpd->debugfs_dir,
			   &kpd->unmapped_count);
	debugfs_create_u32("events_count", 0444, kpd->debugfs_dir,
			   &kpd->events_count);
}

static int mtk_kpd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_kpd *kpd;
	u32 debounce_us = 32000;	/* 32 ms, vendor default is 1024 us */
	unsigned int index;
	int irq, error;

	kpd = devm_kzalloc(dev, sizeof(*kpd), GFP_KERNEL);
	if (!kpd)
		return -ENOMEM;

	kpd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kpd->base))
		return dev_err_probe(dev, PTR_ERR(kpd->base), "ioremap failed\n");

	/* The legacy block is gated by the INFRA "kp" clock; the firmware
	 * usually leaves it on, so a missing clock is not fatal. */
	kpd->clk = devm_clk_get_optional(dev, "kpd");
	if (IS_ERR(kpd->clk))
		return dev_err_probe(dev, PTR_ERR(kpd->clk), "clock lookup failed\n");
	if (kpd->clk) {
		error = clk_prepare_enable(kpd->clk);
		if (error)
			return dev_err_probe(dev, error, "clock enable failed\n");
	}

	error = device_property_read_u32(dev, "mediatek,kpd-hw-map-num",
					 &kpd->hw_map_num);
	if (error)
		return dev_err_probe(dev, error, "missing mediatek,kpd-hw-map-num\n");
	if (kpd->hw_map_num > KPD_NUM_KEYS) {
		dev_warn(dev, "hw-map-num %u clipped to %u\n",
			 kpd->hw_map_num, KPD_NUM_KEYS);
		kpd->hw_map_num = KPD_NUM_KEYS;
	}

	error = device_property_read_u32_array(dev, "mediatek,kpd-hw-init-map",
					       kpd->hw_init_map, kpd->hw_map_num);
	if (error)
		return dev_err_probe(dev, error,
				     "missing mediatek,kpd-hw-init-map\n");

	device_property_read_u32(dev, "mediatek,kpd-key-debounce", &debounce_us);
	if (debounce_us > KP_DEBOUNCE_MAX_US) {
		dev_warn(dev, "debounce %u us exceeds %u, clipping\n",
			 debounce_us, KP_DEBOUNCE_MAX_US);
		debounce_us = KP_DEBOUNCE_MAX_US;
	}

	/* Only register the keycodes the map actually uses, so the input core
	 * reports exactly what this board can produce. */
	kpd->input_dev = devm_input_allocate_device(dev);
	if (!kpd->input_dev)
		return -ENOMEM;

	kpd->input_dev->name = "mtk-kpd-mt6735";
	kpd->input_dev->phys = "mtk-kpd/input0";
	kpd->input_dev->id.bustype = BUS_HOST;

	for (index = 0; index < kpd->hw_map_num; index++)
		if (kpd->hw_init_map[index])
			input_set_capability(kpd->input_dev, EV_KEY,
					     kpd->hw_init_map[index]);
	input_set_capability(kpd->input_dev, EV_MSC, MSC_SCAN);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		error = irq;
		return dev_err_probe(dev, error, "no irq\n");
	}

	/* Read the idle state first: without it the first interrupt would
	 * report every released key as newly pressed. */
	mtk_kpd_read_state(kpd, kpd->state);

	error = devm_request_threaded_irq(dev, irq, NULL, mtk_kpd_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  dev_name(dev), kpd);
	if (error)
		return dev_err_probe(dev, error, "irq request failed\n");

	error = input_register_device(kpd->input_dev);
	if (error)
		return dev_err_probe(dev, error, "input register failed\n");

	platform_set_drvdata(pdev, kpd);

	/* Debounce is the only thing we write; the vendor value (0x400 us)
	 * becomes 32 ticks of the 32 kHz clock. */
	writew((debounce_us * 32 / 1000) & KP_DEBOUNCE_MASK,
	       kpd->base + KP_DEBOUNCE);

	mtk_kpd_debugfs_init(kpd);

	/* Enable last, once everything behind the handler is in place. */
	enable_irq(irq);

	dev_info(dev, "legacy MTK keypad ready: irq %d, hw-map-num %u, debounce %u us\n",
		 irq, kpd->hw_map_num, debounce_us);

	return 0;
}

static void mtk_kpd_remove(struct platform_device *pdev)
{
	struct mtk_kpd *kpd = platform_get_drvdata(pdev);

	debugfs_remove_recursive(kpd->debugfs_dir);
	clk_disable_unprepare(kpd->clk);
}

static const struct of_device_id mtk_kpd_of_match[] = {
	{ .compatible = "mediatek,mt6735-keypad" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_kpd_of_match);

static struct platform_driver mtk_kpd_driver = {
	.probe = mtk_kpd_probe,
	.remove = mtk_kpd_remove,
	.driver = {
		.name = MTK_KPD_DRV_NAME,
		.of_match_table = mtk_kpd_of_match,
	},
};
module_platform_driver(mtk_kpd_driver);

MODULE_DESCRIPTION("MediaTek legacy keypad controller driver (MT6735)");
MODULE_LICENSE("GPL");
