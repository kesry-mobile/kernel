// SPDX-License-Identifier: GPL-2.0-only
/*
 * V168 (MT6737T / Q5C62Q) 720x1280 MIPI-DSI panel: NT35521
 *
 * PORT(v168): this is not an upstream driver.  The vendor Android stack calls
 * the panel "nt35521_dsi_6735_H" (see the stock kernel's /sys/kernel/debug/
 * mtkfb, which reports "LCM Driver=[nt35521_dsi_6735_H] Resolution=720x1280
 * Interface:DSI" and "video mode + CMDQ Enabled").
 *
 * The power-on sequence below was recovered byte-for-byte from the stock
 * bootloader image (原厂备份/lk.img), where the very same table is replayed at
 * boot to show the vendor logo.  The bootloader encodes each entry as
 * { cmd, count, data[count] } in a fixed 130-byte record, with 0xfc meaning
 * "delay count ms" and 0xfd terminating the table; that is reproduced here in
 * a compact form.  The sequence is pushed with *generic* writes so the byte
 * runs reach the panel exactly as the vendor's LCM_UTIL::set_cmdq() sent them.
 *
 * Timing: the bootloader's LCM parameter block gives 720x1280, 4 lanes and
 * BURST_VDO mode; the blanking below (htotal 874 / vtotal 1362, ~59 Hz) is
 * derived from the same block.  See the port's display notes for the evidence
 * and for the parts that are still inferred.
 *
 * Still missing (documented, not guessed): the panel reset / backlight / bias
 * GPIO numbers, and the LCD bias IC at I2C1 0x3e.  Both are currently left as
 * the bootloader set them, which is enough for the warm `fastboot boot` flow.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>

#include <drm/drm_mipi_dsi.h>

/*
 * PORT(v168): the display path is still being brought up, and loading the
 * panel at boot can take the whole machine down before userspace is even
 * reachable.  Until the path is known good the driver stays inert unless it
 * is asked to probe, either as a module:
 *
 *	modprobe panel-v168-nt35521 enable=1
 *
 * or, when built in, from the kernel command line:
 *
 *	panel-v168-nt35521.enable=1
 */
/* 2026-12-20: 默认打开（原来是 0，要 insmod ... enable=1）——boot-linux 没有 initramfs，
 * 面板要内置 + 默认 probe，内核启动时才有 fbcon 把日志打到屏幕上。 */
static bool v168_nt35521_enable = true;
module_param_named(enable, v168_nt35521_enable, bool, 0444);
MODULE_PARM_DESC(enable, "Probe the panel (default 0: stay out of the way)");
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* Bootloader table control codes. */
#define V168_SEQ_DELAY		0xfc	/* next byte = delay in ms */
#define V168_SEQ_END		0xfd	/* end of table */
#define V168_SEQ_MAX_DATA	128	/* max params in one entry */

struct v168_nt35521 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	bool prepared;
};

/*
 * 142 entries / 139 commands, extracted from LK.  Layout:
 *   cmd, count, data[count] ... and { V168_SEQ_DELAY, ms } for delays.
 */
static const u8 v168_init_seq[] = {
0xff, 0x04, 0xaa, 0x55, 0xa5, 0x80,
	0x6f, 0x02, 0x11, 0x00,
	0xf7, 0x02, 0x20, 0x00,
	0x6f, 0x01, 0x06,
	0xf7, 0x01, 0xa0,
	0x6f, 0x01, 0x19,
	0xf7, 0x01, 0x12,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x00,
	0xc8, 0x01, 0x00,
	0xb1, 0x02, 0x6c, 0x21,
	0xb6, 0x01, 0x08,
	0x6f, 0x01, 0x02,
	0xb8, 0x01, 0x08,
	0xbb, 0x02, 0x74, 0x44,
	0xbc, 0x02, 0x00, 0x00,
	0xbd, 0x05, 0x01, 0xac, 0x10, 0x10, 0x01,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x01,
	0xb0, 0x02, 0x05, 0x05,
	0xb1, 0x02, 0x05, 0x05,
	0xbc, 0x02, 0xa0, 0x01,
	0xbd, 0x02, 0xa0, 0x01,
	0xca, 0x01, 0x00,
	0xc0, 0x01, 0x04,
	0xbe, 0x01, 0x5a,
	0xb3, 0x02, 0x37, 0x37,
	0xb4, 0x02, 0x0f, 0x0f,
	0xb9, 0x02, 0x24, 0x24,
	0xba, 0x02, 0x26, 0x26,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x02,
	0xee, 0x01, 0x01,
	0xef, 0x04, 0x09, 0x06, 0x15, 0x18,
	0xb0, 0x06, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x4f,
	0x6f, 0x01, 0x06,
	0xb0, 0x06, 0x00, 0x68, 0x00, 0x80, 0x00, 0xa7,
	0x6f, 0x01, 0x0c,
	0xb0, 0x04, 0x00, 0xd4, 0x01, 0x10,
	0xb1, 0x06, 0x01, 0x3e, 0x01, 0x83, 0x01, 0xbb,
	0x6f, 0x01, 0x06,
	0xb1, 0x06, 0x02, 0x10, 0x02, 0x55, 0x02, 0x57,
	0x6f, 0x01, 0x0c,
	0xb1, 0x04, 0x02, 0x96, 0x02, 0xdc,
	0xb2, 0x06, 0x03, 0x08, 0x03, 0x47, 0x03, 0x72,
	0x6f, 0x01, 0x06,
	0xb2, 0x06, 0x03, 0x9d, 0x03, 0xb5, 0x03, 0xd4,
	0x6f, 0x01, 0x0c,
	0xb2, 0x04, 0x03, 0xe3, 0x03, 0xf4,
	0xb3, 0x04, 0x03, 0xfd, 0x03, 0xff,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x06,
	0xb0, 0x02, 0x29, 0x2a,
	0xb1, 0x02, 0x10, 0x12,
	0xb2, 0x02, 0x14, 0x16,
	0xb3, 0x02, 0x18, 0x1a,
	0xb4, 0x02, 0x08, 0x0a,
	0xb5, 0x02, 0x2e, 0x2e,
	0xb6, 0x02, 0x2e, 0x2e,
	0xb7, 0x02, 0x2e, 0x2e,
	0xb8, 0x02, 0x2e, 0x00,
	0xb9, 0x02, 0x2e, 0x2e,
	0xba, 0x02, 0x2e, 0x2e,
	0xbb, 0x02, 0x01, 0x2e,
	0xbc, 0x02, 0x2e, 0x2e,
	0xbd, 0x02, 0x2e, 0x2e,
	0xbe, 0x02, 0x2e, 0x2e,
	0xbf, 0x02, 0x0b, 0x09,
	0xc0, 0x02, 0x1b, 0x19,
	0xc1, 0x02, 0x17, 0x15,
	0xc2, 0x02, 0x13, 0x11,
	0xc3, 0x02, 0x2a, 0x29,
	0xe5, 0x02, 0x2e, 0x2e,
	0xc4, 0x02, 0x29, 0x2a,
	0xc5, 0x02, 0x1b, 0x19,
	0xc6, 0x02, 0x17, 0x15,
	0xc7, 0x02, 0x13, 0x11,
	0xc8, 0x02, 0x01, 0x0b,
	0xc9, 0x02, 0x2e, 0x2e,
	0xca, 0x02, 0x2e, 0x2e,
	0xcb, 0x02, 0x2e, 0x2e,
	0xcc, 0x02, 0x2e, 0x09,
	0xcd, 0x02, 0x2e, 0x2e,
	0xce, 0x02, 0x2e, 0x2e,
	0xcf, 0x02, 0x08, 0x2e,
	0xd0, 0x02, 0x2e, 0x2e,
	0xd1, 0x02, 0x2e, 0x2e,
	0xd2, 0x02, 0x2e, 0x2e,
	0xd3, 0x02, 0x0a, 0x00,
	0xd4, 0x02, 0x10, 0x12,
	0xd5, 0x02, 0x14, 0x16,
	0xd6, 0x02, 0x18, 0x1a,
	0xd7, 0x02, 0x2a, 0x29,
	0xe6, 0x02, 0x2e, 0x2e,
	0xd8, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xd9, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xe7, 0x01, 0x00,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x03,
	0xb0, 0x02, 0x00, 0x00,
	0xb1, 0x02, 0x00, 0x00,
	0xb2, 0x05, 0x05, 0x00, 0x00, 0x00, 0x00,
	0xb6, 0x05, 0x05, 0x00, 0x00, 0x00, 0x00,
	0xb7, 0x05, 0x05, 0x00, 0x00, 0x00, 0x00,
	0xba, 0x05, 0x57, 0x00, 0x00, 0x00, 0x00,
	0xbb, 0x05, 0x57, 0x00, 0x00, 0x00, 0x00,
	0xc0, 0x04, 0x00, 0x00, 0x00, 0x00,
	0xc1, 0x04, 0x00, 0x00, 0x00, 0x00,
	0xc4, 0x01, 0x60,
	0xc5, 0x01, 0x40,
	0xf0, 0x05, 0x55, 0xaa, 0x52, 0x08, 0x05,
	0xbd, 0x05, 0x03, 0x01, 0x03, 0x03, 0x03,
	0xb0, 0x02, 0x17, 0x06,
	0xb1, 0x02, 0x17, 0x06,
	0xb2, 0x02, 0x17, 0x06,
	0xb3, 0x02, 0x17, 0x06,
	0xb4, 0x02, 0x17, 0x06,
	0xb5, 0x02, 0x17, 0x06,
	0xb8, 0x01, 0x00,
	0xb9, 0x01, 0x00,
	0xba, 0x01, 0x00,
	0xbb, 0x01, 0x02,
	0xbc, 0x01, 0x00,
	0xc0, 0x01, 0x07,
	0xc4, 0x01, 0x80,
	0xc5, 0x01, 0xa4,
	0xc8, 0x02, 0x05, 0x30,
	0xc9, 0x02, 0x01, 0x31,
	0xcc, 0x04, 0x00, 0x00, 0x3c, 0x00,
	0xcd, 0x04, 0x00, 0x00, 0x3c, 0x00,
	0xd1, 0x05, 0x00, 0x05, 0x09, 0x07, 0x10,
	0xd2, 0x05, 0x00, 0x05, 0x0e, 0x07, 0x10,
	0xe5, 0x01, 0x06,
	0xe6, 0x01, 0x06,
	0xe7, 0x01, 0x06,
	0xe8, 0x01, 0x06,
	0xe9, 0x01, 0x06,
	0xea, 0x01, 0x06,
	0xed, 0x01, 0x30,
	0x6f, 0x01, 0x11,
	0xf3, 0x01, 0x01,
	0x62, 0x01, 0x01,
	0x11, 0x01, 0x00,
	V168_SEQ_DELAY, 120,
	0x29, 0x01, 0x00,
	V168_SEQ_DELAY, 50,
	V168_SEQ_END,
};

/* LK's suspend table: display off -> 20 ms -> enter sleep -> 120 ms. */
static const u8 v168_suspend_seq[] = {
	0x28, 0x00,
	V168_SEQ_DELAY, 20,
	0x10, 0x00,
	V168_SEQ_DELAY, 120,
	V168_SEQ_END,
};

static inline struct v168_nt35521 *to_v168_nt35521(struct drm_panel *panel)
{
	return container_of(panel, struct v168_nt35521, panel);
}

static int v168_nt35521_run_table(struct mipi_dsi_device *dsi,
				 const u8 *table, const char *what)
{
	u8 buf[V168_SEQ_MAX_DATA + 1];

	for (;;) {
		u8 cmd = *table++;
		u8 count, i;

		if (cmd == V168_SEQ_END)
			break;

		if (cmd == V168_SEQ_DELAY) {
			unsigned int ms = *table++;

			dev_info(&dsi->dev, "%s: delay %u ms\n", what, ms);
			msleep(ms);
			continue;
		}

		count = *table++;
		buf[0] = cmd;
		for (i = 0; i < count; i++)
			buf[i + 1] = table[i];
		table += count;

		dev_info(&dsi->dev, "%s: %*ph\n", what, count + 1, buf);

		if (mipi_dsi_generic_write(dsi, buf, count + 1) < 0) {
			dev_err(&dsi->dev, "%s: failed to write 0x%02x\n",
				what, cmd);
			return -EIO;
		}
	}

	return 0;
}

static int v168_nt35521_prepare(struct drm_panel *panel)
{
	struct v168_nt35521 *ctx = to_v168_nt35521(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u8 id[2] = { 0 };
	int ret;

	dev_dbg(&dsi->dev, "V168-TRACE prepare begin\n");

	if (ctx->prepared)
		return 0;

	if (ctx->reset_gpio) {
		/* LK pulses reset low for 20 ms, then waits 120 ms. */
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(20);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(120);
	}

	/*
	 * PORT(v168): LK identifies the panel by DCS 0xc5 == 0x5521.
	 *
	 * This read must happen in low-power mode: only then does the host get
	 * LPRX_RD_RDY and complete the transfer.  The MIPI_DSI_MODE_LPM flag
	 * used to be set right *after* this read, so the read went out in HS
	 * mode, the panel never answered, and mtk_dsi_wait_for_irq_done() burned
	 * its full 2 s timeout while the video stream was already stopped by
	 * mtk_dsi_stop() - that was the ~2 s black screen.  The state it left
	 * behind also made the following switch_to_cmd_mode() fail, so the whole
	 * vendor init table was skipped (it only worked because LK had already
	 * initialised the panel).
	 */
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	dev_dbg(&dsi->dev, "V168-TRACE prepare id-read before\n");
	ret = mipi_dsi_dcs_read(dsi, 0xc5, id, sizeof(id));
	if (ret < 0)
		dev_info(&dsi->dev, "panel id (0xc5) not readable: %d\n", ret);
	else
		dev_info(&dsi->dev, "panel id 0xc5 = %02x %02x (LK expects 55 21)\n",
			 id[0], id[1]);

	dev_dbg(&dsi->dev, "V168-TRACE prepare id-read after\n");

	dev_dbg(&dsi->dev, "V168-TRACE prepare table start\n");
	ret = v168_nt35521_run_table(dsi, v168_init_seq, "init");
	if (ret)
		return ret;
	dev_dbg(&dsi->dev, "V168-TRACE prepare table done\n");

	ctx->prepared = true;

	return 0;
}

static int v168_nt35521_unprepare(struct drm_panel *panel)
{
	struct v168_nt35521 *ctx = to_v168_nt35521(panel);

	if (!ctx->prepared)
		return 0;

	v168_nt35521_run_table(ctx->dsi, v168_suspend_seq, "suspend");

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->prepared = false;

	return 0;
}

static int v168_nt35521_panel_enable(struct drm_panel *panel)
{
	return 0;
}

static int v168_nt35521_disable(struct drm_panel *panel)
{
	return 0;
}

/*
 * Derived from the bootloader's LCM parameter block: hback porch 72 / hsync 10
 * / hfront porch 72 => htotal 874, and 38 / 4 / 40 => vtotal 1362.
 */
static const struct drm_display_mode v168_nt35521_mode = {
	.clock = 70400,
	.hdisplay = 720,
	.hsync_start = 720 + 72,
	.hsync_end = 720 + 72 + 10,
	.htotal = 720 + 72 + 10 + 72,
	.vdisplay = 1280,
	.vsync_start = 1280 + 40,
	.vsync_end = 1280 + 40 + 4,
	.vtotal = 1280 + 40 + 4 + 38,
	.width_mm = 65,
	.height_mm = 116,
};

static int v168_nt35521_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &v168_nt35521_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs v168_nt35521_panel_funcs = {
	.prepare = v168_nt35521_prepare,
	.unprepare = v168_nt35521_unprepare,
	.enable = v168_nt35521_panel_enable,
	.disable = v168_nt35521_disable,
	.get_modes = v168_nt35521_get_modes,
};

static int v168_nt35521_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct v168_nt35521 *ctx;
	int ret;

	dev_dbg(dev, "V168-TRACE panel probe begin\n");

	if (!v168_nt35521_enable) {
		dev_info(dev, "NT35521 not probed (enable=1 to bring it up)\n");
		return -ENODEV;
	}

	ctx = devm_drm_panel_alloc(dev, struct v168_nt35521, panel,
				   &v168_nt35521_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	dev_dbg(dev, "V168-TRACE panel alloc ok\n");

	/*
	 * PORT(v168): the NT35521 backlight hangs off the SoC DISP_PWM block
	 * (there is no backlight GPIO), so let the DRM panel core pick it up
	 * through the panel node's "backlight" phandle.  drm_panel_enable()
	 * then turns it on together with the panel instead of leaving the
	 * level the bootloader programmed.
	 */
	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		dev_dbg(dev, "V168-TRACE panel backlight ret=%d\n", ret);
	else
		dev_dbg(dev, "V168-TRACE panel backlight hooked\n");

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	dev_dbg(dev, "V168-TRACE panel gpio ok\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_HSE | MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	drm_panel_add(&ctx->panel);
	dev_dbg(dev, "V168-TRACE panel added, attaching\n");

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach panel\n");
	}

	dev_dbg(dev, "V168-TRACE panel attach ret=%d\n", ret);

	dev_info(dev, "NT35521 720x1280, %u lanes, burst video mode%s\n",
		 dsi->lanes, ctx->reset_gpio ? "" : " (no reset gpio yet)");
	dev_dbg(dev, "V168-TRACE panel probe end\n");

	return 0;
}

static void v168_nt35521_remove(struct mipi_dsi_device *dsi)
{
	struct v168_nt35521 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id v168_nt35521_of_match[] = {
	{ .compatible = "v168,nt35521" },
	{ }
};
MODULE_DEVICE_TABLE(of, v168_nt35521_of_match);

static struct mipi_dsi_driver v168_nt35521_driver = {
	.probe = v168_nt35521_probe,
	.remove = v168_nt35521_remove,
	.driver = {
		.name = "panel-v168-nt35521",
		.of_match_table = v168_nt35521_of_match,
	},
};
module_mipi_dsi_driver(v168_nt35521_driver);

MODULE_AUTHOR("V168 mainline port");
MODULE_DESCRIPTION("V168 (MT6737T) NT35521 720x1280 DSI panel");
MODULE_LICENSE("GPL");
