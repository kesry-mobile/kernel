// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6735 CONNSYS GNSS receiver
 *
 * The MT6735 GNSS receiver is not a chip of its own: it lives inside the SoC
 * connectivity subsystem (CONNSYS) next to WiFi, Bluetooth and FM.  The AP
 * controls it through the MTK "WMT" service layer and exchanges data with the
 * GNSS firmware over the STP task channel GPS_TASK_INDX, the very same
 * transport Bluetooth and WiFi use on this platform.
 *
 * This driver owns the transport only, and exposes it as a standard GNSS
 * receiver:
 *
 *   open()   powers the GNSS block on (mtk_wcn_wmt_func_on(WMTDRV_TYPE_GPS))
 *            and starts pumping the STP channel into the GNSS core
 *   read()   returns the bytes the GNSS firmware sent, unmodified
 *   write()  pushes bytes to the GNSS firmware
 *   close()  stops the pump and powers the block off again
 *
 * The MTK GNSS firmware protocol (the "MNL" command/response layer that MTK's
 * Android mnld speaks) is deliberately left to userspace, exactly like NMEA
 * parsing is for the serial drivers in this directory.  MTK's own daemon opens
 * "/dev/stpgps"; that path can simply be a symlink to this driver's /dev/gnss0,
 * the file operations are the same (open/read/write/close).
 *
 * Unlike the vendor driver this one does not busy-wait in read(): the STP
 * channel is polled from a workqueue while a client has the device open, so
 * one reader can never stall the CONNSYS transport.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/errno.h>
#include <linux/ktime.h>
#include <linux/gnss.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/workqueue.h>

#include "wmt_stp_exp.h"	/* GPS_TASK_INDX, mtk_wcn_stp_* */
#include "wmt_exp.h"		/* WMTDRV_TYPE_GPS, mtk_wcn_wmt_func_on/off */

#define MTK_GNSS_RX_BUF_SIZE	512
#define MTK_GNSS_POLL_MS	20	/* while frames are arriving */
#define MTK_GNSS_IDLE_POLL_MS	200	/* safety net for a missed callback */
#define MTK_GNSS_MAX_PULL	16	/* per poll, bounds a misbehaving peer */

struct mtk_gnss {
	struct gnss_device *gdev;
	struct delayed_work rx_work;
	bool running;
	/*
	 * The firmware speaks only after userspace has loaded the DSP code,
	 * so the delay until its first frame is worth logging: it is the
	 * measurement that proves the bring-up order is right.
	 */
	ktime_t powered_at;
	bool spoke;
};

/*
 * Only one CONNSYS GNSS receiver exists on this SoC and the STP event callback
 * carries no context, so the live instance is kept here.
 */
static struct mtk_gnss *mtk_gnss_ctx;

/*
 * STP only hands a task's data to a registered consumer: the core asks back
 * "is this task active?" and the answer is no unless somebody registered an
 * event callback for it (mtk_wcn_sys_check_function_status() in stp_exp.c).
 * Registering is therefore what makes the transport deliver the firmware's
 * answers at all; it also lets us stop polling for data that is not there.
 */
static void mtk_gnss_event_cb(void)
{
	struct mtk_gnss *gnss = READ_ONCE(mtk_gnss_ctx);

	if (gnss && READ_ONCE(gnss->running)) {
		if (!gnss->spoke) {
			gnss->spoke = true;
			dev_dbg(&gnss->gdev->dev,
				"firmware spoke %lld ms after power-on\n",
				ktime_ms_delta(ktime_get(), gnss->powered_at));
		}
		schedule_delayed_work(&gnss->rx_work, 0);
	}
}

/*
 * Bring-up trace of the frames exchanged with the GNSS firmware.  Compiled out
 * unless this file is enabled through dynamic debug, which is how every other
 * transport in this tree is traced:
 *
 *   echo 'file mtk-connsys.c +p' > /sys/kernel/debug/dynamic_debug/control
 *
 * so the driver needs no private parameter to turn it on.
 */
#define MTK_GNSS_TRACE_BYTES	64

static void mtk_gnss_trace(struct device *dev, const char *dir,
			   const u8 *buf, size_t len)
{
	dev_dbg(dev, "%s %zu byte(s)\n", dir, len);
	print_hex_dump_debug("gnss: ", DUMP_PREFIX_NONE, 16, 1, buf,
			     min(len, (size_t)MTK_GNSS_TRACE_BYTES), true);
}

/*
 * Move everything the CONNSYS GNSS block has queued for us into the GNSS core.
 * "moved" reports back whether the link was busy, so the caller can poll the
 * STP channel briskly while data is flowing and slowly when it is quiet.
 */
static void mtk_gnss_pull(struct mtk_gnss *gnss, bool *moved)
{
	u8 buf[MTK_GNSS_RX_BUF_SIZE];
	int i, n;

	for (i = 0; i < MTK_GNSS_MAX_PULL; i++) {
		n = mtk_wcn_stp_receive_data(buf, sizeof(buf), GPS_TASK_INDX);
		if (n <= 0)
			break;
		mtk_gnss_trace(&gnss->gdev->dev, "RX", buf, n);
		/*
		 * gnss_insert_raw() reports how much of the chunk the GNSS core
		 * took; zero means nobody is draining it (no reader, or one that
		 * cannot keep up), and anything further would be dropped anyway.
		 */
		if (gnss_insert_raw(gnss->gdev, buf, n) <= 0)
			break;
		*moved = true;
	}
}

static void mtk_gnss_rx_work(struct work_struct *work)
{
	struct mtk_gnss *gnss = container_of(to_delayed_work(work),
					     struct mtk_gnss, rx_work);
	bool moved = false;

	if (!gnss->running)
		return;

	mtk_gnss_pull(gnss, &moved);

	/*
	 * The STP event callback already schedules this work the moment the
	 * firmware hands us a frame, so the timer is only a safety net for a
	 * callback that was missed: poll often while the link is busy and back
	 * off once it is idle, rather than waking up 50 times a second for a
	 * silent receiver.
	 */
	schedule_delayed_work(&gnss->rx_work,
			      msecs_to_jiffies(moved ? MTK_GNSS_POLL_MS :
						       MTK_GNSS_IDLE_POLL_MS));
}

static int mtk_gnss_open(struct gnss_device *gdev)
{
	struct mtk_gnss *gnss = gnss_get_drvdata(gdev);

	if (!mtk_wcn_stp_is_ready()) {
		/*
		 * The connectivity core is brought up asynchronously after boot,
		 * so this is a transient condition rather than a property of the
		 * device: say so (MTK_GNSS_OPEN_RETRY) and let userspace come back.
		 * Powering the block on here would only leave a receiver whose
		 * transport is not there yet.
		 */
		dev_dbg(&gdev->dev, "STP transport is not ready yet\n");
		return -EAGAIN;
	}

	/*
	 * The STP core only hands a task's data to a registered consumer: until
	 * mtk_wcn_stp_register_event_cb() has been called for GPS_TASK_INDX the core
	 * answers "function type = 2 is inactive, so no en-queue to rx" and drops the
	 * frame (mtk_wcn_sys_check_function_status() in stp_exp.c).  The firmware's
	 * answer to the power-on command is the first frame that arrives, so the
	 * consumer must be registered *before* the function is turned on; otherwise
	 * the bring-up is torn in half and the receiver streams NMEA without ever
	 * validating a fix (seen when a userspace daemon opened the device 20 s into
	 * boot).  Roll the registration back if the block does not come up.
	 */
	gnss->running = true;
	WRITE_ONCE(mtk_gnss_ctx, gnss);
	gnss->powered_at = ktime_get();
	gnss->spoke = false;
	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, mtk_gnss_event_cb);

	if (mtk_wcn_wmt_func_on(WMTDRV_TYPE_GPS) == MTK_WCN_BOOL_FALSE) {
		mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
		WRITE_ONCE(mtk_gnss_ctx, NULL);
		gnss->running = false;
		dev_err(&gdev->dev, "failed to power on the CONNSYS GNSS block\n");
		return -EIO;
	}

	dev_info(&gdev->dev, "GNSS block powered on\n");
	schedule_delayed_work(&gnss->rx_work, 0);

	return 0;
}

static void mtk_gnss_close(struct gnss_device *gdev)
{
	struct mtk_gnss *gnss = gnss_get_drvdata(gdev);

	gnss->running = false;
	cancel_delayed_work_sync(&gnss->rx_work);

	mtk_wcn_stp_register_event_cb(GPS_TASK_INDX, NULL);
	WRITE_ONCE(mtk_gnss_ctx, NULL);

	mtk_wcn_wmt_func_off(WMTDRV_TYPE_GPS);

	dev_info(&gdev->dev, "GNSS block powered off\n");
}

static int mtk_gnss_write_raw(struct gnss_device *gdev,
			      const unsigned char *buf, size_t count)
{
	int ret;

	mtk_gnss_trace(&gdev->dev, "TX", buf, count);

	ret = mtk_wcn_stp_send_data((PUINT8)buf, (UINT32)count, GPS_TASK_INDX);
	if (ret < 0)
		return ret;

	return count;
}

static const struct gnss_operations mtk_gnss_ops = {
	.open		= mtk_gnss_open,
	.close		= mtk_gnss_close,
	.write_raw	= mtk_gnss_write_raw,
};

static int mtk_gnss_probe(struct platform_device *pdev)
{
	struct mtk_gnss *gnss;
	struct gnss_device *gdev;
	int ret;

	gnss = devm_kzalloc(&pdev->dev, sizeof(*gnss), GFP_KERNEL);
	if (!gnss)
		return -ENOMEM;

	INIT_DELAYED_WORK(&gnss->rx_work, mtk_gnss_rx_work);

	gdev = gnss_allocate_device(&pdev->dev);
	if (!gdev)
		return -ENOMEM;

	gdev->ops = &mtk_gnss_ops;
	gdev->type = GNSS_TYPE_MTK;
	gnss_set_drvdata(gdev, gnss);
	gnss->gdev = gdev;

	ret = gnss_register_device(gdev);
	if (ret) {
		gnss_put_device(gdev);
		return ret;
	}

	platform_set_drvdata(pdev, gnss);
	dev_info(&pdev->dev, "registered %s receiver\n", dev_name(&gdev->dev));

	return 0;
}

static void mtk_gnss_remove(struct platform_device *pdev)
{
	struct mtk_gnss *gnss = platform_get_drvdata(pdev);

	/* the receiver has to be powered down before its driver goes away */
	if (READ_ONCE(gnss->running))
		mtk_gnss_close(gnss->gdev);

	gnss_deregister_device(gnss->gdev);
	gnss_put_device(gnss->gdev);
}

static const struct of_device_id mtk_gnss_of_match[] = {
	{ .compatible = "mediatek,mt6735-gnss" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_gnss_of_match);

static struct platform_driver mtk_gnss_driver = {
	.probe		= mtk_gnss_probe,
	.remove		= mtk_gnss_remove,
	.driver		= {
		.name		= "mtk-connsys-gnss",
		.of_match_table	= mtk_gnss_of_match,
	},
};
module_platform_driver(mtk_gnss_driver);

MODULE_AUTHOR("V168 mainline port");
MODULE_DESCRIPTION("MediaTek MT6735 CONNSYS (SoC combo) GNSS receiver");
MODULE_LICENSE("GPL v2");
