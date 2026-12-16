/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: 原厂 MTK 3.18 驱动用到的、主线 7.3.9 已移除/改签名的内核接口兼容层。
 * 由 connectivity/Makefile 与 btif/Makefile 用 `-include` 强制包含。
 * 只放「主线缺失、改调用点代价大」的接口；能在调用点按主线改的都在源码里改了。
 */
#ifndef _WMT_COMPAT_H
#define _WMT_COMPAT_H

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/timer.h>
#include <linux/sched/debug.h>
#include <linux/pinctrl/consumer.h>
#include <linux/sched/clock.h>
#include <linux/nl80211.h>
#include <linux/mmc/card.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/dma-mapping.h>

/* struct timeval / do_gettimeofday：主线内核态只保留 timespec64 */
struct timeval {
	long tv_sec;
	long tv_usec;
};

static inline void do_gettimeofday(struct timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / 1000;
}

/* strncpy()/strnicmp()：主线已从 include/linux/string.h 移除（改用 strscpy/strncasecmp），
 * 原厂 3.18 代码仍在用（btif、wlan gen2 等）。
 */
static inline char *strncpy(char *dest, const char *src, size_t count)
{
	char *tmp = dest;

	while (count) {
		if ((*tmp = *src) != 0)
			src++;
		tmp++;
		count--;
	}
	return dest;
}

#ifndef strnicmp
#define strnicmp strncasecmp
#endif

/* 主线 7.3.9 的 timer API 改名：from_timer -> timer_container_of，
 * del_timer/del_timer_sync -> timer_delete/timer_delete_sync。
 */
#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif
#ifndef del_timer
#define del_timer(timer) timer_delete(timer)
#endif
#ifndef del_timer_sync
#define del_timer_sync(timer) timer_delete_sync(timer)
#endif

/* 主线 sinfo->filled 用 enum nl80211_sta_info 位图（BIT_ULL），原厂用 STATION_INFO_* 宏 */
#ifndef STATION_INFO_TX_BITRATE
#define STATION_INFO_TX_BITRATE		BIT_ULL(NL80211_STA_INFO_TX_BITRATE)
#define STATION_INFO_SIGNAL		BIT_ULL(NL80211_STA_INFO_SIGNAL)
#define STATION_INFO_TX_PACKETS		BIT_ULL(NL80211_STA_INFO_TX_PACKETS)
#define STATION_INFO_TX_FAILED		BIT_ULL(NL80211_STA_INFO_TX_FAILED)
#define STATION_INFO_INACTIVE_TIME	BIT_ULL(NL80211_STA_INFO_INACTIVE_TIME)
#define STATION_INFO_ASSOC_REQ_IES	BIT_ULL(NL80211_STA_INFO_ASSOC_REQ_IES)
#endif

/* 主线 cfg80211 用 enum nl80211_band（NL80211_BAND_*）；原厂 gen2 代码用 IEEE80211_BAND_* */
#ifndef IEEE80211_BAND_2GHZ
#define IEEE80211_BAND_2GHZ NL80211_BAND_2GHZ
#define IEEE80211_BAND_5GHZ NL80211_BAND_5GHZ
#define IEEE80211_BAND_60GHZ NL80211_BAND_60GHZ
#define IEEE80211_NUM_BANDS NUM_NL80211_BANDS
#endif

/* 主线 mmc_card_removed() 只在 drivers/mmc/core/card.h 内部；hif_sdio 用，等价展开 */
#ifndef MMC_CARD_REMOVED
#define MMC_CARD_REMOVED (1 << 4)
#endif
#ifndef mmc_card_removed
#define mmc_card_removed(c) ((c) && ((c)->state & MMC_CARD_REMOVED))
#endif

/* 主线 fb.h 已无 FB_EVENT_BLANK（fb blank 通知走别的机制）；原厂 wmt_dev.c 用它做
 * 亮灭屏回调，兼容层给个旧值，实际主线不会发该事件（回调不触发，仅保证编译）。
 */
#ifndef FB_EVENT_BLANK
#define FB_EVENT_BLANK 0x09
#endif

/* MODULE_SUPPORTED_DEVICE() 主线已移除（module.h 里不再定义） */
#ifndef MODULE_SUPPORTED_DEVICE
#define MODULE_SUPPORTED_DEVICE(name)
#endif

/* dma_zalloc_coherent 已并入 dma_alloc_coherent（后者返回的内存已清零） */
#define dma_zalloc_coherent(dev, size, handle, flag) \
	dma_alloc_coherent(dev, size, handle, flag)

/* class_create() 主线只接受 name 一个参数；原厂代码都是 class_create(THIS_MODULE, name) */
#define class_create(owner, name) class_create(name)

/* set_fs()/get_fs() 在 5.10 被移除：kernel_read/write 现在直接接受内核指针 */
typedef int mm_segment_t;
#ifndef KERNEL_DS
#define KERNEL_DS 0
#endif
#define get_fs() ((mm_segment_t)0)
#define get_ds() ((mm_segment_t)0)
#define set_fs(x) do { (void)(x); } while (0)

#endif /* _WMT_COMPAT_H */
