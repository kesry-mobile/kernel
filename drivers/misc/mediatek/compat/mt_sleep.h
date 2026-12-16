/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: 原厂 SPM sleep 头（base/power/include/spm_v2/mt_spm.h 等）未移植；
 * 这里只保留 gl_kal.c 用到的类型/常量（wakeup reason 调试用）。
 */
#ifndef _MT_SLEEP_H
#define _MT_SLEEP_H

typedef enum {
	WR_NONE = 0,
	WR_UART_BUSY = 1,
	WR_WAKE_SRC = 4,
} wake_reason_t;

#ifndef WAKE_SRC_CONN2AP
#define WAKE_SRC_CONN2AP (1U << 10)
#endif

#endif /* _MT_SLEEP_H */
