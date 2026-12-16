/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: 原厂 clkbuf（时钟缓冲）驱动未移植到主线；consys 上电时的
 * clk_buf_ctrl(CLK_BUF_CONN, on) 先做 no-op 兼容（后续接 pinctrl/clock 或 clkbuf 驱动）。
 */
#ifndef _MT_CLKBUF_CTL_H
#define _MT_CLKBUF_CTL_H

#include <linux/types.h>

enum clk_buf_id {
	CLK_BUF_NONE = 0,
	CLK_BUF_CONN = 1,
	CLK_BUF_MSDC = 2,
};

static inline bool clk_buf_ctrl(enum clk_buf_id id, bool onoff)
{
	(void)id;
	(void)onoff;
	return true;
}

#endif /* _MT_CLKBUF_CTL_H */
