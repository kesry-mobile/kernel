/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MTK_CLKBUF_CTL_H__
#define __MTK_CLKBUF_CTL_H__
#include <linux/types.h>
#include <linux/mutex.h>

extern struct mutex clk_buf_ctrl_lock;
typedef enum {
	CLK_BUF_SW_DISABLE = 0,
	CLK_BUF_SW_ENABLE  = 1,
} CLK_BUF_SWCTRL_STATUS_T;
extern void clk_buf_set_by_flightmode(bool enable);
extern bool is_clk_buf_from_pmic(void);
extern void clk_buf_get_swctrl_status(CLK_BUF_SWCTRL_STATUS_T *status);
extern void clk_buf_get_rf_drv_curr(void *rf_drv_curr);
extern void clk_buf_save_afc_val(unsigned int afcdac);
#endif
