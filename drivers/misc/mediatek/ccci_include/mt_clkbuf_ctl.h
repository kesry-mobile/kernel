/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MTK_CLKBUF_CTL_H__
#define __MTK_CLKBUF_CTL_H__
#include <linux/types.h>
extern void clk_buf_set_by_flightmode(bool enable);
extern bool is_clk_buf_from_pmic(void);
extern void clk_buf_get_swctrl_status(void *swctrl_status);
extern void clk_buf_get_rf_drv_curr(void *rf_drv_curr);
extern void clk_buf_save_afc_val(unsigned int afcdac);
#endif
