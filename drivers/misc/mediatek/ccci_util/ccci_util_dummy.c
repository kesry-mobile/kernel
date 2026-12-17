// SPDX-License-Identifier: GPL-2.0
/*
 * ccci_util_dummy.c - 原厂 CCCI 的“占位”实现。
 *
 * 原厂把这批函数写成 __weak：没有 eccci 驱动（或没有 BSP 实现）时由它们兜底。
 * 在主线 7.3.9 的 arm64 PIE 链接里，弱定义会让 ld 生成 PLT 项，触发
 * vmlinux.lds.S 的 "Unexpected GOT/PLT entries detected" 断言，所以这里
 * 去掉了 __weak，并且只保留**没有强定义**的那几个函数；
 * 已经有强实现的（ccci_power_off、exec_ccci_kern_func_by_md_id、
 * get_modem_is_enabled、register_ccci_sys_call_back、ccci_get_md_boot_count、
 * ccci_get_ap_platform、is_clk_buf_from_pmic、clk_buf_*）不再在这里重复定义。
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/skbuff.h>

bool spm_is_md1_sleep(void)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}

void spm_ap_mdsrc_req(u8 lock)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
}

int switch_sim_mode(int id, char *buf, unsigned int len)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}

unsigned int get_sim_switch_type(void)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}

unsigned int mt_irq_get_pending(unsigned int irq)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}

int rawbulk_push_upstream_buffer(int transfer_id, const void *buffer,
		unsigned int length)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}

int mbim_start_xmit(struct sk_buff *skb, int ifid)
{
	pr_debug("[ccci/dummy] %s is not supported!\n", __func__);
	return 0;
}
