// SPDX-License-Identifier: GPL-2.0
/*
 * ccci_platform_stubs.c - MTK BSP functions the vendor ECCCI/ccci_util code
 * calls that have no mainline counterpart on V168 (MT6737T/MT6735).
 *
 * 每一项都注明 vendor 那边原本做什么、为什么这里可以是 no-op/固定值。
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/types.h>
#include <mt-plat/mt_boot_common.h>
#include <mt-plat/env.h>
#include <mt-plat/aee.h>
#include <mt-plat/hw_watchpoint.h>
#include <mt-plat/upmu_common.h>
#include <mach/emi_mpu.h>
#include <mach/mt_pbm.h>
#include <linux/mutex.h>

/* ---- 启动模式：V168 只有 normal boot（没有 META/ADVMETA/factory 模式） ---- */
static enum boot_mode_t ccci_boot_mode = NORMAL_BOOT;

enum boot_mode_t get_boot_mode(void)
{
	return ccci_boot_mode;
}
bool is_meta_mode(void)
{
	return false;
}
bool is_advanced_meta_mode(void)
{
	return false;
}
void set_boot_mode(unsigned int bm)
{
	ccci_boot_mode = bm;
}

/* ---- AEE：没有 aee 驱动，只打日志（modem 异常时保留一行提示） ---- */
void aed_md_exception_api(const int *log, int log_size, const int *phy, int phy_size,
			  const char *detail, const int db_opt)
{
	pr_err("[ccci] MD exception: log=%p/%d phy=%p/%d detail=%s db_opt=%d\n",
	       log, log_size, phy, phy_size, detail ? detail : "(null)", db_opt);
}

/* ---- EMI MPU：区域保护由 preloader/LK 配好，主线不再改 ---- */
int emi_mpu_set_region_protection(unsigned int start_addr, unsigned int end_addr,
				  int region, unsigned int access_permission)
{
	pr_debug("[ccci] emi_mpu_set_region_protection(0x%x..0x%x, %d, 0x%x) skipped\n",
		 start_addr, end_addr, region, access_permission);
	return 0;
}

/* ---- PBM：没有 power budget manager 驱动，唤醒/休眠通知忽略 ---- */
void kicker_pbm_by_md(enum md_id id, bool status)
{
	pr_debug("[ccci] kicker_pbm_by_md(%d, %d) skipped\n", id, status);
}
void init_md_section_level(enum pbm_kicker kicker)
{
	pr_debug("[ccci] init_md_section_level(%d) skipped\n", kicker);
}

/* ---- 低电量通知：没有 PMIC/battery 驱动，注册为空操作 ---- */
void register_low_battery_notify(void (*cb)(LOW_BATTERY_LEVEL), LOW_BATTERY_PRIO prio)
{
	pr_debug("[ccci] register_low_battery_notify(prio=%d) skipped\n", prio);
}
void register_battery_percent_notify(void (*cb)(BATTERY_PERCENT_LEVEL),
				     BATTERY_PERCENT_PRIO prio)
{
	pr_debug("[ccci] register_battery_percent_notify(prio=%d) skipped\n", prio);
}

/* ---- PMIC 寄存器：没有 pwrap/PMIC 驱动，配置为空操作 ---- */
unsigned int pmic_config_interface(unsigned int RegNum, unsigned int val,
				   unsigned int MASK, unsigned int SHIFT)
{
	pr_debug("[ccci] pmic_config_interface(0x%x, 0x%x, 0x%x, %d) skipped\n",
		 RegNum, val, MASK, SHIFT);
	return 0;
}

/* ---- 硬件 watchpoint：没有对应驱动，返回失败 ---- */
int add_hw_watchpoint(struct wp_event *wp_event)
{
	return -1;
}
int del_hw_watchpoint(struct wp_event *wp_event)
{
	return -1;
}
void reset_watchpoint(void)
{
}

/* ---- meta 环境：没有 META 模式，读写都是空操作 ---- */
int set_env(char *name, char *value)
{
	return 0;
}
char *get_env(const char *name)
{
	return NULL;
}

/* ---- 26MHz 时钟缓冲控制（RPC 用）：没有驱动，空操作 ---- */
void clk_buf_set_by_flightmode(bool enable)
{
}
bool is_clk_buf_from_pmic(void)
{
	return false;
}
void clk_buf_get_swctrl_status(void *swctrl_status)
{
}
void clk_buf_get_rf_drv_curr(void *rf_drv_curr)
{
}
void clk_buf_save_afc_val(unsigned int afcdac)
{
}

/* vendor 的 26MHz 时钟缓冲驱动里的锁；替身实现只用它做互斥，实际不操作时钟 */
DEFINE_MUTEX(clk_buf_ctrl_lock);
