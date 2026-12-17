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

/*
 * EMI MPU：区域保护由 preloader/LK 配好，主线不再改。
 * 实现放在 drivers/misc/mediatek/compat/wmt_compat_stubs.c（WMT 移植时已经
 * 提供同名 no-op），这里不再重复定义，否则链接报 multiple definition。
 */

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

/* ---- ADC（auxadc）未移植：RPC 里的模数查询返回 0 ---- */
int IMM_get_adc_channel_num(char *channel_name, int len)
{
	return 0;
}
int IMM_GetOneChannelValue(int dwChannel, int data[4], int *rawdata)
{
	if (rawdata)
		*rawdata = 0;
	return 0;
}

/* ---- 内存布局：V168 2 GiB DRAM，物理基址 0x40000000 ---- */
phys_addr_t get_phys_offset(void)
{
	return 0x40000000;
}
phys_addr_t get_max_DRAM_size(void)
{
	return 0x80000000;
}

/* ---- vendor 的 IRQ 状态打印接口，没有对应实现 ---- */
void mt_irq_dump_status(int irq)
{
	pr_debug("[ccci] mt_irq_dump_status(%d) skipped\n", irq);
}

/*
 * ---- ccmni（AP<->MD 数据网卡）驱动尚未移植 ----
 * port_net.c 直接调用 ccmni_ops 的函数指针；这里给一个安全的占位实现：
 * init 成功但不创建 netdev，rx 回调直接释放 skb，get_ch 返回一个静态通道，
 * 其余回调为空操作。等 ccmni 移植进来后删掉这段。
 */
#include "ccmni.h"

static struct ccmni_ch ccmni_stub_ch;
static int ccmni_stub_init(int md_id, ccmni_ccci_ops_t *ccci_info)
{
	return 0;
}
static int ccmni_stub_rx_callback(int md_id, int ccmni_idx, struct sk_buff *skb, void *priv_data)
{
	if (skb)
		kfree_skb(skb);
	return 0;
}
static void ccmni_stub_md_state_callback(int md_id, int ccmni_idx, MD_STATE state, int is_ack)
{
}
static void ccmni_stub_exit(int md_id)
{
}
static void ccmni_stub_dump(int md_id, int ccmni_idx, unsigned int flag)
{
}
static void ccmni_stub_dump_rx_status(int md_id, int ccmni_idx, unsigned long long *status)
{
}
static struct ccmni_ch *ccmni_stub_get_ch(int md_id, int ccmni_idx)
{
	return &ccmni_stub_ch;
}
static int ccmni_stub_is_ack_skb(int md_id, struct sk_buff *skb)
{
	return 0;
}

struct ccmni_dev_ops ccmni_ops = {
	.skb_alloc_size = 0,
	.init = ccmni_stub_init,
	.rx_callback = ccmni_stub_rx_callback,
	.md_state_callback = ccmni_stub_md_state_callback,
	.exit = ccmni_stub_exit,
	.dump = ccmni_stub_dump,
	.dump_rx_status = ccmni_stub_dump_rx_status,
	.get_ch = ccmni_stub_get_ch,
	.is_ack_skb = ccmni_stub_is_ack_skb,
};
