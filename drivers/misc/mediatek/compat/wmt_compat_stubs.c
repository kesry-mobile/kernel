// SPDX-License-Identifier: GPL-2.0-only
/*
 * V168: 原厂 3.18 平台 API 的主线兼容 stub。
 *
 * 这些符号在原厂内核里由 drivers/misc/mediatek/{aee,pmic,emi,hps...} 提供，
 * 主线尚未移植，但搬入的 WMT/consys/WLAN 驱动会调用它们。这里给最小实现保证
 * 链接通过 + 启动不崩，具体行为等对应平台驱动移植后再替换：
 *   - pmic_set_register_value：原厂 PMIC（MT6328）寄存器写；stub 不真正上电
 *     （P0 缺口，实机需要 bootloader 已打开 vcn18/vcn33，或后续补 pwrap+MT6328）
 *   - emi_mpu_set_region_protection：EMI MPU 区域保护；stub 不设保护
 *   - aee_*：AEE 异常上报；stub 只打印
 *   - hps_set_cpu_num_base：HotPlug Strategy CPU 数设置；stub 返回 0
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/printk.h>

#include <mt-plat/aee.h>
#include <mt-plat/mt_hotplug_strategy.h>
#include <mt-plat/upmu_common.h>
#include <mach/emi_mpu.h>

void aee_kernel_dal_api(const char *file, const int line, const char *msg)
{
	pr_info("WMT-AEE: %s:%d %s\n", file ? file : "?", line,
		msg ? msg : "");
}

void aee_kernel_warning_api(const char *file, const int line,
			    const int db_opt, const char *module,
			    const char *msg, ...)
{
	pr_info("WMT-AEE(warn): %s:%d module=%s %s\n", file ? file : "?",
		line, module ? module : "", msg ? msg : "");
}

void aee_kernel_reminding_api(const char *file, const int line,
			      const int db_opt, const char *module,
			      const char *msg, ...)
{
	pr_info("WMT-AEE(remind): %s:%d module=%s %s\n", file ? file : "?",
		line, module ? module : "", msg ? msg : "");
}

void aed_combo_exception_api(const int *log, int log_size, const int *phy,
			     int phy_size, const char *detail, const int db_opt)
{
	pr_info("WMT-AEE(combo): log_size=%d phy_size=%d detail=%s\n",
		log_size, phy_size, detail ? detail : "");
}

int hps_set_cpu_num_base(enum hps_base_type_e type, unsigned int little_cpu,
			 unsigned int big_cpu)
{
	return 0;
}

unsigned short pmic_set_register_value(PMU_FLAGS_LIST_ENUM flagname,
				       unsigned int val)
{
	static atomic_t n = ATOMIC_INIT(0);

	/* 实机调试：把原厂驱动想写的 PMIC 寄存器打出来（前 32 次），
	 * 方便对照原机 LDO 上电序列；本身不写 PMIC（见 5-wmt-port.md）。
	 */
	if (atomic_inc_return(&n) <= 32)
		pr_info("WMT-PMIC(stub): flagname=%d val=0x%x\n", (int)flagname, val);
	return 0;
}

int emi_mpu_set_region_protection(unsigned int start_addr,
				  unsigned int end_addr, int region,
				  unsigned int access_permission)
{
	return 0;
}
