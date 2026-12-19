// SPDX-License-Identifier: GPL-2.0
/*
 * MT6735 (V168) mcusys / 多核支持层  ——  正向移植自厂商 BSP
 *
 * PORT(新写文件): 参考实现全部来自
 *   LineageOS/android_kernel_cyanogen_mt6735 @ cm-14.1 (完整 MT6735 ALPS BSP)
 *     base/power/mt6735/mt-smp.c
 *         mt_smp_init_cpus(): mcusys_smc_write(MP0_AXI_CONFIG, readl(MP0_AXI_CONFIG) & ~ACINACTM)
 *                             CCI400_SI4_SNOOP_CONTROL |= SNOOP_REQ|DVM_MSG_REQ（MT6735 无 CCI，实测该地址恒 0）
 *         mt_smp_prepare_cpus(): 写 MP0_MISC_CONFIG3 强制 AArch32 —— 本机实测二次核已是 AArch64
 *     base/power/mt6735/mt_psci.c
 *         mt_psci_cpu_boot(): cpu_psci_ops.cpu_boot(cpu) 之后 spm_mtcmos_ctrl_cpu(cpu, POWER_ON, 1)
 *     base/power/mt6735/mt_spm_mtcmos.c / mt_spm.h / mt_spm_mtcmos_internal.h
 *         CPUx MTCMOS 上电/下电序列与位定义
 *     include/mt-plat/mt6735/include/mach/mt_secure_api.h
 *         MTK_SIP_KERNEL_MCUSYS_WRITE(0x82000201) —— 本机实测 TEE 返回 -4(PERMISSION_DENY)，
 *         但**直接写 MCUCFG 有效**（与厂商 arm64 分支 mcusys_smc_write = mt_reg_sync_writel 一致）
 *   厂商 DTS: mcucfg@10200000、sleep@10006000；上游 LK mt_reg_base.h 交叉核对一致
 *
 * 物理地址：MCUCFG 0x10200000 / SPM 0x10006000 / INFRACFG_AO 0x10001000
 *
 * 安全设计（远程无人可碰手机的场景）
 *   1) 清 ACINACTM 的唯一正确落点是 .cpu_prepare —— arch/arm64/kernel/smp.c 的
 *      smp_prepare_cpus() 会在 smp_init() 之前对每个二次核调用它。
 *      ★ 不要只挂在 arch_initcall：initcall 等级是 …/arch/subsys/…，而 kernel_init_freeable()
 *      的顺序是 smp_prepare_cpus() -> do_pre_smp_initcalls() -> smp_init() -> do_basic_setup()，
 *      **arch_initcall 其实晚于 smp_init**；挂在那里 + 开机自动上核 = k85/k86 的挂法。
 *      arch_initcall 那份保留为普查与兜底（nosmp / 只上 CPU0 等场景）。
 *   2) cpu_ops 只有在"模式位为 AArch64 且 ACINACTM 已清"时才真正释放核，否则返回 -ENOSYS，
 *      内核会打印 "failed to enable" 并继续单核运行，不会挂
 *   3) 所有硬件等待都用 readl_poll_timeout_atomic（带超时，绝不自旋死等）
 *   4) 两个镜像变体：
 *      - "-all"（默认推荐）：cmdline 不带 maxcpus → 内核在 smp_init() 里自动释放 CPU1-3，
 *        开机即四核（.cpu_prepare 已先清过 ACINACTM，故安全）；
 *      - "-max1"（保守回退）：cmdline maxcpus=1 → 开机只上 CPU0，二次核用
 *        `echo 1 > /sys/devices/system/cpu/cpuN/online` 上，这一步发生在用户态、日志全可捕获
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/cpu.h>
#include <asm/cpu_ops.h>

/* arm64 标准 PSCI cpu_ops —— 厂商 mt_psci.c 就是复用它的 cpu_boot */
extern const struct cpu_operations cpu_psci_ops;

#define V168_TAG "v168-smp"

/* ---- 物理基址 ---- */
#define V168_MCUCFG_PA		0x10200000
#define V168_SPM_PA		0x10006000
#define V168_INFRACFG_AO_PA	0x10001000

/* ---- MCUCFG (厂商 hotplug.h) ---- */
#define MP0_AXI_CONFIG		0x02C		/* ACINACTM = bit4 */
#define MP0_MISC_CONFIG3	0x03C		/* AA64nAA32: bit12=CPU0 bit13=CPU1 bit14=CPU2 bit15=CPU3, 1=AA64 */
#define MP1_MISC_CONFIG3	0x23C
#define ACINACTM		(1U << 4)

/* ---- SPM (厂商 mt_spm.h) ---- */
#define SPM_POWERON_CONFIG_SET	0x000
#define SPM_CA7_CPU0_PWR_CON	0x200
#define SPM_CA7_CPU1_PWR_CON	0x218
#define SPM_CA7_CPU2_PWR_CON	0x21c
#define SPM_CA7_CPU3_PWR_CON	0x220
#define SPM_CA7_CPU0_L1_PDN	0x25c
#define SPM_CA7_CPU1_L1_PDN	0x264
#define SPM_CA7_CPU2_L1_PDN	0x26c
#define SPM_CA7_CPU3_L1_PDN	0x274
#define SPM_PWR_STATUS		0x60c
#define SPM_PWR_STATUS_2ND	0x610
#define SPM_SLEEP_TIMER_STA	0x720
#define SPM_PROJECT_CODE	0xb16

/* SPM PWR_STATUS 位（厂商 mt_spm_mtcmos_internal.h） */
#define CA7_CPU3		(1U << 10)
#define CA7_CPU2		(1U << 11)
#define CA7_CPU1		(1U << 12)
#define CA7_CPU0		(1U << 13)
#define CA7_CPUTOP		(1U << 9)

/* SPM_CA7_CPUx_PWR_CON 位 */
#define PWR_RST_B		(1U << 0)
#define PWR_ISO			(1U << 1)
#define PWR_ON			(1U << 2)
#define PWR_ON_2ND		(1U << 3)
#define PWR_CLK_DIS		(1U << 4)
#define SRAM_CKISO		(1U << 5)
#define SRAM_ISOINT_B		(1U << 6)

/* SPM_CA7_CPUx_L1_PDN 位 */
#define L1_PDN			(1U << 0)
#define L1_PDN_ACK		(1U << 8)

/* ---- INFRACFG_AO ---- */
#define BOOTROM_BOOT_ADDR	0x800
#define BOOTROM_SEC_CTRL	0x804

/* ---- SiP ---- */
#define MTK_SIP_KERNEL_MCUSYS_WRITE		0x82000201ULL
#define MTK_SIP_KERNEL_MCUSYS_ACCESS_COUNT	0x82000202ULL
#define MTK_SIP_BOGUS_TEST			0x820002f0ULL

/* 等待上限（微秒） */
#define V168_WAIT_US	20000

static void __iomem *mcucfg, *spm, *infracfg;
static bool v168_smp_ready;		/* 前置条件全部满足才允许释放核 */
static bool v168_hw_prepared;		/* 清 ACINACTM / 判定只做一次（幂等） */

/* 每核的 SPM 寄存器与状态位 */
struct v168_cpu_spm {
	u32 pwr_con;
	u32 l1_pdn;
	u32 status_bit;
};

static const struct v168_cpu_spm v168_spm[4] = {
	{ SPM_CA7_CPU0_PWR_CON, SPM_CA7_CPU0_L1_PDN, CA7_CPU0 },
	{ SPM_CA7_CPU1_PWR_CON, SPM_CA7_CPU1_L1_PDN, CA7_CPU1 },
	{ SPM_CA7_CPU2_PWR_CON, SPM_CA7_CPU2_L1_PDN, CA7_CPU2 },
	{ SPM_CA7_CPU3_PWR_CON, SPM_CA7_CPU3_L1_PDN, CA7_CPU3 },
};

static noinline s64 v168_sip_smc(u64 id, u64 a0, u64 a1, u64 a2)
{
	register u64 x0 asm("x0") = id;
	register u64 x1 asm("x1") = a0;
	register u64 x2 asm("x2") = a1;
	register u64 x3 asm("x3") = a2;

	asm volatile ("smc #0\n"
		      : "+r" (x0)
		      : "r" (x1), "r" (x2), "r" (x3)
		      : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
			"x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return (s64)x0;
}

/* ------------------------------------------------------------------ */
/* 寄存器映射（幂等）                                                   */
/* ------------------------------------------------------------------ */
static bool v168_map_regs(void)
{
	if (mcucfg)
		return true;

	mcucfg = ioremap(V168_MCUCFG_PA, 0x1000);
	spm = ioremap(V168_SPM_PA, 0x1000);
	infracfg = ioremap(V168_INFRACFG_AO_PA, 0x1000);
	if (!mcucfg || !spm || !infracfg) {
		pr_err(V168_TAG ": ioremap failed (mcucfg=%p spm=%p infracfg=%p)\n",
		       mcucfg, spm, infracfg);
		return false;
	}
	return true;
}

/*
 * ★ 关键前置条件：清 ACINACTM + 判定能否释放二次核（幂等，只做一次）
 *
 * 【顺序生死攸关】
 *   initcall 等级表是 pure/core/postcore/arch/subsys/fs/device/late，而
 *   kernel_init_freeable() 的调用顺序是：
 *       smp_prepare_cpus() -> do_pre_smp_initcalls() -> lockup_detector_init()
 *       -> smp_init() -> do_basic_setup()
 *   → **arch_initcall 晚于 smp_init()**（init/main.c、initcall_level_names[] 可查）。
 *   所以如果清 ACINACTM 只挂在 arch_initcall，而 cmdline 又允许内核开机自动释放
 *   二次核，释放发生时 ACINACTM 还是 1（LK 每次启动都置 1）→ AXI 不一致 →
 *   缓存不一致 → 秒挂（Round 35 的 k85/k86 就是这个症状）。
 *   正确落点 = .cpu_prepare：arch/arm64/kernel/smp.c 的 smp_prepare_cpus() 会在
 *   smp_init() 之前对每个二次核调用它。arch_initcall 那份保留为普查 + 兜底。
 */
static void v168_smp_hw_prepare(void)
{
	u32 axi, misc3;

	if (v168_hw_prepared)
		return;
	v168_hw_prepared = true;

	if (!v168_map_regs()) {
		pr_err(V168_TAG ": 寄存器映射失败 -> 不允许释放二次核\n");
		return;
	}

	axi = readl(mcucfg + MP0_AXI_CONFIG);
	pr_info(V168_TAG ": 清 ACINACTM: %08x -> ", axi);
	writel(axi & ~ACINACTM, mcucfg + MP0_AXI_CONFIG);
	axi = readl(mcucfg + MP0_AXI_CONFIG);
	pr_info(V168_TAG "%08x (ACINACTM=%d)\n", axi, !!(axi & ACINACTM));

	misc3 = readl(mcucfg + MP0_MISC_CONFIG3);
	if (!(axi & ACINACTM) && ((misc3 >> 13) & 0x7) == 0x7) {
		v168_smp_ready = true;
		pr_info(V168_TAG ": 前置条件满足(ACINACTM=0, CPU1-3=AArch64) -> 允许释放二次核\n");
	} else {
		pr_info(V168_TAG ": 前置条件不满足 -> cpu_boot 将拒绝释放(单核安全运行)\n");
	}
}

/* ------------------------------------------------------------------ */
/* 启动探针：只读普查（arch_initcall；注意它晚于 smp_init，故只做打印）  */
/* ------------------------------------------------------------------ */
static int __init v168_mcu_probe(void)
{
	u32 axi, misc3, pwr, pwr2, cfgset;
	s64 cnt0, cnt1, bogus, wret;

	pr_info(V168_TAG ": ===== MT6735 mcusys 探针（普查；注意 arch_initcall 晚于 smp_init）=====\n");

	if (!of_machine_is_compatible("mediatek,mt6735") &&
	    !of_machine_is_compatible("mediatei,mt6735") &&
	    !of_machine_is_compatible("mediatek,mt6735t")) {
		pr_info(V168_TAG ": machine 不是 mt6735, 跳过\n");
		return 0;
	}

	if (!v168_map_regs())
		return -ENOMEM;

	axi = readl(mcucfg + MP0_AXI_CONFIG);
	misc3 = readl(mcucfg + MP0_MISC_CONFIG3);
	pr_info(V168_TAG ": MCUCFG MP0_AXI_CONFIG=%08x (ACINACTM=%d) MP0_MISC_CONFIG3=%08x AA64nAA32[15:12]=%x\n",
		axi, !!(axi & ACINACTM), misc3, (misc3 >> 12) & 0xf);
	pr_info(V168_TAG ": MCUCFG MP1_MISC_CONFIG3=%08x AA64nAA32[15:12]=%x\n",
		readl(mcucfg + MP1_MISC_CONFIG3), (readl(mcucfg + MP1_MISC_CONFIG3) >> 12) & 0xf);

	pwr = readl(spm + SPM_PWR_STATUS);
	pwr2 = readl(spm + SPM_PWR_STATUS_2ND);
	cfgset = readl(spm + SPM_POWERON_CONFIG_SET);
	pr_info(V168_TAG ": SPM PWR_STATUS=%08x PWR_STATUS_2ND=%08x SLEEP_TIMER_STA=%08x POWERON_CONFIG_SET=%08x\n",
		pwr, pwr2, readl(spm + SPM_SLEEP_TIMER_STA), cfgset);
	pr_info(V168_TAG ": SPM 上电状态 CPU0=%d CPU1=%d CPU2=%d CPU3=%d CPUTOP=%d (bit13/12/11/10/9)\n",
		!!(pwr & CA7_CPU0), !!(pwr & CA7_CPU1), !!(pwr & CA7_CPU2),
		!!(pwr & CA7_CPU3), !!(pwr & CA7_CPUTOP));
	pr_info(V168_TAG ": SPM PWR_CON CPU0=%08x CPU1=%08x CPU2=%08x CPU3=%08x L1_PDN CPU0=%08x CPU1=%08x CPU2=%08x CPU3=%08x\n",
		readl(spm + SPM_CA7_CPU0_PWR_CON), readl(spm + SPM_CA7_CPU1_PWR_CON),
		readl(spm + SPM_CA7_CPU2_PWR_CON), readl(spm + SPM_CA7_CPU3_PWR_CON),
		readl(spm + SPM_CA7_CPU0_L1_PDN), readl(spm + SPM_CA7_CPU1_L1_PDN),
		readl(spm + SPM_CA7_CPU2_L1_PDN), readl(spm + SPM_CA7_CPU3_L1_PDN));
	pr_info(V168_TAG ": INFRACFG_AO BOOTROM_BOOT_ADDR=%08x BOOTROM_SEC_CTRL=%08x\n",
		readl(infracfg + BOOTROM_BOOT_ADDR), readl(infracfg + BOOTROM_SEC_CTRL));

	/* SiP 能力（记录用；实测 TEE 拒写 mcusys，直接写才有效） */
	cnt0 = v168_sip_smc(MTK_SIP_KERNEL_MCUSYS_ACCESS_COUNT, 0, 0, 0);
	bogus = v168_sip_smc(MTK_SIP_BOGUS_TEST, 0, 0, 0);
	wret = v168_sip_smc(MTK_SIP_KERNEL_MCUSYS_WRITE,
			    V168_MCUCFG_PA + MP0_MISC_CONFIG3, 0x0000E000ULL, 0);
	cnt1 = v168_sip_smc(MTK_SIP_KERNEL_MCUSYS_ACCESS_COUNT, 0, 0, 0);
	pr_info(V168_TAG ": SiP access_count=%lld->%lld bogus=%lld mcusys_write ret=%lld (直接写才有效)\n",
		cnt0, cnt1, bogus, wret);

	/* ★ 关键前置条件（清 ACINACTM + 模式位）：
	 * 真正的落点是 .cpu_prepare（smp_prepare_cpus 早于 smp_init）；
	 * 这里作为普查时的兜底调用，幂等。
	 */
	v168_smp_hw_prepare();
	pr_info(V168_TAG ": ===== 探针结束 =====\n");
	return 0;
}
arch_initcall(v168_mcu_probe);

/* ------------------------------------------------------------------ */
/* SPM MTCMOS 上电/下电（厂商 mt_spm_mtcmos.c 序列 + 全程超时）          */
/* ------------------------------------------------------------------ */
static int v168_spm_cpu_power_on(unsigned int cpu)
{
	const struct v168_cpu_spm *c;
	u32 v;
	int ret;

	if (cpu < 1 || cpu > 3)
		return -EINVAL;
	c = &v168_spm[cpu];

	/* 使能 SPM 寄存器控制 */
	writel((SPM_PROJECT_CODE << 16) | 1U, spm + SPM_POWERON_CONFIG_SET);

	writel(readl(spm + c->pwr_con) | PWR_ON, spm + c->pwr_con);
	udelay(1);
	writel(readl(spm + c->pwr_con) | PWR_ON_2ND, spm + c->pwr_con);

	ret = readl_poll_timeout_atomic(spm + SPM_PWR_STATUS, v, (v & c->status_bit),
					10, V168_WAIT_US);
	if (ret)
		goto fail;
	ret = readl_poll_timeout_atomic(spm + SPM_PWR_STATUS_2ND, v, (v & c->status_bit),
					10, V168_WAIT_US);
	if (ret)
		goto fail;

	writel(readl(spm + c->pwr_con) & ~PWR_ISO, spm + c->pwr_con);
	writel(readl(spm + c->l1_pdn) & ~L1_PDN, spm + c->l1_pdn);
	ret = readl_poll_timeout_atomic(spm + c->l1_pdn, v, !(v & L1_PDN_ACK),
					10, V168_WAIT_US);
	if (ret)
		goto fail;

	udelay(1);
	writel(readl(spm + c->pwr_con) | SRAM_ISOINT_B, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) & ~SRAM_CKISO, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) & ~PWR_CLK_DIS, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) | PWR_RST_B, spm + c->pwr_con);

	pr_info(V168_TAG ": SPM CPU%d 上电完成 PWR_CON=%08x L1_PDN=%08x PWR_STATUS=%08x\n",
		cpu, readl(spm + c->pwr_con), readl(spm + c->l1_pdn),
		readl(spm + SPM_PWR_STATUS));
	return 0;

fail:
	pr_err(V168_TAG ": SPM CPU%d 上电超时 ret=%d PWR_STATUS=%08x PWR_STATUS_2ND=%08x L1_PDN=%08x\n",
	       cpu, ret, readl(spm + SPM_PWR_STATUS), readl(spm + SPM_PWR_STATUS_2ND),
	       readl(spm + c->l1_pdn));
	return -ETIMEDOUT;
}

static int v168_spm_cpu_power_down(unsigned int cpu)
{
	const struct v168_cpu_spm *c;
	u32 v;
	int ret;

	if (cpu < 1 || cpu > 3)
		return -EINVAL;
	c = &v168_spm[cpu];

	writel((SPM_PROJECT_CODE << 16) | 1U, spm + SPM_POWERON_CONFIG_SET);

	writel(readl(spm + c->pwr_con) | PWR_ISO, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) | SRAM_CKISO, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) & ~SRAM_ISOINT_B, spm + c->pwr_con);
	writel(readl(spm + c->l1_pdn) | L1_PDN, spm + c->l1_pdn);
	ret = readl_poll_timeout_atomic(spm + c->l1_pdn, v, (v & L1_PDN_ACK),
					10, V168_WAIT_US);
	if (ret)
		goto fail;

	writel(readl(spm + c->pwr_con) & ~PWR_RST_B, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) | PWR_CLK_DIS, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) & ~PWR_ON, spm + c->pwr_con);
	writel(readl(spm + c->pwr_con) & ~PWR_ON_2ND, spm + c->pwr_con);

	ret = readl_poll_timeout_atomic(spm + SPM_PWR_STATUS, v, !(v & c->status_bit),
					10, V168_WAIT_US);
	if (ret)
		goto fail;
	ret = readl_poll_timeout_atomic(spm + SPM_PWR_STATUS_2ND, v, !(v & c->status_bit),
					10, V168_WAIT_US);
	if (ret)
		goto fail;

	pr_info(V168_TAG ": SPM CPU%d 下电完成\n", cpu);
	return 0;

fail:
	pr_err(V168_TAG ": SPM CPU%d 下电超时 ret=%d\n", cpu, ret);
	return -ETIMEDOUT;
}

/* ------------------------------------------------------------------ */
/* arm64 cpu_ops：厂商 mt_psci.c 的等价实现                             */
/* ------------------------------------------------------------------ */
static int v168_cpu_init(unsigned int cpu)
{
	return 0;
}

/*
 * smp_prepare_cpus() 会对每个二次核调用这里，**早于 smp_init()**。
 * 这是清 ACINACTM 的唯一正确落点（见 v168_smp_hw_prepare 的顺序说明）。
 * 一律返回 0：即使前置条件不满足，也只让 cpu_boot 的安全闸拒绝释放核，
 * 保持"内核继续单核启动"的语义，而不是把核从 present 里摘掉。
 */
static int v168_cpu_prepare(unsigned int cpu)
{
	v168_smp_hw_prepare();
	return 0;
}

static int v168_cpu_boot(unsigned int cpu)
{
	int ret;

	/* 安全闸：前置条件不满足就绝不释放核 */
	if (!v168_smp_ready) {
		pr_err(V168_TAG ": 拒绝启动 CPU%d（前置条件不满足：ACINACTM/模式位）\n", cpu);
		return -ENOSYS;
	}

	pr_info(V168_TAG ": CPU%d: 先走 PSCI CPU_ON（厂商 mt_psci_cpu_boot 第一步）\n", cpu);
	ret = cpu_psci_ops.cpu_boot(cpu);
	if (ret) {
		pr_err(V168_TAG ": CPU%d PSCI CPU_ON 失败 ret=%d\n", cpu, ret);
		return ret;
	}

	pr_info(V168_TAG ": CPU%d: 再给该核 MTCMOS 上电（厂商第二步）\n", cpu);
	ret = v168_spm_cpu_power_on(cpu);
	if (ret) {
		pr_err(V168_TAG ": CPU%d MTCMOS 上电失败 ret=%d\n", cpu, ret);
		return ret;
	}
	return 0;
}

static void v168_cpu_postboot(void)
{
}

#ifdef CONFIG_HOTPLUG_CPU
static bool v168_cpu_can_disable(unsigned int cpu)
{
	/* PSCI 不支持热插拔下电时如实报告 false，内核就不会调用 cpu_disable */
	if (!cpu_psci_ops.cpu_disable)
		return false;
	if (cpu_psci_ops.cpu_can_disable)
		return cpu_psci_ops.cpu_can_disable(cpu);
	return true;
}

static int v168_cpu_disable(unsigned int cpu)
{
	return cpu_psci_ops.cpu_disable(cpu);
}

static void v168_cpu_die(unsigned int cpu)
{
	cpu_psci_ops.cpu_die(cpu);
}

static int v168_cpu_kill(unsigned int cpu)
{
	int ret = cpu_psci_ops.cpu_kill(cpu);

	if (ret)
		return ret;
	/* cpu_kill 成功返回 0（arch_cpuhp_cleanup_dead_cpu: err 非 0 才告警） */
	return v168_spm_cpu_power_down(cpu);
}
#endif

const struct cpu_operations v168_mtk_cpu_ops = {
	.name		= "mediatek,mt6735-smp",
	.cpu_init	= v168_cpu_init,
	.cpu_prepare	= v168_cpu_prepare,
	.cpu_boot	= v168_cpu_boot,
	.cpu_postboot	= v168_cpu_postboot,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_can_disable = v168_cpu_can_disable,
	.cpu_disable	= v168_cpu_disable,
	.cpu_die	= v168_cpu_die,
	.cpu_kill	= v168_cpu_kill,
#endif
};

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("V168 MT6735 mcusys/multicore support (ACINACTM + SPM MTCMOS cpu_ops)");
