/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PORT (v168 / MT6735 CONNSYS): minimal EMI-MPU shim replacing the BSP's
 * <emi_mpu.h> + emi_mpu_mt6735.c, which do not exist on mainline.
 *
 * Why this matters: the CONNSYS "EMI" window is the shared memory the AP fills
 * with the patch/coredump buffers.  On the stock firmware the connectivity
 * driver protects that window as EMI-MPU region 13 so that the AP (and the MM
 * master) may access it.  LK does not do this for the CONNSYS window, so
 * without the call below the region keeps whatever permission the boot chain
 * left behind and the CONN side can be denied access to its own buffers.
 *
 * Only region 13 is implemented - that is the only one this driver uses.  The
 * register sequence is copied verbatim from
 *   .../base/power/mt6735/emi_mpu_mt6735.c  emi_mpu_set_region_protection()
 *   case 13:  EMI_MPUF2 (base/end), EMI_MPUK2 / EMI_MPUK2_2ND (permissions)
 * with the addresses from
 *   .../mt-plat/mt6735/include/mach/emi_mpu.h
 *     EMI_BASE_ADDR = 0x10203000   (DT: emi@10203000)
 *     EMI_MPUF2     = EMI_BASE_ADDR + 0x0288
 *     EMI_MPUK2     = EMI_BASE_ADDR + 0x02B0
 *     EMI_MPUK2_2ND = EMI_BASE_ADDR + 0x02B4
 *     EMI_MPU_ALIGNMENT = 0x10000, emi_physical_offset = 0x40000000 (DRAM base)
 */
#ifndef _CONSYS_EMI_MPU_SHIM_H_
#define _CONSYS_EMI_MPU_SHIM_H_

#include <linux/io.h>
#include <linux/kernel.h>

/* access permission values (emi_mpu.h) */
#define NO_PROTECTION	0
#define SEC_RW		1
#define SEC_RW_NSEC_R	2
#define SEC_RW_NSEC_W	3
#define SEC_R_NSEC_R	4
#define FORBIDDEN	5
#define SEC_R_NSEC_RW	6

/*
 * 8 bus masters x 3 permission bits, domains 0..3 in the low half:
 *   0 APMCU 1 APMCU_2 2 MM 3 MDMCU 4 MDHW 5 MM_2 6 PERI 7 GPU
 */
#define SET_ACCESS_PERMISSON(d7, d6, d5, d4, d3, d2, d1, d0) \
	((((d3) << 9) | ((d2) << 6) | ((d1) << 3) | ((d0))) | \
	 ((((d7) << 9) | ((d6) << 6) | ((d5) << 3) | ((d4))) << 16))

#define CONSYS_EMI_MPU_BASE		0x10203000
#define CONSYS_EMI_MPU_PHYS_OFFSET	0x40000000
#define CONSYS_EMI_MPU_REGION_F2	0x0288	/* region 13: base/end */
#define CONSYS_EMI_MPU_REGION_K2	0x02B0	/* region 13: apc, domains 0..3 */
#define CONSYS_EMI_MPU_REGION_K2_2ND	0x02B4	/* region 13: apc, domains 4..7 */

static inline int emi_mpu_set_region_protection(unsigned int start,
						unsigned int end,
						int region,
						unsigned int access_permission)
{
	void __iomem *base;
	unsigned int s, e, tmp, tmp2;
	unsigned int ax_pm, ax_pm2;

	if (region != 13) {
		pr_warn("[WMT-PLAT][W]emi_mpu: region %d not implemented\n", region);
		return -EINVAL;
	}

	if ((start == 0) && (end == 0))
		return 0;

	/* 64 KiB alignment, addresses are relative to the DRAM base */
	s = (start - CONSYS_EMI_MPU_PHYS_OFFSET) >> 16;
	e = (end - CONSYS_EMI_MPU_PHYS_OFFSET) >> 16;
	if (e < s)
		return -EINVAL;

	base = ioremap(CONSYS_EMI_MPU_BASE, 0x1000);
	if (!base) {
		pr_err("[WMT-PLAT][E]emi_mpu: ioremap failed\n");
		return -ENOMEM;
	}

	ax_pm = access_permission & 0xFFFF;
	ax_pm2 = access_permission >> 16;

	tmp = readl(base + CONSYS_EMI_MPU_REGION_K2) & 0x0000FFFF;
	tmp2 = readl(base + CONSYS_EMI_MPU_REGION_K2_2ND) & 0x0000FFFF;
	writel(0, base + CONSYS_EMI_MPU_REGION_K2);
	writel(0, base + CONSYS_EMI_MPU_REGION_K2_2ND);
 	writel((s << 16) | e, base + CONSYS_EMI_MPU_REGION_F2);
 	/* region 13 owns the HIGH half of both APC regs (emi_mpu_mt6735.c case 13) */
 	writel(tmp | (ax_pm << 16), base + CONSYS_EMI_MPU_REGION_K2);
 	writel(tmp2 | (ax_pm2 << 16), base + CONSYS_EMI_MPU_REGION_K2_2ND);

	pr_info("[WMT-PLAT][I]emi_mpu region 13: 0x%x..0x%x (raw 0x%08x) apc 0x%08x\n",
		start, end, (s << 16) | e, access_permission);

	iounmap(base);
	return 0;
}

#endif /* _CONSYS_EMI_MPU_SHIM_H_ */
