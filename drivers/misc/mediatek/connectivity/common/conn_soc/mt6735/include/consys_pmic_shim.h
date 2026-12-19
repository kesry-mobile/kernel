/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PORT (v168 / MT6735 CONNSYS): minimal shim replacing the BSP PMIC API.
 *
 * The BSP platform file (mtk_wcn_consys_hw.c) used
 *   #include <upmu_common.h>
 *   pmic_set_register_value(PMIC_RG_xxx, val);
 *   VOL_1800 / VOL_2800 / VOL_3300
 * None of that exists in mainline.  We only need the four VCN*_ON_CTRL bits
 * (MT6328 PMIC), so map them onto the MT6328 register space which mainline
 * exposes through the pwrap regmap (drivers/soc/mediatek/mtk-pmic-wrap.c),
 * with addresses from include/linux/mfd/mt6328/registers.h.
 *
 * BSP reference:
 *   .../mt-plat/mt6735/include/mach/upmu_hw.h
 *     MT6328_PMIC_RG_VCN18_ON_CTRL_ADDR   = MT6328_VCN18_CON0 (0x0a3a) MASK 0x1 SHIFT 3
 *     MT6328_PMIC_RG_VCN28_ON_CTRL_ADDR   = MT6328_VCN28_CON0 (0x0a0e) MASK 0x1 SHIFT 3
 *     MT6328_PMIC_RG_VCN33_ON_CTRL_WIFI   = MT6328_VCN33_CON1 (0x0a12) MASK 0x1 SHIFT 3
 *     MT6328_PMIC_RG_VCN33_ON_CTRL_BT     = MT6328_VCN33_CON2 (0x0a14) MASK 0x1 SHIFT 3
 */
#ifndef _CONSYS_PMIC_SHIM_H_
#define _CONSYS_PMIC_SHIM_H_

/* MT6328 register addresses (include/linux/mfd/mt6328/registers.h) */
#define PMIC_RG_VCN18_ON_CTRL		0x0a3a	/* MT6328_VCN18_CON0 */
#define PMIC_RG_VCN28_ON_CTRL		0x0a0e	/* MT6328_VCN28_CON0 */
#define PMIC_RG_VCN33_ON_CTRL_WIFI	0x0a12	/* MT6328_VCN33_CON1 */
#define PMIC_RG_VCN33_ON_CTRL_BT	0x0a14	/* MT6328_VCN33_CON2 */

/*
 * BSP VOL_xxxx were passed to its own (mV-ish) PMIC API; mainline
 * regulator_set_voltage() takes microvolts, hence the uV values here.
 */
#define VOL_1200	1200000
#define VOL_1800	1800000
#define VOL_2800	2800000
#define VOL_3300	3300000
#define VOL_3400	3400000

void consys_pmic_set_register_value(unsigned int reg, unsigned int val);
#define pmic_set_register_value(reg, val) \
	consys_pmic_set_register_value((reg), (val))

#endif /* _CONSYS_PMIC_SHIM_H_ */
