/* SPDX-License-Identifier: GPL-2.0 */
/* Minimal stand-in for the MTK BSP <mach/emi_mpu.h>: the modem driver programs
 * EMI MPU regions to keep AP/MD/DSP apart. The mainline port leaves EMI MPU
 * alone (it is already set up by the bootloader) and the call is a no-op. */
#ifndef __MACH_EMI_MPU_H__
#define __MACH_EMI_MPU_H__
#define NO_PROTECTION 0
#define SEC_RW 1
#define SEC_R 2
#define FORBIDDEN 3
#define SEC_RW_NSEC_R 4
#define SEC_R_NSEC_R 5
#define FORBIDDEN_NSEC_R 6
#define NO_PROTECTION_NSEC 7
#ifndef SET_ACCESS_PERMISSON
#define SET_ACCESS_PERMISSON(d3, d2, d1, d0) \
	(((d3) << 9) | ((d2) << 6) | ((d1) << 3) | (d0))
#endif
extern int emi_mpu_set_region_protection(unsigned int start_addr, unsigned int end_addr,
					 int region, unsigned int access_permission);
#endif
