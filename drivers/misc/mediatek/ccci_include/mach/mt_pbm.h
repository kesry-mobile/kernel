/* SPDX-License-Identifier: GPL-2.0 */
/* Minimal stand-in for the MTK BSP <mach/mt_pbm.h> (power budget manager). */
#ifndef __MACH_MT_PBM_H__
#define __MACH_MT_PBM_H__
#include <linux/types.h>
enum pbm_kicker {
	KR_DLPT = 0,
	KR_MD = 1,
	KR_CPU = 2,
	KR_GPU = 3,
	KR_FLASH = 4,
	KR_MD1 = 1,
	KR_MD2 = 2,
	KR_MD3 = 3,
};
enum md_id {
	MD1 = 0,
	MD2 = 1,
};
extern void kicker_pbm_by_md(enum md_id id, bool status);
extern void init_md_section_level(enum pbm_kicker kicker);
#endif
