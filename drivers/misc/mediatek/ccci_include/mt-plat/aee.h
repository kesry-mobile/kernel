/* SPDX-License-Identifier: GPL-2.0 */
/* Minimal stand-in for the MTK BSP <mt-plat/aee.h>: only the modem exception
 * hook is used; it just logs in the port (see ccci_platform_stubs.c). */
#ifndef __MT_PLAT_AEE_H__
#define __MT_PLAT_AEE_H__
#define DB_OPT_DEFAULT 0
void aed_md_exception_api(const int *log, int log_size, const int *phy, int phy_size,
			  const char *detail, const int db_opt);
#endif
