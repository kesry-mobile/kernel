/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MACH_MT_SPM_SLEEP_H__
#define __MACH_MT_SPM_SLEEP_H__
#include <linux/types.h>
extern void spm_ap_mdsrc_req(u8 lock);
extern bool spm_is_md1_sleep(void);
#endif
