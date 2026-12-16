/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: 原厂 vcore DVFS 驱动未移植；WLAN 的 vcorefs_request_dvfs_opp(KIR_WIFI, ...)
 * 先做 no-op 兼容。
 */
#ifndef _MT_VCORE_DVFS_
#define _MT_VCORE_DVFS_

enum {
	KIR_WIFI = 0,
	KIR_BT = 1,
};

#define OPPI_PERF 0
#define OPPI_UNREQ (-1)

static inline int vcorefs_request_dvfs_opp(int id, int opp)
{
	(void)id;
	(void)opp;
	return 0;
}

#endif /* _MT_VCORE_DVFS_ */
