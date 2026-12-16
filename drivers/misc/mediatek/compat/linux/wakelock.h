/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * V168: Android wakelock API 的主线兼容层（用主线 wakeup_source 实现）。
 * 原厂 3.18 驱动用 wake_lock_init/lock/unlock/destroy/active（osal.c、wmt_plat_alps.c）。
 */
#ifndef _LINUX_WAKELOCK_H
#define _LINUX_WAKELOCK_H

#include <linux/pm_wakeup.h>

#define WAKE_LOCK_SUSPEND 0
#define WAKE_LOCK_IDLE 1

struct wake_lock {
	struct wakeup_source *ws;
};

static inline void wake_lock_init(struct wake_lock *lock, int type,
				  const char *name)
{
	(void)type;
	lock->ws = wakeup_source_register(NULL, name);
}

static inline void wake_lock_destroy(struct wake_lock *lock)
{
	if (lock->ws) {
		wakeup_source_unregister(lock->ws);
		lock->ws = NULL;
	}
}

static inline void wake_lock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_stay_awake(lock->ws);
}

static inline void wake_unlock(struct wake_lock *lock)
{
	if (lock->ws)
		__pm_relax(lock->ws);
}

static inline int wake_lock_active(struct wake_lock *lock)
{
	return lock->ws && lock->ws->active;
}

#endif /* _LINUX_WAKELOCK_H */
