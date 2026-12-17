/* SPDX-License-Identifier: GPL-2.0 */
/* Minimal stand-in for the MTK BSP <mt-plat/env.h> (meta environment). */
#ifndef __MT_PLAT_ENV_H__
#define __MT_PLAT_ENV_H__
extern int set_env(char *name, char *value);
extern char *get_env(const char *name);
#endif
