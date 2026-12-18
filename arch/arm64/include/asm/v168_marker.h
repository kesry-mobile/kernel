/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ASM_V168_MARKER_H
#define __ASM_V168_MARKER_H

#include <linux/types.h>
#include <asm/cacheflush.h>
#include <asm/memory.h>

/*
 * V168 启动调试用的「屏幕颜色标记」。
 *
 * 设备没有串口，所以用屏幕颜色判断启动走到哪一步：把 LK 留下的 framebuffer
 * （物理 0x7F000000，原厂 DT 的 mtkfb@7f000000，16 MiB）整片填成一种颜色，
 * 每个可疑的启动点调用一次，屏幕上最终停住的那个颜色就是最后到达的点。
 *
 * 颜色是 16 位 RGB565 值，重复成 32 位写，16bpp/32bpp 的屏都能看出明显区别。
 * 只能在 paging_init() 之后调用（线性映射 __va 已建立）；写完刷一下 cache，
 * 让显示控制器能看到。
 */
#define V168_FB_PA		0x7F000000UL
#define V168_FB_FILL_SIZE	(8 * 1024 * 1024)	/* 填 8 MiB，足够覆盖一屏 */

#define V168_COLOR_WHITE	0xFFFF
#define V168_COLOR_RED		0xF800
#define V168_COLOR_GREEN	0x07E0
#define V168_COLOR_BLUE		0x001F
#define V168_COLOR_YELLOW	0xFFE0
#define V168_COLOR_MAGENTA	0xF81F
#define V168_COLOR_CYAN		0x07FF
#define V168_COLOR_BLACK	0x0000

static inline void v168_fb_color(u16 rgb565)
{
	u32 *p = (u32 *)__va(V168_FB_PA);
	u32 v = (u32)rgb565 | ((u32)rgb565 << 16);
	unsigned int n = V168_FB_FILL_SIZE / 4;
	unsigned int i;

	for (i = 0; i < n; i++)
		p[i] = v;
	dcache_clean_poc((unsigned long)p, (unsigned long)(p + n));
}

#endif /* __ASM_V168_MARKER_H */
