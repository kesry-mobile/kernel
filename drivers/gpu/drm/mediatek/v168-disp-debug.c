// SPDX-License-Identifier: GPL-2.0-only
/*
 * PORT(v168): MT6735 display register peek/poke tool.
 *
 * This port has no /dev/mem, no /dev/kmem and no kprobes, so there is no
 * generic way to look at the MM (display) registers from userspace.
 *
 * The DDP pipeline of this board is fully configured - the DRM connector
 * reports connected, fbcon is bound to mediatekdrmfb and the CRTC/plane state
 * looks correct - but no frame is ever produced: the RDMA and OVL interrupt
 * counters stay at 0 and writing a solid colour into /dev/fb1 changes nothing
 * on the panel.
 *
 * Two hard lessons from the k63/k64 bring-up decide how this tool works:
 *
 *   1. Reading a register of an MM block whose clock gate is still off does
 *      not return garbage, it hangs the AXI bus and freezes the whole SoC
 *      (the very first, read-only, full-window version of this tool did that).
 *      So only the block ranges below may be touched, and only after the
 *      panel driver has brought the pipeline up.
 *   2. Repairing a bus hang needs the hardware watchdog, and the panel keeps
 *      whatever was last scanned out - so keep an AUTO_REBOOT window.
 *
 * Interface (/sys/kernel/debug/v168-disp/):
 *   regs   read-only, dumps the blocks listed in v168_blocks[] with names
 *   peek   echo "<hexaddr>" > peek, then read it back -> "<addr> <value>"
 *   poke   echo "<hexaddr> <hexval>" > poke -> writes, prints readback to dmesg
 */
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define V168_MM_BASE	0x14000000
#define V168_MM_SIZE	0x20000

/*
 * Only these ranges are safe to touch once the DDP clocks are running.  The
 * sizes stay small on purpose: everything outside them (wdma, aal, ccorr,
 * gamma, mdp, cam, ...) belongs to blocks this port never enables.
 */
static const struct {
	u32 base;
	u32 size;
	const char *name;
} v168_blocks[] = {
	{ 0x14000000, 0x80,  "mmsys-routing" },	/* OVL0_MOUT_EN(30) COL0_SEL_IN(58) */
	/* PORT(v168) ROUND 45: the clock gates and the software resets.  Both were
	 * outside every window so far, and both decide whether a display module
	 * does anything at all - its registers read back correct either way.  They
	 * live in the same mmsys page that is already read safely.
	 */
	{ 0x14000100, 0x20,  "mmsys-cg0/1" },	/* 0=CON 4=SET 8=CLR, +0x10 for CG1 */
	{ 0x14000140, 0x20,  "mmsys-swrst" },	/* SW0_RST_B: 1 = module released */
	{ 0x14014000, 0x100, "disp-mutex0" },	/* real address per mt6735.dtsi */
	{ 0x14007000, 0x1000, "ovl0" },
	{ 0x14008000, 0x1000, "rdma0" },
	{ 0x1400b000, 0x100, "color0" },
	{ 0x1400f000, 0x100, "dither0" },
	{ 0x14011000, 0x200, "dsi0" },
	/* smi-larb0/mipi-tx stay out: their gates may be off (read = bus hang) */
};
static void __iomem *v168_mm;
static struct dentry *v168_dir;
static u32 v168_peek_addr = 0x14000000;

static bool v168_allowed(u32 addr, u32 len)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(v168_blocks); i++) {
		if (addr >= v168_blocks[i].base &&
		    addr + len <= v168_blocks[i].base + v168_blocks[i].size)
			return true;
	}

	return false;
}

static int v168_regs_show(struct seq_file *s, void *unused)
{
	int i, off;

	for (i = 0; i < ARRAY_SIZE(v168_blocks); i++) {
		seq_printf(s, "=== %s @ %08x ===\n", v168_blocks[i].name,
			   v168_blocks[i].base);
		for (off = 0; off < v168_blocks[i].size; off += 32) {
			int col;

			seq_printf(s, "%08x:", v168_blocks[i].base + off);
			for (col = 0; col < 8; col++)
				seq_printf(s, " %08x",
					   readl(v168_mm + v168_blocks[i].base -
						 V168_MM_BASE + off + col * 4));
			seq_putc(s, '\n');
		}
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(v168_regs);

static ssize_t v168_peek_write(struct file *file, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	char buf[32];
	u32 addr;

	if (len == 0 || len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (kstrtou32(buf, 16, &addr))
		return -EINVAL;
	if (!v168_allowed(addr, 4))
		return -EINVAL;

	v168_peek_addr = addr;

	return len;
}

static ssize_t v168_peek_read(struct file *file, char __user *ubuf,
			      size_t len, loff_t *ppos)
{
	char buf[64];
	int n;

	n = snprintf(buf, sizeof(buf), "%08x %08x\n", v168_peek_addr,
		     readl(v168_mm + v168_peek_addr - V168_MM_BASE));

	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static const struct file_operations v168_peek_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = v168_peek_read,
	.write = v168_peek_write,
};

static ssize_t v168_poke_write(struct file *file, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	char buf[64];
	u32 addr, val;
	void __iomem *reg;

	if (len == 0 || len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (sscanf(buf, "%x %x", &addr, &val) != 2)
		return -EINVAL;
	if (!v168_allowed(addr, 4))
		return -EINVAL;

	reg = v168_mm + (addr - V168_MM_BASE);
	writel(val, reg);
	pr_info("V168-POKE %08x <= %08x (readback %08x)\n", addr, val, readl(reg));

	return len;
}

static const struct file_operations v168_poke_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = v168_poke_write,
};

static int __init v168_disp_debug_init(void)
{
	v168_mm = ioremap(V168_MM_BASE, V168_MM_SIZE);
	if (!v168_mm)
		return -ENOMEM;

	v168_dir = debugfs_create_dir("v168-disp", NULL);
	debugfs_create_file("regs", 0444, v168_dir, NULL, &v168_regs_fops);
	debugfs_create_file("peek", 0600, v168_dir, NULL, &v168_peek_fops);
	debugfs_create_file("poke", 0200, v168_dir, NULL, &v168_poke_fops);

	pr_info("V168-POKE ready: %d whitelisted blocks, use after the panel is up\n",
		(int)ARRAY_SIZE(v168_blocks));

	return 0;
}

static void __exit v168_disp_debug_exit(void)
{
	debugfs_remove_recursive(v168_dir);
	iounmap(v168_mm);
}

module_init(v168_disp_debug_init);
module_exit(v168_disp_debug_exit);

MODULE_AUTHOR("v168 linux port");
MODULE_DESCRIPTION("MT6735 display register peek/poke (v168 port tool)");
MODULE_LICENSE("GPL");
