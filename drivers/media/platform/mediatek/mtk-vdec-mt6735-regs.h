/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6735 VDEC register map (reverse engineered from the vendor
 * userspace driver, /system/lib/libvcodecdrv.so, build 2017-09-11).
 *
 * The vendor kernel driver for this SoC does NOT program the codec: it only
 * handles power, clocks and the interrupt, and hands the register page to
 * userspace through vcodec_mmap() (whitelist: PA 0x16000000 + 0x29000 for
 * VDEC, 0x17000000 + 0x2000 for VENC).  All register programming therefore
 * lives in libvcodecdrv.so, in the H264_HAL_{Write,Read}<block>() accessors:
 *
 *	H264_HAL_WriteMC(handle, byte_offset, value, ...)
 *
 * Each accessor adds a fixed block base to the mapped VDEC region; those bases
 * are visible in the accessor's debug-print path (add.w r4, r0, #base) and are
 * reproduced below.  Offsets are BYTE offsets, cross-checked against the
 * mainline mtk-vcodec driver:
 *
 *   - VLD  + 0x108 software reset  == writel(0x1, vdec_vld_addr + 0x0108)
 *				       in mtk_vdec_hw_break()
 *   - MISC + 0x100 / + 0x104       == hw-break trigger / status
 *   - MISC + 0x0		      == VDEC_MISC_BASE + 0
 *
 * Naming is deliberately neutral (BLK_OFF_<block>_<offset>) because the
 * register semantics are still being recovered; see
 * notes/round101-vdec-register-map.md.
 */

#ifndef __MTK_VDEC_MT6735_REGS_H__
#define __MTK_VDEC_MT6735_REGS_H__

#include <linux/bits.h>

/* VDEC physical region, as whitelisted by the vendor vcodec_mmap(). */
#define VDEC_PHYS_BASE			0x16000000
#define VDEC_REGION_SIZE		0x29000

/*
 * Block bases, relative to VDEC_PHYS_BASE.  Recovered from the
 * add.w r4, r0, #<base> instruction in each H264_HAL_{Write,Read}* accessor.
 */
#define VDEC_BLK_MISC			0x20000
#define VDEC_BLK_CRC			0x20000	/* shares the MISC block, high offsets */
#define VDEC_BLK_VLD			0x21000
#define VDEC_BLK_VLDTOP			0x21800
#define VDEC_BLK_MC			0x22000
#define VDEC_BLK_AVCVLD			0x23000
#define VDEC_BLK_AVCMV			0x24000
#define VDEC_BLK_PP			0x25000

/* --- MISC block (H264_HAL_WriteMISC / ReadMISC) ------------------------- */
#define VDEC_MISC_0000			0x0000	/* WriteSYS also touches 0x0 */
/*
 * Bits kept when the vendor library ORs the "init" pattern into MISC+0x000:
 * the write is `(old & 0xff400000) | 0x00801ff0` and the resulting word on a
 * live Android decode is exactly 0x00801ff0.
 */
#define VDEC_MISC_0000_OR		0x00801ff0
#define VDEC_MISC_0004			0x0004
#define VDEC_MISC_0028			0x0028
#define VDEC_MISC_003C			0x003c
#define VDEC_MISC_0040			0x0040
#define VDEC_MISC_0054			0x0054
#define VDEC_MISC_0058			0x0058
#define VDEC_MISC_0084			0x0084
#define VDEC_MISC_00C8			0x00c8
#define VDEC_MISC_00CC			0x00cc
#define VDEC_MISC_00EC			0x00ec
#define VDEC_MISC_00F0			0x00f0
#define VDEC_MISC_00F4			0x00f4
#define VDEC_MISC_0100			0x0100	/* hw break trigger */
#define VDEC_MISC_0104			0x0104	/* hw break status */
#define VDEC_MISC_0160			0x0160
#define VDEC_MISC_0178			0x0178
#define VDEC_MISC_00A4			0x00a4	/* dec-done status, bit 16 */


/*
 * Mapping window.  The first 4 KiB of the 0x16000000 region belongs to the
 * vdecsys syscon (clock gates + resets, mt6735.dtsi) and the LARB lives at
 * 0x16010000, so the driver claims only the codec block area starting at
 * VDEC_BLK_MISC.  0x9000 covers MISC/CRC, VLD, VLDTOP, MC, AVCVLD, AVCMV and
 * PP -- every block the vendor library touches.  VDEC_ADDR() converts an
 * absolute block/offset pair from the tables below into a mapped offset.
 */
#define VDEC_MAP_BASE		0x20000
#define VDEC_MAP_SIZE		0x9000
#define VDEC_ADDR(blk, off)	((blk) + (off) - VDEC_MAP_BASE)
/* --- VLD block ---------------------------------------------------------- */
#define VDEC_VLD_008C			0x008c
#define VDEC_VLD_00B0			0x00b0
#define VDEC_VLD_00B4			0x00b4
#define VDEC_VLD_00B8			0x00b8
#define VDEC_VLD_00C0			0x00c0
#define VDEC_VLD_00CC			0x00cc
#define VDEC_VLD_00F4			0x00f4
#define VDEC_VLD_0108			0x0108	/* software reset */
#define VDEC_VLD_0110			0x0110
#define VDEC_VLD_0120			0x0120
#define VDEC_VLD_0260			0x0260
#define VDEC_VLD_0264			0x0264

/* --- VLDTOP block ------------------------------------------------------- */
#define VDEC_VLDTOP_0028		0x0028
#define VDEC_VLDTOP_002C		0x002c
#define VDEC_VLDTOP_0040		0x0040
#define VDEC_VLDTOP_0050		0x0050
#define VDEC_VLDTOP_0054		0x0054
#define VDEC_VLDTOP_0058		0x0058
#define VDEC_VLDTOP_0068		0x0068
#define VDEC_VLDTOP_006C		0x006c
#define VDEC_VLDTOP_0070		0x0070
#define VDEC_VLDTOP_0094		0x0094

/* --- MC block (dominant: 38 distinct offsets) --------------------------- */
#define VDEC_MC_0024			0x0024
#define VDEC_MC_0090			0x0090
#define VDEC_MC_0208			0x0208
#define VDEC_MC_020C			0x020c
#define VDEC_MC_0220			0x0220
#define VDEC_MC_0224			0x0224
#define VDEC_MC_0228			0x0228
#define VDEC_MC_022C			0x022c
#define VDEC_MC_0238			0x0238
#define VDEC_MC_0250			0x0250
#define VDEC_MC_0260			0x0260
#define VDEC_MC_0264			0x0264
#define VDEC_MC_03DC			0x03dc	/* reference frame list entry 0 (luma) */
#define VDEC_MC_045C			0x045c	/* reference frame list entry 1 */
#define VDEC_MC_04DC			0x04dc	/* B-frame reference list swap */
#define VDEC_MC_04E0			0x04e0
#define VDEC_MC_055C			0x055c
#define VDEC_MC_0560			0x0560
#define VDEC_MC_0564			0x0564
#define VDEC_MC_0568			0x0568
#define VDEC_MC_056C			0x056c
#define VDEC_MC_05E4			0x05e4
#define VDEC_MC_0768			0x0768
#define VDEC_MC_0850			0x0850
#define VDEC_MC_0854			0x0854
#define VDEC_MC_0858			0x0858
#define VDEC_MC_0920			0x0920
#define VDEC_MC_0980			0x0980
#define VDEC_MC_0A20			0x0a20
#define VDEC_MC_0A24			0x0a24
#define VDEC_MC_0A5C			0x0a5c
#define VDEC_MC_0A60			0x0a60
#define VDEC_MC_0AE8			0x0ae8
#define VDEC_MC_0AEC			0x0aec
#define VDEC_MC_0AF0			0x0af0
#define VDEC_MC_0AF4			0x0af4
#define VDEC_MC_0B38			0x0b38
#define VDEC_MC_0B3C			0x0b3c
#define VDEC_MC_0B40			0x0b40
#define VDEC_MC_0B48			0x0b48

/* --- AVCVLD block ------------------------------------------------------- */
#define VDEC_AVCVLD_0084		0x0084
#define VDEC_AVCVLD_0088		0x0088
#define VDEC_AVCVLD_008C		0x008c
#define VDEC_AVCVLD_0090		0x0090
#define VDEC_AVCVLD_0094		0x0094
#define VDEC_AVCVLD_0098		0x0098
#define VDEC_AVCVLD_009C		0x009c
#define VDEC_AVCVLD_00A0		0x00a0
#define VDEC_AVCVLD_00A4		0x00a4
#define VDEC_AVCVLD_00F0		0x00f0
#define VDEC_AVCVLD_01A8		0x01a8
#define VDEC_AVCVLD_01AC		0x01ac
#define VDEC_AVCVLD_0228		0x0228
#define VDEC_AVCVLD_022C		0x022c
#define VDEC_AVCVLD_0230		0x0230
#define VDEC_AVCVLD_0234		0x0234
#define VDEC_AVCVLD_0238		0x0238
#define VDEC_AVCVLD_0280		0x0280
#define VDEC_AVCVLD_028C		0x028c
#define VDEC_AVCVLD_02C8		0x02c8
#define VDEC_AVCVLD_02D0		0x02d0
#define VDEC_AVCVLD_02D4		0x02d4
#define VDEC_AVCVLD_02D8		0x02d8

/* --- AVCMV block -------------------------------------------------------- */
#define VDEC_AVCMV_0100			0x0100
#define VDEC_AVCMV_0104			0x0104
#define VDEC_AVCMV_0108			0x0108
#define VDEC_AVCMV_010C			0x010c
#define VDEC_AVCMV_0180			0x0180
#define VDEC_AVCMV_0184			0x0184
#define VDEC_AVCMV_0188			0x0188
#define VDEC_AVCMV_018C			0x018c
#define VDEC_AVCMV_0200			0x0200
#define VDEC_AVCMV_0204			0x0204
#define VDEC_AVCMV_0208			0x0208
#define VDEC_AVCMV_020C			0x020c
#define VDEC_AVCMV_0220			0x0220

/* --- PP block ----------------------------------------------------------- */
#define VDEC_PP_003C			0x003c
#define VDEC_PP_0804			0x0804
#define VDEC_PP_0C98			0x0c98

/* --- SYS block (H264_HAL_WriteSYS) -------------------------------------- */
#define VDEC_SYS_0000			0x0000
#define VDEC_SYS_0018			0x0018

/*
 * ---------------------------------------------------------------------------
 * Semantics.
 *
 * Recovered from MediaTek's own kernel driver for the same IP family
 * (drivers/media/platform/mtk-vcodec/<soc>/mtk_vcodec_dec_pm.c:
 * mtk_vdec_hw_break() and mtk_vdec_dump_addr_reg()) and from the mainline
 * mtk-vcodec VDEC hardware helper (mtk_vcodec_dec_hw.h: VDEC_HW_ACTIVE,
 * VDEC_IRQ_CFG, VDEC_IRQ_CLR, VDEC_IRQ_CFG_REG).  The vendor userspace library
 * writes the same registers, so the names are shared.
 */

/* MISC + 0xa4: decoder status and interrupt acknowledge (one register). */
#define VDEC_IRQ_CFG_REG		VDEC_MISC_00A4
#define VDEC_DEC_DONE			BIT(16)	/* vendor ISR gate */
#define VDEC_IRQ_CFG			BIT(0)	/* ack, part 1 */
#define VDEC_IRQ_CLR			BIT(4)	/* ack, part 2 */

/* MISC + 0x100 / + 0x104: forced hardware break, used before any reset. */
#define VDEC_HW_BREAK			VDEC_MISC_0100
#define VDEC_HW_BREAK_STATUS		VDEC_MISC_0104
#define VDEC_HW_BREAK_TRIGGER		BIT(0)
#define VDEC_HW_BREAK_DONE		(BIT(0) | BIT(4))

/* VLD + 0x108: software reset of the video front end. */
#define VDEC_VLD_SW_RESET		VDEC_VLD_0108

/*
 * Bitstream window in the VLD block (vendor: RPTR / VSTART / VEND / VBAR /
 * WPTR).  VBAR is the buffer base, VSTART/VEND delimit the picture data.
 */
#define VDEC_VLD_00EC			0x00ec
#define VDEC_VLD_RPTR			VDEC_VLD_00B0
#define VDEC_VLD_VSTART			VDEC_VLD_00B4
#define VDEC_VLD_VEND			VDEC_VLD_00B8
#define VDEC_VLD_VBAR			VDEC_VLD_00EC
#define VDEC_VLD_WPTR			VDEC_VLD_0110

/* Output frame addresses in the MC block (vendor: PY_ADD / PC_ADD). */
#define VDEC_MC_PY_ADD			VDEC_MC_0224
#define VDEC_MC_PC_ADD			VDEC_MC_0228

/* Motion-vector working buffer base (vendor: MC dump register 0x20c). */
#define VDEC_AVCMV_BASE			VDEC_AVCMV_020C

#endif /* __MTK_VDEC_MT6735_REGS_H__ */
