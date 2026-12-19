/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6737/MT6735 VENC (H.264 hardware encoder) register definitions.
 *
 * All offsets are byte offsets inside the VENC register window at physical
 * address 0x17002000 (one 4 KiB page).  The naming follows the vendor
 * userspace library (libvcodecdrv.so), whose writes we captured on a working
 * Android encode; see notes/round149-venc-oracle.md and
 * notes/venc-trace-320x240.txt for the raw evidence behind every offset here.
 *
 * Registers that the vendor library never names but that the driver needs are
 * prefixed VENC_REG_ and carry a comment with what the trace proved about them.
 */
#ifndef __MTK_VENC_MT673X_REGS_H__
#define __MTK_VENC_MT673X_REGS_H__

/* -------------------------------------------------------------- the block -- */

#define VENC_PHYS_BASE		0x17002000
#define VENC_MAP_SIZE		0x4000

/* Clock gate block for this subsystem (owned by the clk driver). */
#define VENCSYS_PHYS_BASE	0x17000000

/*
 * SMI LARB3: the bus arbiter in front of the encoder.  Not part of the codec,
 * but it decides per port whether the encoder's AXI master is enabled and
 * whether its transactions are routed through the M4U.  Mapped on demand by the
 * "smi" command only.
 */
#define VENC_SMI_LARB3_PHYS	0x17001000

/* --------------------------------------------------------- sequence level -- */

/*
 * 0x000: global mode / codec select (vendor H264_SetHWModeSel).
 * Only bit 22 (0x00400000) was ever observed to change: clear for an IDR
 * ("intra only"), set for an inter picture.  Everything else is constant on
 * this part and is reproduced verbatim.
 */
#define VENC_REG_MODE		0x0000
#define VENC_MODE_IDR		0x0fa0bff0
#define VENC_MODE_P		0x0f60bff0

/*
 * R160: bit 4 (0x10) of 0x000 *disables* the quantiser.
 *
 * The two constants above came from a readback of a live Android register page,
 * which is not what the library writes - it is the state the hardware leaves
 * behind while a picture is being coded.  Writing them back makes the engine
 * ignore 0x004/0x008 completely: a sweep of QP 0..51 produces byte-identical
 * output, which is the anomaly rounds 158/159 chased.
 *
 * Measured on k321 (320x240, debugfs path, same source and period):
 *
 *   0x000 = 0x0fa0bfe0   QP  8 -> 15349 B, QP 26 -> 3494 B, QP 45 -> 1248 B
 *   0x000 = 0x00000010   QP  8 ->  4330 B, QP 26 -> 4330 B, QP 45 -> 4330 B
 *   0x000 = 0x0fa0bff0   QP  8 ->  3447 B, QP 26 -> 3447 B, QP 45 -> 3447 B
 *   0x000 = 0x00000000   QP  8 -> 15349 B, QP 45 -> 1248 B
 *
 * and the full control range under 0x0200bfe0 (the value the library writes for
 * every phase) is monotonic:
 *
 *   QP      0     4     8    16    26    32    40    45    51
 *   bytes 25969 19273 15349 7783 3494 2648 1706 1248   818
 *
 * So the picture command must be issued with bit 4 clear.  The SPS/PPS header
 * phases keep VENC_MODE_P: they are separate commands and the engine's header
 * generator is happy with the old value.
 */
#define VENC_MODE_QP_ENABLE	0x0200bfe0

/*
 * 0x004: SPS pack #1 - QP (bits 31:24) and the frame period (bits 23:0).
 *
 * R158: the period encoding is now exact instead of approximate.  The vendor
 * library writes
 *
 *   30 fps, GOP 30 (period 900 = 0x384)  ->  0x68e10384
 *   15 fps, GOP 30 (period 450 = 0x1c2)  ->  0x687081c2
 *
 * which is nothing but the same 10-bit period twice:
 *
 *   0x004 = (qp * 4) << 24 | ((period & 0x3ff) << 14) | (period & 0x3ff)
 *
 * (900 -> 0xE10000 | 0x384, 450 -> 0x708000 | 0x1c2).  R157 wrote
 * ((period >> 2) << 16) | (period & 0xff), which silently dropped bits [13:8]
 * of the period (0x00E10084 instead of 0x00E10384), so the CPU and the engine
 * disagreed about the period whenever the period was not a multiple of 256.
 */
#define VENC_REG_SPS_QP_GOP	0x0004
#define VENC_SPS_QP(qp)		((u32)((qp) * 4) << 24)
#define VENC_SPS_PERIOD(period) \
	(((u32)((period) & 0x3ff) << 14) | (u32)((period) & 0x3ff))

/*
 * 0x008: SPS pack #2 - profile/level/entropy flags plus the second QP copy.
 *
 * The vendor library writes 0x626e6bae for QP 26 and 0x626e5fae for QP 23, so
 * bits [15:8] are (qp * 4 + 3), bit 7..0 are the constant 0xae and everything
 * from bit 17 up is the syntax configuration.  Which bits of that upper field
 * select profile/level is measured on silicon in R158 (see the table in
 * mtk-venc-mt673x.c); the driver only ever changes the whole upper word.
 */
#define VENC_REG_SPS_PROFILE	0x0008
#define VENC_SPS2_BASE		0x626e0000
#define VENC_SPS2_QP(qp)	((u32)((qp) * 4 + 3) << 8)
#define VENC_SPS2_FIXED		0x000000ae
#define VENC_SPS2_SYNTAX_MASK	0xfffe0000

/*
 * 0x00c: SPS/PPS pack #3 (entropy mode, transform 8x8, deblocking, ...).
 *
 * R158: this is the word that carries CABAC / 8x8 transform, i.e. the part of
 * the profile that is not in the SPS syntax flags.  The vendor library writes
 * 0x924e0000 for a Main-profile, CABAC, 8x8-transform encode and the live
 * Android capture writes 0x104e0000 (bit 31 clear = CAVLC, no 8x8) - the two
 * differ exactly in the entropy/transform bits.
 */
#define VENC_REG_SPS_PPS		0x000c
#define VENC_SPS_PPS_BASELINE		0x104e0000
#define VENC_SPS_PPS_MAIN		0x924e0000
/*
 * R172: the same word with the 8x8 transform bit clear.  Only bit 31 has been
 * shown to change what the engine codes (a single-bit poke of it left every
 * stream byte-identical while 0x030 bit 31 switched the slice syntax to
 * CABAC), so this is what the driver programs whenever CABAC is wanted with
 * t8x8 = 0: the pack word can then never promise a transform that the SPS and
 * the PPS do not declare.
 */
#define VENC_SPS_PPS_CABAC_NO8X8	0x904e0000

/* 0x024: macroblock counts: (total << 16) | (mb_height << 8) | mb_width. */
#define VENC_REG_MB_COUNT	0x0024
#define VENC_MB_COUNT(total, mw, mh) \
	(((u32)(total) << 16) | ((u32)(mh) << 8) | (u32)(mw))

/*
 * 0x028: source geometry.
 *   bits [31:17] = width
 *   bits [16:7]  = width
 *   bits [3:0]   = number of padding lines needed to fill the last macroblock
 *                  row, i.e. (-height) & 15
 * Verified against ten different (width, height) pairs.
 */
#define VENC_REG_GEOMETRY	0x0028
#define VENC_GEOMETRY(w, h)	(((u32)(w) << 17) | ((u32)(w) << 7) | \
				 ((u32)(-(int)(h)) & 0xf))

/*
 * 0x030: entropy coder of the picture command.
 *
 * R172: this is not a constant.  The vendor library writes 0xa7e00000 where
 * this driver wrote 0x07c00000.  The words differ in bits 31, 29 and 21 and
 * bit 31 is the one that matters: set, the engine codes CABAC slices, clear it
 * codes CAVLC (measured one bit at a time, comparing whole streams).  Bits 29
 * and 21 travel with the vendor word, change nothing measurable, and are
 * reproduced so the value matches the reference exactly.
 *
 * The coder has to be declared identically in four places - this register, the
 * pack word in 0x00c, profile_idc in the SPS and entropy_coding_mode_flag in
 * the PPS.  When only some of them agree the stream stops being decodable,
 * which is what round 161 measured as "Main profile does not work".
 */
#define VENC_REG_0030		0x0030
/* CAVLC, no transform (Baseline) */
#define VENC_0030_CAVLC		0x07c00000
/*
 * CABAC only: bit 31.  This is the word the engine takes when the PPS does not
 * declare transform_8x8_mode_flag, and the one measured to decode with it.
 */
#define VENC_0030_CABAC		0x87c00000
/*
 * CABAC *and* the 8x8 transform: K368 measured that bits 29/21 (which only the
 * vendor word carries) make the engine code 8x8 macroblocks.  A PPS that claims
 * the transform must go with this word and vice versa.
 */
#define VENC_0030_CABAC_8X8	0xa7e00000

/*
 * 0x048: bitstream buffer physical address >> 4.  Written twice per frame
 * (sequence and frame level), always the same value.
 */
#define VENC_REG_BS_ADDR		0x0048

/* 0x04c: (fps << 16) | 0x0503; low half constant on this part. */
#define VENC_REG_FPS		0x004c
#define VENC_FPS(fps)		(((u32)(fps) << 16) | 0x0503)

/* 0x050: constant on this part (bitstream buffer size is not encoded here). */
#define VENC_REG_0050		0x0050
#define VENC_0050_VALUE		0x00002308

/* 0x12c: constant on this part. */
#define VENC_REG_012C		0x012c
#define VENC_012C_VALUE		0x000001f4

/* ------------------------------------------------------------ frame level -- */

/*
 * 0x010: per-picture configuration.  Observed 0x0010b406 for an IDR and
 * 0x00108500 for an inter picture; the low bits also carry a "force intra"
 * flag in some vendor paths (0x...06/0x...07 seen with FORCE_INTRA_ON).
 */
#define VENC_REG_FRM_CFG	0x0010
#define VENC_FRM_CFG_BASE	0x0010b406
#define VENC_FRM_CFG_P		0x00000100

/*
 * 0x0010b406 is the picture configuration the vendor trace uses for the
 * sequence-header kick (frame 0, before the first picture).  It was the missing
 * command phase: without it nothing runs on silicon, with it the engine writes
 * the SPS and PPS itself.
 */
#define VENC_PIC_CFG_SEQHDR	0x0010b406

/*
 * Per-picture configuration word (0x010).  R157, measured on silicon:
 *
 *   0x0010b406  produces an IDR slice  (nal_ref_idc 3, nal_unit_type 5)
 *   0x00108400  produces a P slice     (nal_ref_idc 2, nal_unit_type 1)
 *
 * The live Android capture is consistent with this once the frame order is
 * read correctly: the first picture of a recording uses 0x0010b406 and every
 * following one 0x00108400 - i.e. this word selects the picture type, and the
 * "sequence header" phase the earlier rounds hypothesised is simply the IDR.
 */
#define VENC_PIC_CFG_IDR	0x0010b406
#define VENC_PIC_CFG_P		0x00108400

/* 0x014 / 0x018: frame number, identical in both. */
#define VENC_REG_FRM_NUM	0x0014
#define VENC_REG_FRM_NUM2	0x0018

/* 0x01c: rate-control housekeeping, always 0 with software RC. */
#define VENC_REG_FRM_RC		0x001c

/* 0x020: conditional (ViLTE / RFS paths only), left untouched here. */
#define VENC_REG_FRM_ALT	0x0020

/* 0x124 / 0x128: rate-control and buffer configuration. */
#define VENC_REG_RC_CFG		0x0124
#define VENC_REG_RC_BUF		0x0128
#define VENC_RC_BUF_VALUE	0x00010000

/* -------------------------------------------------------- memory pointers -- */

/*
 * 0x064: work buffer base >> 4.  The vendor library passes the base of the
 * buffer that holds the RCPU image at +0x58.
 */
#define VENC_REG_WORK_BASE	0x0064

/*
 * 0x068: RCPU code window, expressed as (work buffer + 0x10) >> 7.
 * On a 64 KiB-aligned buffer this is simply (base >> 7) + 0x1.
 */
#define VENC_REG_RCPU_WINDOW	0x0068
#define VENC_RCPU_WINDOW(base)	((u32)(((base) + 0x10) >> 7))

/* 0x06c / 0x070: two more work buffers, >> 4. */
#define VENC_REG_WORK_1		0x006c
#define VENC_REG_WORK_2		0x0070

/*
 * 0x074..0x088: the six frame planes, physical address >> 4.
 * The vendor library swaps the first four between encoder passes, i.e. the
 * "current" pair and the "reference" pair trade places every frame.
 */
#define VENC_REG_CUR_LUMA	0x0074
#define VENC_REG_CUR_CHROMA	0x0078
#define VENC_REG_REF_LUMA	0x007c
#define VENC_REG_REF_CHROMA	0x0080
#define VENC_REG_REC_LUMA	0x0084
#define VENC_REG_REC_CHROMA	0x0088

/*
 * 0x08c / 0x090: second view (3D / ViLTE).  Always written by the vendor
 * library even when the feature is disabled, so we mirror that.
 */
#define VENC_REG_VIEW2_LUMA	0x008c
#define VENC_REG_VIEW2_CHROMA	0x0090

/*
 * 0x094: source frame chroma >> 4.
 *
 * R156 live capture of a real 320x240 encode on Android: 0x094 - 0x06c is
 * exactly 0x12c0 (>>4), i.e. 0x12c00 bytes = 76800 = one 320x240 luma plane.
 * So on this BSP the source pair is 0x06c (luma) / 0x094 (chroma), while the
 * older userspace library we reverse-engineered put the pair at 0x06c / 0x070.
 * Both registers exist; the live driver is the authority for this part.
 */
#define VENC_REG_SRC_CHROMA	0x0094

/* ------------------------------------------------------------ status / irq -- */

/*
 * 0x058: start register.  Bit encoding is identical to the interrupt status
 * register: bit 0 = SPS, bit 1 = PPS, bit 2 = frame.  A complete encode is one
 * kick with bit 2.
 */
#define VENC_REG_START		0x0058
#define VENC_START_SPS		BIT(0)
#define VENC_START_PPS		BIT(1)
#define VENC_START_FRAME	BIT(2)
/* all three start bits, which is what produced interrupts on silicon */
#define VENC_START_ALL		0x3f

/* 0x05c: interrupt status, 0x060: acknowledge (write back what was read). */
#define VENC_REG_IRQ_STATUS	0x005c
#define VENC_REG_IRQ_ACK	0x0060
#define VENC_IRQ_SPS		BIT(0)
#define VENC_IRQ_PPS		BIT(1)
#define VENC_IRQ_FRAME		BIT(2)
#define VENC_IRQ_DRAM		BIT(3)
#define VENC_IRQ_PAUSE		BIT(4)
#define VENC_IRQ_SWITCH		BIT(5)

/*
 * 0x098: bytes produced by the command that just finished.  R156 briefly moved
 * this to 0x09c on the strength of a live capture; R157 settled it the hard way:
 * with the count read from 0x09c every SPS/PPS/frame command reported 0 or a
 * value larger than the whole buffer, while the same commands read from 0x098
 * report exactly 14 (SPS), 8 (PPS) and the slice length - and those bytes are
 * demonstrably in the buffer.  0x09c is a second, unrelated counter (it also
 * moves on its own), kept only for the diagnostics command.
 */
#define VENC_REG_BS_BYTES	0x0098
#define VENC_REG_BS_NOISE	0x009c

/* 0x0a4: interrupt enable mask; 0x3f enables all six sources. */
#define VENC_REG_IRQ_ENABLE	0x00a4
#define VENC_IRQ_ENABLE_ALL	0x3f

/*
 * 0x0a8: engine reset.  Vendor sequence, all in one go:
 *     write 0, write 0, read (poll for bit 0), write 1, read (poll for bit 0)
 * The "1" state means "out of reset / ready".
 */
#define VENC_REG_RESET		0x00a8
#define VENC_RESET_ASSERT	0x00000000
#define VENC_RESET_RELEASE	0x00000001
#define VENC_RESET_DONE		BIT(0)

/* 0x0ac: pause handshake, only used by the vendor timeout/retry path. */
#define VENC_REG_PAUSE		0x00ac

/* 0x0ec: engine enable, written 1 before a kick and 0 after completion. */
#define VENC_REG_ENABLE		0x00ec
#define VENC_ENABLE_ON		0x00000001
#define VENC_ENABLE_OFF		0x00000000

/* 0x0f4 / 0x0fc: written 0 by the sequence-level program. */
#define VENC_REG_00F4		0x00f4
#define VENC_REG_00FC		0x00fc

#endif /* __MTK_VENC_MT673X_REGS_H__ */
