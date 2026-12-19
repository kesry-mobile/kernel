// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6737/MT6735 VENC -- mainline H.264 hardware encoder.
 *
 * The VENC block is a register-programmed H.264 encoder: an ARM "RCPU" core
 * runs a microcode image out of DRAM and drives the CABAC/CAVLC, motion
 * estimation and bitstream writer pipelines.  A frame is one register program
 * followed by one kick, and the engine reports the encoded byte count in a
 * register.  Everything the block needs is in DRAM and reachable through the
 * IOMMU, so a mainline driver is a plain register driver - there is no VPU or
 * SCP firmware hand-off involved on this part.
 *
 * This driver is the encoder counterpart of mtk-vdec-mt673x.  The register
 * semantics come from a captured Android encode (see notes/round149-venc-oracle.md
 * and notes/venc-trace-320x240.txt); the register header documents every offset
 * and which evidence established it.
 *
 * Bring-up is deliberately split from the V4L2 path: nothing touches the block
 * at probe time, and a set of debugfs commands powers the encoder up, reads its
 * identification registers, runs the reset handshake and (later) kicks a single
 * frame.  On this board a register access to an unclocked or wedged video block
 * hangs the AXI interconnect and takes the whole phone down, so every access
 * stays behind an explicit, reviewable command.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "mtk-venc-mt673x-regs.h"
#include "mtk-venc-mt673x-rcpu.h"

/*
 * R165: how much room the bitstream buffer must have left for an access unit to
 * be believable.  The engine writes into a window of v->bs_size bytes and 0x098
 * reports the byte count; a picture that filled the window is not a picture, so
 * anything within this guard of the end is treated as "did not fit".
 */
#define MTK_VENC_BS_GUARD	4096

/*
 * R173: header buffers.
 *
 * The SPS this driver writes carries a full VUI - aspect ratio, video signal,
 * timing, an HRD block and the bitstream restriction - which is ~40 bytes once
 * the HRD's bit_rate_value_minus1 / cpb_size_value_minus1 ue(v) fields have the
 * length a multi-megabit rate needs.  The old 64-byte buffer was only enough
 * while the *conservative* bound in mtk_venc_nal_wrap() held, which capped the
 * RBSP at 38 bytes and therefore at about 2.1 Mbit/s.
 */
#define MTK_VENC_SPS_MAX	96
#define MTK_VENC_PPS_MAX	32

#define MTK_VENC_DRIVER_NAME	"mtk-venc-mt673x"

#define MTK_VENC_MIN_W		64
#define MTK_VENC_MIN_H		64
#define MTK_VENC_MAX_W		1920
/*
 * R169: height is not capped at 1088.  What the block is limited by is
 * picture area (level 3.1: 3600 macroblocks), and the vendor's own
 * 720x1280 screen recordings prove a 1280-high picture is fine - it is the
 * same area as 1280x720.  MTK_VENC_MAX_PIXELS is the real limit and is
 * enforced in mtk_venc_frame_size_apply().
 */
#define MTK_VENC_MAX_H		1280
#define MTK_VENC_MAX_PIXELS	(MTK_VENC_MAX_W * 1088)

/*
 * R169: the block is limited by picture area (level 3.1), so a format
 * request is fitted by shrinking the height until it fits.  This has to
 * happen in the format path, not at start_streaming: a client that is
 * told 1920x1280 would hand over 1920x1280 frames and get a 1088-line
 * picture.
 */
static void mtk_venc_fit_area(u32 *w, u32 *h)
{
	if (*w * *h > MTK_VENC_MAX_PIXELS)
		*h = ALIGN(max_t(u32, MTK_VENC_MIN_H,
				   MTK_VENC_MAX_PIXELS / *w), 16);
}


/*
 * The VENC hardware codes 32x32 super-blocks, so both the source frame and the
 * reconstructed frame are allocated with the height rounded up to 32 lines.
 * The vendor allocator asks for exactly 2:1 luma/chroma blocks of that size
 * (320x240 -> 0x14000 luma, 0xa000 chroma), which is what these two helpers
 * reproduce.
 */
/*
 * R156: the vendor address pairs settle the alignment.  The live 320x240
 * encode puts the source chroma exactly 0x12c00 bytes above the source luma,
 * and 0x12c00 = 76800 = 320 * 240: the plane pitch is w and the height is only
 * macroblock aligned, not 32-line aligned.  With ALIGN(h, 32) our chroma sat at
 * 81920 instead of 76800, i.e. every plane pointer we published was wrong for
 * any height that is not a multiple of 32.
 */
#define MTK_VENC_ALIGN_H(h)	ALIGN((h), 16)
#define MTK_VENC_LUMA_SIZE(w, h)	((w) * MTK_VENC_ALIGN_H(h))
#define MTK_VENC_CHROMA_SIZE(w, h)	((w) * MTK_VENC_ALIGN_H(h) / 2)

/* Bitstream buffer handed to one frame. */
#define MTK_VENC_BS_MIN_SIZE	SZ_256K

#define MTK_VENC_VMODE_SPS	0
#define MTK_VENC_VMODE_PPS	1
#define MTK_VENC_VMODE_FRAME	2

/* ----------------------------------------------------------------- params -- */

/*
 * hw=0 keeps every m2m job off the hardware: the job is completed with an error
 * and a line in dmesg.  Bring-up and experimentation go through the debugfs
 * commands instead, so a half-finished frame program can never be reached by a
 * normal V4L2 client.
 */
static bool hw_enable = true;
module_param_named(hw, hw_enable, bool, 0644);
MODULE_PARM_DESC(hw, "let V4L2 jobs drive the encoder block (default: on)");

static uint venc_qp = 26;
module_param_named(qp, venc_qp, uint, 0644);
MODULE_PARM_DESC(qp, "initial frame QP (the vendor software rate control starts near 22-26)");

static uint venc_fps = 30;
module_param_named(fps, venc_fps, uint, 0644);
MODULE_PARM_DESC(fps, "frame rate programmed into the sequence-level registers");

static uint venc_gop = 30;
module_param_named(gop, venc_gop, uint, 0644);
MODULE_PARM_DESC(gop, "intra period in frames (1 = every frame is an IDR)");

/*
 * Where the RCPU image lives inside the work buffer, and how the two work-buffer
 * pointers are derived from a physical address.  Both come straight from the
 * captured vendor program; they are module parameters because the exact
 * derivation is the one thing the oracle trace could not pin down (0x064 and
 * 0x068 clearly do not describe the same buffer in that trace).
 */
static uint rcpu_offset;
module_param_named(rcpu_off, rcpu_offset, uint, 0444);
MODULE_PARM_DESC(rcpu_off, "offset of the RCPU image inside its buffer");

/*
 * R158 bring-up knobs: the two "syntax pack" words (0x008 / 0x00c) carry the
 * profile, the level, the entropy mode and the transform flags, but which bit
 * is which can only be settled by writing candidates into a live engine and
 * looking at the SPS it emits.  0 means "use the measured table in
 * mtk_venc_profiles[]", any other value overrides the whole word.  These are
 * removed once the table is complete.
 */
static uint sps2_override;
module_param_named(sps2, sps2_override, uint, 0644);
MODULE_PARM_DESC(sps2, "override the 0x008 syntax pack (0 = profile table)");

static uint sps3_override;
module_param_named(sps3, sps3_override, uint, 0644);
MODULE_PARM_DESC(sps3, "override the 0x00c syntax pack (0 = profile table)");

/*
 * R161: who writes the sequence headers.
 *
 *   0  the engine's own SPS/PPS (0x058 = 1 / 2), which is what every round
 *      before 161 did
 *   1  the driver writes the SPS and the PPS, the engine only produces the
 *      slice (default)
 *   2  the driver writes them *and* asks the engine for its version, comparing
 *      the two byte by byte in the mirror configuration (validation harness:
 *      the generated header must be identical to the engine's)
 *   3  like 1, but the engine's headers are still generated so the intended
 *      differences (reference count, VUI) are logged per picture
 *
 * The engine's SPS is fixed at profile 66, level 3.1, max_num_ref_frames = 2 and
 * no VUI, none of which corresponds to a register this driver can reach, so the
 * sequence-level syntax has to come from software to be mainline-correct.
 */
static uint swhdr = 1;
module_param_named(swhdr, swhdr, uint, 0644);
MODULE_PARM_DESC(swhdr, "0 = engine SPS/PPS, 1 = driver writes them, 2 = compare, 3 = compare (mainline values)");

/*
 * R161: CABAC.  The vendor library asks for Main profile and its PPS says
 * entropy_coding_mode = 1, so the block can encode CABAC; whether the *engine*
 * actually does is measured in this round (see the notes).  -1 = follow the
 * profile (Baseline => CAVLC, Main/High => CABAC), 0/1 force it.
 */
static int swcabac = -1;
module_param_named(swcabac, swcabac, int, 0644);
MODULE_PARM_DESC(swcabac, "force CABAC off/on (-1 = follow the profile)");

/*
 * R172: the 8x8 transform.
 *
 * The Main/High pack word 0x924e0000 turns CABAC *and* the 8x8 transform on,
 * and a stream that uses the transform needs transform_8x8_mode_flag = 1 in
 * the PPS plus a High-profile SPS.  R172 measured that CABAC itself comes from
 * 0x030 bit 31 alone, and that the transform-on combination is what made the
 * round-161 Main-profile streams undecodable, so the default is off: CABAC
 * without it already removes 2.2-3.3x of the bitstream and decodes to
 * pixel-identical output.  Set to 1 to experiment with the transform.
 */
static int t8x8 = -1;
module_param_named(t8x8, t8x8, int, 0644);
MODULE_PARM_DESC(t8x8, "8x8 transform: -1 follow the profile, 0 force off, 1 force on");

/*
 * R161 used to hide Main/High behind this switch because their slices came out
 * undecodable.  R172 found the actual fault: the pack word asked for CABAC
 * while the driver's own PPS declared CAVLC, and the 8x8 flag was set from the
 * same single bit.  With the entropy mode and the transform declared
 * consistently (see t8x8) Main produces a valid CABAC stream that is 2.2-3.3x
 * smaller than the Baseline one, so the menu offers it by default now.
 * exp_main = 0 hides Main/High again for a client that must not see them.
 */
static bool exp_main = true;
module_param_named(exp_main, exp_main, bool, 0644);
MODULE_PARM_DESC(exp_main, "offer Main/High profile in the control menu (experimental)");

/*
 * R162 test hook: make the next N picture kicks fail (the command is issued with
 * an empty start mask, so the status bit never arrives).  This is the only way to
 * exercise the recovery path on purpose - a real wedge cannot be scheduled - and
 * it is what the acceptance run uses to prove that a failed kick recovers and
 * turns the next picture into an IDR.
 */
static uint kick_fault;
module_param_named(kick_fault, kick_fault, uint, 0644);
MODULE_PARM_DESC(kick_fault, "fail the next N picture kicks (recovery test)");

/*
 * R164: the SPS's HRD block (see mtk_venc_sps_build()).
 *
 * -1 (default) writes it for rate-controlled streams that ask for CBR, 0 never
 * writes it, 1 always does.  HRD is a promise about the bitstream buffer, so it
 * only makes sense where the rate controller actually holds a rate; a fixed-QP
 * stream has no rate to promise and gets no block.
 *
 * R167: this was briefly changed to 0 on the strength of a 8.6 dB measurement
 * that turned out to be the measurement, not the stream - see
 * tools/rawpsnr.py and notes/round167-measurement-trap.md.  Comparing raw
 * planes puts every variant of this driver's VUI within 0.06 dB of the engine's
 * own stream, HRD or not, so the block stays.
 */
static int hrd = -1;
module_param_named(hrd, hrd, int, 0644);
MODULE_PARM_DESC(hrd, "SPS HRD block (-1 = CBR streams, 0 = never, 1 = always)");

/*
 * R165: how much bitstream the HRD block promises the decoder's CPB, expressed
 * in milliseconds of the stream's own target rate.
 *
 * 1000 is what the rate controller actually keeps: it hands out one second of
 * pictures worth of bits (gop_budget = bitrate/fps*gop), so a one-second buffer
 * is the smallest one that cannot overflow by construction.  The knob exists
 * because "smallest that cannot overflow" is a claim that has to be *measured*:
 * tools/cpb-check.py replays the real access-unit sizes through the leaky
 * bucket the SPS describes, and with cpb_ms = 500 it shows exactly which
 * pictures break it.  Lower values are only for that experiment.
 */
static int cpb_ms = 1000;
module_param_named(cpb_ms, cpb_ms, int, 0644);
MODULE_PARM_DESC(cpb_ms, "HRD CPB size in ms of the target bit rate (default 1000)");

/*
 * R165 test hook: OR a mask into one register of the *picture* programme, once,
 * for the next encode.
 *
 * Item 1 of R165 asks whether the block can be made to emit more than one slice
 * per picture.  The vendor library cannot answer that (its fgMultiSlice field is
 * never read - see notes/round165), so the only way left is to set candidate
 * bits in the words that are not fully understood and scan the resulting
 * bitstream for extra NAL units.  The register keeps every bit the driver
 * already programs and only adds the mask, so a bit that does nothing costs one
 * picture and the stream stays decodable.
 */
/*
 * R171: inter-picture configuration word (0x010).
 *
 * The vendor library writes 0x00108400 for an inter picture; this driver has
 * always written 0x0010b506 (the IDR word with bit 0x100 set).  Both produced a
 * P slice, so it was never revisited - but R169/170 measured that inter pictures
 * cost almost as much as IDRs (5.2 kB vs 8.8 kB; a *flat* picture still costs
 * 4.1 kB where tens of bytes would be correct).  This knob lets the two words be
 * compared on the same content:
 *   0 = 0x0010b506 (driver, R157..R170)
 *   1 = 0x00108400 (vendor trace)
 *   2 = 0x00108500 (vendor word with the driver's 0x100 bit kept)
 */
static uint pcfg;
module_param_named(pcfg, pcfg, uint, 0644);
MODULE_PARM_DESC(pcfg, "inter-picture 0x010 value: 0 = driver 0x10b506, 1 = vendor 0x108400, 2 = 0x108500");

/*
 * R171: persistent register poke for scanning (see the scan in notes/round171).
 *
 * poke_or is ORed into the register at poke_off before every picture's kick, on
 * top of whatever the driver programmed.  probe_off/probe_mask stay the one-shot
 * version used by the bring-up tests.
 */
static uint poke_off;
static uint poke_or;
module_param_named(poke_off, poke_off, uint, 0644);
module_param_named(poke_or, poke_or, uint, 0644);
MODULE_PARM_DESC(poke_off, "register offset to OR poke_or into before every picture (0 = off)");
MODULE_PARM_DESC(poke_or, "mask ORed into poke_off before every picture");
static uint probe_off;
static u32 probe_mask;
module_param_named(probe_off, probe_off, uint, 0644);
MODULE_PARM_DESC(probe_off, "register offset to OR a mask into, next picture only (0 = off)");
module_param_named(probe_mask, probe_mask, uint, 0644);
MODULE_PARM_DESC(probe_mask, "mask ORed into probe_off for the next picture");

/*
 * R165: size of the two motion-vector / reconstruction workspaces (0x084, 0x088)
 * in KiB, 0 = the historical 64 KiB.  See the comment where they are allocated:
 * a 720p picture at a low quantiser makes the engine report a DRAM error with
 * the 64 KiB buffers, so the real requirement is measured with this knob.
 */
static uint mv_kb;
module_param_named(mv_kb, mv_kb, uint, 0644);
MODULE_PARM_DESC(mv_kb, "MV/REC workspace size in KiB (0 = 64 KiB, the historical value)");

/*
 * R166: the highest quantiser an *inter* picture may use.
 *
 * Measured on silicon, 720p, fixed QP, one GOP, scored against the source as the
 * decoder reconstructs it:
 *
 *   QP 40 -> 37.7 dB    QP 44 -> 35.6 dB    QP 45 -> 36.4 dB
 *   QP 46 ->  8.5 dB    QP 47 ->  8.8 dB    QP 48 -> 10.2 dB    QP 51 ->  9.7 dB
 *
 * The break is a cliff between 45 and 46, not a gradual loss, and it is specific
 * to the inter path: with gop = 1 (every picture an IDR) QP 48 and 51 decode at
 * 35.5 / 34.7 dB and their chroma is alive.  The slice headers are identical on
 * both sides of the cliff (same fields, slice_qp_delta 19 vs 20, same deblocking
 * fields), and the vendor's own encoder - driven from Android in this round -
 * emits QP 49..51 pictures that decode cleanly, because at those quantisers its
 * pictures are almost entirely skipped (mean 467 bytes) and its reference never
 * has to agree with a picture full of coded residuals.
 *
 * So the block reconstructs inter pictures with a reference the decoder does not
 * share above QP 45.  A driver must not emit that: the ceiling is therefore
 * enforced here rather than left to the client, and a rate that cannot be met
 * within it is overshot honestly instead of producing a stream that does not
 * decode.  0 disables the clamp (for experiments only).
 */
static int qp_inter_max = 45;
module_param_named(qp_inter_max, qp_inter_max, int, 0644);
MODULE_PARM_DESC(qp_inter_max, "highest QP for inter pictures (45 = measured limit, 0 = no clamp)");

/*
 * R167: what the rate controller is told a picture spent.
 *
 * The controller is fed the size of what the engine wrote, and the driver puts
 * SPS + PPS (+ now SEI) in front of the access unit.  Those bytes are not
 * picture data: they are the same shape on every stream and they are not what
 * the client's bitrate is about.  Charging them to the controller makes a
 * header that grew (a VUI, an HRD block) look like a picture that overspent,
 * which is the size of the gap R166 could not explain between a stream carrying
 * the engine's headers and one carrying ours.  The default now counts the
 * slice; 1 keeps the old bookkeeping for an A/B.
 */
static uint rc_hdr = 1;
module_param_named(rc_hdr, rc_hdr, uint, 0644);
MODULE_PARM_DESC(rc_hdr, "charge SPS/PPS/SEI bytes to the rate controller as well (0 = slice only)");

/*
 * R169: how far a picture may deviate from its allowance before the per-picture
 * loop moves the quantiser, in percent on top of the 3% dead band.
 *
 * R168 measured the vendor's own streams: frame-size CV 0.88-2.74 against our
 * 0.06.  A stream in which every picture is the same size is a stream whose hard
 * pictures were starved and whose easy pictures wasted bits; the vendor lets the
 * size swing and spends where the content needs it.  The loop is what forbids
 * that, so this widens its tolerance: 0 keeps R164, 50 means "a picture may be
 * 1.5x its allowance before anything moves", 200 means 3x.  The GOP-level search
 * still holds the rate, which is what the measurement has to confirm.
 */
static uint rc_freedom;
module_param_named(rc_freedom, rc_freedom, uint, 0644);
MODULE_PARM_DESC(rc_freedom, "per-picture allowance tolerance in percent on top of the 3% dead band");

/*
 * R167: how often the engine's own sequence-header command runs.
 *
 * R166 measured that issuing it before the first picture instead of never is
 * worth 1.8 dB and made it "once per stream", which is what the vendor does.
 * This knob issues it before *every* picture, so "the command's cadence" and
 * "the header bytes" can be measured as separate causes.
 */
static uint hdr_each;
module_param_named(hdr_each, hdr_each, uint, 0644);
MODULE_PARM_DESC(hdr_each, "run the engine SPS/PPS command before every picture (0 = once per stream)");

/*
 * R167: HRD signalling.
 *
 * R164 declared an HRD in the VUI when a rate is promised, but a decoder cannot
 * run that model without the SEI messages that drive it: buffering_period()
 * initialises the CPB and pic_timing() says when each picture leaves it.  A
 * stream that declares an HRD and ships no SEI is a stream whose HRD a
 * conformant decoder has to ignore.  Both are written now; 0 restores the R166
 * bitstream for comparison.
 */
static int sei = 1;
module_param_named(sei, sei, int, 0644);
MODULE_PARM_DESC(sei, "write HRD buffering_period/pic_timing SEI alongside a VUI HRD (1 = on)");

/*
 * R167: where the scene detector looks.
 *
 * R165 detects a cut from the *produced* size, which can only work after the
 * picture that hit the cut has already been paid for: it is encoded as an inter
 * picture, blows the rate, and the *next* picture becomes the IDR.  Looking at
 * the source makes the cut picture itself the IDR - one picture earlier and
 * without the overshoot.  The digest is the luma plane sampled on an 8x8 grid,
 * so the comparison is cheap and needs no frame copy or allocation.
 */
static uint scene_sad = 1;
module_param_named(scene_sad, scene_sad, uint, 0644);
MODULE_PARM_DESC(scene_sad, "detect scene cuts from the source frames (1) instead of from the produced size (0)");

/* ---------------------------------------------------------------- structs -- */

struct mtk_venc;

struct mtk_venc_ctx {
	struct v4l2_fh		fh;
	struct mtk_venc		*venc;
	struct v4l2_m2m_ctx	*m2m_ctx;

	/*
	 * R167: input-side scene detector.  sad_prev holds the previous
	 * source frame's luma on an 8x8 grid and sad_ema the running mean
	 * difference of the same measure, so a cut is "much bigger than this
	 * stream's normal motion" rather than a fixed threshold.
	 */
	u8			*sad_prev;
	u32			sad_samples;
	u32			sad_ema;
	bool			sad_ready;
	struct v4l2_pix_format_mplane out_fmt;	/* NV12 source */
	struct v4l2_pix_format_mplane cap_fmt;	/* H.264 bitstream */
	u32			job_count;

	/*
	 * R158: this is a stateful encoder, so every parameter a client can
	 * change is a per-instance V4L2 control (the mainline m2m pattern; the
	 * driver used to read module parameters, which cannot work with more
	 * than one client).
	 */
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl	*ctrl_bitrate;
	struct v4l2_ctrl	*ctrl_bitrate_mode;
	struct v4l2_ctrl	*ctrl_gop;
	struct v4l2_ctrl	*ctrl_i_qp;
	struct v4l2_ctrl	*ctrl_p_qp;
	struct v4l2_ctrl	*ctrl_min_qp;
	struct v4l2_ctrl	*ctrl_max_qp;
	struct v4l2_ctrl	*ctrl_profile;
	struct v4l2_ctrl	*ctrl_level;
	struct v4l2_ctrl	*ctrl_force_key;
	/* R174: the two syntax tools the profile implies, as real controls */
	struct v4l2_ctrl	*ctrl_entropy;
	struct v4l2_ctrl	*ctrl_8x8;
	/* R176: per-picture-type quantiser windows and two AU-level switches */
	struct v4l2_ctrl	*ctrl_i_min_qp;
	struct v4l2_ctrl	*ctrl_i_max_qp;
	struct v4l2_ctrl	*ctrl_p_min_qp;
	struct v4l2_ctrl	*ctrl_p_max_qp;
	struct v4l2_ctrl	*ctrl_repeat_seq;
	struct v4l2_ctrl	*ctrl_aud;

	/*
	 * The block has no rate-control hardware at all: the vendor library
	 * implements CBR in software and writes a fresh QP into 0x004/0x008
	 * before every frame (R150 established that the bitrate never reaches a
	 * register).  This is the same idea, one frame of history at a time.
	 */
	u32			rc_qp;		/* QP the last picture used (integer) */
	bool			rc_inited;
	/*
	 * R164: the quantiser is carried in 1/16 QP units and the picture quantiser
	 * is dithered around it.
	 *
	 * The engine takes one integer QP per picture (there is no slice-segmentation
	 * register, see the notes), so the smallest rate step the block can make is
	 * one whole QP = 8-11% of the bits.  That is why R162/R163 could not get
	 * gop < fps closer than a couple of percent: the controller was quantised
	 * twice, once by the encoder and once by its own integer arithmetic.  A
	 * fractional nominal QP plus Bresenham dithering fixes the second one: the
	 * shortfall of one picture is carried into the next, so over a GOP the
	 * average quantiser is the fractional value the controller asked for
	 * (16 levels per QP instead of 1).
	 */
	s32			rc_qp_q4;	/* nominal QP, 1/16 units */
	u32			rc_dither;	/* 0..15, carries the fraction */
	/*
	 * R161: the rate controller works on a GOP budget instead of a single
	 * frame.  An IDR costs several times an inter picture, so a controller
	 * that only looks at one frame at a time either starves the GOP or lets
	 * the IDR through and never pays the debt back (R160 measured +15% at
	 * 512 kbit/s for exactly that reason).  These four fields are the state
	 * of the current GOP and the allowance the running picture was given.
	 */
	u32			rc_gop_frames;	/* pictures encoded since the IDR */
	u64			rc_gop_bits;	/* bits they produced */
	u64			rc_frame_target;/* bits allowed for that picture */
	/*
	 * R162: one-pole average of the bits per picture over roughly one second,
	 * for the long-term rate (the GOP budget alone drifts when the GOP length
	 * is not a multiple of the frame rate).
	 */
	s64			rc_avg_bits;
	/*
	 * R163: discrete per-GOP quantiser search.
	 *
	 * A GOP shorter than a second leaves the per-picture loop too few pictures
	 * to settle: at gop = 10 it starts from the quantiser the previous GOP
	 * dragged in (usually the high end, because that GOP had spent its budget)
	 * and never converges before the GOP ends - R162 measured -5% over three
	 * GOPs that way, and one QP step is worth 8-11% of the bits, so no
	 * per-picture correction can land on the budget from such a start.
	 *
	 * The GOP is therefore also the unit that counts: its total bits and the
	 * mean quantiser it used are measured, the total is projected for each
	 * candidate quantiser with the same half-bits-per-6-QP model the step
	 * calculator uses, and the winner becomes the state the next GOP starts
	 * from.  rc_gop_base therefore tracks "the quantiser this content wants",
	 * not "the quantiser the last picture needed".  R164 keeps it in 1/16 units
	 * and locates the minimum between the two best candidates with a parabola,
	 * so the base is continuous even though the candidates are not.
	 */
	s32			rc_gop_base_q4;	/* QP the next GOP starts from, 1/16 */
	u32			rc_gop_qp_sum;	/* sum of the QP over the current GOP, 1/16 */
	u32			rc_gop_qp_n;	/* pictures contributing to the sum */
	/*
	 * R175: the block's own bits-per-QP slope, in 1/16 QP per doubling, and the
	 * two-picture measurement it is refined from.
	 *
	 * Every step this controller makes is "this picture wants d QP", and d has
	 * to come from a model of bits(qp).  The textbook model is a halving per
	 * 6 QP; measured on this block at 720p the inter pictures go from 5965 B at
	 * QP 26 to 2070 B at QP 42 - a halving per 10.5 QP.  With the textbook slope
	 * the controller can only ever ask for 6 QP, so a picture three times its
	 * allowance walked 26 -> 32 -> 38 -> 43 over four pictures instead of
	 * landing on 42 in one, and that transient was the whole frame-size CV of a
	 * 512 kbit/s stream (0.40 measured, against 0.04 once the level is found).
	 *
	 * The estimate is only taken from consecutive inter pictures whose
	 * quantisers differ by at least 3 QP: closer than that the content change
	 * between two pictures is larger than the quantiser change, so the ratio
	 * would measure the scene, not the block.
	 */
	s32			rc_slope_q4;	/* QP per doubling of the bits, 1/16 */
	u32			rc_slope_n;	/* how many measurements refined it */
	s32			rc_prev_qp;	/* previous inter picture, for the slope estimate */
	u64			rc_prev_bits;
	bool			rc_prev_valid;
	/*
	 * R175: the first inter picture of a stream starts at the quantiser the IDR
	 * came to rest at instead of at the client's constant-quality seed.  The
	 * controller has no other measurement of this content yet, and a P picture
	 * seeded three quantisers too fine spends three times its allowance.
	 */
	bool			rc_seed_pending;
	u32			rc_last_idr_qp;
	/*
	 * R163: a stream that runs on a fixed quantiser has no bit-rate control,
	 * so its rate is only known after the fact.  The level's MaxBR is still a
	 * conformance limit, so the driver watches the measured rate and says so
	 * once instead of silently emitting a stream that violates its own level.
	 */
	s64			cqp_avg_bits;
	bool			cqp_rate_warned;
	/*
	 * R165: a picture that blew through several times its allowance means the
	 * content changed under the reference, not that the quantiser was wrong.
	 * Answering it with a coarser quantiser punishes the *next* GOP for a scene
	 * the last one saw; the vendor does the thing every encoder does and starts
	 * a new GOP there.  Set by the rate controller after the offending picture,
	 * consumed by the next device_run().
	 */
	bool			rc_scene_idr;
	/* R166: say it once per stream when the inter QP ceiling is enforced */
	bool			qp_clamp_warned;
	/*
	 * How many pictures may not be tested for a scene change after one was
	 * found.  A cut makes the following pictures expensive too while the
	 * one-second average is still the *old* scene's, so without this the
	 * detector sees "another cut" a picture later and the stream becomes a
	 * chain of IDRs (measured on the first R165 run: IDRs at 16, 18 and 20).
	 */
	u32			rc_scene_hold;
	bool			force_key;	/* FORCE_KEY_FRAME pending */
	/*
	 * R176: the sequence-header bookkeeping belongs to the *stream*, not to
	 * the device.  It used to live in struct mtk_venc, so two instances kept
	 * telling each other "the headers changed" and forced an IDR on every
	 * picture of both streams.
	 */
	u8			sps_sent[64];
	u32			sps_sent_len;
	u8			pps_sent[32];
	u32			pps_sent_len;
	bool			hdr_sent;	/* the stream has seen a header */
	bool			hdr_sent_once;	/* ... and REPEAT_SEQ_HEADER = 0 used it */


	u32			frame_num;	/* pictures in this stream, for diagnostics */
	u32			gop_pics;	/* pictures since the last IDR (frame_num) */
	struct v4l2_fract	timeperframe;
};

struct mtk_venc {
	struct device		*dev;
	void __iomem		*base;
	struct clk		*clk;
	struct clk		*clk_larb;
	struct device		*larb_dev;
	/*
	 * R156: the encoder's AXI master is arbitrated by SMI LARB3, and whether
	 * it may master the bus at all is decided by two register blocks that
	 * live *outside* the VENC page we already map:
	 *
	 *   0x17001000  SMI LARB3     (per-port enable / M4U routing)
	 *   0x17000000  VENCSYS       (clock gate block, CG_CON)
	 *
	 * A kick that reports "frame done" while not one byte reaches DRAM is
	 * exactly what a closed bus path looks like, so these two pages are
	 * mapped on demand and exposed through the "smi" / "smiw" commands.
	 */
	void __iomem		*larb_base;
	void __iomem		*cg_base;

	struct v4l2_ctrl_handler	ctrl_handler;
	struct v4l2_device	v4l2_dev;
	struct video_device	vdev;
	struct v4l2_m2m_dev	*m2m_dev;
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	struct media_device	mdev;
	bool			mc_registered;
#endif

	struct mutex		lock;		/* video node serialisation */
	struct mutex		hw_lock;	/* engine serialisation */

	bool			powered;
	int			irq;
	bool			irq_enabled;
	struct completion	done;
	u32			last_irq_status;

	/*
	 * R152: the RCPU image *is* published, through 0x08c.  The reference
	 * vendor trace writes 0x08c = 0x00043600 and 0x090 = 0x00043400, which
	 * decode (<<4) to exactly the two allocations the oracle log names
	 * "#03 = 0x4040 bytes = RCPU microcode" and "#02 = 0x400 bytes = small
	 * param buffer".  r149's "microcode at work-buffer + 0x58" was a
	 * misreading of that trace, so the image is copied at offset 0 and the
	 * pair gets its own page-aligned allocations.
	 */
	void			*rcpu_cpu;
	dma_addr_t		rcpu_dma;
	size_t			rcpu_size;
	/* the small parameter block behind 0x090 */
	void			*rparam_cpu;
	dma_addr_t		rparam_dma;
	/* the scratch region behind 0x06c / 0x070 */
	void			*scratch_cpu;
	dma_addr_t		scratch_dma;
	size_t			scratch_size;
	/* motion-vector workspaces behind 0x084 / 0x088 */
	void			*mv1_cpu;
	dma_addr_t		mv1_dma;
	void			*mv2_cpu;
	dma_addr_t		mv2_dma;
	size_t			mv_size;
	/*
	 * Every buffer above, plus the frames and the bitstream buffer, is
	 * allocated with dma_alloc_pages() instead of dma_alloc_coherent(): the
	 * block sits behind the M4U IOMMU, so the memory does not have to be
	 * physically contiguous, and the board's 96 MB CMA pool has nothing left
	 * for 120 KiB frame buffers (CmaFree measured at 136 kB).
	 */
	struct page		*rcpu_page;
	struct page		*rparam_page;
	struct page		*scratch_page;
	struct page		*mv1_page;
	struct page		*mv2_page;
	struct page		*cur_page;
	struct page		*ref_page;
	struct page		*bs_page;

	/* one NV12 source frame plus its 32-line aligned geometry */
	void			*cur_cpu;
	dma_addr_t		cur_dma;
	void			*ref_cpu;
	dma_addr_t		ref_dma;
	size_t			frame_size;	/* luma + chroma, one block each */
	u32			frame_w, frame_h;
	/*
	 * R176: the size the client asked for.  The engine codes a macroblock
	 * aligned picture, so for 1920x1080 this is 1920x1080 while frame_h is
	 * 1088: the source copy pads the difference and the SPS crops it away.
	 */
	u32			disp_w, disp_h;
	bool			src_swap;	/* NV21 source: chroma pairs come swapped */

	/* bitstream out */
	void			*bs_cpu;
	dma_addr_t		bs_dma;
	size_t			bs_size;
	size_t			bs_len;

	/*
	 * R157: the engine writes the SPS, the PPS and the picture each at offset
	 * zero of the bitstream buffer, one command at a time, so an Annex-B access
	 * unit has to be assembled by the driver: capture each command's bytes into
	 * these small buffers, then write SPS + PPS + slice into the front of the
	 * bitstream buffer.  The slice needs its own staging buffer because it can
	 * be almost as large as the bitstream buffer itself.
	 */
	u8			sps[MTK_VENC_SPS_MAX];
	u32			sps_len;
	u8			pps[32];
	u32			pps_len;
	/*
	 * R164: the sequence headers the last access unit actually carried.
	 * H.264 7.4.1.2.3 wants an IDR with any SPS change, because a decoder may
	 * not be able to reconcile a new SPS with the reference pictures that were
	 * decoded under the old one - so the driver compares the headers it is
	 * about to send with these and turns the picture into an IDR if they moved.
	 */
	/* R176: bytes the frame buffers were allocated with (they never shrink) */
	size_t			frame_cap;
	/* R176: whose picture the single reference buffer holds, or NULL */
	struct mtk_venc_ctx	*ref_owner;
	/*
	 * R166: whether the engine's own sequence-header command has been run for
	 * this stream.  It is not only an output path: running it changes the way
	 * the following pictures are encoded (measured +1.8 dB at 2 Mbit/s when it
	 * is run before the first picture instead of not at all), so with swhdr = 1
	 * it is issued once per stream and its bytes are thrown away.
	 */
	bool			hdr_engine_done;
	/* R171: one log line per stream for the persistent poke */
	bool			poke_reported;
	void			*slice_cpu;
	size_t			slice_cap;
	u32			slice_len;
	/*
	 * R167: HRD SEI.  One buffering_period per IDR (it initialises the
	 * CPB) and one pic_timing in front of every picture (it is constant
	 * for a stream: the delay belongs to the rate, not the picture).
	 */
	u8			sei_bp[64];
	/* how many bytes of the last access unit were headers (R168) */
	u32			au_hdr_len;
	u32			sei_bp_len;
	u8			sei_pt[32];
	u32			sei_pt_len;
	u32			pic_cfg;	/* picture config used for the frame phase */

	/* engine bookkeeping */
	u32			frame_num;
	bool			last_idr;
	u32			jobs_ok;
	u32			jobs_err;
	/*
	 * R162: engine recovery.  A kick that comes back without its status bit
	 * means the block stopped talking; the only way back that R157..R161
	 * found is to power the domain down and up again, after which the stream
	 * needs an IDR (the engine lost its reference picture).
	 */
	u32			recoveries;
	bool			need_idr;
	/*
	 * R165: set when the picture that just went out had to be retried at a
	 * coarser quantiser (it did not fit the bitstream window, or the block did
	 * not answer).  The GOP around such a picture is not scored, exactly like
	 * a GOP cut short by a scene change.
	 */
	bool			rc_no_settle;
	/*
	 * R165: 1/16-QP floor learned from a picture the block could not encode.
	 * The rate controller never asks for less than this again for the rest of
	 * the stream (the client's own MIN_QP control still wins above it).
	 */
	s32			rc_qp_floor_q4;

	/*
	 * R158: per-job configuration.  device_run() copies the client's
	 * controls in here before it programs the block, the debugfs path leaves
	 * the module-parameter defaults in place, and mtk_venc_program_frame()
	 * reads only this (so it does not have to know where a setting came
	 * from).
	 */
	u32			cfg_fps;
	u32			cfg_gop;
	u32			cfg_qp;
	u32			cfg_profile;
	u32			cfg_entropy;	/* R174: V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_* */
	bool			cfg_8x8;	/* R174: transform_8x8_mode_flag */
	bool			cfg_aud;	/* R176: AU delimiter in the stream */
	bool			cfg_repeat_seq;	/* R176: SPS/PPS with every IDR */
	u32			cfg_level;
	u32			cfg_bitrate;
	u32			cfg_bitrate_mode;
	/*
	 * R163: the source frames' colour description, copied from the client's
	 * OUTPUT format.  The VUI in the SPS is written from these, so the stream
	 * tells a decoder what it actually contains.
	 */
	u32			cfg_colorspace;
	u32			cfg_ycbcr_enc;
	u32			cfg_quantization;
	u32			cfg_xfer_func;

	/* R160: last rate-control decision, for the per-frame log line */
	u64			rc_target_bits;
	u64			rc_idr_ceiling;	/* R175: what an intra picture may cost at most */
	u64			rc_produced_bits;
	s32			rc_step;

	/*
	 * R159: the quantiser the engine reported in the slice header of the
	 * last picture (0 when it could not be parsed).  The QP fields we
	 * program are not consumed, so this is the only real readout.
	 */
	u32			real_qp;

	/*
	 * R175: the quantiser the picture on the wire actually used.  An intra
	 * picture that came out above its ceiling is encoded a second time at a
	 * coarser quantiser (see mtk_venc_encode_frame), and the rate controller has
	 * to score the picture at the quantiser that produced the bytes it will be
	 * charged for.
	 */
	u32			pic_qp;

	struct dentry		*debugfs;
};

/* ---------------------------------------------------------- register access -- */

static inline u32 venc_read(struct mtk_venc *v, u32 off)
{
	return readl(v->base + off);
}

/*
 * The vendor HAL issues a full barrier after every single register write: the
 * encoder's state machine is sensitive to posted writes being reordered.
 */
static inline void venc_write(struct mtk_venc *v, u32 off, u32 val)
{
	writel(val, v->base + off);
	/* see above: the posted write has to be visible before the next access */
	wmb();
}

/* ------------------------------------------------------------- power / clock -- */

static int mtk_venc_power_on(struct mtk_venc *v)
{
	int ret;

	if (v->powered)
		return 0;

	ret = pm_runtime_resume_and_get(v->dev);
	if (ret) {
		dev_err(v->dev, "cannot power the VEN domain on: %d\n", ret);
		return ret;
	}

	if (v->larb_dev)
		pm_runtime_get_sync(v->larb_dev);

	ret = clk_prepare_enable(v->clk);
	if (ret) {
		dev_err(v->dev, "cannot enable the block clock: %d\n", ret);
		goto err_larb;
	}

	if (v->clk_larb) {
		ret = clk_prepare_enable(v->clk_larb);
		if (ret) {
			dev_err(v->dev, "cannot enable the SMI larb clock: %d\n",
				ret);
			clk_disable_unprepare(v->clk);
			goto err_larb;
		}
	}

	v->powered = true;
	return 0;

err_larb:
	if (v->larb_dev)
		pm_runtime_put(v->larb_dev);
	pm_runtime_put(v->dev);
	return ret;
}

static void mtk_venc_power_off(struct mtk_venc *v)
{
	if (!v->powered)
		return;

	/*
	 * The interrupt line is level triggered.  A line that is still asserted
	 * when the domain gets clock gated keeps the GIC firing, and the
	 * handler's register read with the clocks off hangs the interconnect.
	 */
	if (v->irq_enabled) {
		disable_irq(v->irq);
		v->irq_enabled = false;
	}

	if (v->clk_larb)
		clk_disable_unprepare(v->clk_larb);
	clk_disable_unprepare(v->clk);
	if (v->larb_dev)
		pm_runtime_put(v->larb_dev);
	pm_runtime_put(v->dev);

	v->powered = false;
}

/* --------------------------------------------------------------- register dump -- */

struct mtk_venc_reg_name {
	u32	off;
	const char *name;
};

static const struct mtk_venc_reg_name mtk_venc_interesting[] = {
	{ VENC_REG_MODE,		"mode" },
	{ VENC_REG_SPS_QP_GOP,		"sps_qp_gop" },
	{ VENC_REG_SPS_PROFILE,		"sps_profile" },
	{ VENC_REG_SPS_PPS,		"sps_pps" },
	{ VENC_REG_FRM_CFG,		"frm_cfg" },
	{ VENC_REG_FRM_NUM,		"frm_num" },
	{ VENC_REG_FRM_NUM2,		"frm_num2" },
	{ VENC_REG_FRM_RC,		"frm_rc" },
	{ VENC_REG_MB_COUNT,		"mb_count" },
	{ VENC_REG_GEOMETRY,		"geometry" },
	{ VENC_REG_0030,		"reg0030" },
	{ VENC_REG_BS_ADDR,		"bs_addr" },
	{ VENC_REG_FPS,			"fps" },
	{ VENC_REG_0050,		"reg0050" },
	{ VENC_REG_START,		"start" },
	{ VENC_REG_IRQ_STATUS,		"irq_status" },
	{ VENC_REG_IRQ_ACK,		"irq_ack" },
	{ VENC_REG_WORK_BASE,		"work_base" },
	{ VENC_REG_RCPU_WINDOW,		"rcpu_window" },
	{ VENC_REG_WORK_1,		"work1" },
	{ VENC_REG_WORK_2,		"work2" },
	{ VENC_REG_CUR_LUMA,		"cur_luma" },
	{ VENC_REG_CUR_CHROMA,		"cur_chroma" },
	{ VENC_REG_REF_LUMA,		"ref_luma" },
	{ VENC_REG_REF_CHROMA,		"ref_chroma" },
	{ VENC_REG_REC_LUMA,		"rec_luma" },
	{ VENC_REG_REC_CHROMA,		"rec_chroma" },
	{ VENC_REG_VIEW2_LUMA,		"rcpu_code" },
	{ VENC_REG_VIEW2_CHROMA,	"rcpu_param" },
	{ VENC_REG_BS_BYTES,		"bs_bytes" },
	{ VENC_REG_BS_NOISE,		"noise_09c" },
	{ VENC_REG_IRQ_ENABLE,		"irq_enable" },
	{ VENC_REG_RESET,		"reset" },
	{ VENC_REG_ENABLE,		"enable" },
	{ VENC_REG_RC_CFG,		"rc_cfg" },
	{ VENC_REG_RC_BUF,		"rc_buf" },
	{ VENC_REG_012C,		"reg012c" },
};

static void mtk_venc_dump_regs(struct mtk_venc *v, const char *tag)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_venc_interesting); i++)
		dev_info(v->dev, "%s: %-12s [0x%03x] = 0x%08x\n", tag,
			 mtk_venc_interesting[i].name,
			 mtk_venc_interesting[i].off,
			 venc_read(v, mtk_venc_interesting[i].off));
}

/* --------------------------------------------------------------- irq -- */

static irqreturn_t mtk_venc_isr(int irq, void *data)
{
	struct mtk_venc *v = data;
	u32 status;

	status = venc_read(v, VENC_REG_IRQ_STATUS);
	/*
	 * Acknowledge by writing back exactly what was read: the block clears an
	 * interrupt bit only when it is set in the ack register, so a blind
	 * "write 0x3f" would also clear sources that fired in the meantime.
	 */
	if (status)
		venc_write(v, VENC_REG_IRQ_ACK, status);

	v->last_irq_status = status;

	/*
	 * DRAM / PAUSE / SWITCH are asynchronous events, not "the picture is
	 * done": only the FRAME bit ends a frame job.  (Upstream's IRQ handling
	 * makes the same distinction; treating any status as completion would
	 * return a half-written bitstream.)
	 */
	if (status & VENC_IRQ_FRAME)
		complete(&v->done);

	return IRQ_HANDLED;
}

/* --------------------------------------------------------------- reset -- */

/*
 * The vendor sequence is: write 0, write 0, read, write 1, read.  Both reads
 * are reported so the first hardware run tells us whether the register really
 * reads back a "reset done" bit (the oracle could not answer that - its MMIO
 * accessor synthesises the value).
 */
static void mtk_venc_reset(struct mtk_venc *v)
{
	u32 r0, r1;

	venc_write(v, VENC_REG_RESET, VENC_RESET_ASSERT);
	venc_write(v, VENC_REG_RESET, VENC_RESET_ASSERT);
	r0 = venc_read(v, VENC_REG_RESET);
	venc_write(v, VENC_REG_RESET, VENC_RESET_RELEASE);
	r1 = venc_read(v, VENC_REG_RESET);

	dev_info(v->dev, "reset: read back 0x%08x (asserted), 0x%08x (released)\n",
		 r0, r1);
}

/*
 * R162: park the engine in a state that is safe to leave behind.
 *
 * R160 once left 0x0ec = 1 behind and the next boot never enumerated, so a test
 * session has to end with the block quiesced.  Clearing enable/IRQ/mode was the
 * first version of that; the block now also gets its pending interrupts
 * acknowledged and its reset handshake run, so nothing is left in flight when the
 * domain is clock gated and powered down afterwards.
 */
static void mtk_venc_park(struct mtk_venc *v)
{
	if (!v->powered)
		return;

	if (v->irq_enabled) {
		disable_irq(v->irq);
		v->irq_enabled = false;
	}
	venc_write(v, VENC_REG_ENABLE, VENC_ENABLE_OFF);
	venc_write(v, VENC_REG_IRQ_ENABLE, 0);
	venc_write(v, VENC_REG_IRQ_ACK, VENC_IRQ_ENABLE_ALL);
	venc_write(v, VENC_REG_MODE, 0);
	venc_write(v, VENC_REG_START, 0);
	mtk_venc_reset(v);

	dev_info(v->dev,
		 "parked: enable 0x%08x irqen 0x%08x mode 0x%08x status 0x%08x\n",
		 venc_read(v, VENC_REG_ENABLE),
		 venc_read(v, VENC_REG_IRQ_ENABLE),
		 venc_read(v, VENC_REG_MODE),
		 venc_read(v, VENC_REG_IRQ_STATUS));
}

/*
 * The DMA visibility helpers are defined with the buffer code further down (they
 * need nothing but v->dev), but recovery has to re-publish the microcode image,
 * so the one it uses is declared here.
 */
static inline void venc_sync_to_dev(struct mtk_venc *v, dma_addr_t dma,
				    size_t size);

/*
 * R162: bring the engine back after a kick that never completed.
 *
 * The failure modes measured on this part are "status bit never arrives" and
 * "status arrives with zero bytes written"; both are the block having stopped
 * its AXI traffic, and the only thing that has ever recovered it is a power
 * domain cycle (R42: register pokes during a wedge hang the whole interconnect,
 * R160: a stuck 0x064/0x068 window survives everything but a reboot).
 *
 * The sequence is therefore: quiesce everything the block could still be doing,
 * drop the domain, bring it back, run the reset handshake, and re-publish the
 * microcode.  Every register a picture needs is programmed by the caller after
 * this returns, so nothing else has to be restored here.  The one piece of state
 * that cannot be recovered is the reference picture, hence need_idr.
 */
/*
 * R175: put the block back into the state a picture starts from.
 *
 * device_run() powers the VEN domain down after every job, so every picture
 * begins on a block that has just come out of a reset.  The two attempts of a
 * re-encoded picture do not: the second one runs in the same power session as
 * the first, and the engine keeps per-picture state across the reset handshake
 * - its intra neighbour buffer at least.  Measured on k374: the re-encoded IDR
 * of a 720x1280 stream decoded with "top block unavailable for requested intra
 * mode" and "error while decoding MB 36 0", i.e. its first row was predicted
 * from rows no decoder can see.  A power cycle is what normally clears that
 * state, so the retry has to do it too.
 */
static int mtk_venc_reinit(struct mtk_venc *v)
{
	u32 status = 0;
	int ret;

	if (v->irq) {
		if (v->irq_enabled) {
			disable_irq(v->irq);
			v->irq_enabled = false;
		}
		status = venc_read(v, VENC_REG_IRQ_STATUS);
	}
	if (v->powered) {
		venc_write(v, VENC_REG_IRQ_ACK,
			   status ? status : VENC_IRQ_ENABLE_ALL);
		venc_write(v, VENC_REG_ENABLE, VENC_ENABLE_OFF);
		venc_write(v, VENC_REG_IRQ_ENABLE, 0);
		venc_write(v, VENC_REG_MODE, 0);
		venc_write(v, VENC_REG_START, 0);
	}

	mtk_venc_power_off(v);
	ret = mtk_venc_power_on(v);
	if (ret)
		return ret;
	mtk_venc_reset(v);

	/*
	 * The image lives in DMA memory the domain reset does not touch; re-sync
	 * it anyway, a stale cache line here would wedge the block for ever.
	 */
	memcpy((u8 *)v->rcpu_cpu + rcpu_offset, mtk_venc_rcpu_code,
	       MTK_VENC_RCPU_SIZE);
	venc_sync_to_dev(v, v->rcpu_dma, v->rcpu_size);

	return 0;
}

static int mtk_venc_recover(struct mtk_venc *v)
{
	int ret;

	v->recoveries++;
	dev_warn(v->dev, "engine did not complete a command, recovering (attempt %u)\n",
		 v->recoveries);

	ret = mtk_venc_reinit(v);
	if (ret) {
		dev_err(v->dev, "recovery failed: the VEN domain will not come back (%d)\n",
			ret);
		return ret;
	}

	v->need_idr = true;
	return 0;
}

/* ----------------------------------------------------- work buffer setup -- */

/* ------------------------------------------------------------------ buffers -- */

/*
 * Non-contiguous, IOMMU-mapped allocation.  Returns the CPU address and fills in
 * the device address and the page, or NULL.
 */
static void *venc_dma_alloc(struct device *dev, size_t size, dma_addr_t *dma,
			    struct page **page)
{
	struct page *p;

	p = dma_alloc_pages(dev, size, dma, DMA_BIDIRECTIONAL, GFP_KERNEL);
	if (!p)
		return NULL;
	*page = p;

	return page_address(p);
}

static void venc_dma_free(struct device *dev, size_t size, void *cpu,
			  dma_addr_t dma, struct page *page)
{
	if (!cpu || !page)
		return;
	dma_free_pages(dev, size, page, dma, DMA_BIDIRECTIONAL);
}

/* CPU wrote this buffer; make it visible to the engine. */
static inline void venc_sync_to_dev(struct mtk_venc *v, dma_addr_t dma,
				    size_t size)
{
	dma_sync_single_for_device(v->dev, dma, size, DMA_TO_DEVICE);
}

/* the engine wrote this buffer; make it visible to the CPU. */
static inline void venc_sync_to_cpu(struct mtk_venc *v, dma_addr_t dma,
				    size_t size)
{
	dma_sync_single_for_cpu(v->dev, dma, size, DMA_FROM_DEVICE);
}

static int mtk_venc_alloc_work(struct mtk_venc *v)
{
	struct device *dev = v->dev;

	v->rcpu_size = PAGE_ALIGN(MTK_VENC_RCPU_SIZE + rcpu_offset);
	v->rcpu_cpu = venc_dma_alloc(dev, v->rcpu_size, &v->rcpu_dma,
				     &v->rcpu_page);
	if (!v->rcpu_cpu)
		return dev_err_probe(dev, -ENOMEM, "no RCPU buffer\n");

	memcpy((u8 *)v->rcpu_cpu + rcpu_offset, mtk_venc_rcpu_code,
	       MTK_VENC_RCPU_SIZE);
	venc_sync_to_dev(v, v->rcpu_dma, v->rcpu_size);

	/*
	 * 0x090 points at the second half of that pair: a 0x400-byte block in the
	 * vendor trace (allocation #02), page aligned and not a frame buffer.  It
	 * is zeroed because nothing in the trace shows its contents.
	 */
	v->rparam_cpu = venc_dma_alloc(dev, PAGE_SIZE, &v->rparam_dma,
				       &v->rparam_page);
	if (!v->rparam_cpu)
		return dev_err_probe(dev, -ENOMEM, "no RCPU param buffer\n");
	memset(v->rparam_cpu, 0, PAGE_SIZE);
	venc_sync_to_dev(v, v->rparam_dma, PAGE_SIZE);

	/*
	 * Scratch for 0x06c / 0x070.  In the vendor trace those two point just
	 * past the end of the allocation pool and 0x070 - 0x06c is exactly one
	 * luma plane, so the engine expects a luma-sized region there.
	 */
	/*
	 * R170: a *whole source frame* is staged here, not just its luma.  The
	 * old size was one luma plane, which fitted 720p by accident and
	 * overflowed by a megabyte at 1920x1088 - on top of the frame buffers,
	 * which is why 1080p decoded with a clean luma and a garbage chroma.
	 */
	v->scratch_size = MTK_VENC_LUMA_SIZE(MTK_VENC_MAX_W, MTK_VENC_MAX_H) +
			   MTK_VENC_CHROMA_SIZE(MTK_VENC_MAX_W, MTK_VENC_MAX_H);
	v->scratch_cpu = venc_dma_alloc(dev, v->scratch_size, &v->scratch_dma,
					&v->scratch_page);
	if (!v->scratch_cpu)
		return dev_err_probe(dev, -ENOMEM, "no scratch region\n");

	/*
	 * Motion-vector workspaces: 0x084/0x088 (REC luma/chroma) point into these.
	 *
	 * R165: they used to be a fixed 64 KiB, which is enough at 320x240 and was
	 * enough for the 720p streams R164 measured - all of those ran at QP 43..51,
	 * i.e. with almost no residual data.  A 720p picture at QP 7 exposes the
	 * limit: the engine reports status bit 0x8 (the DRAM/bus error) and writes
	 * nothing, repeatedly, and the retry at a coarser quantiser works.  The
	 * parameter exists so the size the block actually needs can be measured
	 * instead of guessed: mv_kb = 0 keeps the historical 64 KiB.
	 */
	v->mv_size = mv_kb ? (size_t)clamp_val(mv_kb, 16, 4096) * 1024 : SZ_64K;
	v->mv1_cpu = venc_dma_alloc(dev, v->mv_size, &v->mv1_dma, &v->mv1_page);
	v->mv2_cpu = venc_dma_alloc(dev, v->mv_size, &v->mv2_dma, &v->mv2_page);
	if (!v->mv1_cpu || !v->mv2_cpu)
		return dev_err_probe(dev, -ENOMEM, "no motion-vector buffers\n");

	dev_info(dev,
		 "work: rcpu %pad (+0x%x, 0x%x bytes), scratch %pad, mv %pad/%pad\n",
		 &v->rcpu_dma, rcpu_offset, MTK_VENC_RCPU_SIZE,
		 &v->scratch_dma, &v->mv1_dma, &v->mv2_dma);

	return 0;
}

static void mtk_venc_free_work(struct mtk_venc *v)
{
	struct device *dev = v->dev;

	venc_dma_free(dev, v->rcpu_size, v->rcpu_cpu, v->rcpu_dma,
		      v->rcpu_page);
	venc_dma_free(dev, PAGE_SIZE, v->rparam_cpu, v->rparam_dma,
		      v->rparam_page);
	venc_dma_free(dev, v->scratch_size, v->scratch_cpu, v->scratch_dma,
		      v->scratch_page);
	venc_dma_free(dev, v->mv_size, v->mv1_cpu, v->mv1_dma, v->mv1_page);
	venc_dma_free(dev, v->mv_size, v->mv2_cpu, v->mv2_dma, v->mv2_page);

	v->rcpu_cpu = NULL;
	v->rcpu_page = NULL;
	v->rparam_cpu = NULL;
	v->rparam_page = NULL;
	v->scratch_cpu = NULL;
	v->scratch_page = NULL;
	v->mv1_cpu = NULL;
	v->mv1_page = NULL;
	v->mv2_cpu = NULL;
	v->mv2_page = NULL;
}

static int mtk_venc_alloc_frames(struct mtk_venc *v, u32 w, u32 h)
{
	struct device *dev = v->dev;
	size_t luma = MTK_VENC_LUMA_SIZE(w, h);
	size_t total = luma + MTK_VENC_CHROMA_SIZE(w, h);
	/*
	 * R176: the buffers stay at their largest size.  Two encoder instances with
	 * different geometries used to free and reallocate them on every picture
	 * (and lose each other's reference doing it); a bigger allocation than the
	 * current picture needs costs nothing but memory, and the offsets the engine
	 * is programmed with are derived from frame_w/frame_h anyway.
	 */
	if (v->cur_cpu && total <= v->frame_cap) {
		v->frame_w = w;
		v->frame_h = h;
		return 0;
	}

	if (v->frame_size == total && v->frame_w == w && v->frame_h == h)
		return 0;

	if (v->cur_cpu) {
		venc_dma_free(dev, v->frame_cap, v->cur_cpu, v->cur_dma,
			      v->cur_page);
		venc_dma_free(dev, v->frame_cap, v->ref_cpu, v->ref_dma,
			      v->ref_page);
		v->cur_cpu = NULL;
		v->ref_cpu = NULL;
		v->cur_page = NULL;
		v->ref_page = NULL;
		v->frame_size = 0;
	}

	v->cur_cpu = venc_dma_alloc(dev, total, &v->cur_dma, &v->cur_page);
	if (!v->cur_cpu)
		return dev_err_probe(dev, -ENOMEM, "no source frame\n");

	v->ref_cpu = venc_dma_alloc(dev, total, &v->ref_dma, &v->ref_page);
	if (!v->ref_cpu) {
		venc_dma_free(dev, total, v->cur_cpu, v->cur_dma, v->cur_page);
		v->cur_cpu = NULL;
		v->cur_page = NULL;
		return dev_err_probe(dev, -ENOMEM, "no reference frame\n");
	}

	/* a fresh reference buffer holds nothing worth predicting from */
	v->ref_owner = NULL;
	v->frame_cap = total;
	v->frame_size = total;
	v->frame_size = total;
	v->frame_w = w;
	v->frame_h = h;

	dev_info(dev, "frames %ux%u: current %pad, reference %pad (%zu bytes each)\n",
		 w, h, &v->cur_dma, &v->ref_dma, total);

	return 0;
}

static int mtk_venc_alloc_bs(struct mtk_venc *v)
{
	size_t want;

	/*
	 * R165: the bitstream window scales with the picture.
	 *
	 * It used to be a fixed 256 KiB, which is fine at 320x240 and for the 720p
	 * streams R164 measured (QP 43..51, 10-40 KB per picture) but not for a 720p
	 * picture at a low quantiser: half a luma plane is what an intra picture
	 * roughly needs at QP ~8, and the engine reports a DRAM error when its
	 * output does not fit, so the window is at least that large.  The geometry
	 * can change mid-stream (a new S_FMT after STREAMOFF), so the buffer is
	 * resized rather than kept at whatever the first format needed.
	 */
	want = max_t(size_t, MTK_VENC_BS_MIN_SIZE,
		     MTK_VENC_LUMA_SIZE(v->frame_w ? : 320,
					v->frame_h ? : 240) / 2);
	if (v->bs_cpu && v->bs_size == want)
		return 0;

	if (v->bs_cpu) {
		kfree(v->slice_cpu);
		venc_dma_free(v->dev, v->bs_size, v->bs_cpu, v->bs_dma,
			      v->bs_page);
		v->bs_cpu = NULL;
		v->slice_cpu = NULL;
	}

	v->bs_size = want;
	v->bs_cpu = venc_dma_alloc(v->dev, v->bs_size, &v->bs_dma,
				   &v->bs_page);
	if (!v->bs_cpu)
		return dev_err_probe(v->dev, -ENOMEM, "no bitstream buffer\n");

	dev_info(v->dev, "bitstream buffer %pad (%zu bytes)\n", &v->bs_dma,
		 v->bs_size);

	/*
	 * Staging buffer for the encoded slice, so that SPS, PPS and slice can be
	 * concatenated without ever moving the DMA buffer.
	 */
	v->slice_cap = v->bs_size;
	v->slice_cpu = kmalloc(v->slice_cap, GFP_KERNEL);
	if (!v->slice_cpu)
		return dev_err_probe(v->dev, -ENOMEM, "no slice staging buffer\n");

	return 0;
}

/* ------------------------------------------------------- frame programming -- */

/* ----------------------------------------------------- encoder parameters -- */

/*
 * R158: the two "syntax pack" words per H.264 profile.
 *
 * The hardware wants bit fields where the vendor ABI exposes an enum, so every
 * entry below was measured by programming the pack word into a live engine and
 * reading back the SPS it generated (debugfs "enc").  "sps2" is the upper half
 * of 0x008 - the QP copy in bits [15:0] is added per frame - and "sps3" is the
 * complete 0x00c word, which carries CABAC and the 8x8 transform.
 *
 * The level is deliberately not part of this table: the engine derives
 * level_idc itself from the geometry and the frame rate (320x240/30 and
 * 1280x720/30 both report level 3.1, and no register change moved it), so the
 * V4L2 level control can only be advisory on this part.
 */
struct mtk_venc_profile_pack {
	u32	sps2;
	u32	sps3;
};

static const struct mtk_venc_profile_pack mtk_venc_profiles[] = {
	[V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE] = {
		.sps2 = VENC_SPS2_BASE,
		.sps3 = VENC_SPS_PPS_BASELINE,
	},
	[V4L2_MPEG_VIDEO_H264_PROFILE_MAIN] = {
		.sps2 = VENC_SPS2_BASE,
		.sps3 = VENC_SPS_PPS_MAIN,
	},
	[V4L2_MPEG_VIDEO_H264_PROFILE_HIGH] = {
		.sps2 = VENC_SPS2_BASE,
		.sps3 = VENC_SPS_PPS_MAIN,
	},
};

static const struct mtk_venc_profile_pack *
mtk_venc_profile_pack(u32 profile)
{
	if (profile >= ARRAY_SIZE(mtk_venc_profiles) ||
	    !mtk_venc_profiles[profile].sps3)
		profile = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;

	return &mtk_venc_profiles[profile];
}

/*
 * The complete register program for one picture.  Every value below was read
 * out of the vendor library by the oracle; the comments say which invariant the
 * register encodes (see the register header for the derivations).
 *
 * A vendor frame does the following in one go, twice for some registers:
 *   1. reset handshake (0x0a8)
 *   2. sequence level   (SPS/PPS description, geometry, bitstream address)
 *   3. frame level      (picture type, frame number, RC housekeeping)
 *   4. memory pointers  (work buffers + the six frame planes)
 *   5. mode, enable, kick, wait, byte count
 */
static bool mtk_venc_cabac_enabled(struct mtk_venc *v);
static bool mtk_venc_t8x8_enabled(struct mtk_venc *v);

static u32 mtk_venc_pic_cfg_inter(void)
{
	switch (pcfg) {
	case 1:
		return 0x00108400;
	case 2:
		return 0x00108500;
	default:
		return VENC_FRM_CFG_BASE | VENC_FRM_CFG_P;
	}
}

static void mtk_venc_program_frame(struct mtk_venc *v, bool idr, u32 frame_num,
				   u32 qp)
{
	u32 w = v->frame_w;
	u32 h = v->frame_h;
	u32 mb_w = w / 16;
	u32 mb_h = DIV_ROUND_UP(h, 16);
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u32 period = fps * max(v->cfg_gop, 1u);
	const struct mtk_venc_profile_pack *pack =
		mtk_venc_profile_pack(v->cfg_profile);
	u32 sps2 = sps2_override ? sps2_override : pack->sps2;
	u32 sps3 = sps3_override ? sps3_override : pack->sps3;
	bool cabac = mtk_venc_cabac_enabled(v);
	/*
	 * R176: the transform stays tied to CABAC.  The two really are separate
	 * syntax tools and High profile allows CAVLC + 8x8, but this block does not
	 * code that combination consistently: with the driver able to request it
	 * (k379) the streams decoded with 32 error lines at every quantiser tried,
	 * while CABAC + 8x8 has been clean since R172.  The constraint is the
	 * block's, not the standard's.
	 */
	bool eight = cabac && mtk_venc_t8x8_enabled(v);
	u32 pic_cfg;

	/*
	 * R172: three declarations, one truth.  The pack word, the picture
	 * command (0x030) and the driver's own PPS all describe the entropy coder
	 * and the 8x8 transform, and the engine believes whichever of them it
	 * reads last - a mismatch is not a quality loss but an undecodable
	 * stream, because the decoder is told to expect syntax the slices do not
	 * carry (or vice versa).
	 *
	 *   0x00c  0x904e0000 = CABAC, no transform   0x924e0000 = CABAC + 8x8
	 *   0x030  0x87c00000 = CABAC (bit 31)        0xa7e00000 = CABAC + 8x8
	 *   PPS    transform_8x8_mode_flag             (same bit, same source)
	 */
	/*
	 * R176: this word always follows the entropy/transform pair.
	 *
	 * It used to be written only when CABAC was on, so a CAVLC stream kept the
	 * profile pack's 0x924e0000 (the CABAC + 8x8 value Main carries) and the
	 * engine coded slices the PPS disagreed with: every CAVLC stream this
	 * driver produced desynced a few pictures in ("out of range intra chroma
	 * pred mode"), which is what r174 mistook for a working Baseline path.
	 */
	if (!sps3_override)
		sps3 = !cabac ? VENC_SPS_PPS_BASELINE :
				(eight ? VENC_SPS_PPS_MAIN :
					 VENC_SPS_PPS_CABAC_NO8X8);

	pic_cfg = !cabac ? VENC_0030_CAVLC :
		  eight ? VENC_0030_CABAC_8X8 : VENC_0030_CABAC;

	/* 1. reset handshake */
	mtk_venc_reset(v);

	/* 2. sequence level */
	venc_write(v, VENC_REG_SPS_QP_GOP,
		   VENC_SPS_QP(qp) | VENC_SPS_PERIOD(period));
	venc_write(v, VENC_REG_SPS_PROFILE,
		   (sps2 & VENC_SPS2_SYNTAX_MASK) | VENC_SPS2_QP(qp) |
		   VENC_SPS2_FIXED);
	venc_write(v, VENC_REG_SPS_PPS, sps3);
	venc_write(v, VENC_REG_MB_COUNT,
		   VENC_MB_COUNT(mb_w * mb_h, mb_w, mb_h));
	venc_write(v, VENC_REG_GEOMETRY, VENC_GEOMETRY(w, h));
	venc_write(v, VENC_REG_0030, pic_cfg);
	venc_write(v, VENC_REG_BS_ADDR, (u32)(v->bs_dma >> 4));
	venc_write(v, VENC_REG_FPS, VENC_FPS(fps));
	venc_write(v, VENC_REG_0050, VENC_0050_VALUE);
	venc_write(v, VENC_REG_012C, VENC_012C_VALUE);

	/* 3. frame level */
	venc_write(v, VENC_REG_FRM_CFG,
		   idr ? VENC_FRM_CFG_BASE : mtk_venc_pic_cfg_inter());
	venc_write(v, VENC_REG_FRM_NUM, frame_num);
	venc_write(v, VENC_REG_FRM_NUM2, frame_num);
	venc_write(v, VENC_REG_FRM_RC, 0);
	venc_write(v, VENC_REG_BS_ADDR, (u32)(v->bs_dma >> 4));
	venc_write(v, VENC_REG_FPS, VENC_FPS(fps));
	venc_write(v, VENC_REG_0050, VENC_0050_VALUE);
	venc_write(v, VENC_REG_RC_CFG, 0);
	venc_write(v, VENC_REG_RC_BUF, VENC_RC_BUF_VALUE);

	/*
	 * 4. memory pointers.
	 *
	 * The oracle run that finally mapped these (a per-step 0xAA pre-fill, so
	 * every write could be attributed) settled what the pointers mean:
	 *   0x048  bitstream buffer base >> 4.  The reference trace writes it
	 *          twice per frame (0x0004ea60 = bsp >> 4); one later trace
	 *          variant had 0 here only because it passed a NULL bitstream
	 *          buffer, which is what round 151 copied by mistake
	 *   0x064  bitstream buffer base >> 4 (both registers carry it)
	 *   0x068  bitstream buffer size >> 7 (0x800 / 0x960 / 0x1c20 scale with
	 *          w*h, so it is a size, not a pointer)
	 *   0x06c  scratch region base >> 4
	 *   0x070  0x06c + one luma plane, i.e. the second half of that scratch
	 *   0x074/0x078  current luma / chroma
	 *   0x07c/0x080  reference luma / chroma (the first four swap every frame)
	 *   0x084/0x088  motion-vector workspaces, 8 bytes per macroblock
	 *   0x08c  RCPU microcode base >> 4 (the trace's 0x00043600 decodes to
	 *          exactly the 0x4040-byte microcode allocation)
	 *   0x090  RCPU param/stack block base >> 4 (0x00043400 = the 0x400-byte
	 *          allocation that sits right below the microcode)
	 */
	venc_write(v, VENC_REG_BS_ADDR, (u32)(v->bs_dma >> 4));
	venc_write(v, VENC_REG_WORK_BASE, (u32)(v->bs_dma >> 4));
	venc_write(v, VENC_REG_RCPU_WINDOW, (u32)(v->bs_size >> 7));
	venc_write(v, VENC_REG_WORK_1, (u32)(v->scratch_dma >> 4));
	venc_write(v, VENC_REG_WORK_2,
		   (u32)((v->scratch_dma + MTK_VENC_LUMA_SIZE(w, h)) >> 4));
	venc_write(v, VENC_REG_CUR_LUMA, (u32)(v->cur_dma >> 4));
	venc_write(v, VENC_REG_CUR_CHROMA,
		   (u32)((v->cur_dma + MTK_VENC_LUMA_SIZE(w, h)) >> 4));
	venc_write(v, VENC_REG_REF_LUMA, (u32)(v->ref_dma >> 4));
	venc_write(v, VENC_REG_REF_CHROMA,
		   (u32)((v->ref_dma + MTK_VENC_LUMA_SIZE(w, h)) >> 4));
	venc_write(v, VENC_REG_REC_LUMA, (u32)(v->mv1_dma >> 4));
	venc_write(v, VENC_REG_REC_CHROMA, (u32)(v->mv2_dma >> 4));
	/*
	 * The microcode pair.  This is the write the engine needed: without it the
	 * RCPU has no program, which is exactly what rounds 151/152 observed on
	 * silicon (every kick timed out with IRQ status 0 and no bus hang).
	 */
	venc_write(v, VENC_REG_VIEW2_LUMA,
		   (u32)((v->rcpu_dma + rcpu_offset) >> 4));
	venc_write(v, VENC_REG_VIEW2_CHROMA, (u32)(v->rparam_dma >> 4));
	/*
	 * 0x094: the source chroma plane on this BSP.  The live 320x240 capture
	 * has 0x06c + 0x12c0 = 0x094, and 0x12c00 is exactly one luma plane, so
	 * this is not a second view - it is the colour plane of the source frame
	 * that 0x06c points at.
	 */
	venc_write(v, VENC_REG_SRC_CHROMA,
		   (u32)((v->scratch_dma + MTK_VENC_LUMA_SIZE(w, h)) >> 4));

	/*
	 * 5. explicitly NOT written here: 0x000 (mode select / engine arm) and
	 * 0x0a4 (interrupt enable mask).
	 *
	 * k277 proved that programming the whole block but never setting the start
	 * register is still not safe: the sequence that included these two wedged
	 * the AXI interconnect and the watchdog reset the phone.  Without the RCPU
	 * microcode loaded, 0x000 most likely selects the codec *and* arms the
	 * engine, which then masters the bus with no valid program.  They are
	 * issued separately now, in the order mode -> irqen -> go, so each one can
	 * be the single variable in a hardware test.
	 */
	(void)idr;
}

/* ------------------------------------------------------------ bitstream out -- */
/*
 * R157: the reference SPS/PPS block that used to live here is gone.
 *
 * Rounds 150-156 carried three hand-written SPS arrays and a PPS array that the
 * driver memcpy-ed into the bitstream buffer, because the engine was believed to
 * emit only the picture.  That was wrong twice over: the engine generates SPS,
 * PPS and slice itself (one start command each, 14 / 8 / N bytes), and the stale
 * copy left dirty CPU cache lines over the region the engine then wrote through
 * the M4U, so the captured "SPS" was the driver's own bytes instead of the
 * engine's.  The header bytes now come from the hardware and nowhere else.
 */

/* ------------------------------------------------------------------ kick -- */

/*
 * Program one picture without starting it.
 *
 * Splitting "program" from "kick" is deliberate: the vendor trace tells us which
 * registers a frame uses and with what values, but not how the engine's start
 * bitmaps behave, so the bring-up loop arms the block once and then re-kicks it
 * with different start masks (and with 0x064 / 0x068 poked through regwrite)
 * without re-running the program.  A wrong guess then costs a 1 s timeout
 * instead of a kernel rebuild plus a boot cycle.
 */
static int mtk_venc_arm(struct mtk_venc *v, bool idr, u32 frame_num, u32 qp)
{
	if (!v->powered || !v->rcpu_cpu || !v->cur_cpu) {
		dev_err(v->dev, "engine not ready (power/work/frame buffers)\n");
		return -EINVAL;
	}

	/*
	 * R157: prime the bitstream buffer with 0xAA and *clean* it, nothing else.
	 *
	 * The fill used to be followed by a memcpy of the hand-written SPS/PPS.
	 * Those bytes were never cleaned, so they stayed dirty in the CPU cache and
	 * the cache invalidate that follows a kick handed them back instead of what
	 * the engine had written through the M4U: every "captured SPS" was in fact
	 * the driver's own copy.  The engine generates both headers, so the memcpy
	 * is gone and the buffer is only primed.
	 */
	memset(v->bs_cpu, 0xaa, v->bs_size);
	venc_sync_to_dev(v, v->bs_dma, v->bs_size);

	mtk_venc_program_frame(v, idr, frame_num, qp);

	/*
	 * R165: one-shot register probe (see probe_off).  Applied after the whole
	 * picture programme and before the kick, so the bit under test reaches the
	 * engine in exactly the state it would have had anyway, plus that bit.
	 */
	if (poke_off) {
		u32 before = venc_read(v, poke_off);
		u32 after = before | poke_or;

		if (after != before) {
			venc_write(v, poke_off, after);
			if (!v->poke_reported) {
				v->poke_reported = true;
				dev_info(v->dev, "poke: 0x%03x 0x%08x | 0x%08x -> 0x%08x (every picture)\n",
					 poke_off, before, poke_or, after);
			}
		}
	}

	if (probe_off) {
		u32 before = venc_read(v, probe_off);
		u32 after = before | probe_mask;

		venc_write(v, probe_off, after);
		dev_info(v->dev, "probe: 0x%03x 0x%08x | 0x%08x -> 0x%08x\n",
			 probe_off, before, probe_mask, after);
		probe_off = 0;
		probe_mask = 0;
	}

	dev_info(v->dev,
		 "armed %s frame %u qp %u: bs 0x%pad reg 0x%08x mode 0x%08x\n",
		 idr ? "IDR" : "P", frame_num, qp, &v->bs_dma,
		 venc_read(v, VENC_REG_BS_ADDR), venc_read(v, VENC_REG_MODE));

	return 0;
}

/*
 * Start the engine with an explicit start mask and wait for the matching status
 * bit.  Returns the encoded byte count on success.
 */
/*
 * Kick and poll instead of waiting on the completion: the debugfs path runs with
 * the Linux IRQ disabled (IRQF_NO_AUTOEN), so no handler acks the block and the
 * status stays latched until we read it.  Each phase therefore reports its own
 * status bits, which is what makes the two-phase vendor flow observable.
 */
static u32 mtk_venc_kick_poll(struct mtk_venc *v, u32 mask, u32 expect,
			      unsigned int timeout_ms, const char *tag,
			      u32 *out_bytes)
{
	u32 status = 0;
	unsigned int i;

	/*
	 * R157: the count register is 0x098 (VENC_REG_BS_BYTES).  R156 moved it to
	 * 0x09c by mistake, which is why every driver-side capture came back as 0
	 * for SPS/PPS and as a value larger than the whole buffer for the picture,
	 * while the same commands read from 0x098 report 14 / 8 / slice length.
	 *
	 * The order the manual register sequence uses is kept: wait for the status
	 * bit, acknowledge it, then read the count.
	 */
	venc_write(v, VENC_REG_ENABLE, VENC_ENABLE_ON);
	venc_write(v, VENC_REG_START, mask);

	for (i = 0; i < timeout_ms; i += 10) {
		/*
		 * 10 ms is the poll interval the vendor uses; the block answers a
		 * picture in well under that.
		 */
		usleep_range(8000, 12000);
		status = venc_read(v, VENC_REG_IRQ_STATUS);
		if (status)
			break;
	}

	venc_write(v, VENC_REG_IRQ_ACK, status ? status : VENC_IRQ_ENABLE_ALL);
	/*
	 * R165: 0x8 is the block's own DRAM/bus error bit.  It means the engine
	 * gave up on a memory access - measured when its output did not fit the
	 * bitstream window, or when a workspace was too small - and reporting it as
	 * a plain timeout would hide the one piece of information that says which
	 * of the two happened.
	 */
	if (status & VENC_IRQ_DRAM)
		dev_warn(v->dev,
			 "%s: engine reported a DRAM/bus error (status 0x%08x), it stopped mid-picture\n",
			 tag, status);
	/*
	 * R162: the count register keeps the *previous* command's value when the
	 * current one never ran, so it may only be believed when the matching
	 * status bit actually arrived.  Without this a timed-out picture kick
	 * looked like a successful one carrying the last frame's byte count, and
	 * the stale slice went out as this frame's bitstream.
	 */
	if (out_bytes)
		*out_bytes = (status & expect) ?
			     venc_read(v, VENC_REG_BS_BYTES) : 0;

	/*
	 * Park the engine again before returning.  Leaving 0x0ec = 1 wedges the
	 * AXI interconnect on the *next* boot (observed twice: the phone stops
	 * enumerating during early boot after a session that left the encoder
	 * enabled), and the count is already captured at this point.
	 */
	venc_write(v, VENC_REG_ENABLE, VENC_ENABLE_OFF);
	venc_write(v, VENC_REG_IRQ_ENABLE, 0);
	venc_write(v, VENC_REG_MODE, 0);

	dev_info(v->dev, "%s: mask 0x%x status 0x%08x bytes 0x%x\n",
		 tag, mask, status, out_bytes ? *out_bytes : 0);
	return status;
}

/*
 * Collect the bytes a single start command produced.
 *
 * Every command writes its output at offset 0 of the bitstream buffer, and
 * 0x098 reports how many bytes it produced (14 for the SPS, 8 for the PPS, the
 * slice length for the picture), so the caller has to copy the bytes out before
 * the next command overwrites them.
 */
static u32 mtk_venc_capture(struct mtk_venc *v, void *dst, size_t room, u32 n)
{
	if (!n || n > room || n > v->bs_size)
		return 0;
	/* the block wrote through the M4U, so the CPU copy is stale */
	venc_sync_to_cpu(v, v->bs_dma, v->bs_size);
	memcpy(dst, v->bs_cpu, n);
	return n;
}

/* ------------------------------------------------- H.264 header reading -- */

/*
 * R159: what quantiser did the engine actually use?
 *
 * Nothing else in this driver answered that question.  The QP fields in
 * 0x004/0x008 are not consumed (a sweep over QP 5..51 produces byte-identical
 * output), yet Android's encoder changes quality frame by frame, so the engine
 * has a live quantiser that our command flow never reaches.  The only place the
 * real value can be read is the bitstream itself: the engine writes the slice
 * header, and H.264 puts `slice_qp_delta` there, with the PPS providing
 * `pic_init_qp_minus26`:
 *
 *	QP = 26 + pic_init_qp_minus26 + slice_qp_delta
 *
 * So the driver parses the SPS, the PPS and the slice header it just captured
 * and reports the real QP.  That is also the groundwork for generating our own
 * headers (profile/level/CABAC), which is the only way to control the syntax
 * the engine will not let us change.
 */

struct mtk_venc_bitreader {
	const u8	*data;
	size_t		len;		/* bytes */
	size_t		bit;		/* bit position */
	bool		fail;
};

struct mtk_venc_sps_info {
	unsigned int	log2_max_frame_num;	/* width of frame_num in the slice */
	int		poc_type;
	unsigned int	log2_max_poc_lsb;
	bool		frame_mbs_only;
};

struct mtk_venc_pps_info {
	bool		entropy;		/* CABAC */
	bool		bottom_field_pic_order;	/* slice header carries the bottom delta */
	bool		redundant_pic_cnt;
	bool		weighted_pred;
	int		pic_init_qp_minus26;
};

static u32 mtk_venc_br_u(struct mtk_venc_bitreader *br, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < n; i++) {
		size_t byte = br->bit >> 3;

		if (byte >= br->len) {
			br->fail = true;
			return 0;
		}
		val = (val << 1) |
		      ((br->data[byte] >> (7 - (br->bit & 7))) & 1);
		br->bit++;
	}
	return val;
}

/* unsigned Exp-Golomb */
static u32 mtk_venc_br_ue(struct mtk_venc_bitreader *br)
{
	unsigned int zeros = 0;
	u32 rest;

	while (!br->fail && !mtk_venc_br_u(br, 1)) {
		if (++zeros > 31) {
			br->fail = true;
			return 0;
		}
	}
	if (br->fail)
		return 0;

	rest = zeros ? mtk_venc_br_u(br, zeros) : 0;
	return rest + ((1u << zeros) - 1);
}

/* signed Exp-Golomb */
static s32 mtk_venc_br_se(struct mtk_venc_bitreader *br)
{
	u32 val = mtk_venc_br_ue(br);

	if (br->fail)
		return 0;
	return (val & 1) ? (s32)((val + 1) / 2) : -(s32)(val / 2);
}

/*
 * The engine escapes emulation-prevention bytes (00 00 03) inside its RBSP, so
 * the header is copied through a small unescape buffer first.  A slice header
 * is a handful of bytes; 64 is generous and keeps this off the stack budget.
 */
#define MTK_VENC_HDR_BYTES	64

static size_t mtk_venc_unescape(const u8 *src, size_t len, u8 *dst, size_t room)
{
	size_t i, o = 0;
	unsigned int zeros = 0;

	for (i = 0; i < len && o < room; i++) {
		if (zeros >= 2 && src[i] == 0x03) {
			zeros = 0;
			continue;	/* the emulation-prevention byte itself */
		}
		dst[o++] = src[i];
		zeros = src[i] ? 0 : zeros + 1;
	}
	return o;
}

/* skip an Annex-B start code and the NAL header; return the RBSP offset */
static int mtk_venc_rbsp_start(const u8 *data, size_t len, size_t *off)
{
	size_t i;

	for (i = 0; i + 3 < len; i++) {
		if (data[i] != 0)
			continue;
		if (data[i + 1] != 0)
			continue;
		if (data[i + 2] == 1) {
			*off = i + 3 + 1;	/* start code + NAL header byte */
			return 0;
		}
		if (data[i + 2] == 0 && data[i + 3] == 1) {
			*off = i + 4 + 1;
			return 0;
		}
	}
	return -EINVAL;
}

static int mtk_venc_parse_sps(const u8 *sps, size_t len,
			      struct mtk_venc_sps_info *out)
{
	struct mtk_venc_bitreader br;
	u8 hdr[MTK_VENC_HDR_BYTES];
	size_t off, n;
	unsigned int profile;
	unsigned int log2_frame_num_minus4;

	memset(out, 0, sizeof(*out));
	if (mtk_venc_rbsp_start(sps, len, &off))
		return -EINVAL;
	n = mtk_venc_unescape(sps + off, len - off, hdr, sizeof(hdr));

	br.data = hdr;
	br.len = n;
	br.bit = 0;
	br.fail = false;

	profile = mtk_venc_br_u(&br, 8);
	mtk_venc_br_u(&br, 8);			/* constraint flags */
	mtk_venc_br_u(&br, 8);			/* level_idc */
	mtk_venc_br_ue(&br);			/* seq_parameter_set_id */

	/* the high profiles carry an extra block before the frame-num field */
	if (profile == 100 || profile == 110 || profile == 122 ||
	    profile == 244 || profile == 44 || profile == 83 ||
	    profile == 86 || profile == 118 || profile == 128) {
		unsigned int chroma = mtk_venc_br_ue(&br);

		if (chroma == 3)
			mtk_venc_br_u(&br, 1);	/* separate_colour_plane_flag */
		mtk_venc_br_ue(&br);		/* bit_depth_luma_minus8 */
		mtk_venc_br_ue(&br);		/* bit_depth_chroma_minus8 */
		mtk_venc_br_u(&br, 1);		/* qpprime_y_zero_transform_bypass */
		if (mtk_venc_br_u(&br, 1)) {	/* seq_scaling_matrix_present */
			br.fail = true;		/* not used by this engine */
		}
	}

	log2_frame_num_minus4 = mtk_venc_br_ue(&br);
	out->log2_max_frame_num = log2_frame_num_minus4 + 4;
	out->poc_type = mtk_venc_br_ue(&br);
	if (out->poc_type == 0)
		out->log2_max_poc_lsb = mtk_venc_br_ue(&br) + 4;
	else if (out->poc_type == 1)
		br.fail = true;			/* unused, and needs more fields */

	if (br.fail)
		return -EINVAL;

	mtk_venc_br_ue(&br);			/* max_num_ref_frames */
	mtk_venc_br_u(&br, 1);			/* gaps_in_frame_num_allowed */
	mtk_venc_br_ue(&br);			/* pic_width_in_mbs */
	mtk_venc_br_ue(&br);			/* pic_height_in_map_units */
	out->frame_mbs_only = mtk_venc_br_u(&br, 1);

	return br.fail ? -EINVAL : 0;
}

static int mtk_venc_parse_pps(const u8 *pps, size_t len,
			      const struct mtk_venc_sps_info *sps,
			      struct mtk_venc_pps_info *out)
{
	struct mtk_venc_bitreader br;
	u8 hdr[MTK_VENC_HDR_BYTES];
	size_t off, n;

	(void)sps;
	memset(out, 0, sizeof(*out));
	if (mtk_venc_rbsp_start(pps, len, &off))
		return -EINVAL;
	n = mtk_venc_unescape(pps + off, len - off, hdr, sizeof(hdr));

	br.data = hdr;
	br.len = n;
	br.bit = 0;
	br.fail = false;

	mtk_venc_br_ue(&br);			/* pic_parameter_set_id */
	mtk_venc_br_ue(&br);			/* seq_parameter_set_id */
	out->entropy = mtk_venc_br_u(&br, 1);
	out->bottom_field_pic_order = mtk_venc_br_u(&br, 1);

	if (mtk_venc_br_ue(&br) != 0)		/* num_slice_groups_minus1 */
		br.fail = true;			/* FMO is never used here */

	mtk_venc_br_ue(&br);			/* num_ref_idx_l0_default_active */
	mtk_venc_br_ue(&br);			/* num_ref_idx_l1_default_active */
	out->weighted_pred = mtk_venc_br_u(&br, 1);
	mtk_venc_br_u(&br, 2);			/* weighted_bipred_idc */
	out->pic_init_qp_minus26 = mtk_venc_br_se(&br);
	mtk_venc_br_se(&br);			/* pic_init_qs_minus26 */
	mtk_venc_br_se(&br);			/* chroma_qp_index_offset */
	mtk_venc_br_u(&br, 1);			/* deblocking_filter_control_present */
	mtk_venc_br_u(&br, 1);			/* constrained_intra_pred */
	out->redundant_pic_cnt = mtk_venc_br_u(&br, 1);

	return br.fail ? -EINVAL : 0;
}

/*
 * Read slice_qp_delta out of the engine's own slice header.
 *
 * Everything before that field depends on the SPS/PPS, so both are parsed
 * first.  Constructions this engine never emits (weight tables, ref-list
 * modifications, FMO, B slices with reordering) return -EOPNOTSUPP instead of a
 * guessed value.
 */
static int mtk_venc_slice_qp(const u8 *slice, size_t len,
			     const struct mtk_venc_sps_info *sps,
			     const struct mtk_venc_pps_info *pps,
			     u32 *qp)
{
	struct mtk_venc_bitreader br;
	u8 hdr[MTK_VENC_HDR_BYTES];
	size_t off, n;
	unsigned int nal_type, nal_ref_idc;
	unsigned int slice_type;
	bool field_pic = false;
	s32 delta;

	if (!len || mtk_venc_rbsp_start(slice, len, &off))
		return -EINVAL;
	nal_ref_idc = (slice[off - 1] >> 5) & 0x3;
	nal_type = slice[off - 1] & 0x1f;
	n = mtk_venc_unescape(slice + off, len - off, hdr, sizeof(hdr));

	br.data = hdr;
	br.len = n;
	br.bit = 0;
	br.fail = false;

	mtk_venc_br_ue(&br);			/* first_mb_in_slice */
	slice_type = mtk_venc_br_ue(&br) % 5;
	mtk_venc_br_ue(&br);			/* pic_parameter_set_id */
	mtk_venc_br_u(&br, sps->log2_max_frame_num);

	if (!sps->frame_mbs_only)
		field_pic = mtk_venc_br_u(&br, 1);

	if (nal_type == 5)			/* idr_pic_id */
		mtk_venc_br_ue(&br);

	if (sps->poc_type == 0) {
		mtk_venc_br_u(&br, sps->log2_max_poc_lsb);
		if (pps->bottom_field_pic_order && !field_pic)
			mtk_venc_br_se(&br);
	}

	if (pps->redundant_pic_cnt)
		mtk_venc_br_ue(&br);

	if (slice_type == 1)			/* B */
		mtk_venc_br_u(&br, 1);		/* direct_spatial_mv_pred_flag */

	if (slice_type == 0 || slice_type == 1 || slice_type == 3) {
		/* P, B, SP */
		if (mtk_venc_br_u(&br, 1)) {	/* num_ref_idx_active_override */
			mtk_venc_br_ue(&br);
			if (slice_type == 1)
				mtk_venc_br_ue(&br);
		}
	}

	if (slice_type != 2 && slice_type != 4) {	/* not I / SI */
		if (mtk_venc_br_u(&br, 1))	/* ref_pic_list_modification_flag */
			return -EOPNOTSUPP;	/* needs the modification loop */
	}

	if (pps->weighted_pred && (slice_type == 0 || slice_type == 3))
		return -EOPNOTSUPP;		/* needs pred_weight_table() */

	if (nal_ref_idc) {
		if (nal_type == 5) {
			mtk_venc_br_u(&br, 1);	/* no_output_of_prior_pics */
			mtk_venc_br_u(&br, 1);	/* long_term_reference_flag */
		} else if (mtk_venc_br_u(&br, 1)) {
			return -EOPNOTSUPP;	/* adaptive ref_pic_marking loop */
		}
	}

	if (pps->entropy && slice_type != 2 && slice_type != 4)
		mtk_venc_br_ue(&br);		/* cabac_init_idc */

	delta = mtk_venc_br_se(&br);
	if (br.fail)
		return -EINVAL;

	*qp = 26 + pps->pic_init_qp_minus26 + delta;
	return 0;
}

/*
 * Report the quantiser of the picture that was just captured.  This is the only
 * trustworthy QP readout on this part, so it is kept in the encoder path (one
 * line of dmesg per picture, and the value is stored for later reporting).
 */
static void mtk_venc_report_qp(struct mtk_venc *v, u32 requested)
{
	struct mtk_venc_sps_info sps;
	struct mtk_venc_pps_info pps;
	u32 qp;

	v->real_qp = 0;
	if (!v->sps_len || !v->pps_len || !v->slice_len)
		return;
	if (mtk_venc_parse_sps(v->sps, v->sps_len, &sps) ||
	    mtk_venc_parse_pps(v->pps, v->pps_len, &sps, &pps))
		return;
	if (mtk_venc_slice_qp(v->slice_cpu, v->slice_len, &sps, &pps, &qp))
		return;

	v->real_qp = qp;
	if (v->rc_target_bits) {
		dev_info(v->dev,
			 "quantiser: requested qp %u, engine used qp %u (target %llu bits, produced %llu, step %+d)\n",
			 requested, qp, v->rc_target_bits, v->rc_produced_bits,
			 v->rc_step);
	} else {
		dev_info(v->dev, "quantiser: requested qp %u, engine used qp %u\n",
			 requested, qp);
	}
}

/* ------------------------------------------------- H.264 header writing -- */

/*
 * R161: the driver writes the SPS and the PPS.
 *
 * Up to R160 the engine generated both sequence headers (0x058 = 1 and 2), which
 * left two properties of every stream unfixable:
 *
 *   - the SPS declares max_num_ref_frames = 2 although the driver feeds the
 *     engine exactly one reference picture, so decoders warn that the stream
 *     needs more reference slots than its own SPS allows;
 *   - there is no VUI at all: no frame rate for raw .h264 files, no bitstream
 *     restrictions, and no way to declare Main/CABAC or a level that matches
 *     the geometry.
 *
 * Neither is reachable through a register (R158 swept 0x008/0x00c and the level
 * never moved), so the two NAL units are generated here and the engine only
 * produces the slice.  The fields the slice still depends on are pinned:
 *
 *   - log2_max_frame_num = 16 and log2_max_pic_order_cnt_lsb = 16, because the
 *     engine writes both with those widths (R159 verified this by parsing the
 *     engine's own slice header to read the real quantiser - a different width
 *     makes the parse produce garbage);
 *   - entropy mode, deblocking_filter_control_present, the default reference
 *     counts and pic_init_qp_minus26 = 0, because all four change either the
 *     slice header or the macroblock syntax and therefore have to describe what
 *     the engine actually emits.
 *
 * "mirror" mode writes exactly what the engine would (profile 66, level 3.1,
 * two references, no VUI); swhdr=2 compares the two and is how this writer is
 * checked against a known-good producer.
 */
#define MTK_VENC_LOG2_FRAME_NUM		16
#define MTK_VENC_LOG2_POC_LSB		16


struct mtk_venc_bitwriter {
	u8	*buf;
	size_t	cap;		/* bytes */
	size_t	bit;		/* write position */
	bool	over;
};

static void mtk_venc_bw_put(struct mtk_venc_bitwriter *bw, unsigned int n,
			    u32 val)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		size_t byte = bw->bit >> 3;

		if (byte >= bw->cap) {
			bw->over = true;
			return;
		}
		if ((val >> (n - 1 - i)) & 1)
			bw->buf[byte] |= 1u << (7 - (bw->bit & 7));
		bw->bit++;
	}
}

static void mtk_venc_bw_ue(struct mtk_venc_bitwriter *bw, u32 val)
{
	u32 v = val + 1;
	u32 x = v;
	unsigned int len = 0;

	while (x >>= 1)
		len++;

	mtk_venc_bw_put(bw, len, 0);
	mtk_venc_bw_put(bw, len + 1, v);
}

static void mtk_venc_bw_se(struct mtk_venc_bitwriter *bw, s32 val)
{
	mtk_venc_bw_ue(bw, val <= 0 ? (u32)(-2 * val) : (u32)(2 * val - 1));
}

/* rbsp_trailing_bits(): the stop bit, then zeroes up to the byte boundary */
static void mtk_venc_bw_trailing(struct mtk_venc_bitwriter *bw)
{
	mtk_venc_bw_put(bw, 1, 1);
	while (bw->bit & 7)
		mtk_venc_bw_put(bw, 1, 0);
}

/*
 * Annex-B wrapper: four-byte start code, NAL header byte, then the RBSP with the
 * emulation-prevention (00 00 03) bytes inserted.  The four-byte start code is
 * what the engine emits too, so a byte comparison stays meaningful.
 */
static size_t mtk_venc_nal_wrap(u8 *out, size_t room, u8 nal_hdr,
				const u8 *rbsp, size_t len)
{
	size_t i, o = 5, zeros = 0;

	/*
	 * R173: this used to demand room for the worst case (5 + len + len/2 + 2),
	 * i.e. an escape byte after every second byte.  Real RBSPs escape rarely,
	 * so the check rejected NALs that fit: with a 64-byte SPS buffer it capped
	 * the RBSP at 38 bytes, and the SPS grows past that at about 2.1 Mbit/s
	 * (the HRD's ue(v) fields gain a bit) - which is the real reason 720p CBR
	 * above 2 Mbit/s produced "sps 0".  Bound every write instead.
	 */
	if (room < o)
		return 0;
	out[0] = 0;
	out[1] = 0;
	out[2] = 0;
	out[3] = 1;
	out[4] = nal_hdr;
	for (i = 0; i < len; i++) {
		if (zeros >= 2 && rbsp[i] <= 3) {
			if (o >= room)
				return 0;
			out[o++] = 3;
			zeros = 0;
		}
		if (o >= room)
			return 0;
		out[o++] = rbsp[i];
		zeros = rbsp[i] ? 0 : zeros + 1;
	}
	return o;
}

/*
 * R167: the two SEI messages that make the VUI's HRD block usable.
 *
 * The SPS says "this stream is rate controlled, the CPB holds N bits, CBR or
 * VBR, and these are the field widths of the delays".  A decoder still cannot
 * run the CPB model until buffering_period() tells it how full the buffer is at
 * the first picture and pic_timing() says when each picture leaves it.  Without
 * them the model is uninitialised and conformance checking silently does
 * nothing - which is what R166 shipped, and the vendor ships no VUI at all.
 *
 * Both messages are written for the shape this driver produces:
 * frame_mbs_only = 1 (so pic_timing carries no field_pic_flag), no pic_struct,
 * one NAL HRD with cpb_cnt = 1, 24-bit delay fields (the SPS writes
 * cpb_removal_delay_length_minus1 = dpb_output_delay_length_minus1 = 23).
 *
 * Timing model, exactly the one the encoder implements: pictures are delivered
 * as they are encoded, in real time, so the first one is removed cpb_ms after
 * the stream started and every later one follows one frame period behind.  In
 * field ticks (num_units_in_tick = 1, time_scale = 2 * fps) one frame is 2
 * ticks, hence cpb_removal_delay = 2 for every picture; the initial delay is in
 * the 90 kHz units buffering_period() uses, i.e. cpb_ms * 90.
 */
static void mtk_venc_build_sei(struct mtk_venc *v, bool mirror)
{
	struct mtk_venc_bitwriter bw;
	u8 rbsp[32];
	u32 i, n, n_ref = 2;
	u64 d90;

	v->sei_bp_len = 0;
	v->sei_pt_len = 0;

	/* only the SPS this driver writes carries the VUI that the SEI feeds */
	if (mirror || !sei || !v->cfg_bitrate || !v->sps_len)
		return;
	if (!(hrd > 0 || (hrd < 0 && v->cfg_bitrate_mode ==
			  V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)))
		return;

	d90 = (u64)clamp_t(int, cpb_ms, 50, 4000) * 90;
	if (d90 > 0xffffff)
		d90 = 0xffffff;

	/* ---- pic_timing: cpb_removal_delay(24) + dpb_output_delay(24) ---- */
	memset(rbsp, 0, sizeof(rbsp));
	bw.buf = rbsp;
	bw.cap = sizeof(rbsp);
	bw.bit = 0;
	bw.over = false;
	mtk_venc_bw_put(&bw, 8, 1);	/* payload_type = pic_timing */
	mtk_venc_bw_put(&bw, 8, 7);	/* payload_size (patched below) */
	mtk_venc_bw_put(&bw, 24, 2);	/* cpb_removal_delay: one frame */
	mtk_venc_bw_put(&bw, 24, 0);	/* dpb_output_delay: no reordering */
	/*
	 * Pad to the byte boundary with zeroes: the stop bit belongs to
	 * the SEI RBSP, not to the payload (x264 writes it the same way,
	 * and a strict reader treats it as payload data otherwise).
	 */
	while (bw.bit & 7)
		mtk_venc_bw_put(&bw, 1, 0);
	if (!bw.over) {
		n = bw.bit >> 3;
		rbsp[n] = 0x80;	/* rbsp_trailing_bits() of the SEI RBSP */
		rbsp[1] = n - 2;
		v->sei_pt_len = mtk_venc_nal_wrap(v->sei_pt, sizeof(v->sei_pt),
						  0x06, rbsp, n + 1);
	}

	/* ---- buffering_period: the CPB starts empty and fills in cpb_ms ---- */
	memset(rbsp, 0, sizeof(rbsp));
	bw.buf = rbsp;
	bw.cap = sizeof(rbsp);
	bw.bit = 0;
	bw.over = false;
	mtk_venc_bw_put(&bw, 8, 0);	/* payload_type = buffering_period */
	bw.bit += 8;			/* payload_size, patched below */
	mtk_venc_bw_ue(&bw, 0);		/* seq_parameter_set_id */
	for (i = 0; i <= n_ref; i++) {
		mtk_venc_bw_put(&bw, 24, (u32)d90);	/* nal_initial_cpb_removal_delay */
		mtk_venc_bw_put(&bw, 24, 0);		/* ..._offset */
	}
	/*
	 * Pad to the byte boundary with zeroes: the stop bit belongs to
	 * the SEI RBSP, not to the payload (x264 writes it the same way,
	 * and a strict reader treats it as payload data otherwise).
	 */
	while (bw.bit & 7)
		mtk_venc_bw_put(&bw, 1, 0);
	if (!bw.over) {
		n = bw.bit >> 3;
		rbsp[n] = 0x80;
		rbsp[1] = n - 2;
		v->sei_bp_len = mtk_venc_nal_wrap(v->sei_bp, sizeof(v->sei_bp),
						  0x06, rbsp, n + 1);
	}
}

struct mtk_venc_h264_cfg {
	u32	mb_w, mb_h;	/* coded geometry, macroblocks */
	u32	fps;
	u32	profile_idc;	/* 66 Baseline, 77 Main, 100 High */
	u32	level_idc;
	u32	refs;		/* max_num_ref_frames */
	u32	refs_l0_minus1;	/* num_ref_idx_l0_default_active_minus1 */
	u32	refs_l1_minus1;	/* num_ref_idx_l1_default_active_minus1 */
	bool	cabac;
	bool	t8x8;		/* transform_8x8_mode_flag (PPS) */
	bool	vui;		/* write timing_info + bitstream restrictions */
	/*
	 * R163: the VUI's video_signal_type block.  H.264 calls the primaries,
	 * transfer and matrix triple the "colour description"; a decoder that
	 * gets it wrong renders the stream with the wrong gamma, so it is worth
	 * deriving from the V4L2 colour fields instead of leaving them
	 * unspecified.
	 */
	bool	full_range;	/* video_full_range_flag */
	u32	primaries;	/* colour_primaries */
	u32	transfer;	/* transfer_characteristics */
	u32	matrix;		/* matrix_coefficients */
	/*
	 * R164: HRD.  A hardware decoder that is told a CPB model can pipeline
	 * without over-allocating; the values here describe what the software rate
	 * controller actually does (a one-second buffer at the target rate), so the
	 * claim is true rather than decorative.  hrd = false leaves the VUI without
	 * any HRD block, which is what the vendor encoder does.
	 */
	bool	hrd;
	bool	cbr;		/* cbr_flag of the CPB entry */
	u32	bitrate;	/* bit/s, for bit_rate_value_minus1 */
	/*
	 * R176: frame_cropping, in H.264 crop units (2 pixels horizontally and 2
	 * lines vertically for 4:2:0 with frame_mbs_only).  A non-zero value means
	 * the coded picture is larger than the one the client asked for.
	 */
	u32	crop_right;
	u32	crop_bottom;
};

/*
 * level limits that can matter for this block: macroblocks per second,
 * macroblock count and the maximum bit rate in kbit/s (Baseline/Main column of
 * table A-1; High allows more at 4.x, which this block cannot use anyway).
 */
static const struct {
	u32	idc;
	u32	max_mbps;
	u32	max_fs;
	u32	max_br;		/* kbit/s */
} mtk_venc_h264_levels[] = {
	{ 10, 1485, 99, 64 },		{ 11, 3000, 396, 192 },
	{ 12, 6000, 396, 384 },		{ 13, 11880, 396, 768 },
	{ 20, 11880, 396, 2000 },	{ 21, 19800, 792, 4000 },
	{ 22, 20250, 1620, 4000 },	{ 30, 40500, 1620, 10000 },
	{ 31, 108000, 3600, 14000 },	{ 32, 216000, 5120, 20000 },
	{ 40, 245760, 8192, 20000 },	{ 41, 245760, 8192, 50000 },
	{ 42, 522240, 8704, 50000 },	{ 50, 589824, 22080, 135000 },
	{ 51, 983040, 36864, 240000 },	{ 52, 2073600, 36864, 240000 },
};

/*
 * V4L2 level enum -> H.264 level_idc.  This kernel's enum has an extra 1B entry
 * between 1.0 and 1.1 (include/uapi/linux/v4l2-controls.h), so the table is not
 * the obvious 10,11,12,... sequence - getting it wrong would write level_idc 3
 * where 3.0 belongs.
 */
static u32 mtk_venc_level_enum_to_idc(u32 val)
{
	static const u8 map[] = { 10, 11, 11, 12, 13, 20, 21, 22, 30,
				  31, 32, 40, 41, 42, 50, 51, 52 };

	return val < ARRAY_SIZE(map) ? map[val] : 51;
}

/*
 * The smallest level this geometry, frame rate and bit rate fit in.  A level
 * that is too low makes conformant decoders refuse the stream, so the client's
 * choice is raised to this - never lowered.  The bit rate only counts when the
 * client runs a rate-controlled mode (bitrate != 0); with a fixed quantiser the
 * output size is whatever the content needs, which no level can promise up
 * front, so CQP streams are levelled by geometry alone.
 */
static u32 mtk_venc_level_required(u32 mb_w, u32 mb_h, u32 fps, u32 bitrate)
{
	u64 mbps = (u64)mb_w * mb_h * fps;
	u32 fs = mb_w * mb_h;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_venc_h264_levels); i++) {
		if (mbps > mtk_venc_h264_levels[i].max_mbps ||
		    fs > mtk_venc_h264_levels[i].max_fs)
			continue;
		if (bitrate &&
		    bitrate / 1000 > mtk_venc_h264_levels[i].max_br)
			continue;
		return mtk_venc_h264_levels[i].idc;
	}
	return 52;
}

static u32 mtk_venc_sps_profile_idc(u32 profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		/*
		 * The block's High pack word is the Main one (R158), and Main on
		 * this part means CABAC plus the 8x8 transform - which is
		 * conformant only when the SPS says profile 100.  Declaring High
		 * is therefore the honest description of a Main-profile encode
		 * here; the extra SPS block (chroma_format_idc and friends) is
		 * written for it.
		 */
		return 100;
	default:
		return 66;
	}
}

static bool mtk_venc_cabac_enabled(struct mtk_venc *v)
{
	if (swcabac >= 0)
		return swcabac != 0;
	/*
	 * R174: the entropy mode is a control now, but a Baseline profile may not
	 * carry CABAC - a client that asks for Baseline is asking for CAVLC, and
	 * honouring the entropy default instead would produce an illegal SPS.
	 */
	if (v->cfg_profile == V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE)
		return false;
	return v->cfg_entropy != V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC;
}

/*
 * R172: the 8x8 transform is a High-profile tool, so by default it follows the
 * profile the client asked for.  It is not free-standing: the pack word, the
 * picture command and the PPS all have to agree with it (see program_frame()
 * and mtk_venc_pps_build()).
 */
static bool mtk_venc_t8x8_enabled(struct mtk_venc *v)
{
	if (t8x8 >= 0)
		return t8x8 != 0;
	return v->cfg_8x8;
}

/* the bit-rate ceiling of one level, in kbit/s (table A-1, Baseline/Main) */
static u32 mtk_venc_level_max_br(u32 idc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_venc_h264_levels); i++)
		if (mtk_venc_h264_levels[i].idc == idc)
			return mtk_venc_h264_levels[i].max_br;

	return mtk_venc_h264_levels[ARRAY_SIZE(mtk_venc_h264_levels) - 1].max_br;
}

/*
 * R163: V4L2 colour description -> H.264 VUI colour description.
 *
 * H.264 carries three separate enumerations (primaries, transfer, matrix) and
 * V4L2 carries one colours enum plus three optional overrides, so the overrides
 * win where the client set them: ycbcr_enc replaces the matrix coefficients and
 * xfer_func the transfer characteristics, while colorspace supplies the
 * primaries and the defaults of the other two.  The numbers are the code points
 * of H.264 E.1.1 (colour_primaries), E.1.2 (transfer_characteristics) and E.1.3
 * (matrix_coefficients); 2 is "unspecified", which is what an unknown V4L2
 * colour encodes to - a client that says nothing gets a stream that claims
 * nothing instead of a stream that claims BT.709.  The range flag follows the
 * quantisation field for the same reason.
 */
static void mtk_venc_vui_colour(u32 colorspace, u32 ycbcr_enc, u32 xfer_func,
				u32 quantization,
				struct mtk_venc_h264_cfg *cfg)
{
	cfg->full_range = quantization == V4L2_QUANTIZATION_FULL_RANGE;
	cfg->primaries = 2;
	cfg->transfer = 2;
	cfg->matrix = 2;

	switch (colorspace) {
	case V4L2_COLORSPACE_REC709:
		cfg->primaries = 1;
		cfg->transfer = 1;
		cfg->matrix = 1;
		break;
	case V4L2_COLORSPACE_SRGB:
		cfg->primaries = 1;
		cfg->transfer = 13;	/* IEC 61966-2-1 sRGB */
		cfg->matrix = 1;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_M:
		cfg->primaries = 4;	/* BT.470 System M (525 lines) */
		cfg->transfer = 4;
		cfg->matrix = 4;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		cfg->primaries = 5;	/* BT.470 System B/G (625 lines) */
		cfg->transfer = 5;
		cfg->matrix = 5;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		cfg->primaries = 6;
		cfg->transfer = 6;
		cfg->matrix = 6;
		break;
	case V4L2_COLORSPACE_SMPTE240M:
		cfg->primaries = 7;
		cfg->transfer = 7;
		cfg->matrix = 7;
		break;
	case V4L2_COLORSPACE_BT2020:
		cfg->primaries = 9;
		/*
		 * 14 is "BT.2020 (10-bit)".  H.264 has no 8-bit BT.2020 transfer
		 * code point and this block only encodes 8-bit 4:2:0, so 14 is
		 * the closest true statement - the same choice x264 makes.
		 */
		cfg->transfer = 14;
		cfg->matrix = 9;
		break;
	case V4L2_COLORSPACE_JPEG:
		/*
		 * V4L2 defines this as SRGB + 601 + full range (videodev2.h), so
		 * the stream should say the same instead of leaving three fields
		 * unspecified.
		 */
		cfg->primaries = 1;
		cfg->transfer = 13;
		cfg->matrix = 5;
		cfg->full_range = true;
		break;
	case V4L2_COLORSPACE_OPRGB:
		/* opRGB is the sRGB curve on the BT.709 primaries */
		cfg->primaries = 1;
		cfg->transfer = 13;
		cfg->matrix = 1;
		break;
	case V4L2_COLORSPACE_DCI_P3:
		/* 12 = SMPTE EG 432-1 (DCI-P3); its gamma has no H.264 code point */
		cfg->primaries = 12;
		cfg->matrix = 2;
		break;
	default:
		break;
	}

	switch (ycbcr_enc) {
	case V4L2_YCBCR_ENC_601:
	case V4L2_YCBCR_ENC_XV601:
		cfg->matrix = 5;	/* BT.470 B/G, the 601 matrix in V4L2 */
		break;
	case V4L2_YCBCR_ENC_709:
	case V4L2_YCBCR_ENC_XV709:
		cfg->matrix = 1;
		break;
	case V4L2_YCBCR_ENC_SMPTE240M:
		cfg->matrix = 7;
		break;
	case V4L2_YCBCR_ENC_BT2020:
	case V4L2_YCBCR_ENC_BT2020_CONST_LUM:
		cfg->matrix = 9;
		break;
	/*
	 * V4L2_YCBCR_ENC_SYCC exists only in the uapi half of videodev2.h (it is
	 * an alias of ENC_601 there and deprecated), so it needs no case here.
	 */
	default:
		/* DEFAULT or a numeric encoding: keep what the colours said */
		break;
	}

	switch (xfer_func) {
	case V4L2_XFER_FUNC_709:
		cfg->transfer = 1;
		break;
	case V4L2_XFER_FUNC_SRGB:
	case V4L2_XFER_FUNC_OPRGB:
		cfg->transfer = 13;
		break;
	case V4L2_XFER_FUNC_SMPTE240M:
		cfg->transfer = 7;
		break;
	case V4L2_XFER_FUNC_SMPTE2084:
		cfg->transfer = 16;	/* PQ */
		break;
	case V4L2_XFER_FUNC_NONE:
		cfg->transfer = 8;	/* linear */
		break;
	default:
		break;
	}
}

static int mtk_venc_sps_build(const struct mtk_venc_h264_cfg *cfg, bool mirror,
			      u8 *out, size_t room, u32 *out_len)
{
	u8 rbsp[MTK_VENC_SPS_MAX];
	struct mtk_venc_bitwriter bw = { .buf = rbsp, .cap = sizeof(rbsp) };
	size_t len, n;

	memset(rbsp, 0, sizeof(rbsp));
	mtk_venc_bw_put(&bw, 8, cfg->profile_idc);
	mtk_venc_bw_put(&bw, 8, 0);		/* constraint_set flags */
	mtk_venc_bw_put(&bw, 8, cfg->level_idc);
	mtk_venc_bw_ue(&bw, 0);			/* seq_parameter_set_id */
	if (cfg->profile_idc == 100) {
		mtk_venc_bw_ue(&bw, 1);		/* chroma_format_idc 4:2:0 */
		mtk_venc_bw_ue(&bw, 0);		/* bit_depth_luma_minus8 */
		mtk_venc_bw_ue(&bw, 0);		/* bit_depth_chroma_minus8 */
		mtk_venc_bw_put(&bw, 1, 0);	/* qpprime_y_zero_transform_bypass */
		mtk_venc_bw_put(&bw, 1, 0);	/* seq_scaling_matrix_present */
	}
	mtk_venc_bw_ue(&bw, MTK_VENC_LOG2_FRAME_NUM - 4);
	mtk_venc_bw_ue(&bw, 0);			/* pic_order_cnt_type */
	mtk_venc_bw_ue(&bw, MTK_VENC_LOG2_POC_LSB - 4);
	mtk_venc_bw_ue(&bw, cfg->refs);		/* max_num_ref_frames */
	mtk_venc_bw_put(&bw, 1, 0);	/* gaps_in_frame_num_value_allowed */
	mtk_venc_bw_ue(&bw, cfg->mb_w - 1);	/* pic_width_in_mbs_minus1 */
	mtk_venc_bw_ue(&bw, cfg->mb_h - 1);	/* pic_height_in_map_units_minus1 */
	mtk_venc_bw_put(&bw, 1, 1);		/* frame_mbs_only_flag */
	mtk_venc_bw_put(&bw, 1, 1);		/* direct_8x8_inference_flag */
	if (cfg->crop_right || cfg->crop_bottom) {
		/*
		 * R176: the coded picture is macroblock aligned; a 1920x1080 request
		 * is coded as 1088 lines and the padding is cropped here, so a
		 * decoder displays what the client asked for.
		 */
		mtk_venc_bw_put(&bw, 1, 1);	/* frame_cropping_flag */
		mtk_venc_bw_ue(&bw, 0);		/* frame_crop_left_offset */
		mtk_venc_bw_ue(&bw, cfg->crop_right);
		mtk_venc_bw_ue(&bw, 0);		/* frame_crop_top_offset */
		mtk_venc_bw_ue(&bw, cfg->crop_bottom);
	} else {
		mtk_venc_bw_put(&bw, 1, 0);	/* frame_cropping_flag */
	}

	if (mirror || !cfg->vui) {
		mtk_venc_bw_put(&bw, 1, 0);	/* vui_parameters_present_flag */
	} else {
		mtk_venc_bw_put(&bw, 1, 1);	/* vui_parameters_present_flag */
		/*
		 * R162: square pixels, like x264's default (aspect_ratio_idc
		 * 1).  V4L2 has no sample-aspect control for encoders and this
		 * block does not scale, so the only honest default is 1:1.
		 */
		mtk_venc_bw_put(&bw, 1, 1);	/* aspect_ratio_info_present */
		mtk_venc_bw_put(&bw, 8, 1);	/* aspect_ratio_idc = 1:1 */
		mtk_venc_bw_put(&bw, 1, 0);	/* overscan_info_present */
		/*
		 * R163: video_signal_type.  video_format 5 means "unspecified" (as
		 * opposed to PAL/NTSC/component), the range flag follows the
		 * quantisation the source frames arrive in, and the colour
		 * description is derived from the V4L2 colour fields - see
		 * mtk_venc_vui_colour() for the mapping.
		 */
		mtk_venc_bw_put(&bw, 1, 1);	/* video_signal_type_present */
		mtk_venc_bw_put(&bw, 3, 5);	/* video_format */
		mtk_venc_bw_put(&bw, 1, cfg->full_range ? 1 : 0);
		mtk_venc_bw_put(&bw, 1, 1);	/* colour_description_present */
		mtk_venc_bw_put(&bw, 8, cfg->primaries);
		mtk_venc_bw_put(&bw, 8, cfg->transfer);
		mtk_venc_bw_put(&bw, 8, cfg->matrix);
		mtk_venc_bw_put(&bw, 1, 0);	/* chroma_loc_info_present */
		mtk_venc_bw_put(&bw, 1, 1);	/* timing_info_present */
		mtk_venc_bw_put(&bw, 32, 1);	/* num_units_in_tick */
		mtk_venc_bw_put(&bw, 32, 2 * cfg->fps);	/* time_scale */
		mtk_venc_bw_put(&bw, 1, 1);	/* fixed_frame_rate_flag */
		/*
		 * R164: HRD.  nal_hrd describes the bitstream buffer the *decoder*
		 * needs; declaring it lets a hardware decoder size its CPB.  The
		 * numbers are the ones the software rate controller actually
		 * keeps: bit_rate = the control's rate, cpb_size = the window
		 * cpb_ms describes (one second by default), cbr_flag = whether the
		 * client asked for CBR.  With hrd
		 * false the block is omitted entirely (that is what the vendor
		 * encoder's SPS looks like), and no decoder is worse off: absent
		 * HRD means "no model promised".
		 */
		if (cfg->hrd) {
			u32 br_scale = 0, cpb_scale = 0;
			u64 br = cfg->bitrate;
			/*
			 * R165: the CPB is a knob rather than "one second" (see
			 * cpb_ms).  Clamped so a broken module parameter cannot
			 * produce a VUI that promises a buffer the rate
			 * controller could never fill - and never zero, which
			 * would make the ue(v) below say "1 bit".
			 */
			u64 cpb = max_t(u64, 1,
					(u64)cfg->bitrate *
					(u64)clamp_t(int, cpb_ms, 50, 4000) /
					1000);
			u64 br_val, cpb_val;

			/* pick the smallest scales that fit the 16-bit fields */
			while (br_scale < 15 && (br >> (6 + br_scale)) > 65535)
				br_scale++;
			while (cpb_scale < 15 && (cpb >> (4 + cpb_scale)) > 65535)
				cpb_scale++;
			br_val = br >> (6 + br_scale);
			cpb_val = cpb >> (4 + cpb_scale);

			/*
			 * H.264 E.1.1 order: nal_hrd_parameters_present_flag, then
			 * hrd_parameters() if set, then the vcl flag, then
			 * low_delay_hrd_flag if either was set.  Writing the vcl flag
			 * before the block (the first R164 attempt did) shifts every
			 * following bit: the block then decodes as cpb_cnt = 1 with
			 * half the real bit rate, and a decoder that trusts it sizes
			 * the wrong buffer.
			 */
			mtk_venc_bw_put(&bw, 1, 1);	/* nal_hrd_present */
			mtk_venc_bw_ue(&bw, 0);		/* cpb_cnt_minus1 */
			mtk_venc_bw_put(&bw, 4, br_scale);
			mtk_venc_bw_put(&bw, 4, cpb_scale);
			mtk_venc_bw_ue(&bw, br_val ? br_val - 1 : 0);
			mtk_venc_bw_ue(&bw, cpb_val ? cpb_val - 1 : 0);
			mtk_venc_bw_put(&bw, 1, cfg->cbr ? 1 : 0);	/* cbr_flag */
			mtk_venc_bw_put(&bw, 5, 23);	/* initial_cpb_removal_delay_length_minus1 */
			mtk_venc_bw_put(&bw, 5, 23);	/* cpb_removal_delay_length_minus1 */
			mtk_venc_bw_put(&bw, 5, 23);	/* dpb_output_delay_length_minus1 */
			mtk_venc_bw_put(&bw, 5, 24);	/* time_offset_length */
			mtk_venc_bw_put(&bw, 1, 0);	/* vcl_hrd_present */
			mtk_venc_bw_put(&bw, 1, 0);	/* low_delay_hrd_flag */
		} else {
			mtk_venc_bw_put(&bw, 1, 0);	/* nal_hrd_present */
			mtk_venc_bw_put(&bw, 1, 0);	/* vcl_hrd_present */
		}
		mtk_venc_bw_put(&bw, 1, 0);	/* pic_struct_present */
		mtk_venc_bw_put(&bw, 1, 1);	/* bitstream_restriction_flag */
		mtk_venc_bw_put(&bw, 1, 1);	/* motion_vectors_over_pic_boundaries */
		mtk_venc_bw_ue(&bw, 0);		/* max_bytes_per_pic_denom */
		mtk_venc_bw_ue(&bw, 0);		/* max_bits_per_mb_denom */
		mtk_venc_bw_ue(&bw, 16);	/* log2_max_mv_length_horizontal */
		mtk_venc_bw_ue(&bw, 16);	/* log2_max_mv_length_vertical */
		/*
		 * R166: the vendor declares 1 here - every Android recording this
		 * round produced carries `max_num_reorder = 1` - and so does the
		 * engine's own SPS.  It is a decoder hint (0 is the tight value for a
		 * stream without B pictures), and R166 measured that the DPB
		 * declaration is not free: declaring one reference where the encoder
		 * behaves like two cost 1.8 dB.  Follow the vendor.
		 */
		mtk_venc_bw_ue(&bw, 1);	/* max_num_reorder_frames */
		mtk_venc_bw_ue(&bw, cfg->refs + 1);	/* max_dec_frame_buffering */
	}
	mtk_venc_bw_trailing(&bw);
	if (bw.over)
		return -ENOSPC;

	len = bw.bit / 8;
	n = mtk_venc_nal_wrap(out, room, 0x67, rbsp, len);
	if (!n)
		return -ENOSPC;
	*out_len = n;
	return 0;
}

static int mtk_venc_pps_build(const struct mtk_venc_h264_cfg *cfg,
			      u8 *out, size_t room, u32 *out_len)
{
	u8 rbsp[MTK_VENC_PPS_MAX];
	struct mtk_venc_bitwriter bw = { .buf = rbsp, .cap = sizeof(rbsp) };
	size_t len, n;

	memset(rbsp, 0, sizeof(rbsp));
	mtk_venc_bw_ue(&bw, 0);			/* pic_parameter_set_id */
	mtk_venc_bw_ue(&bw, 0);			/* seq_parameter_set_id */
	mtk_venc_bw_put(&bw, 1, cfg->cabac ? 1 : 0);
	mtk_venc_bw_put(&bw, 1, 0);	/* bottom_field_pic_order_in_frame_present */
	mtk_venc_bw_ue(&bw, 0);			/* num_slice_groups_minus1 */
	mtk_venc_bw_ue(&bw, cfg->refs_l0_minus1);
	mtk_venc_bw_ue(&bw, cfg->refs_l1_minus1);
	mtk_venc_bw_put(&bw, 1, 0);		/* weighted_pred_flag */
	mtk_venc_bw_put(&bw, 2, 0);		/* weighted_bipred_idc */
	mtk_venc_bw_se(&bw, 0);			/* pic_init_qp_minus26 */
	mtk_venc_bw_se(&bw, 0);			/* pic_init_qs_minus26 */
	mtk_venc_bw_se(&bw, 0);			/* chroma_qp_index_offset */
	mtk_venc_bw_put(&bw, 1, 1);		/* deblocking_filter_control_present */
	mtk_venc_bw_put(&bw, 1, 0);		/* constrained_intra_pred_flag */
	mtk_venc_bw_put(&bw, 1, 0);		/* redundant_pic_cnt_present_flag */
	/*
	 * The optional tail only exists when there is more RBSP data, and a
	 * decoder decides that from the very same rule - so these three fields go
	 * together or not at all.  Main profile on this block is CABAC *and* the
	 * 8x8 transform (the vendor's own PPS carries
	 * transform_8x8_mode_flag = 1, see the PPS hex in the notes), and the
	 * engine encodes what the pack word says, not what we claim here.
	 */
	if (cfg->t8x8) {
		mtk_venc_bw_put(&bw, 1, 1);	/* transform_8x8_mode_flag */
		mtk_venc_bw_put(&bw, 1, 0);	/* pic_scaling_matrix_present_flag */
		mtk_venc_bw_se(&bw, 0);		/* second_chroma_qp_index_offset */
	}
	mtk_venc_bw_trailing(&bw);
	if (bw.over)
		return -ENOSPC;

	len = bw.bit / 8;
	n = mtk_venc_nal_wrap(out, room, 0x68, rbsp, len);
	if (!n)
		return -ENOSPC;
	*out_len = n;
	return 0;
}

/*
 * Fill v->sps / v->pps for the picture that is about to run.  Called from the
 * encode path only, i.e. with the per-job configuration already copied into
 * v->cfg_*.
 */
static void mtk_venc_build_headers(struct mtk_venc *v, bool mirror)
{
	struct mtk_venc_h264_cfg cfg = {
		.mb_w = v->frame_w / 16,
		.mb_h = DIV_ROUND_UP(v->frame_h, 16),
		.fps = v->cfg_fps ? v->cfg_fps : 30,
	};
	u32 level;

	if (!cfg.mb_w || !cfg.mb_h) {
		v->sps_len = 0;
		v->pps_len = 0;
		return;
	}

	if (mirror) {
		cfg.profile_idc = 66;
		cfg.level_idc = 31;
		cfg.refs = 2;
		cfg.refs_l0_minus1 = 1;	/* the engine's PPS asks for two L0 refs */
		cfg.refs_l1_minus1 = 1;	/* ... and two L1 refs */
		cfg.cabac = false;
		cfg.t8x8 = false;
		cfg.vui = false;
	} else {
		cfg.profile_idc = mtk_venc_sps_profile_idc(v->cfg_profile);
		level = mtk_venc_level_enum_to_idc(v->cfg_level);
		cfg.level_idc = max_t(u32, level,
				      mtk_venc_level_required(cfg.mb_w, cfg.mb_h,
							      cfg.fps,
							      v->cfg_bitrate));
		if (cfg.level_idc != level)
			dev_info_ratelimited(v->dev,
					     "h264 level %u raised to %u for %ux%u@%u\n",
					     level, cfg.level_idc,
					     cfg.mb_w * 16, cfg.mb_h * 16,
					     cfg.fps);
		/*
		 * R166: two reference frames, exactly like the engine's own SPS/PPS
		 * and like the vendor's stream.
		 *
		 * R165 had this at one, on the theory that the driver only feeds one
		 * reference buffer.  Measured against the same input at the same rate,
		 * that costs 1.8 dB (36.61 vs 38.44 dB Y-PSNR at 2 Mbit/s) - and both
		 * the engine's own headers and the vendor's Android recordings declare
		 * `max_num_ref_frames = 2`, `num_ref_idx_l0_default_active = 2`,
		 * `max_num_reorder = 1`.  The slice headers this driver sends override
		 * the default down to the one reference the programme actually feeds,
		 * so the declaration is a decoder-side allocation hint, and getting it
		 * wrong makes the decoder manage its DPB differently from the encoder.
		 */
		cfg.refs = 2;
		cfg.refs_l0_minus1 = 1;
		cfg.refs_l1_minus1 = 1;
		cfg.cabac = cfg.profile_idc != 66 &&
			    mtk_venc_cabac_enabled(v);
		/*
		 * R172: the 8x8 transform follows the profile (High only) unless
		 * t8x8 forces it, and the PPS flag is derived from the same value
		 * the pack word and 0x030 use.  A stream that uses the transform
		 * must also say High in its SPS - Main may not declare it - so the
		 * profile is raised to 100 when the transform is on.
		 */
		cfg.t8x8 = cfg.cabac && mtk_venc_t8x8_enabled(v);
		if (cfg.t8x8 && cfg.profile_idc < 100)
			cfg.profile_idc = 100;
		/*
		 * R176: if the client asked for a size the engine cannot code exactly,
		 * the SPS says which part of the coded picture to display (crop units:
		 * two pixels horizontally and two lines vertically for 4:2:0 with
		 * frame_mbs_only).  mtk_venc_copy_source() padded the same area with
		 * zeros, so the decoder never shows it.
		 */
		if (v->disp_w && v->disp_w < v->frame_w)
			cfg.crop_right = (v->frame_w - v->disp_w) / 2;
		if (v->disp_h && v->disp_h < v->frame_h)
			cfg.crop_bottom = (v->frame_h - v->disp_h) / 2;
		cfg.vui = true;
		/* R163: the colour description comes from the source frames */
		mtk_venc_vui_colour(v->cfg_colorspace, v->cfg_ycbcr_enc,
				    v->cfg_xfer_func, v->cfg_quantization,
				    &cfg);
		/* R164: and the HRD block only where a rate is actually promised */
		cfg.bitrate = v->cfg_bitrate;
		cfg.cbr = v->cfg_bitrate_mode ==
			  V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
		cfg.hrd = v->cfg_bitrate &&
			  (hrd > 0 || (hrd < 0 && cfg.cbr));
	}

	if (mtk_venc_sps_build(&cfg, mirror, v->sps, sizeof(v->sps),
			       &v->sps_len)) {
		/*
		 * R173: this used to fail silently and the only symptom was
		 * "encode IDR failed: sps 0 pps 8" once per picture.  A client
		 * cannot act on that, and neither could the bring-up: the failure
		 * has to name itself.
		 */
		dev_err(v->dev,
			"cannot build the SPS (%ux%u qp %u bitrate %u hrd %d cbr %d)\n",
			cfg.mb_w * 16, cfg.mb_h * 16, v->cfg_qp, v->cfg_bitrate,
			cfg.hrd, cfg.cbr);
		v->sps_len = 0;
	}
	if (mtk_venc_pps_build(&cfg, v->pps, sizeof(v->pps), &v->pps_len))
		v->pps_len = 0;
	mtk_venc_build_sei(v, mirror);
}

static void mtk_venc_hdr_cmp(struct mtk_venc *v, const char *tag,
			     const u8 *sw, u32 sw_len, const u8 *hw, u32 hw_len)
{
	u32 i, diff = 0, first = 0;
	bool have_first = false;

	for (i = 0; i < min_t(u32, sw_len, hw_len); i++) {
		if (sw[i] == hw[i])
			continue;
		diff++;
		if (!have_first) {
			first = i;
			have_first = true;
		}
	}

	if (!diff && sw_len == hw_len) {
		dev_info(v->dev, "header %s: driver header == engine header (%u bytes)\n",
			 tag, sw_len);
		return;
	}
	if (have_first)
		dev_info(v->dev,
			 "header %s: driver %u B, engine %u B, %u bytes differ, first at %u (driver 0x%02x, engine 0x%02x)\n",
			 tag, sw_len, hw_len, diff, first, sw[first], hw[first]);
	else
		dev_info(v->dev, "header %s: driver %u B, engine %u B (length only)\n",
			 tag, sw_len, hw_len);
}

/*
 * R157: one hardware encode, end to end.
 *
 * The engine runs three commands per access unit and each of them writes its
 * output at offset 0 of the bitstream buffer, reporting the length in 0x098:
 *
 *   0x058 = 1  ->  SPS    14 bytes
 *   0x058 = 2  ->  PPS     8 bytes
 *   0x058 = 4  ->  slice  (its own length)
 *
 * so the driver captures each piece and lays out SPS + PPS + slice itself.  The
 * headers therefore always match the slice: profile, entropy mode and QP come
 * from the same register programme instead of from a hand-written table.
 *
 * R161 changes who writes the first two units: the engine's SPS/PPS cannot say
 * "one reference frame" or carry a VUI, so the driver generates them (see the
 * header-writing section above) and only the slice comes from the block.  The
 * engine's versions are still reachable with swhdr = 0, and swhdr = 2/3 runs
 * both paths to compare them.
 *
 * 0x010 selects the picture type: 0x0010b406 gives an IDR slice and 0x00108400
 * a P slice (verified by the NAL type of the captured slice).
 *
 * R158: the frame number is a parameter now.  It used to come from (and be
 * incremented in) the driver-wide counter, which cannot work for a stateful
 * encoder: every open file handle is an independent stream with its own
 * picture order count, so the caller owns the counter (see ctx->frame_num).
 */
/*
 * R175: defined with the rate controller below; the intra re-encode above
 * that section needs it, so it is declared here.
 */
static s32 mtk_venc_log2_q4(u64 x);

static int mtk_venc_encode_frame(struct mtk_venc_ctx *ctx, bool idr,
				 u32 qp, u32 frame_num, u64 pic_target,
				 s32 slope_q4)
{
	struct mtk_venc *v = ctx->venc;
	u8 hw_sps[MTK_VENC_SPS_MAX], hw_pps[MTK_VENC_PPS_MAX];
	u32 hw_sps_len = 0, hw_pps_len = 0;
	u32 st_sps = 0, st_pps = 0, st_frm;
	u32 n_sps = 0, n_pps = 0, n_frm = 0;
	unsigned int attempt = 0;	/* retries of this picture (R165) */
	bool faulty_kick = false;	/* test hook, see kick_fault */
	bool rate_retried = false;	/* R175: this picture was re-encoded once */
	size_t total;
	int ret;

	/*
	 * R161: who writes the sequence headers.  swhdr = 0 keeps the engine's
	 * own SPS/PPS; anything else generates them in software and, for 2 and
	 * 3, still asks the engine for its version so the two can be compared
	 * (that is what verifies the writer - see mtk_venc_build_headers()).
	 *
	 * R166: the engine's header command is *also* a configuration step for the
	 * block, not just an output path.  With swhdr = 1 the driver used to skip it
	 * entirely and the pictures that followed encoded 1.8 dB worse at the same
	 * rate (36.61 vs 38.44 dB Y-PSNR at 2 Mbit/s, identical input).  It is
	 * therefore issued once per stream even when our own bytes go on the wire -
	 * which is also how the vendor uses it: one SPS/PPS command per stream.
	 */
	if (swhdr)
		mtk_venc_build_headers(v, swhdr == 2);

	if (!swhdr || hdr_each ||
	    (swhdr == 1 && !v->hdr_engine_done) || swhdr >= 2) {
		/* ---- phase 1: engine SPS ---- */
		ret = mtk_venc_arm(v, true, 0, qp);
		if (ret)
			return ret;
		venc_write(v, VENC_REG_FRM_CFG, VENC_PIC_CFG_IDR);
		venc_write(v, VENC_REG_FRM_NUM, 0);
		venc_write(v, VENC_REG_FRM_NUM2, 0);
		venc_write(v, VENC_REG_MODE, VENC_MODE_P);
		venc_write(v, VENC_REG_IRQ_ENABLE, VENC_IRQ_ENABLE_ALL);
		st_sps = mtk_venc_kick_poll(v, VENC_START_SPS, VENC_IRQ_SPS, 500,
					    "sps", &n_sps);
		hw_sps_len = mtk_venc_capture(v, hw_sps, sizeof(hw_sps), n_sps);

		/* ---- phase 2: engine PPS ---- */
		ret = mtk_venc_arm(v, true, 0, qp);
		if (ret)
			return ret;
		venc_write(v, VENC_REG_FRM_CFG, VENC_PIC_CFG_IDR);
		venc_write(v, VENC_REG_MODE, VENC_MODE_P);
		venc_write(v, VENC_REG_IRQ_ENABLE, VENC_IRQ_ENABLE_ALL);
		st_pps = mtk_venc_kick_poll(v, VENC_START_PPS, VENC_IRQ_PPS, 500,
					    "pps", &n_pps);
		hw_pps_len = mtk_venc_capture(v, hw_pps, sizeof(hw_pps), n_pps);

		if (!swhdr) {
			memcpy(v->sps, hw_sps, hw_sps_len);
			v->sps_len = hw_sps_len;
			memcpy(v->pps, hw_pps, hw_pps_len);
			v->pps_len = hw_pps_len;
		} else {
			mtk_venc_hdr_cmp(v, "sps", v->sps, v->sps_len,
					 hw_sps, hw_sps_len);
			mtk_venc_hdr_cmp(v, "pps", v->pps, v->pps_len,
					 hw_pps, hw_pps_len);
		}
		v->hdr_engine_done = true;
	}

	/* ---- phase 3: the picture ---- */
retry_picture:
	ret = mtk_venc_arm(v, idr, frame_num, qp);
	if (ret)
		return ret;
	venc_write(v, VENC_REG_FRM_CFG, idr ? VENC_PIC_CFG_IDR : VENC_PIC_CFG_P);
	venc_write(v, VENC_REG_FRM_NUM, frame_num);
	venc_write(v, VENC_REG_FRM_NUM2, frame_num);
	/*
	 * R160: the picture command must be issued with 0x000 bit 4 clear, or
	 * the engine ignores the QP in 0x004/0x008 entirely (see
	 * VENC_MODE_QP_ENABLE in the register header).  The picture *type* comes
	 * from 0x010 above, so this value is the same for IDR and inter.
	 */
	venc_write(v, VENC_REG_MODE, VENC_MODE_QP_ENABLE);

	/*
	 * R162 test hook: with kick_fault set the command goes out with an empty
	 * start mask, so the block never completes it and the recovery path runs
	 * exactly as it would after a real wedge.
	 */
	if (kick_fault) {
		kick_fault--;
		faulty_kick = true;
		dev_warn(v->dev, "kick_fault: issuing an empty start mask on purpose\n");
	} else {
		/* only the deliberately broken attempt is skipped, the retry is real */
		faulty_kick = false;
	}

	st_frm = mtk_venc_kick_poll(v, faulty_kick ? 0 : VENC_START_FRAME,
				    VENC_IRQ_FRAME, 2000, "frame", &n_frm);
	v->slice_len = mtk_venc_capture(v, v->slice_cpu, v->slice_cap, n_frm);

	/*
	 * R162: a picture that produced no bytes means the engine stopped talking,
	 * so one power-domain recovery and one retry inside the same job is worth
	 * it - the client then gets its frame instead of an error, and the stream
	 * continues with an IDR (the reference picture is gone).
	 *
	 * R165: the second failure mode is a picture that ran *into the end of the
	 * bitstream buffer*.  A scene cut encoded at a quantiser the flat scene
	 * before it had driven to the floor produces more bytes than the buffer
	 * holds (720p at QP 0: the whole 921600-byte window), 0x098 then reports a
	 * full window and the access unit is not a picture.  Neither failure is
	 * answered by retrying the same quantiser, and before this the driver
	 * simply failed that picture, forced an IDR on the next one, failed that
	 * too and repeated until the content changed - a 24-picture storm of IDRs
	 * at 7.3 Mbit/s each, measured.  Both are answered the same way: retry the
	 * same picture coarser, which halves the size per six QP.
	 */
	if ((!n_frm || n_frm + v->sps_len + v->pps_len +
	      v->sei_bp_len + v->sei_pt_len >=
	      v->bs_size - MTK_VENC_BS_GUARD) && attempt < 3) {
		u32 next_qp = min_t(u32, qp + 12, 51);

		if (!n_frm && mtk_venc_recover(v)) {
			/* the block does not answer at all; report, do not spin */
			attempt = 3;
		} else {
			attempt++;
			dev_warn(v->dev,
				 "picture %u at qp %u produced %u bytes (%u-byte window): retry %u at qp %u as an IDR\n",
				 frame_num, qp, n_frm, (u32)v->bs_size, attempt,
				 next_qp);
			qp = next_qp;
			idr = true;
			/*
			 * The picture that just failed has no reference to continue
			 * from, and its size says nothing about the rate, so the GOP
			 * it belonged to must not be scored by the quantiser search.
			 */
			v->rc_no_settle = true;
			/*
			 * And the rate controller has to learn the new floor: the
			 * quantiser it asked for is one the block cannot encode at
			 * this size, so the next picture must not start there
			 * again (the k353 log shows the storm that produces - every
			 * picture failed, was retried, and the next one started
			 * eight QP lower again).
			 */
			v->rc_qp_floor_q4 = (s32)next_qp * 16;
			goto retry_picture;
		}
	}

	/*
	 * R175: an intra picture that came out above its ceiling is encoded again
	 * at the quantiser the measurement says it needed.
	 *
	 * Only an intra picture can be retried.  An inter picture's first attempt
	 * has already written its reconstruction into the reference buffer - the
	 * engine updates the reference in place - so a second attempt would predict
	 * from a frame the decoder never sees.  An IDR references nothing: the
	 * second attempt's bytes are the ones that go out, and its reconstruction is
	 * what the following pictures predict from.
	 *
	 * This is what lets a rate-controlled stream start at the right quality
	 * instead of climbing to it, and it answers a scene cut the same way: the
	 * intra picture of the new scene would otherwise be encoded against a
	 * quantiser chosen for the old one.
	 */
	if (idr && !rate_retried && !attempt && v->cfg_bitrate && pic_target &&
	    slope_q4 > 0 && v->rc_idr_ceiling) {
		u64 produced = (u64)v->slice_len * 8;
		u64 ceiling = min_t(u64, pic_target, v->rc_idr_ceiling);

		if (produced > ceiling) {
			s32 l2_q4 = mtk_venc_log2_q4(produced) -
				    mtk_venc_log2_q4(ceiling);
			s32 d_qp = (s32)((s64)slope_q4 * l2_q4 / 256);
			u32 next_qp = (u32)clamp_t(s32, (s32)qp + d_qp,
						   (s32)qp + 1, 51);

			if (next_qp > qp) {
				/*
				 * The second attempt may not inherit the first one's
				 * per-picture engine state, or its first row of macroblocks
				 * decodes with intra modes that reference rows the decoder
				 * does not have (see mtk_venc_reinit).
				 */
				if (mtk_venc_reinit(v)) {
					dev_err(v->dev,
						"re-encode: the VEN domain will not come back, keeping the first attempt\n");
					return -EIO;
				}
				rate_retried = true;
				dev_info(v->dev,
					 "rc: IDR %u used %llu bits of %llu allowed: re-encoding at qp %u (was %u)\n",
					 frame_num, (unsigned long long)produced,
					 (unsigned long long)ceiling, next_qp, qp);
				qp = next_qp;
				goto retry_picture;
			}
		}
	}


	/* R159: and read the quantiser out of the header the engine just wrote */
	mtk_venc_report_qp(v, qp);

	if (!v->sps_len || !v->pps_len || !v->slice_len) {
		v->bs_len = 0;
		dev_err(v->dev,
			"encode %s failed: sps %u pps %u slice %u (st 0x%x/0x%x/0x%x)\n",
			idr ? "IDR" : "P", v->sps_len, v->pps_len, v->slice_len,
			st_sps, st_pps, st_frm);
		return -EIO;
	}

	/* lay the access unit out in the bitstream buffer the client will read */
	venc_sync_to_cpu(v, v->bs_dma, v->bs_size);
	/*
	 * R167: SPS and PPS first, then the HRD SEI, then the picture.  A
	 * buffering_period has to follow the SPS whose CPB it initialises, and
	 * only an IDR carries one (it resets the model); pic_timing goes in
	 * front of every picture.
	 */
	total = 0;
	/*
	 * R176: the access unit delimiter goes first - H.264 7.4.1.2.3 says it
	 * has to be the first NAL unit of the access unit, before the parameter
	 * sets.  `0x09 0xf0` is the whole NAL: primary_pic_type 7 (any slice
	 * type) followed by the rbsp trailing bits.
	 */
	if (v->cfg_aud) {
		static const u8 aud[6] = { 0x00, 0x00, 0x00, 0x01, 0x09, 0xf0 };

		memcpy(v->bs_cpu, aud, sizeof(aud));
		total = sizeof(aud);
	}
	/*
	 * R168: the sequence headers travel with the IDR that needs them, not with
	 * every picture.  The vendor does the same (its streams carry SPS/PPS at
	 * the IDR and nowhere else), and it is what the standard expects: a
	 * parameter set is valid until it is redefined, so repeating it 30 times a
	 * second is 29 bytes per picture of pure overhead - 0.35% of a 2 Mbit/s
	 * 720p stream, which the rate controller then has to find again.
	 *
	 * A change of headers still forces an IDR (see the hdr_sent check in
	 * device_run()), so a decoder can never be running on a stale set.
	 *
	 * R176: REPEAT_SEQ_HEADER decides between "every IDR carries them" (the
	 * default) and "once per stream".
	 */
	if (idr && (v->cfg_repeat_seq || !ctx->hdr_sent_once)) {
		memcpy(v->bs_cpu + total, v->sps, v->sps_len);
		total += v->sps_len;
		memcpy(v->bs_cpu + total, v->pps, v->pps_len);
		total += v->pps_len;
		if (v->sei_bp_len) {
			memcpy(v->bs_cpu + total, v->sei_bp, v->sei_bp_len);
			total += v->sei_bp_len;
		}
		ctx->hdr_sent_once = true;
	}
	if (v->sei_pt_len) {
		memcpy(v->bs_cpu + total, v->sei_pt, v->sei_pt_len);
		total += v->sei_pt_len;
	}
	memcpy(v->bs_cpu + total, v->slice_cpu, v->slice_len);
	total += v->slice_len;
	/* what this access unit spent on headers, for the rate controller */
	v->au_hdr_len = total - v->slice_len;
	venc_sync_to_dev(v, v->bs_dma, total);
	v->bs_len = total;

	dev_info(v->dev,
		 "encode %s %u: sps %u pps %u slice %u total %zu (st 0x%x/0x%x/0x%x)\n",
		 idr ? "IDR" : "P", frame_num, v->sps_len, v->pps_len,
		 v->slice_len, total, st_sps, st_pps, st_frm);
	/* R175: the quantiser the bytes on the wire were made with */
	v->pic_qp = qp;
	return 0;
}

/* ---------------------------------------------------------------- debugfs -- */

static int mtk_venc_regs_show(struct seq_file *s, void *unused)
{
	struct mtk_venc *v = s->private;
	unsigned int i;

	seq_printf(s, "powered: %s  irq: %d  frames: %ux%u\n",
		   v->powered ? "yes" : "no", v->irq, v->frame_w, v->frame_h);
	seq_printf(s, "rcpu 0x%pad param 0x%pad\n", &v->rcpu_dma, &v->rparam_dma);
	seq_printf(s, "scratch 0x%pad mv 0x%pad/0x%pad\n",
		   &v->scratch_dma, &v->mv1_dma, &v->mv2_dma);
	seq_printf(s, "cur    0x%pad ref  0x%pad bs    0x%pad\n",
		   &v->cur_dma, &v->ref_dma, &v->bs_dma);

	for (i = 0; i < ARRAY_SIZE(mtk_venc_interesting); i++)
		seq_printf(s, "0x%03x %-12s = 0x%08x\n",
			   mtk_venc_interesting[i].off,
			   mtk_venc_interesting[i].name,
			   v->powered ?
			   venc_read(v, mtk_venc_interesting[i].off) : 0);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_venc_regs);

/*
 * R161: the sequence headers the driver wrote for the last picture (or the
 * engine's own with swhdr = 0), so a test can read them without decoding a
 * stream and without trusting the log.
 *
 * R163: the file also answers the two questions a stream-level test asks
 * without a decoder - "what does the VUI claim about colour and timing" and
 * "where is the rate controller" - so the SPS bytes are not the only readout.
 */
static int mtk_venc_hdr_show(struct seq_file *s, void *unused)
{
	struct mtk_venc *v = s->private;
	struct mtk_venc_h264_cfg colour = { 0 };
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u32 level, mb_w = v->frame_w / 16;
	u32 mb_h = DIV_ROUND_UP(v->frame_h, 16);
	unsigned int i;

	mtk_venc_vui_colour(v->cfg_colorspace, v->cfg_ycbcr_enc,
			    v->cfg_xfer_func, v->cfg_quantization, &colour);

	/*
	 * The level that matters is the one in the SPS, which is the client's
	 * choice raised to what the geometry and bit rate need - not the raw
	 * control value.  R162's notes quote "1080p -> level_idc 40" from the
	 * stream while this file said 31 for the same run, so print both.
	 */
	level = max_t(u32, mtk_venc_level_enum_to_idc(v->cfg_level),
		      mtk_venc_level_required(mb_w, mb_h, fps, v->cfg_bitrate));

	seq_printf(s,
		   "swhdr %u swcabac %d profile-%u level ctrl %u -> sps %u (%u.%u) fps %u gop %u %ux%u\n",
		   swhdr, swcabac, v->cfg_profile, v->cfg_level, level,
		   level / 10, level % 10, fps, v->cfg_gop,
		   v->frame_w, v->frame_h);
	seq_printf(s,
		   "colour: colorspace %u ycbcr %u quant %u xfer %u -> vui primaries %u transfer %u matrix %u full_range %u\n",
		   v->cfg_colorspace, v->cfg_ycbcr_enc, v->cfg_quantization,
		   v->cfg_xfer_func, colour.primaries, colour.transfer,
		   colour.matrix, colour.full_range);
	seq_printf(s,
		   "rc: %u bit/s qp %u last target %llu bits produced %llu step %d\n",
		   v->cfg_bitrate, v->cfg_qp,
		   v->rc_target_bits, v->rc_produced_bits, v->rc_step);
	seq_printf(s, "au: %zu bytes\n", v->bs_len);
	seq_puts(s, "sps:");
	for (i = 0; i < v->sps_len; i++)
		seq_printf(s, " %02x", v->sps[i]);
	seq_printf(s, "   (%u bytes)\npps:", v->sps_len);
	for (i = 0; i < v->pps_len; i++)
		seq_printf(s, " %02x", v->pps[i]);
	seq_printf(s, "   (%u bytes)\n", v->pps_len);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_venc_hdr);

static int mtk_venc_frame_size_apply(struct mtk_venc *v, u32 w, u32 h)
{
	int ret;

	w = clamp_val(ALIGN(w, 16), MTK_VENC_MIN_W, MTK_VENC_MAX_W);
	h = clamp_val(ALIGN(h, 16), MTK_VENC_MIN_H, MTK_VENC_MAX_H);

	/*
	 * R169: the block is limited by picture area, not by either side -
	 * 720x1280 is the same picture as 1280x720.  Clamping only the two
	 * dimensions separately would let a 1920x1280 request through and
	 * fail at the engine, so the area is what gets clamped: shrink the
	 * height until the picture fits, which is a legal format the client
	 * sees in the S_FMT reply.
	 */
	if (w * h > MTK_VENC_MAX_PIXELS)
		h = ALIGN(max_t(u32, MTK_VENC_MIN_H,
				  MTK_VENC_MAX_PIXELS / w), 16);

	ret = mtk_venc_alloc_frames(v, w, h);
	if (ret)
		return ret;

	return mtk_venc_alloc_bs(v);
}

/*
 * R176: copy the client's frame into the engine's source region.
 *
 * The engine codes a macroblock aligned picture, so the source has to be laid
 * out as one: the client's rows are copied with its own stride into the coded
 * width, the padding rows below the picture are zeroed, and the chroma plane
 * starts at the *coded* luma size rather than at the client's.  Doing this with
 * one flat memcpy only works while the two geometries are equal - which is why
 * a 1920x1080 request used to read its chroma 15360 bytes too early and encode
 * a scrambled picture.
 *
 * NV21 arrives with the two chroma bytes of each pixel pair the other way round;
 * the engine only reads NV12, so the pair is swapped here.
 */
static void mtk_venc_copy_source(struct mtk_venc *v, const u8 *src,
				 size_t cap, size_t len)
{
	u32 w = v->frame_w, coded_h = v->frame_h;
	u32 dw = v->disp_w ? min(v->disp_w, w) : w;
	u32 dh = v->disp_h ? min(v->disp_h, coded_h) : coded_h;
	size_t luma = (size_t)w * coded_h;
	u8 *dst = v->scratch_cpu;
	u32 y;

	/* the client's buffer may be shorter than its format claims */
	len = min(len, cap);
	while (dh && (size_t)dw * dh * 3 / 2 > len)
		dh--;

	for (y = 0; y < dh; y++)
		memcpy(dst + (size_t)y * w, src + (size_t)y * dw, dw);
	for (; y < coded_h; y++)
		memset(dst + (size_t)y * w, 0, w);

	for (y = 0; y < dh / 2; y++) {
		u8 *d = dst + luma + (size_t)y * w;
		const u8 *s = src + (size_t)dw * dh + (size_t)y * dw;
		u32 x;

		if (!v->src_swap) {
			memcpy(d, s, dw);
			continue;
		}
		for (x = 0; x + 1 < dw; x += 2) {
			d[x] = s[x + 1];
			d[x + 1] = s[x];
		}
	}
	for (; y < coded_h / 2; y++)
		memset(dst + luma + (size_t)y * w, 0, w);
}


static ssize_t mtk_venc_bringup_write(struct file *file,
				      const char __user *ubuf, size_t count,
				      loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct mtk_venc *v = s->private;
	char cmd[64] = { 0 };
	int ret = 0;

	if (count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, ubuf, count))
		return -EFAULT;

	strim(cmd);

	/* one line per command, so a blocking step is identifiable from dmesg */
	dev_info(v->dev, "bringup: '%s'\n", cmd);

	/*
	 * Deliberately no engine mutex here.
	 *
	 * k276/k278 both stranded this interface: a writer was killed while
	 * sleeping inside the critical section (the sleeping point is printk - the
	 * console blocks), and a task that dies there never runs its
	 * mutex_unlock(), so the lock leaks and every later command waits forever.
	 * This file is a single-operator bring-up interface; serialisation buys
	 * nothing and the failure mode costs a reboot.
	 */

	/*
	 * R162: this interface is down to what a driver test actually needs -
	 * power the block, park it, encode one picture through the normal path,
	 * dump the registers.  The experiment commands of the bring-up rounds
	 * (register pokes, sweeps, SMI/CG access, picture-config overrides) only
	 * existed to find out how the block works; the answers are in the driver
	 * and in docs/31, so the knobs are gone.
	 */
	if (!strncmp(cmd, "power", 5)) {
		ret = mtk_venc_power_on(v);
		if (!ret) {
			dev_info(v->dev, "powered up; identification registers:\n");
			mtk_venc_dump_regs(v, "id");
		}
	} else if (!strncmp(cmd, "off", 3)) {
		mtk_venc_power_off(v);
		dev_info(v->dev, "powered off\n");
	} else if (!strncmp(cmd, "safe", 4)) {
		mtk_venc_park(v);
	} else if (!strncmp(cmd, "dump", 4)) {
		mtk_venc_dump_regs(v, "dump");
	} else {
		dev_info(v->dev, "commands: power | off | safe | dump\n");
		ret = -EINVAL;
	}

	return ret < 0 ? ret : count;
}
static int mtk_venc_bringup_show(struct seq_file *s, void *unused)
{
	seq_puts(s,
		 "power | off | safe | dump\n");
	return 0;
}

static int mtk_venc_bringup_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_venc_bringup_show, inode->i_private);
}

static const struct file_operations mtk_venc_bringup_fops = {
	.owner		= THIS_MODULE,
	.open		= mtk_venc_bringup_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= mtk_venc_bringup_write,
};

/*
 * The last access unit as the engine produced it: `dd if=.../bs of=out.h264`
 * plus a length from /sys/kernel/debug/venc/hdr ("au: N bytes").
 *
 * R163: this used to hand out the whole bitstream window with its 0xAA pre-fill,
 * which was the only way to tell "wrote nowhere" from "wrote at a write-pointer
 * offset" while the engine's output path was still being found.  That question
 * is answered, so the file now reports the access unit itself - the same bytes
 * the driver copied to the capture buffer.
 */
static ssize_t mtk_venc_bs_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct mtk_venc *v = file->private_data;

	if (!v->bs_cpu || !v->bs_len)
		return 0;

	/* see mtk_venc_dump_bs(): non-coherent DMA, invalidate before reading */
	venc_sync_to_cpu(v, v->bs_dma, v->bs_size);

	return simple_read_from_buffer(ubuf, count, ppos, v->bs_cpu,
				       min_t(size_t, v->bs_len, v->bs_size));
}

static const struct file_operations mtk_venc_bs_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.read		= mtk_venc_bs_read,
	.llseek		= default_llseek,
};

/*
 * R167: the engine's own reconstruction, so the reference a picture predicts
 * from can be compared with what a decoder reconstructs from the same bitstream.
 *
 * The file is frame_size * 2 bytes: the current picture's reconstruction (luma
 * plane then chroma plane) followed by the reference buffer's.  Both are the
 * engine's, not the decoder's, which is the whole point - a picture that decodes
 * correctly while the engine's reference is wrong behaves exactly like the QP 46
 * failure (intra fine, every inter picture garbage, no quantiser setting fixes
 * it), and this is the instrument that tells the two apart.
 */
static ssize_t mtk_venc_recon_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct mtk_venc *v = file->private_data;
	size_t fs = v->frame_size, mv = v->mv_size, total, done = 0;

	if (!v->cur_cpu || !v->ref_cpu || !fs)
		return 0;

	/* cur, ref, then the pair the driver calls mv1/mv2 (R168) */
	total = fs * 2 + mv * 2;
	if (*ppos >= total)
		return 0;
	if (count > total - *ppos)
		count = total - *ppos;

	venc_sync_to_cpu(v, v->cur_dma, fs);
	venc_sync_to_cpu(v, v->ref_dma, fs);
	if (mv) {
		venc_sync_to_cpu(v, v->mv1_dma, mv);
		venc_sync_to_cpu(v, v->mv2_dma, mv);
	}

	while (done < count) {
		size_t off = *ppos + done;
		const u8 *base;
		size_t o, n, span;

		if (off < fs) {
			base = v->cur_cpu;
			o = off;
			span = fs - off;
		} else if (off < fs * 2) {
			base = v->ref_cpu;
			o = off - fs;
			span = fs * 2 - off;
		} else if (off < fs * 2 + mv && mv) {
			base = v->mv1_cpu;
			o = off - fs * 2;
			span = mv - o;
		} else {
			base = v->mv2_cpu;
			o = off - fs * 2 - mv;
			span = total - off;
		}
		n = min_t(size_t, count - done, span);

		if (copy_to_user(ubuf + done, base + o, n))
			return -EFAULT;
		done += n;
	}
	*ppos += done;
	return done;
}

static const struct file_operations mtk_venc_recon_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.read		= mtk_venc_recon_read,
	.llseek		= default_llseek,
};

static void mtk_venc_debugfs_init(struct mtk_venc *v)
{
	v->debugfs = debugfs_create_dir("venc", NULL);

	debugfs_create_file("regs", 0444, v->debugfs, v, &mtk_venc_regs_fops);
	debugfs_create_file("hdr", 0444, v->debugfs, v, &mtk_venc_hdr_fops);
	debugfs_create_file("bringup", 0644, v->debugfs, v,
			    &mtk_venc_bringup_fops);
	debugfs_create_file("bs", 0444, v->debugfs, v, &mtk_venc_bs_fops);
	debugfs_create_file("recon", 0444, v->debugfs, v,
			    &mtk_venc_recon_fops);
}

/* ------------------------------------------------------------ V4L2 formats -- */

struct mtk_venc_fmt {
	u32	fourcc;
};

static const struct mtk_venc_fmt mtk_venc_out_formats[] = {
	{ V4L2_PIX_FMT_NV12 },
	{ V4L2_PIX_FMT_NV21 },
};

static const struct mtk_venc_fmt mtk_venc_cap_formats[] = {
	{ V4L2_PIX_FMT_H264 },
};

static void mtk_venc_fill_fmt(struct v4l2_pix_format_mplane *pix,
			      enum v4l2_buf_type type, u32 fourcc)
{
	u32 w = pix->width ? pix->width : 320;
	u32 h = pix->height ? pix->height : 240;

	memset(pix, 0, sizeof(*pix));
	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->pixelformat = fourcc;
	pix->num_planes = 1;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		pix->plane_fmt[0].bytesperline = w;
		pix->plane_fmt[0].sizeimage = MTK_VENC_LUMA_SIZE(w, h) +
					      MTK_VENC_CHROMA_SIZE(w, h);
	} else {
		pix->plane_fmt[0].bytesperline = 0;
		pix->plane_fmt[0].sizeimage = max_t(u32, w * h,
						    MTK_VENC_BS_MIN_SIZE);
		pix->flags = V4L2_FMT_FLAG_COMPRESSED;
	}
}

/* ------------------------------------------------------------------ queue -- */

static int mtk_venc_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				unsigned int *num_planes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_pix_format_mplane *pix;
	unsigned int i;

	pix = (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) ?
	      &ctx->out_fmt : &ctx->cap_fmt;

	if (*num_planes) {
		if (*num_planes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < *num_planes; i++)
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}

	*num_planes = pix->num_planes;
	for (i = 0; i < *num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;

	return 0;
}

static int mtk_venc_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix;
	unsigned int plane;

	pix = (vb->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) ?
	      &ctx->out_fmt : &ctx->cap_fmt;

	for (plane = 0; plane < pix->num_planes; plane++) {
		if (vb2_plane_size(vb, plane) < pix->plane_fmt[plane].sizeimage)
			return -EINVAL;
		vb2_set_plane_payload(vb, plane, pix->plane_fmt[plane].sizeimage);
	}

	return 0;
}

static void mtk_venc_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int mtk_venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(q);
	struct mtk_venc *v = ctx->venc;

	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		/*
		 * Source geometry is authoritative for the frame buffers: they
		 * are sized from it, so it has to be settled before the first
		 * job runs.
		 */
		mutex_lock(&v->hw_lock);
		mtk_venc_frame_size_apply(v, ctx->out_fmt.width,
					  ctx->out_fmt.height);
		mutex_unlock(&v->hw_lock);

		/*
		 * R161: a start of streaming is the start of a stream.  The
		 * sequence counters (frame_num, the GOP position) and the rate
		 * controller are per stream, not per file handle, so a client
		 * that encodes twice does not continue the first stream's
		 * numbering in the second one.
		 */
		ctx->frame_num = 0;
		ctx->gop_pics = 0;
		ctx->rc_inited = false;
		ctx->rc_gop_frames = 0;
		ctx->rc_gop_bits = 0;
		ctx->rc_qp = 0;
		ctx->rc_qp_q4 = 0;
		ctx->rc_dither = 0;
		ctx->rc_frame_target = 0;
		ctx->rc_avg_bits = 0;
		ctx->rc_gop_base_q4 = 0;
		ctx->rc_gop_qp_sum = 0;
		ctx->rc_gop_qp_n = 0;
		/* R175: the slope estimate and the startup seed are per stream */
		ctx->rc_slope_q4 = 0;
		ctx->rc_slope_n = 0;
		ctx->rc_prev_valid = false;
		ctx->rc_seed_pending = false;
		ctx->rc_last_idr_qp = 0;
		ctx->cqp_avg_bits = 0;
		ctx->cqp_rate_warned = false;
		/* R165: a scene-change IDR belongs to the stream that saw it */
		ctx->rc_scene_idr = false;
		/* R167: the input-side detector's previous-picture digest */
		kvfree(ctx->sad_prev);
		ctx->sad_prev = NULL;
		ctx->sad_samples = ((ctx->out_fmt.width + 7) / 8) *
				   ((ctx->out_fmt.height + 7) / 8);
		if (ctx->sad_samples)
			ctx->sad_prev = kvzalloc(ctx->sad_samples, GFP_KERNEL);
		ctx->sad_ready = false;
		ctx->sad_ema = 0;
		/* R164: a new stream starts with no sequence header on the wire */
		ctx->hdr_sent = false;
		/* R176: and REPEAT_SEQ_HEADER = 0 has to send them once again */
		ctx->hdr_sent_once = false;
		/* R166: the next stream runs the engine header command again */
		v->hdr_engine_done = false;
		ctx->sps_sent_len = 0;
		ctx->pps_sent_len = 0;
		/* the per-picture log reads these; do not print the old stream's */
		v->rc_target_bits = 0;
		v->rc_produced_bits = 0;
		v->rc_step = 0;
	}

	return 0;
}

static void mtk_venc_stop_streaming(struct vb2_queue *q)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	while ((buf = v4l2_m2m_src_buf_remove(ctx->m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	while ((buf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	/* R167: the detector's digest lives as long as the stream */
	kvfree(ctx->sad_prev);
	ctx->sad_prev = NULL;
}

static const struct vb2_ops mtk_venc_qops = {
	.queue_setup		= mtk_venc_queue_setup,
	.buf_prepare		= mtk_venc_buf_prepare,
	.buf_queue		= mtk_venc_buf_queue,
	.start_streaming	= mtk_venc_start_streaming,
	.stop_streaming		= mtk_venc_stop_streaming,
};

static int mtk_venc_queue_init(void *priv, struct vb2_queue *src_vq,
			       struct vb2_queue *dst_vq)
{
	struct mtk_venc_ctx *ctx = priv;
	struct mtk_venc *v = ctx->venc;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &mtk_venc_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->is_output = 1;
	src_vq->lock = &v->lock;
	src_vq->dev = v->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &mtk_venc_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->is_output = 0;
	dst_vq->lock = &v->lock;
	dst_vq->dev = v->dev;

	return vb2_queue_init(dst_vq);
}

/* --------------------------------------------------------- rate control -- */

/*
 * R158: software rate control.
 *
 * The block has no rate-control hardware.  R150's 24-run matrix (3 sizes x 2
 * bitrates x 2 frame rates x 2 GOPs) showed that the bitrate never reaches a
 * register and that the SPS/PPS are byte-identical for 512 kbit/s and
 * 4 Mbit/s, which is exactly what a software rate controller looks like: the
 * vendor HAL recomputes the QP every frame and writes it into 0x004 / 0x008.
 * This is the same loop, driven by the standard V4L2 bitrate controls.
 *
 * R161: the budget is per GOP, not per frame.
 *
 * R160 compared every picture against bitrate/fps and let an accumulator carry
 * the difference.  That converged to +0.6% at 1 Mbit/s and -5% at 2 Mbit/s, but
 * 512 kbit/s came out 15% hot: an IDR costs several times an inter picture, and a
 * controller that only looks at one frame has no way to say "this picture may
 * spend more because the next 29 may spend less".  The allowance below says it:
 *
 *     gop_budget = bitrate / fps * gop                      bits per GOP
 *     IDR        = min(4 * bitrate / fps, gop_budget / 3)
 *     P          = (gop_budget - bits already spent) / frames left
 *
 * so the IDR's extra bits come out of the same GOP instead of being added on
 * top, and any overspend is repaid by the pictures that follow it inside the
 * same GOP.  The quantiser correction is then a plain comparison of the picture
 * that just ran with the allowance it was given; H.264 spends half the bits for
 * every 6 QP, hence the logarithmic steps in mtk_venc_rc_qp_delta().
 *
 * With bitrate = 0 the loop is bypassed and the client's I/P QP controls are
 * used verbatim, which is the constant-quality mode a stateful encoder should
 * also offer.
 */

/* R175: the slope helpers the rate controller steps with (defined below) */
static s32 mtk_venc_log2_q4(u64 x);

static u64 mtk_venc_rc_frame_target(struct mtk_venc *v, bool idr,
				    u32 gop_frames, u64 gop_bits)
{
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u32 gop = max(v->cfg_gop, 1u);
	u64 avg = (u64)v->cfg_bitrate / fps;
	u64 budget = avg * gop;
	u64 target;

	if (!avg)
		avg = 1;
	if (!budget)
		budget = avg;

	if (idr) {
		/*
		 * An intra picture carries the whole scene.  Four average
		 * frames is the usual allowance; the gop_budget/3 cap keeps a
		 * long-GOP stream from spending so much on the IDR that the
		 * following pictures have to run at the QP ceiling.
		 */
		u64 share = gop > 1 ? budget / 3 : avg;

		target = min_t(u64, avg * 4, share);
	} else {
		u32 left = gop > gop_frames ? gop - gop_frames : 1;

		target = gop_bits < budget ? (budget - gop_bits) / left
					   : avg / 6;
		/*
		 * R164: an inter picture may not be handed more than two average
		 * frames, even when most of the GOP budget is still unspent.
		 *
		 * Late in a GOP that ran coarse, (budget - spent)/left can be many
		 * times an average frame.  The controller then reads "you are far
		 * under your allowance" on a picture that cannot possibly spend it
		 * and drops the quantiser to the floor - the k343 log shows exactly
		 * that: QP 51 -> 0 -> 51 between consecutive pictures, and a stream
		 * at twice its target rate.  The cap keeps one picture from being
		 * asked for something no picture can do; whatever the GOP did not
		 * spend is the GOP-level search's problem (mtk_venc_rc_gop_settle).
		 */
		target = min_t(u64, target, avg * 2);
	}

	return max_t(u64, target, avg / 8);
}


/*
 * R175: log2 in 1/16 units, for x >= 1.
 *
 * The rate controller needs "how many doublings is this ratio", which is the
 * only thing that turns a measured picture size into a quantiser step.  A
 * linear approximation of log2(1 + f) is 20% off at the top of the mantissa and
 * the step it produces is then 20% off too, so this uses a 17-entry table with
 * linear interpolation inside each entry: worst case 0.6% of a QP at the slopes
 * the block runs at.
 */
static const u8 mtk_venc_log2_frac[17] = {
	0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 15, 16,
};

static s32 mtk_venc_log2_q4(u64 x)
{
	u32 msb, frac, idx, rem;
	s32 out;

	if (x < 2)
		return 0;

	msb = fls64(x) - 1;		/* floor(log2(x)) */
	if (msb >= 16)
		frac = (u32)(x >> (msb - 16)) & 0xffff;
	else
		frac = (u32)(x << (16 - msb)) & 0xffff;

	idx = frac >> 12;		/* which 1/16 step of the mantissa */
	rem = (frac >> 8) & 0xf;	/* position inside that step */
	out = (s32)msb * 16;
	out += (s32)mtk_venc_log2_frac[idx] +
	       ((s32)mtk_venc_log2_frac[idx + 1] -
		(s32)mtk_venc_log2_frac[idx]) * (s32)rem / 16;

	return out;
}

/*
 * R175: the ceiling an intra picture is measured against.
 *
 * The first picture of a stream carries the whole cost of learning what this
 * content wants; nothing has been encoded yet, so the rate-derived starting
 * quantiser is a guess that can be several QP off.  Its ceiling is therefore
 * tight - two average frames - so a wrong guess costs one re-encode instead of
 * a first second at three times the rate.  Every later intra picture keeps its
 * normal allowance: a scene cut really does need more bits than an average
 * frame, and squeezing it to 2x would answer a content change with a quality
 * cliff.  The ceiling only decides whether the picture is measured and
 * re-encoded; it does not change what the controller charges for it.
 */
#define VENC_RC_IDR_CEILING_NUM	2
#define VENC_RC_IDR_CEILING_DEN	1
static const u8 mtk_venc_rc_step_pct[] = {
	200, 178, 159, 141, 126, 112, 100, 89, 79, 71, 63, 56, 50,
};

/*
 * R164: how large a picture comes out when it is encoded d QP away from the
 * nominal quantiser, in percent (the same 6-QP-per-halving model, interpolated
 * between the integer steps).
 *
 * This exists because of the dithering: a picture that ran one QP coarser than
 * the nominal produces ~11% fewer bits by construction, and a per-picture loop
 * that ignores that sees an 11% error that is not there.  Without this
 * correction the loop spends its whole authority answering the dither pattern -
 * which is exactly what the first R164 measurement showed (gop 30 at
 * 512 kbit/s came out +1.7% instead of the +0.0% of R163).
 */
static u32 mtk_venc_rc_size_pct(s32 qp_q4, s32 nominal_q4)
{
	s32 d4 = qp_q4 - nominal_q4;
	s32 step = d4 >> 4;		/* floor, dither stays within +-1 step */
	s32 rem = d4 - step * 16;
	s32 lo, hi, pct;

	step = clamp_t(s32, step, -6, 5);
	rem = clamp_t(s32, rem, 0, 15);
	lo = (s32)mtk_venc_rc_step_pct[step + 6];
	hi = (s32)mtk_venc_rc_step_pct[step + 7];

	/*
	 * Signed, both halves of this.  The table descends (a coarser picture is
	 * smaller), so hi - lo is negative for every negative shift, and doing that
	 * in u32 wraps to ~4.29e9: the scale then came out as a garbage-large
	 * number, the frame target with it, and the controller answered a picture
	 * that was over budget with a huge negative step (k343: QP 26 -> 0 in three
	 * pictures, twice the target rate).
	 */
	pct = lo + (hi - lo) * rem / 16;

	return (u32)clamp_t(s32, pct, 36, 280);
}

/*
 * R175: the starting quantiser of a rate-controlled stream.
 *
 * The client's I/P-QP controls are constant-quality settings; in CBR the only
 * thing that says what quality the content can afford is the rate itself.  The
 * constants below are fitted to this block's own ladder at 720p, 30 fps, CABAC
 * (512 kbit/s -> QP 42.2, 2 Mbit/s -> QP 25.4):
 *
 *     qp = -7.3 - 8.6 * log2(bits per pixel per frame)
 *
 * which is a sane prior for camera content and costs one picture of accuracy
 * when the content is unusual - the intra re-encode catches the overshoot in
 * that case, and the per-picture loop catches it for the inter pictures.  R174
 * started at the client's seed QP 26 instead, spent three times an average
 * frame on the first two pictures and needed four to climb down.
 */
#define VENC_RC_INIT_BIAS_Q4	(-117)	/* 1/16 QP at 1 bit per pixel */
#define VENC_RC_INIT_SLOPE_Q4	138	/* 1/16 QP per doubling of bits/pixel */
/* the measured slope the controller starts with, 1/16 QP per doubling */
#define VENC_RC_SLOPE_DEFAULT_Q4 160


/*
 * R175: one closed-form step per GOP, on the slope the block actually has.
 *
 * R163 scored thirteen candidate shifts by projecting the GOP total with a
 * table that assumes a halving per 6 QP, and R164 found the minimum between the
 * best two candidates with a parabola.  That minimum is the answer to
 *
 *     bits * 2^(-d / slope) = budget   =>   d = slope * log2(bits / budget)
 *
 * so the whole search collapses into one multiplication - and, unlike the
 * table, it can use the slope the block measured (rc_slope_q4) instead of the
 * textbook one.  At 512 kbit/s that was the difference between needing 10 QP
 * and asking for 6.
 *
 * The dead band and the "do not score a GOP a scene cut ran through" rule
 * survive unchanged: one QP is 8-11% of the bits, so a GOP already inside 2% of
 * its budget must not be re-seeded by a modelling error.
 */
static void mtk_venc_rc_gop_settle(struct mtk_venc_ctx *ctx)
{
	struct mtk_venc *v = ctx->venc;
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u32 gop = max(v->cfg_gop, 1u);
	u32 min_qp, max_qp;
	u64 avg, budget, bits, cur_err;
	s32 mean_q4, l2_q4, shift_q4;

	if (!v->cfg_bitrate || !ctx->rc_gop_qp_n)
		return;

	min_qp = ctx->ctrl_min_qp->val;
	max_qp = ctx->ctrl_max_qp->val;
	avg = (u64)v->cfg_bitrate / fps;
	budget = avg * gop;
	bits = ctx->rc_gop_bits;

	/*
	 * Four pictures is the smallest sample worth steering a whole GOP with;
	 * below that one picture of noise would move all of them.
	 */
	if (ctx->rc_gop_qp_n < 4 || !budget || !bits)
		return;

	/* the mean quantiser the GOP actually ran at, in 1/16 QP units */
	mean_q4 = DIV_ROUND_CLOSEST(ctx->rc_gop_qp_sum, ctx->rc_gop_qp_n);
	mean_q4 = clamp_t(s32, mean_q4, (s32)min_qp * 16, (s32)max_qp * 16);

	/* positive: this GOP has to run coarser to fit its budget */
	l2_q4 = mtk_venc_log2_q4(bits) - mtk_venc_log2_q4(budget);
	shift_q4 = (s32)((s64)ctx->rc_slope_q4 * l2_q4 / 16);

	cur_err = bits > budget ? bits - budget : budget - bits;
	if (cur_err <= budget / 50)
		shift_q4 = 0;

	ctx->rc_gop_base_q4 = clamp_t(s32, mean_q4 + shift_q4,
				      (s32)min_qp * 16, (s32)max_qp * 16);

	dev_dbg(v->dev,
		"rc: gop %u pictures, %llu/%llu bits, mean qp %d.%02d -> base %d.%02d (shift %+d.%02d, slope %d.%02d)\n",
		ctx->rc_gop_qp_n, bits, budget, mean_q4 >> 4,
		(mean_q4 & 15) * 100 / 16, ctx->rc_gop_base_q4 >> 4,
		(ctx->rc_gop_base_q4 & 15) * 100 / 16, shift_q4 >> 4,
		(shift_q4 & 15) * 100 / 16, ctx->rc_slope_q4 >> 4,
		(ctx->rc_slope_q4 & 15) * 100 / 16);
}

/*
 * R176: the quantiser window one picture may run in.
 *
 * H264_MIN_QP/MAX_QP are the stream-wide window; the four per-type controls
 * narrow it for intra or inter pictures.  The engine itself has no per-type
 * limiter, so this is where they are applied - and the per-type window wins
 * over the stream-wide one when the two disagree, because a client that set it
 * meant it for exactly this picture type.
 */
static void mtk_venc_qp_limits(struct mtk_venc_ctx *ctx, bool idr,
			       u32 *min_qp, u32 *max_qp)
{
	u32 lo = ctx->ctrl_min_qp->val;
	u32 hi = ctx->ctrl_max_qp->val;

	lo = max_t(u32, lo, (u32)(idr ? ctx->ctrl_i_min_qp->val :
					 ctx->ctrl_p_min_qp->val));
	hi = min_t(u32, hi, (u32)(idr ? ctx->ctrl_i_max_qp->val :
					 ctx->ctrl_p_max_qp->val));
	/*
	 * R166: inter pictures stop being self-consistent above QP 45 (see
	 * qp_inter_max).  Intra pictures are unaffected - an all-IDR stream decodes
	 * at 34.7 dB even at QP 51 - so the clamp only applies where it must.
	 * R176: it lives here so that every caller - the per-picture choice and the
	 * "this rate is not reachable" report - sees the same window.
	 */
	if (!idr && qp_inter_max > 0 && qp_inter_max < 51 &&
	    hi > (u32)qp_inter_max) {
		hi = qp_inter_max;
		if (!ctx->qp_clamp_warned) {
			ctx->qp_clamp_warned = true;
			dev_info(ctx->venc->dev,
				 "inter qp limited to %d (measured: the block stops reconstructing inter pictures consistently above it; qp_inter_max=0 disables)\n",
				 qp_inter_max);
		}
	}
	if (lo > hi)
		lo = hi;

	*min_qp = lo;
	*max_qp = hi;
}

static u32 mtk_venc_rc_next_qp(struct mtk_venc_ctx *ctx, bool idr, bool scene)
{
	struct mtk_venc *v = ctx->venc;
	u32 min_qp, max_qp;

	mtk_venc_qp_limits(ctx, idr, &min_qp, &max_qp);


	if (!v->cfg_bitrate)
		return clamp_t(u32, idr ? ctx->ctrl_i_qp->val
					: ctx->ctrl_p_qp->val, min_qp, max_qp);

	if (!ctx->rc_inited) {
		s32 l2_q4;
		s32 qp_q4;

		/*
		 * R175: a rate-controlled stream starts where the rate says, not at the
		 * client's constant-quality seed (see VENC_RC_INIT_* above).
		 */
		l2_q4 = mtk_venc_log2_q4((u64)v->cfg_bitrate /
					 (v->cfg_fps ? v->cfg_fps : 30)) -
			mtk_venc_log2_q4((u64)v->frame_w * v->frame_h);
		qp_q4 = VENC_RC_INIT_BIAS_Q4 -
			(VENC_RC_INIT_SLOPE_Q4 * l2_q4) / 16;

		ctx->rc_qp_q4 = clamp_t(s32, qp_q4, (s32)min_qp * 16,
					(s32)max_qp * 16);
		ctx->rc_gop_base_q4 = ctx->rc_qp_q4;
		ctx->rc_dither = 0;
		ctx->rc_gop_frames = 0;
		ctx->rc_gop_bits = 0;
		ctx->rc_slope_q4 = VENC_RC_SLOPE_DEFAULT_Q4;
		ctx->rc_seed_pending = true;
		ctx->rc_inited = true;
		dev_info(v->dev,
			 "rc: starting at qp %d.%02d for %u kbit/s at %ux%u (%u fps)\n",
			 ctx->rc_qp_q4 >> 4, (ctx->rc_qp_q4 & 15) * 100 / 16,
			 v->cfg_bitrate / 1000, v->frame_w, v->frame_h,
			 v->cfg_fps ? v->cfg_fps : 30);
	}

	/*
	 * An IDR opens a new GOP, so the budget accounting restarts with it -
	 * but only after the GOP that just ended has been scored: that is what
	 * decides the quantiser this picture starts from (R163).
	 *
	 * R165: a GOP cut short by a scene change is *not* scored.  Its total is
	 * dominated by the one picture that saw the cut, so the search would
	 * conclude "this content wants a much coarser quantiser" and hand that
	 * verdict to a GOP that is looking at completely different content.  The
	 * operating point is kept instead: the quantiser was right for the scene
	 * that just ended, and the new scene starts from the same place.
	 */
	if (idr) {
		if (scene || v->rc_no_settle) {
			ctx->rc_gop_base_q4 = ctx->rc_qp_q4;
			if (v->rc_no_settle)
				dev_dbg(v->dev,
					"rc: GOP not scored (a picture in it had to be retried)\n");
			v->rc_no_settle = false;
		} else {
			mtk_venc_rc_gop_settle(ctx);
			ctx->rc_qp_q4 = ctx->rc_gop_base_q4;
		}
		ctx->rc_dither = 0;
		ctx->rc_gop_frames = 0;
		ctx->rc_gop_bits = 0;
		ctx->rc_gop_qp_sum = 0;
		ctx->rc_gop_qp_n = 0;
		ctx->rc_prev_valid = false;
	}

	/*
	 * R175: the first inter picture starts where the intra picture came to
	 * rest.  The controller has no measurement of this content yet, and the
	 * intra picture it just encoded is the only one available: starting three
	 * quantisers too fine there is what cost R174's 512 kbit/s stream four
	 * pictures of climbing (and two pictures at 3x their allowance).
	 */
	if (!idr && ctx->rc_seed_pending) {
		ctx->rc_seed_pending = false;
		ctx->rc_qp_q4 = (s32)clamp_t(u32, ctx->rc_last_idr_qp, min_qp,
					     max_qp) * 16;
		ctx->rc_gop_base_q4 = ctx->rc_qp_q4;
		dev_dbg(v->dev, "rc: first inter picture starts at qp %u\n",
			ctx->rc_last_idr_qp);
	}


	ctx->rc_frame_target = mtk_venc_rc_frame_target(v, idr,
							ctx->rc_gop_frames,
							ctx->rc_gop_bits);

	/*
	 * R164: Bresenham dithering of the fractional quantiser.
	 *
	 * The engine takes one integer QP, so a nominal 26.4 has to become 26 for
	 * 9 pictures out of 16 and 27 for the other 7 - carrying the fraction in
	 * rc_dither is what makes the average come out at 26.4 instead of 26.  The
	 * pattern is deterministic (no RNG), so the same input gives the same
	 * bitstream, which matters for the header-mirror tests.
	 */
	ctx->rc_qp_q4 = clamp_t(s32, ctx->rc_qp_q4, (s32)min_qp * 16,
				(s32)max_qp * 16);
	/*
	 * R165: never go back to a quantiser the block could not encode at.  The
	 * floor is learned from a failed picture (see mtk_venc_encode_frame) and
	 * decays with the client's MIN_QP, so a client that asks for a floor above
	 * it still gets its way.
	 */
	if (ctx->rc_qp_q4 < v->rc_qp_floor_q4)
		ctx->rc_qp_q4 = clamp_t(s32, v->rc_qp_floor_q4,
					(s32)min_qp * 16, (s32)max_qp * 16);
	{
		u32 qp = (u32)(ctx->rc_qp_q4 >> 4);

		ctx->rc_dither += (u32)(ctx->rc_qp_q4 & 0xf);
		if (ctx->rc_dither >= 16) {
			ctx->rc_dither -= 16;
			if (qp < max_qp)
				qp++;
		}
		ctx->rc_qp = qp;
	}

	/*
	 * R175: what this picture may cost before it is worth measuring again.
	 * Only an intra picture can be re-encoded (it references nothing), so the
	 * ceiling is only armed for those.
	 */
	if (!idr) {
		v->rc_idr_ceiling = 0;
	} else if (!ctx->frame_num) {
		/*
		 * R175: the first picture of a stream is the one picture the controller
		 * has measured nothing about, so it is the one whose cost is held near an
		 * average frame: a prior that guessed this content wrong then shows up as
		 * one re-encode instead of a first second at three times the rate.
		 */
		v->rc_idr_ceiling = min_t(u64, ctx->rc_frame_target,
					  (u64)v->cfg_bitrate /
					  (v->cfg_fps ? v->cfg_fps : 30) *
					  VENC_RC_IDR_CEILING_NUM /
					  VENC_RC_IDR_CEILING_DEN);
	} else {
		/*
		 * A later intra picture keeps the allowance it was given: a scene cut
		 * does need more bits than an average frame, and squeezing it to 2x
		 * would answer a content change with a quality cliff.
		 */
		v->rc_idr_ceiling = ctx->rc_frame_target;
	}


	return clamp_t(u32, ctx->rc_qp, min_qp, max_qp);
}

/*
 * How far to move the quantiser for one picture's mis-spend, in 1/16 QP units.
 *
 * R164: this is now the *inverse* of the same model the GOP search uses
 * (bits(qp) = bits * 2^((qp_used - qp)/6)), solved against the table instead of
 * being approximated by a few bands.
 *
 * The banded version could not converge: a picture that spent 60% of its
 * allowance (a 40% error, worth 4.4 QP) landed in the "-1 QP" band, so a GOP
 * whose content simply wanted a lower quantiser walked towards it one QP per
 * picture and ran out of pictures first - measured at gop 10 / 2 Mbit/s, where
 * the first two GOPs came out 18% and 5% under and the stream never caught up.
 * Inverting the table answers the same question exactly: -4.4 QP, clamped to
 * six QP so one picture can never slam the quantiser to a rail.
 */
/*
 * How far to move the quantiser for one picture's mis-spend, in 1/16 QP units.
 *
 * R175: the step is the measured slope applied to how many doublings off the
 * allowance the picture came out:
 *
 *     need = rc_slope_q4 * log2(produced / target) / 16
 *
 * R164 wrote this as the inverse of a six-QP table, which is the same idea with
 * the textbook slope.  The table could not express more than +-6 QP, so a
 * picture three times its allowance produced a step that was both capped and
 * 40% too small: that is the 26 -> 32 -> 38 -> 43 climb of R174's stream.
 */
static s32 mtk_venc_rc_qp_delta(struct mtk_venc_ctx *ctx, u64 produced,
				u64 target)
{
	u32 ratio;
	s32 l2_q4;
	s64 d_q4;

	if (!target || !produced)
		return 0;

	/*
	 * Dead band: a static scene must not be chased, and R169 widens it so a
	 * picture may legitimately come out several times its share (see
	 * rc_freedom).
	 */
	ratio = (u32)min_t(u64, div64_u64(produced * 100, target), 1000);
	{
		u32 band = min_t(u32, 3 + rc_freedom, 97u);

		if (ratio + band >= 100 && ratio <= 100 + band)
			return 0;
	}

	l2_q4 = mtk_venc_log2_q4(produced) - mtk_venc_log2_q4(target);
	d_q4 = (s64)ctx->rc_slope_q4 * l2_q4 / 16;

	/*
	 * One picture may not slam the quantiser across the whole range: 16 QP is a
	 * 3x mis-spend on the measured slope, more than any single picture of a
	 * scene is worth.  Whatever is left over is the GOP search's problem.
	 */
	return (s32)clamp_t(s64, d_q4, -256, 256);
}

/*
 * R167: the bytes the rate controller should hear about.
 *
 * Sequence headers are not picture data.  A stream with a VUI and an HRD in
 * its SPS carries 30-40 bytes that a stream with the engine's bare SPS does
 * not, and charging those to the controller biases its quantiser decision
 * by the difference - the size of the R166 gap between the two header paths.
 */

static u32 mtk_venc_rc_bytes(struct mtk_venc *v)
{
	if (rc_hdr || v->bs_len <= v->au_hdr_len)
		return v->bs_len;
	return v->bs_len - v->au_hdr_len;
}

static void mtk_venc_rc_update(struct mtk_venc_ctx *ctx, u32 qp,
			       u32 produced_bytes)
{
	struct mtk_venc *v = ctx->venc;
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u64 avg = (u64)v->cfg_bitrate / fps;
	u64 produced = (u64)produced_bytes * 8;
	u64 target = ctx->rc_frame_target;
	u32 min_qp, max_qp;
	u32 window;
	bool was_idr;
	s32 delta;

	if (!v->cfg_bitrate || !produced_bytes)
		return;
	if (!target)
		target = 1;
	if (!avg)
		avg = 1;

	/*
	 * R162: bookkeeping for one picture.
	 *
	 * was_idr marks the picture that opened this GOP.  Its allowance is a
	 * heuristic ("this picture may spend four average frames"), so its size is
	 * not a rate to steer the quantiser with: the k331 measurement showed an
	 * easy IDR undershooting its allowance by 2x, the loop answering with -6 QP,
	 * and the following P pictures overshooting by 2.4x - a whole GOP of
	 * accuracy lost.  The IDR keeps the quantiser; the P pictures are steered
	 * by their own spend (see mtk_venc_rc_next_qp).
	 */
	was_idr = !ctx->rc_gop_frames;
	mtk_venc_qp_limits(ctx, was_idr, &min_qp, &max_qp);
	if (was_idr) {
		/*
		 * R175: the inter pictures of a new stream start where this picture came
		 * to rest, and a slope estimate may not span the discontinuity an IDR
		 * represents (the content on either side of it is unrelated).
		 */
		ctx->rc_last_idr_qp = qp;
		ctx->rc_prev_valid = false;
	}
	ctx->rc_gop_bits += produced;
	ctx->rc_gop_frames++;
	/* R163: the per-GOP search scores the quantiser the GOP actually ran at */
	ctx->rc_gop_qp_sum += qp * 16;
	ctx->rc_gop_qp_n++;

	window = fps > 1 ? fps : 2;

	/*
	 * R164: compare the picture with the allowance it would have had *at its
	 * own quantiser*.
	 *
	 * The dither moves the picture quantiser +-1 around the nominal, which is
	 * +-11% of the bits - larger than every threshold in the step calculator.
	 * Feeding the raw comparison into the loop therefore has it chasing the
	 * dither instead of the budget.  Scaling the target by the same model the
	 * dither was chosen with removes the pattern from the measurement and
	 * leaves the real error.
	 */
	if (!was_idr) {
		u32 pct = mtk_venc_rc_size_pct((s32)qp * 16, ctx->rc_qp_q4);

		target = DIV_ROUND_CLOSEST_ULL(target * pct, 100);
		if (!target)
			target = 1;
	}

	/*
	 * R175: learn the block's bits-per-QP slope from the closest thing to a
	 * controlled experiment this loop has - two consecutive inter pictures
	 * whose quantisers differ by at least 3 QP.
	 */
	if (!was_idr && ctx->rc_prev_valid && produced && ctx->rc_prev_bits) {
		s32 dqp = (s32)qp - ctx->rc_prev_qp;

		if (dqp >= 3 || dqp <= -3) {
			s32 l2 = mtk_venc_log2_q4(ctx->rc_prev_bits) -
				 mtk_venc_log2_q4(produced);

			if (l2) {
				s64 est = (s64)dqp * 256 / l2;
				s32 e = (s32)clamp_t(s64, est, 4 * 16, 24 * 16);

				/*
				 * The first estimate replaces the fitted default outright;
				 * later ones are a slow average, because two pictures also
				 * differ in what they contain.
				 */
				if (!ctx->rc_slope_n)
					ctx->rc_slope_q4 = e;
				else
					ctx->rc_slope_q4 =
						(3 * ctx->rc_slope_q4 + e) / 4;
				ctx->rc_slope_n++;
			}
		}
	}
	if (!was_idr) {
		ctx->rc_prev_qp = (s32)qp;
		ctx->rc_prev_bits = produced;
		ctx->rc_prev_valid = true;
	}

	delta = was_idr ? 0 : mtk_venc_rc_qp_delta(ctx, produced, target);

	/*
	 * R165: scene change.
	 *
	 * A cut makes the inter picture carry a whole new scene, so it spends
	 * several times its allowance no matter what quantiser was chosen.  The
	 * per-picture loop can only read that as "you were far too fine" and answers
	 * with the coarsest allowable step, which then runs into the *next* GOP -
	 * measured as the 0.27 frame-size CV of R164 against the vendor's 0.42-0.83,
	 * i.e. our stream was flatter than the content.
	 *
	 * Both tests have to pass: three times the allowance (so the picture really
	 * is anomalous for its slot) *and* three times the one-second average (so a
	 * stream that is simply hard everywhere, like real camera motion, is not
	 * cut to pieces).  rc_avg_bits is still the pre-cut average here - it is
	 * updated below - which is what makes the second test mean "this picture is
	 * unlike what came before".
	 *
	 * The detector only runs after the GOP has taught it what the scene looks
	 * like: with fewer than four pictures scored, the one-second average is
	 * still the startup average of a stream whose first IDR is several average
	 * frames, so ordinary moving 720p content "changed scene" at picture 2 (the
	 * first R165 run did exactly that).
	 */
	if (!was_idr && ctx->rc_frame_target && ctx->rc_avg_bits > 0 &&
	    ctx->rc_gop_frames >= 4 &&
	    produced > 3 * ctx->rc_frame_target &&
	    (s64)produced > 3 * ctx->rc_avg_bits) {
		if (ctx->rc_scene_hold) {
			ctx->rc_scene_hold--;
		} else {
			ctx->rc_scene_idr = true;
			ctx->rc_scene_hold = max_t(u32, 4, fps / 2);
			dev_info(v->dev,
				 "rc: scene change at picture %u: %llu bits vs %llu allowed and %lld average -> IDR, detector muted for %u pictures\n",
				 ctx->frame_num, produced, ctx->rc_frame_target,
				 ctx->rc_avg_bits, ctx->rc_scene_hold);
		}
	} else if (ctx->rc_scene_hold) {
		ctx->rc_scene_hold--;
	}

	if (!ctx->rc_avg_bits)
		ctx->rc_avg_bits = (s64)avg;
	ctx->rc_avg_bits += ((s64)produced - ctx->rc_avg_bits) / (s64)window;

	/*
	 * R162: the GOP line as a second tie-breaker.
	 *
	 * A GOP can sit a few percent off its budget with every picture inside the
	 * per-picture band.  Comparing the spend so far with the ideal line
	 * (avg * pictures into the GOP) catches that; R164 makes the nudge a
	 * quarter of a QP, because the quantiser now has 1/16 resolution and a
	 * whole step here was most of the residual error.
	 */
	if (!delta) {
		u64 line = avg * ctx->rc_gop_frames;
		u64 budget = avg * (u64)max(v->cfg_gop, 1u);

		if (ctx->rc_gop_bits > line + budget / 33)
			delta = 4;
		else if (ctx->rc_gop_bits + budget / 33 < line)
			delta = -4;
	}

	if (!delta && ctx->rc_avg_bits > (s64)(avg + avg / 20))
		delta = 2;
	else if (!delta && ctx->rc_avg_bits < (s64)(avg - avg / 20))
		delta = -2;

	if (delta)
		ctx->rc_qp_q4 = clamp_t(s32, ctx->rc_qp_q4 + delta,
					(s32)min_qp * 16, (s32)max_qp * 16);

	v->rc_target_bits = target;
	v->rc_produced_bits = produced;
	v->rc_step = delta;

	/*
	 * R174: a client that asks for more bits than the quantiser range can
	 * spend gets a stream that is quietly under its rate.  Say so, once a
	 * second: the quantiser is on its floor and the picture is well under the
	 * allowance it was given.
	 */
	if (v->cfg_bitrate && target && produced < target / 2 &&
	    ctx->rc_qp <= min_qp)
		dev_info_ratelimited(v->dev,
			"cannot reach %u kbit/s at this size: quantiser is at %u and the picture used %llu of %llu bits\n",
			v->cfg_bitrate / 1000, ctx->rc_qp,
			(unsigned long long)produced, (unsigned long long)target);
	/*
	 * R176: the other end of the same story.  A picture that sits on the
	 * ceiling and still spends well over its allowance means the rate is below
	 * what this content costs at the coarsest quantiser the block can encode
	 * consistently - the client gets a stream that is over its rate and now a
	 * line saying why.
	 */
	else if (v->cfg_bitrate && target && produced > target * 3 / 2 &&
		 ctx->rc_qp >= max_qp)
		dev_info_ratelimited(v->dev,
			"cannot reach %u kbit/s at this size: quantiser is at the %u ceiling and the picture used %llu of %llu bits\n",
			v->cfg_bitrate / 1000, ctx->rc_qp,
			(unsigned long long)produced, (unsigned long long)target);

	dev_dbg(v->dev,
		"rc: %u bit/s -> qp %u (nominal %d.%02d, step %d/16, gop frame %u/%u, 1s avg %lld bits, last %u bytes)\n",
		v->cfg_bitrate, ctx->rc_qp, ctx->rc_qp_q4 >> 4,
		(ctx->rc_qp_q4 & 15) * 100 / 16, delta, ctx->rc_gop_frames,
		max(v->cfg_gop, 1u), ctx->rc_avg_bits, produced_bytes);
}

/*
 * R163: a fixed-quantiser stream has no rate control, so nothing knows its bit
 * rate before it has been encoded - but the level in the SPS still promises a
 * maximum (table A-1, MaxBR).  Watch the measured rate and say so once when the
 * stream leaves that promise, instead of quietly emitting a stream that its own
 * level says no decoder is obliged to keep up with.
 */
static void mtk_venc_level_check_cqp(struct mtk_venc_ctx *ctx, u32 qp,
				     u32 produced_bytes)
{
	struct mtk_venc *v = ctx->venc;
	u32 fps = v->cfg_fps ? v->cfg_fps : 30;
	u32 level_idc, max_br;
	u64 rate_kbit;
	s64 bits;

	if (v->cfg_bitrate || ctx->cqp_rate_warned || !produced_bytes)
		return;

	level_idc = max_t(u32, mtk_venc_level_enum_to_idc(v->cfg_level),
			  mtk_venc_level_required(v->frame_w / 16,
						  DIV_ROUND_UP(v->frame_h, 16),
						  fps, 0));
	max_br = mtk_venc_level_max_br(level_idc);

	bits = (s64)produced_bytes * 8;
	if (!ctx->cqp_avg_bits)
		ctx->cqp_avg_bits = bits;
	ctx->cqp_avg_bits += (bits - ctx->cqp_avg_bits) /
			     (s64)(fps > 1 ? fps : 2);

	/*
	 * One second of pictures: a single frame says nothing about a rate.  The
	 * average is bits per picture, so it only becomes a bit rate once the
	 * frame rate is applied - comparing it with MaxBR directly would put the
	 * threshold 30x too high (which is exactly how the first run of this
	 * check passed a 3.5 Mbit/s stream at level 1.3).
	 */
	if (ctx->frame_num < fps)
		return;
	rate_kbit = (u64)ctx->cqp_avg_bits * fps / 1000;
	if (rate_kbit <= max_br)
		return;

	ctx->cqp_rate_warned = true;
	dev_warn(v->dev,
		 "fixed-QP stream averages ~%llu kbit/s at qp %u, above the %u kbit/s that level %u.%u allows; raise V4L2_CID_MPEG_VIDEO_H264_LEVEL or use a bit rate\n",
		 rate_kbit, qp, max_br, level_idc / 10, level_idc % 10);
}

/* --------------------------------------------------------------- controls -- */
static struct mtk_venc_ctx *mtk_venc_ctrl_to_ctx(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct mtk_venc_ctx, ctrl_handler);
}

static int mtk_venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_venc_ctx *ctx = mtk_venc_ctrl_to_ctx(ctrl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		/*
		 * A button: device_run() turns the next picture into an IDR and
		 * clears the flag again.  Nothing is programmed here because the
		 * job that uses it may still be queued.
		 */
		ctx->force_key = ctrl->val != 0;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_MIN_QP:
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_MAX_QP:
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_MIN_QP:
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_MAX_QP:
		/*
		 * R176: a window whose floor is above its ceiling is not a window.
		 * Refusing it here means the client reads -EINVAL instead of
		 * silently getting the floor for every picture.
		 */
		if (ctx->ctrl_i_min_qp->val > ctx->ctrl_i_max_qp->val ||
		    ctx->ctrl_p_min_qp->val > ctx->ctrl_p_max_qp->val)
			return -EINVAL;
		break;
	default:
		/* every other control is read by device_run() per job */
		break;
	}

	return 0;
}

static const struct v4l2_ctrl_ops mtk_venc_ctrl_ops = {
	.s_ctrl = mtk_venc_s_ctrl,
};

/*
 * The per-instance control set of a mainline stateful H.264 encoder.
 *
 * The profile menu only offers values this block can actually produce.  The
 * level is advisory: no register changes level_idc (the engine derives it from
 * the geometry and the frame rate), so the control exists for clients that set
 * it and the value is reported back unchanged.
 */
static int mtk_venc_init_ctrls(struct mtk_venc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrl_handler;
	u32 mask;
	int ret;

	v4l2_ctrl_handler_init(hdl, 18);

	ctx->ctrl_bitrate = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_BITRATE,
			0, 100000000, 1000, 0);
	ctx->ctrl_bitrate_mode = v4l2_ctrl_new_std_menu(hdl,
			&mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			V4L2_MPEG_VIDEO_BITRATE_MODE_CBR,
			BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_CQ),
			V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	ctx->ctrl_gop = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_GOP_SIZE,
			1, 1000, 1, 30);
	ctx->ctrl_i_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			0, 51, 1, 22);
	ctx->ctrl_p_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
			0, 51, 1, 26);
	ctx->ctrl_min_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			0, 51, 1, 0);
	ctx->ctrl_max_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			0, 51, 1, 51);
	/*
	 * R161 hid Main/High because their streams would not decode.  R172 showed
	 * the cause was entropy mode declared inconsistently (0x030 vs pack word
	 * vs PPS), not the profile: with t8x8 = 0 the engine codes CABAC and the
	 * driver declares CABAC, and the result decodes to pixel-identical output
	 * at 2.2-3.3x fewer bytes.  They are ordinary menu entries now.
	 *
	 * Baseline stays the default control value because it is what the stock
	 * Android encoder on this phone produces (SPS profile 66, CAVLC), so a
	 * client that says nothing keeps getting the stream the vendor's own
	 * stack would have produced.
	 */
	/*
	 * R174: the syntax tools the profile implies, as the controls mainline
	 * defines for them.  ENTROPY_MODE picks CAVLC or CABAC (Baseline forces
	 * CAVLC no matter what this says), 8X8_TRANSFORM picks the transform and
	 * raises the SPS profile to High because Main may not declare it.
	 */
	ctx->ctrl_entropy = v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
			V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, 0,
			V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
	ctx->ctrl_8x8 = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 0, 1, 1, 0);
	/*
	 * R176: the per-picture-type quantiser windows.  H264_MIN_QP/MAX_QP are
	 * the stream-wide window; these narrow it for intra or inter pictures
	 * only, which is what a client that wants "sharp keys, cheap inter"
	 * actually needs.  The engine has no per-type limiter of its own, so the
	 * window is enforced where the quantiser is chosen (mtk_venc_qp_limits):
	 * the controller simply never asks outside it.
	 */
	ctx->ctrl_i_min_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_I_FRAME_MIN_QP, 0, 51, 1, 0);
	ctx->ctrl_i_max_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_I_FRAME_MAX_QP, 0, 51, 1, 51);
	ctx->ctrl_p_min_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_P_FRAME_MIN_QP, 0, 51, 1, 0);
	ctx->ctrl_p_max_qp = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_P_FRAME_MAX_QP, 0, 51, 1, 51);
	/*
	 * R176: the two access-unit switches.  REPEAT_SEQ_HEADER set (the
	 * default, and what the vendor does) means every IDR carries SPS and
	 * PPS; clear means the stream carries them once.  AU_DELIMITER puts an
	 * access unit delimiter in front of every picture, which a client that
	 * writes a bare byte stream to a file wants and a container client does
	 * not; the default is off so existing streams do not change.
	 */
	ctx->ctrl_repeat_seq = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER, 0, 1, 1, 1);
	ctx->ctrl_aud = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_AU_DELIMITER, 0, 1, 1, 0);

	mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
	       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED);
	if (!exp_main)
		mask |= BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
			BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	ctx->ctrl_profile = v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			mask,
			V4L2_MPEG_VIDEO_H264_PROFILE_MAIN);
	/*
	 * The level menu goes up to 5.0 because the *bit rate* decides the level
	 * for rate-controlled clients: 50 Mbit/s of 720p needs 4.1, and a
	 * 1080p stream at a high bit rate needs 5.0 even though its geometry
	 * alone would fit 4.2.
	 */
	ctx->ctrl_level = v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			V4L2_MPEG_VIDEO_H264_LEVEL_5_0, 0,
			V4L2_MPEG_VIDEO_H264_LEVEL_3_1);
	ctx->ctrl_force_key = v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops,
			V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			0, 0, 0, 0);

	/* device-wide controls (buffer requirements) are visible per file too */
	v4l2_ctrl_add_handler(hdl, &ctx->venc->ctrl_handler, NULL, true);

	if (hdl->error) {
		ret = hdl->error;
		dev_err(ctx->venc->dev, "cannot create controls: %d\n", ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ctx->fh.ctrl_handler = hdl;
	return 0;
}

/* ---------------------------------------------------------------- m2m job -- */

/*
 * R167: a scene cut, seen in the source instead of in the output.
 *
 * The digest is the luma plane on an 8x8 grid: one sample per 8x8 cell.  Two
 * consecutive digests give a mean absolute difference that is large exactly
 * when the picture changed wholesale, and the pass costs w*h/64 byte reads -
 * a few thousand operations at 720p, against the 1.4 MB the frame copy next to
 * it already moves.
 *
 * "Wholesale" is relative, so both tests have to pass, the same shape the R165
 * size detector uses and for the same reason: above an absolute floor (12 luma
 * levels of mean change), and several times this stream's own recent motion.  A
 * pan or a busy scene therefore does not cut itself to pieces, and a cut back to
 * a scene the stream has seen before still counts, because the measure compares
 * consecutive pictures, not pictures with a stored background.
 */
#define MTK_VENC_SAD_FLOOR	12
static bool mtk_venc_scene_sad(struct mtk_venc_ctx *ctx, const u8 *y,
			       u32 w, u32 h)
{
	u32 sw = w / 8, sh = h / 8, x, yy, sum = 0, mean, prev;

	if (!ctx->sad_prev || !sw || !sh || sw * sh > ctx->sad_samples)
		return false;

	for (yy = 0; yy < sh; yy++) {
		const u8 *row = y + (size_t)yy * 8 * w;
		u8 *dig = ctx->sad_prev + yy * sw;

		for (x = 0; x < sw; x++) {
			u32 s = row[x * 8];
			u32 p = dig[x];

			sum += s > p ? s - p : p - s;
			dig[x] = s;
		}
	}

	mean = sum / (sw * sh);
	prev = ctx->sad_ema;
	ctx->sad_ema = (prev * 7 + mean) / 8;
	if (!ctx->sad_ready) {
		ctx->sad_ready = true;
		ctx->sad_ema = mean;
		return false;
	}
	if (mean <= MTK_VENC_SAD_FLOOR || mean * 2 <= prev * 5)
		return false;

	/* the new scene is the new normal: do not let the old level mute it */
	ctx->sad_ema = mean;
	return true;
}

static void mtk_venc_device_run(void *priv)
{
	struct mtk_venc_ctx *ctx = priv;
	struct mtk_venc *v = ctx->venc;
	struct vb2_v4l2_buffer *src, *dst;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	bool idr, scene = false, sad_cut = false;
	const char *idr_why = "first";
	u32 qp;
	int ret = 0;

	src = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);

	ctx->job_count++;

	mutex_lock(&v->hw_lock);
	if (!hw_enable) {
		dev_info_ratelimited(v->dev,
				     "job %u: hardware path disabled (hw=0)\n",
				     ctx->job_count);
		state = VB2_BUF_STATE_ERROR;
		goto finish;
	}

	ret = mtk_venc_power_on(v);
	if (ret) {
		state = VB2_BUF_STATE_ERROR;
		goto finish;
	}

	ret = mtk_venc_frame_size_apply(v, ctx->out_fmt.width,
					ctx->out_fmt.height);
	if (ret) {
		state = VB2_BUF_STATE_ERROR;
		goto out_power;
	}

	/*
	 * The engine reads its source frame from 0x06c (luma) / 0x094 (chroma),
	 * which is the scratch region - not the CUR/REF pair it reconstructs into.
	 */
	/*
	 * R176: what the client asked for, and which chroma order it sent, before
	 * the copy - the copy is what pads to the coded geometry and swaps NV21
	 * back to NV12, and it runs before the register program.
	 */
	v->disp_w = ctx->out_fmt.width;
	v->disp_h = ctx->out_fmt.height;
	v->src_swap = ctx->out_fmt.pixelformat == V4L2_PIX_FMT_NV21;
	mtk_venc_copy_source(v, vb2_plane_vaddr(&src->vb2_buf, 0),
			     min_t(size_t, v->frame_size, v->scratch_size),
			     vb2_get_plane_payload(&src->vb2_buf, 0));
	venc_sync_to_dev(v, v->scratch_dma, v->frame_size);

	/*
	 * R167: a cut is cheapest to catch before the picture is programmed -
	 * then the picture that hit it *is* the IDR, instead of being encoded
	 * against the old scene and paying for a second one.
	 */
	if (scene_sad)
		sad_cut = mtk_venc_scene_sad(ctx, v->scratch_cpu,
					     v->frame_w, v->frame_h);

	/*
	 * Per-job configuration.  Everything the register program needs is taken
	 * from the client's control handler here, once, so a control change
	 * always lands on a frame boundary and the debugfs path keeps its own
	 * defaults.
	 */
	{
		u32 num = ctx->timeperframe.numerator;
		u32 den = ctx->timeperframe.denominator;

		v->cfg_fps = (num && den) ? max_t(u32, den / num, 1u) : 30;
	}
	v->cfg_gop = ctx->ctrl_gop->val;
	v->cfg_profile = ctx->ctrl_profile->val;
	v->cfg_level = ctx->ctrl_level->val;
	v->cfg_bitrate = ctx->ctrl_bitrate->val;
	v->cfg_bitrate_mode = ctx->ctrl_bitrate_mode->val;
	v->cfg_entropy = ctx->ctrl_entropy->val;
	v->cfg_8x8 = ctx->ctrl_8x8->val != 0;
	v->cfg_aud = ctx->ctrl_aud->val != 0;
	v->cfg_repeat_seq = ctx->ctrl_repeat_seq->val != 0;
	/*
	 * R163: the colour description of the *source* frames is what the SPS VUI
	 * has to describe, so it comes from the OUTPUT format.
	 */
	/*
	 * R176: what the client asked for, and which chroma order it sent: the
	 * SPS crops the macroblock padding away and the copy re-orders NV21.
	 */
	v->cfg_colorspace = ctx->out_fmt.colorspace;
	v->cfg_ycbcr_enc = ctx->out_fmt.ycbcr_enc;
	v->cfg_quantization = ctx->out_fmt.quantization;
	v->cfg_xfer_func = ctx->out_fmt.xfer_func;

	{
		const char *why = "first";

		/*
		 * R176: the block has a single reference buffer, so a picture may only
		 * predict from a reference this instance produced itself.  With two clients
		 * running at once that means every switch restarts the stream with an IDR -
		 * valid, and much better than predicting from another stream's picture.
		 */
		idr = false;
		if (v->ref_owner && v->ref_owner != ctx) {
			idr = true;
			why = "context";
		}
		if (ctx->force_key) {
			ctx->force_key = false;
			v4l2_ctrl_s_ctrl(ctx->ctrl_force_key, 0);
			idr = true;
			why = "client";
		}
		/*
		 * A GOP starts with an IDR: gop_pics == 0 is the first picture of the
		 * stream (or the picture after a forced key frame), gop_pics == gop is
		 * the first picture of the next GOP.  R161 lost the first case when the
		 * counter became GOP-relative, which made the very first picture an
		 * inter picture and every decoder complain about the missing reference.
		 */
		if (!ctx->gop_pics || ctx->gop_pics >= v->cfg_gop) {
			idr = true;
			if (ctx->gop_pics)
				why = "gop";
		}

		/*
		 * R162: after an engine recovery the reference picture is gone, so the
		 * next picture has to be an IDR no matter where in the GOP we are.
		 */
		if (v->need_idr) {
			v->need_idr = false;
			idr = true;
			why = "recovery";
		}

		/*
		 * R165: the rate controller saw a scene change in the picture that just
		 * went out, so this one opens a new GOP instead of predicting from a
		 * reference that belongs to the old scene.  The flag is consumed here
		 * for the same reason force_key is: one event, one picture.
		 */
		scene = ctx->rc_scene_idr;
		ctx->rc_scene_idr = false;
		if (sad_cut) {
			idr = true;
			scene = true;
			why = "scene";
			ctx->rc_scene_hold = max_t(u32, 4, v->cfg_fps / 2);
		}
		if (scene) {
			idr = true;
			why = "scene";
		}
		idr_why = why;
	}

	/*
	 * R164: a sequence header that differs from the one already on the wire
	 * has to be accompanied by an IDR (H.264 7.4.1.2.3), otherwise the picture
	 * may reference pictures that were decoded under the old SPS - the decoder
	 * then has a parameter set it never used and a reference it cannot trust.
	 * The headers are built here, before the picture type is fixed, so a client
	 * that changes level, profile, colour description, HRD or frame size
	 * mid-stream gets a clean splice instead of a corrupt stream.  swhdr = 0
	 * hands the headers to the engine, which always writes the same bytes, so
	 * there is nothing to compare.
	 */
	if (swhdr) {
		mtk_venc_build_headers(v, swhdr == 2);
		if (ctx->hdr_sent &&
		    (v->sps_len != ctx->sps_sent_len ||
		     v->pps_len != ctx->pps_sent_len ||
		     memcmp(v->sps, ctx->sps_sent, v->sps_len) ||
		     memcmp(v->pps, ctx->pps_sent, v->pps_len))) {
			if (!idr)
				dev_info(v->dev,
					 "sequence headers changed (%u/%u -> %u/%u bytes): forcing an IDR at picture %u\n",
					 ctx->sps_sent_len, ctx->pps_sent_len,
					 v->sps_len, v->pps_len, ctx->frame_num);
			idr = true;
			idr_why = "headers";
		}
	}

	/*
	 * R161: frame_num is a sequence counter, not a stream counter.
	 *
	 * H.264 7.4.3 resets frame_num to zero at every IDR picture, and this
	 * engine derives both the slice's frame_num and its pic_order_cnt_lsb
	 * from the value programmed here (POC = 2 * frame_num, which is why the
	 * P pictures carry even POC values).  R160 passed the running picture
	 * number, so the second IDR of a 40-frame stream said frame_num 30 with
	 * gops_in_frame_num_allowed = 0: every decoder then has to treat it as a
	 * frame_num gap, which is where the surviving "number of reference frames
	 * (0+2) exceeds max (1)" warning came from - the headers were fine, the
	 * slice numbering was not.  Passing the picture's index *inside the GOP*
	 * makes an IDR say 0 and the pictures after it say 1..gop-1 again.
	 */
	if (idr)
		ctx->gop_pics = 0;

	qp = mtk_venc_rc_next_qp(ctx, idr, scene);
	v->cfg_qp = qp;

	/*
	 * R165: say *why* every intra picture is intra.  The bitstream only shows
	 * that it is, and the rate controller's decisions are indistinguishable
	 * from a GOP boundary or a recovery without this line - which is exactly
	 * what the first R165 run needed and could not get.
	 */
	if (idr)
		dev_info(v->dev, "idr at picture %u: %s%s (qp %u)\n",
			 ctx->frame_num, idr_why,
			 scene ? " + scene cover" : "", qp);

	ret = mtk_venc_encode_frame(ctx, idr, qp, ctx->gop_pics,
				    ctx->rc_frame_target, ctx->rc_slope_q4);
	if (ret) {
		state = VB2_BUF_STATE_ERROR;
		v->jobs_err++;
	} else {
		ctx->gop_pics++;
		ctx->frame_num++;
		v->jobs_ok++;
		v->ref_owner = ctx;
		if (swhdr && v->sps_len && v->pps_len) {
			memcpy(ctx->sps_sent, v->sps, v->sps_len);
			ctx->sps_sent_len = v->sps_len;
			memcpy(ctx->pps_sent, v->pps, v->pps_len);
			ctx->pps_sent_len = v->pps_len;
			ctx->hdr_sent = true;
		}
		mtk_venc_rc_update(ctx, v->pic_qp ? v->pic_qp : qp,
				   mtk_venc_rc_bytes(v));
		mtk_venc_level_check_cqp(ctx, qp, v->bs_len);
	}

out_power:
	mtk_venc_power_off(v);
finish:
	if (state == VB2_BUF_STATE_DONE) {
		v4l2_m2m_buf_copy_metadata(src, dst);
		vb2_set_plane_payload(&dst->vb2_buf, 0, v->bs_len);
		memcpy(vb2_plane_vaddr(&dst->vb2_buf, 0), v->bs_cpu, v->bs_len);
	}
	mutex_unlock(&v->hw_lock);

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(v->m2m_dev, ctx->m2m_ctx);
}

static void mtk_venc_job_abort(void *priv)
{
}

static const struct v4l2_m2m_ops mtk_venc_m2m_ops = {
	.device_run	= mtk_venc_device_run,
	.job_abort	= mtk_venc_job_abort,
};

/* --------------------------------------------------------------- ioctls -- */

static int mtk_venc_querycap(struct file *file, void *priv,
			     struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VENC_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6737 VENC", sizeof(cap->card));
	/*
	 * R157: v4l2-compliance warns when the media device bus_info and the
	 * V4L2 bus_info disagree, so reuse the platform device name that the
	 * media controller reports.
	 */
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(video_devdata(file)->dev.parent));
	return 0;
}

static int mtk_venc_enum_fmt(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	const struct mtk_venc_fmt *fmts;
	unsigned int n;

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		fmts = mtk_venc_out_formats;
		n = ARRAY_SIZE(mtk_venc_out_formats);
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		fmts = mtk_venc_cap_formats;
		n = ARRAY_SIZE(mtk_venc_cap_formats);
	} else {
		return -EINVAL;
	}

	if (f->index >= n)
		return -EINVAL;

	f->pixelformat = fmts[f->index].fourcc;
	f->flags = (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) ?
		   V4L2_FMT_FLAG_COMPRESSED : 0;

	return 0;
}

/*
 * R157: V4L2 passes a NULL file handle to the format ioctls on purpose -
 * v4l_g_fmt()/v4l_s_fmt()/v4l_try_fmt() in v4l2-ioctl.c call
 * "ops->vidioc_g_fmt_vid_out_mplane(file, NULL, arg)".  Dereferencing `priv`
 * there oopsed the kernel (v4l2-compliance caught it at once), so the context
 * is taken from the file instead, which is what mainline m2m drivers do.
 */
static struct mtk_venc_ctx *mtk_venc_file_ctx(struct file *file)
{
	return container_of(file->private_data, struct mtk_venc_ctx, fh);
}

/*
 * R158, v4l2-compliance: ENUM_FRAMESIZES has to answer for *every* format the
 * node enumerates, on both queues.
 *
 * This is not cosmetic: testEnumFormatsType() calls testEnumFrameSizes() for
 * each format and, for a stateful encoder, treats a non-zero return as a
 * failure of the whole ENUM_FMT walk - which then leaves the tool's internal
 * format map empty and makes every later G_FMT/TRY_FMT/S_FMT report
 * "... not reported by ENUM_FMT".  index 0 must therefore succeed with valid
 * stepwise values, index > 0 must return -EINVAL, and `reserved` must be zeroed
 * (the tool fills the struct with 0xff before the call).
 */
static int mtk_venc_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index)
		return -EINVAL;

	switch (fsize->pixel_format) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_H264:
		break;
	default:
		return -EINVAL;
	}

	memset(fsize->reserved, 0, sizeof(fsize->reserved));
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_VENC_MIN_W;
	fsize->stepwise.max_width = MTK_VENC_MAX_W;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MTK_VENC_MIN_H;
	fsize->stepwise.max_height = MTK_VENC_MAX_H;
	fsize->stepwise.step_height = 2;
	return 0;
}

/*
 * Frame intervals.
 *
 * R158, v4l2-compliance: the tool probes ENUM_FRAMEINTERVALS at the declared
 * minimum and maximum size (which must be answered) *and* one pixel outside
 * that range (which must be rejected with -EINVAL - a driver that answers that
 * probe is reported as "found frame intervals for invalid size").  `reserved`
 * is part of the ABI and has to be zeroed, the tool checks it with the struct
 * pre-filled with 0xff.
 */
static int mtk_venc_enum_frameintervals(struct file *file, void *priv,
					struct v4l2_frmivalenum *fival)
{
	if (fival->index)
		return -EINVAL;

	switch (fival->pixel_format) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_H264:
		break;
	default:
		return -EINVAL;
	}

	if (fival->width < MTK_VENC_MIN_W || fival->width > MTK_VENC_MAX_W ||
	    fival->height < MTK_VENC_MIN_H || fival->height > MTK_VENC_MAX_H)
		return -EINVAL;

	memset(fival->reserved, 0, sizeof(fival->reserved));
	fival->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fival->discrete.numerator = 1;
	fival->discrete.denominator = venc_fps ? venc_fps : 30;
	return 0;
}
static struct v4l2_pix_format_mplane *mtk_venc_ctx_fmt(struct mtk_venc_ctx *ctx,
						       struct v4l2_format *f)
{
	return (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) ?
	       &ctx->out_fmt : &ctx->cap_fmt;
}

/*
 * R158, v4l2-compliance: a stateful encoder's capture queue follows its raw
 * queue.  The tool sets a non-8-aligned size on OUTPUT and then requires the
 * CAPTURE side to report at least that size, and it requires the colour fields
 * (colorspace / ycbcr_enc / quantization / xfer_func) to be identical on both
 * queues, so they are propagated here instead of being set per queue.
 */
static void mtk_venc_sync_capture(struct mtk_venc_ctx *ctx, bool follow_size)
{
	struct v4l2_pix_format_mplane *out = &ctx->out_fmt;
	struct v4l2_pix_format_mplane *cap = &ctx->cap_fmt;
	u32 w = follow_size ? out->width : max(cap->width, out->width);
	u32 h = follow_size ? out->height : max(cap->height, out->height);

	cap->width = w;
	cap->height = h;
	cap->field = V4L2_FIELD_NONE;
	cap->pixelformat = V4L2_PIX_FMT_H264;
	cap->num_planes = 1;
	cap->plane_fmt[0].bytesperline = 0;
	cap->plane_fmt[0].sizeimage = max_t(u32, w * h, MTK_VENC_BS_MIN_SIZE);
	cap->flags = V4L2_FMT_FLAG_COMPRESSED;
	cap->colorspace = out->colorspace;
	cap->ycbcr_enc = out->ycbcr_enc;
	cap->quantization = out->quantization;
	cap->xfer_func = out->xfer_func;
}

static int mtk_venc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_venc_ctx *ctx = mtk_venc_file_ctx(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	u32 fourcc = pix->pixelformat;
	u32 colorspace, ycbcr_enc, quantization, xfer_func;

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		if (fourcc != V4L2_PIX_FMT_NV12 && fourcc != V4L2_PIX_FMT_NV21)
			fourcc = V4L2_PIX_FMT_NV12;
	} else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
		if (fourcc != V4L2_PIX_FMT_H264)
			fourcc = V4L2_PIX_FMT_H264;
	} else {
		return -EINVAL;
	}

	/* the caller's colour description must survive the geometry fixup */
	colorspace = pix->colorspace;
	ycbcr_enc = pix->ycbcr_enc;
	quantization = pix->quantization;
	xfer_func = pix->xfer_func;

	/*
	 * R158, v4l2-compliance: TRY_FMT/S_FMT have to answer with a *usable*
	 * format, so clamp the geometry into the range this block supports
	 * before the plane sizes are derived from it.  Without this a request of
	 * 0xffffffff x 0xffffffff wrapped ALIGN(h, 16) to zero, and the driver
	 * answered a well-formed format whose sizeimage was 0
	 * ("fail: !pfmt.sizeimage" in v4l2-compliance).
	 */
	pix->width = clamp_t(u32, pix->width, MTK_VENC_MIN_W, MTK_VENC_MAX_W);
	pix->height = clamp_t(u32, pix->height, MTK_VENC_MIN_H, MTK_VENC_MAX_H);
	/* R176: 4:2:0 needs even sizes, and the crop units are two pixels wide */
	pix->width = ALIGN(pix->width, 2);
	pix->height = ALIGN(pix->height, 2);
	mtk_venc_fit_area(&pix->width, &pix->height);

	mtk_venc_fill_fmt(pix, f->type, fourcc);

	if (colorspace)
		pix->colorspace = colorspace;
	pix->ycbcr_enc = ycbcr_enc;
	pix->quantization = quantization;
	pix->xfer_func = xfer_func;

	(void)ctx;

	return 0;
}

static int mtk_venc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_venc_ctx *ctx = mtk_venc_file_ctx(file);

	if (f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		f->fmt.pix_mp = ctx->out_fmt;
	else if (f->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		f->fmt.pix_mp = ctx->cap_fmt;
	else
		return -EINVAL;

	return 0;
}

static int mtk_venc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_venc_ctx *ctx = mtk_venc_file_ctx(file);
	struct mtk_venc *v = ctx->venc;
	int ret;

	ret = mtk_venc_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;

	*mtk_venc_ctx_fmt(ctx, f) = f->fmt.pix_mp;

	/*
	 * Keep the two queues consistent: a new raw size makes the bitstream
	 * side follow it exactly, a new bitstream size may only grow beyond it.
	 */
	mtk_venc_sync_capture(ctx,
			      f->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	/* keep the geometry in sync so a kick can run without a client */
	mutex_lock(&v->hw_lock);
	mtk_venc_frame_size_apply(v, ctx->out_fmt.width, ctx->out_fmt.height);
	mutex_unlock(&v->hw_lock);

	return 0;
}

/*
 * Frame rate.  A stateful encoder announces its raw-side timing through
 * G/S_PARM (V4L2_CAP_TIMEPERFRAME); the value feeds the sequence-level period
 * (0x004) and the software rate controller, so a client that records at 15 fps
 * gets a 15 fps timebase in the SPS instead of the module default.
 */
static int mtk_venc_g_parm(struct file *file, void *priv,
			   struct v4l2_streamparm *p)
{
	struct mtk_venc_ctx *ctx = mtk_venc_file_ctx(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	/* the tool requires writebuffers/outputmode/extendedmode/reserved to be 0 */
	memset(&p->parm, 0, sizeof(p->parm));
	p->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.output.timeperframe = ctx->timeperframe;
	return 0;
}

static int mtk_venc_s_parm(struct file *file, void *priv,
			   struct v4l2_streamparm *p)
{
	struct mtk_venc_ctx *ctx = mtk_venc_file_ctx(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	if (p->parm.output.timeperframe.numerator &&
	    p->parm.output.timeperframe.denominator)
		ctx->timeperframe = p->parm.output.timeperframe;

	/* report only the fields this driver owns, all others stay zero */
	memset(&p->parm, 0, sizeof(p->parm));
	p->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.output.timeperframe = ctx->timeperframe;
	return 0;
}

/*
 * Events.
 *
 * R158, v4l2-compliance: a stateful *encoder* must accept a V4L2_EVENT_EOS
 * subscription and must refuse V4L2_EVENT_SOURCE_CHANGE (a decoder wants the
 * opposite).  EOS is how a client learns that the last queued frame has been
 * encoded, so the subscription is part of the ABI even though the driver does
 * not raise the event yet; control events keep working through the standard
 * helper.
 */
static int mtk_venc_subscribe_event(struct v4l2_fh *fh,
				    const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops mtk_venc_ioctl_ops = {
	.vidioc_querycap		= mtk_venc_querycap,

	.vidioc_enum_fmt_vid_cap		= mtk_venc_enum_fmt,
	.vidioc_enum_fmt_vid_out		= mtk_venc_enum_fmt,
	.vidioc_enum_framesizes		= mtk_venc_enum_framesizes,
	.vidioc_enum_frameintervals	= mtk_venc_enum_frameintervals,
	.vidioc_g_fmt_vid_cap_mplane	= mtk_venc_g_fmt,
	.vidioc_g_fmt_vid_out_mplane	= mtk_venc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= mtk_venc_try_fmt,
	.vidioc_try_fmt_vid_out_mplane	= mtk_venc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= mtk_venc_s_fmt,
	.vidioc_s_fmt_vid_out_mplane	= mtk_venc_s_fmt,
	.vidioc_g_parm			= mtk_venc_g_parm,
	.vidioc_s_parm			= mtk_venc_s_parm,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd		= v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd		= v4l2_m2m_ioctl_encoder_cmd,

	.vidioc_subscribe_event		= mtk_venc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* -------------------------------------------------------------- file ops -- */

static int mtk_venc_open(struct file *file)
{
	struct mtk_venc *v = video_drvdata(file);
	struct mtk_venc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->venc = v;
	ctx->timeperframe.numerator = 1;
	ctx->timeperframe.denominator = v->cfg_fps ? v->cfg_fps : 30;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);

	mtk_venc_fill_fmt(&ctx->out_fmt, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			  V4L2_PIX_FMT_NV12);
	mtk_venc_fill_fmt(&ctx->cap_fmt, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			  V4L2_PIX_FMT_H264);

	ret = mtk_venc_init_ctrls(ctx);
	if (ret)
		goto err_fh;

	ctx->m2m_ctx = v4l2_m2m_ctx_init(v->m2m_dev, ctx, mtk_venc_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_ctrls;
	}

	ctx->fh.m2m_ctx = ctx->m2m_ctx;

	dev_info(v->dev, "open: ctx %p fh %p", ctx, &ctx->fh);

	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_fh:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int mtk_venc_release(struct file *file)
{
	struct mtk_venc_ctx *ctx = container_of(file->private_data,
						struct mtk_venc_ctx, fh);

	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	kvfree(ctx->sad_prev);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations mtk_venc_fops = {
	.owner		= THIS_MODULE,
	.open		= mtk_venc_open,
	.release	= mtk_venc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* ---------------------------------------------------------------- probe -- */

static int mtk_venc_register_device(struct mtk_venc *v)
{
	int ret;

	ret = v4l2_device_register(v->dev, &v->v4l2_dev);
	if (ret)
		return dev_err_probe(v->dev, ret, "cannot register v4l2_device\n");

	/*
	 * Device-wide controls: how many buffers a client must provide on the
	 * OUTPUT side before the pipeline can run a steady stream.
	 *
	 * R158, v4l2-compliance: for a stateful *encoder* the tool requires
	 * MIN_BUFFERS_FOR_OUTPUT to exist and MIN_BUFFERS_FOR_CAPTURE to be
	 * absent (it requires the exact opposite for a stateful decoder), so
	 * only the first one is created here.
	 */
	v4l2_ctrl_handler_init(&v->ctrl_handler, 1);
	v4l2_ctrl_new_std(&v->ctrl_handler, NULL,
			  V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 32, 1, 2);
	if (v->ctrl_handler.error) {
		ret = v->ctrl_handler.error;
		v4l2_ctrl_handler_free(&v->ctrl_handler);
		v4l2_device_unregister(&v->v4l2_dev);
		return ret;
	}
	v->v4l2_dev.ctrl_handler = &v->ctrl_handler;

	v->m2m_dev = v4l2_m2m_init(&mtk_venc_m2m_ops);
	if (IS_ERR(v->m2m_dev)) {
		ret = PTR_ERR(v->m2m_dev);
		dev_err(v->dev, "cannot init m2m: %d\n", ret);
		v4l2_device_unregister(&v->v4l2_dev);
		return ret;
	}

	strscpy(v->vdev.name, MTK_VENC_DRIVER_NAME, sizeof(v->vdev.name));
	v->vdev.v4l2_dev = &v->v4l2_dev;
	v->vdev.fops = &mtk_venc_fops;
	v->vdev.ioctl_ops = &mtk_venc_ioctl_ops;
	v->vdev.lock = &v->lock;
	v->vdev.release = video_device_release_empty;
	v->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	v->vdev.vfl_dir = VFL_DIR_M2M;
	video_set_drvdata(&v->vdev, v);

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	v->mdev.dev = v->dev;
	media_device_init(&v->mdev);
	v->v4l2_dev.mdev = &v->mdev;
#endif

	ret = video_register_device(&v->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(v->dev, "cannot register video device: %d\n", ret);
		goto err_cleanup;
	}

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	ret = v4l2_m2m_register_media_controller(v->m2m_dev, &v->vdev,
						 MEDIA_ENT_F_PROC_VIDEO_ENCODER);
	if (ret) {
		dev_err(v->dev, "cannot register media controller: %d\n", ret);
		goto err_video;
	}
	v->mc_registered = true;

	ret = media_device_register(&v->mdev);
	if (ret) {
		dev_err(v->dev, "cannot register media device: %d\n", ret);
		goto err_mc;
	}
#endif

	return 0;

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
err_mc:
	v4l2_m2m_unregister_media_controller(v->m2m_dev);
	v->mc_registered = false;
err_video:
	video_unregister_device(&v->vdev);
#endif
err_cleanup:
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	media_device_cleanup(&v->mdev);
#endif
	v4l2_m2m_release(v->m2m_dev);
	v4l2_ctrl_handler_free(&v->ctrl_handler);
	v4l2_device_unregister(&v->v4l2_dev);
	return ret;
}

static int mtk_venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_venc *v;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;

	v->dev = dev;
	mutex_init(&v->lock);
	mutex_init(&v->hw_lock);
	init_completion(&v->done);

	/*
	 * Defaults for the debugfs bring-up path.  The V4L2 path overwrites these
	 * per job from the client's control handler; the module parameters stay
	 * because the debugfs commands are the only way to drive the block when
	 * there is no client (and they are what the silicon tests use).
	 */
	v->cfg_fps = venc_fps ? venc_fps : 30;
	v->cfg_gop = venc_gop ? venc_gop : 30;
	v->cfg_qp = venc_qp;
	/*
	 * R173: Main (CABAC) is the default.  At the same quantiser it produces
	 * *pixel-identical* pictures at 3.3x fewer bits (r172), and Main is the
	 * profile every H.264 decoder supports; Baseline stays one control write
	 * away for a client that wants the vendor's own configuration, and High
	 * adds the 8x8 transform.
	 */
	v->cfg_profile = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
	v->cfg_level = V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
	/* the colour the media framework puts on a 720p+ stream */
	v->cfg_colorspace = V4L2_COLORSPACE_REC709;
	v->cfg_ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	v->cfg_quantization = V4L2_QUANTIZATION_DEFAULT;
	v->cfg_xfer_func = V4L2_XFER_FUNC_DEFAULT;

	v->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(v->base))
		return dev_err_probe(dev, PTR_ERR(v->base),
				     "cannot map registers\n");

	v->clk = devm_clk_get(dev, "venc");
	if (IS_ERR(v->clk))
		v->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(v->clk))
		return dev_err_probe(dev, PTR_ERR(v->clk), "no block clock\n");

	/* the SMI_LARB3 gate inside vencsys, if the DT describes it */
	v->clk_larb = devm_clk_get_optional(dev, "larb");
	if (IS_ERR(v->clk_larb))
		return dev_err_probe(dev, PTR_ERR(v->clk_larb),
				     "bad larb clock\n");

	{
		struct device_node *np;

		np = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
		if (np) {
			struct platform_device *larb_pdev =
				of_find_device_by_node(np);

			if (larb_pdev)
				v->larb_dev = &larb_pdev->dev;
			else
				dev_warn(dev, "larb node without device\n");
			of_node_put(np);
		}
	}

	v->irq = platform_get_irq_optional(pdev, 0);
	if (v->irq <= 0) {
		dev_info(dev, "no encoder irq (%d), completion is polled\n",
			 v->irq);
		v->irq = 0;
	} else {
		ret = devm_request_irq(dev, v->irq, mtk_venc_isr,
				       IRQF_NO_AUTOEN, "mtk-venc", v);
		if (ret) {
			dev_warn(dev, "irq %d request failed (%d)\n", v->irq, ret);
			v->irq = 0;
		} else {
			dev_info(dev, "irq %d acquired (armed per frame)\n",
				 v->irq);
		}
	}

	platform_set_drvdata(pdev, v);
	v->pic_cfg = VENC_PIC_CFG_IDR;

	pm_runtime_enable(dev);

	/*
	 * No register access here on purpose.  On this board a read from an
	 * unclocked or wedged video block hangs the AXI interconnect and the SPM
	 * watchdog resets the phone; the block is only touched from the bring-up
	 * commands and from a real job.
	 */
	dev_info(dev, "window 0x%x..0x%x mapped, no probe-time register access\n",
		 VENC_PHYS_BASE, VENC_PHYS_BASE + VENC_MAP_SIZE);

	ret = mtk_venc_alloc_work(v);
	if (ret)
		goto err_pm;

	mtk_venc_debugfs_init(v);

	ret = mtk_venc_register_device(v);
	if (ret)
		goto err_work;

	dev_info(dev, "ready: /dev/video%d, NV12 -> H.264, %u bytes of RCPU microcode\n",
		 v->vdev.num, MTK_VENC_RCPU_SIZE);

	return 0;

err_work:
	debugfs_remove_recursive(v->debugfs);
	mtk_venc_free_work(v);
err_pm:
	pm_runtime_disable(dev);
	return ret;
}

static void mtk_venc_remove(struct platform_device *pdev)
{
	struct mtk_venc *v = platform_get_drvdata(pdev);

	if (!v)
		return;

	if (v->larb_base)
		iounmap(v->larb_base);
	if (v->cg_base)
		iounmap(v->cg_base);

	if (video_is_registered(&v->vdev)) {
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
		media_device_unregister(&v->mdev);
		if (v->mc_registered)
			v4l2_m2m_unregister_media_controller(v->m2m_dev);
		v->mc_registered = false;
#endif
		video_unregister_device(&v->vdev);
		v4l2_m2m_release(v->m2m_dev);
		v4l2_device_unregister(&v->v4l2_dev);
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
		media_device_cleanup(&v->mdev);
#endif
	}

	mtk_venc_power_off(v);
	mtk_venc_free_work(v);
	venc_dma_free(v->dev, v->frame_cap, v->cur_cpu, v->cur_dma,
		      v->cur_page);
	venc_dma_free(v->dev, v->frame_cap, v->ref_cpu, v->ref_dma,
		      v->ref_page);
	venc_dma_free(v->dev, v->bs_size, v->bs_cpu, v->bs_dma, v->bs_page);
	kfree(v->slice_cpu);
	if (v->larb_dev)
		put_device(v->larb_dev);

	debugfs_remove_recursive(v->debugfs);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_venc_mt673x_of_match[] = {
	{ .compatible = "mediatek,mt6737-venc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_venc_mt673x_of_match);

static struct platform_driver mtk_venc_mt673x_driver = {
	.probe	= mtk_venc_probe,
	.remove	= mtk_venc_remove,
	.driver	= {
		.name		= "mtk-venc-mt673x",
		.of_match_table	= mtk_venc_mt673x_of_match,
	},
};
module_platform_driver(mtk_venc_mt673x_driver);

MODULE_DESCRIPTION("MediaTek MT6737/MT6735 VENC H.264 encoder");
MODULE_LICENSE("GPL");
