// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6735 VDEC / VENC -- milestone 2b: V4L2 mem2mem plumbing.
 *
 * What works now:
 *   - the VDEC register window is claimed and readable (milestone 2a),
 *   - a V4L2 mem2mem video device with the normative decoder format pair:
 *     OUTPUT = H.264 bitstream, CAPTURE = NV12,
 *   - buffers are allocated through vb2-dma-contig (IOMMU/CMA backed), which is
 *     what the hardware will need once the register program lands,
 *   - QUERYCAP / ENUM_FMT / G_FMT / TRY_FMT / S_FMT / REQBUFS / QBUF / STREAMON
 *     are handled, so the interface can be exercised end to end.
 *
 * What does NOT work yet: the hardware job itself.  mtk_vdec_device_run()
 * deliberately completes both buffers with VB2_BUF_STATE_ERROR instead of
 * pretending to decode -- the register program (bitstream address, SPS/PPS
 * derived fields, reference lists) is still being recovered from the vendor
 * userspace driver, see notes/round101-vdec-register-map.md.
 *
 * Deliberately absent: the interrupt.  k195 requested SPI 179 (level low) and
 * the board stopped responding; the VDEC line is level triggered and we only
 * know how to ack MISC+0xa4, not how to mask the source.  It comes back when
 * the enable/mask semantics are recovered from libvcodecdrv.so.
 *
 * R102-SYSCON-FETCH: vdecsys syscon writes, vendor ResetHW and the VLD barrel-shifter
 * setup are implemented; the debugfs "fetch" trigger reads a queued bitstream
 * through the VLD front end without starting a picture.
 *
 * R103-DECSTART: the first picture program (subset of the vendor DecStart
 * sequence) is implemented and can be fired from debugfs "decode".
 *
 * Why a separate driver at all: mainline mtk-vcodec drives MT8173/MT8183 via
 * VPU/SCP firmware and requires "mediatek,vpu"/"mediatek,scp" in DT, neither of
 * which exists on MT6735.  The vendor kernel for this SoC only does
 * power/clock/IRQ and maps the register page to userspace (vcodec_mmap():
 * PA 0x16000000+0x29000), so the register program has to be rebuilt in kernel
 * space from the vendor userspace sequences.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <media/media-device.h>
#include <media/media-request.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#include "mtk-vdec-mt6735-regs.h"

/*
 * R142: the DPB/reference path is on by default.
 *
 * These two parameters exist so a boot can A/B the path without a rebuild, which
 * is how it was brought up:
 *   insmod mtk-vcodec-mt6735.ko dpb=0        - IDR-only, exactly the k258 path
 *   insmod mtk-vcodec-mt6735.ko dpb_copy=0   - hardware writes the slot directly
 * The validated default is `dpb=1 dpb_copy=1`: block-mode slot pool created
 * lazily after the first picture, references published by copying the proven
 * scratch picture into the slot.
 */
static bool dpb_enable = true;
module_param_named(dpb, dpb_enable, bool, 0644);
MODULE_PARM_DESC(dpb, "enable the DPB/reference path for P/B pictures");
static bool dpb_copy_enable = true;
module_param_named(dpb_copy, dpb_copy_enable, bool, 0644);
MODULE_PARM_DESC(dpb_copy,
		 "publish references by copying the scratch picture instead of decoding into a slot");

#define VCODEC_ID_REGS		4

#define MTK_VDEC_DRIVER_NAME	"mtk-vdec-mt673x"
#define MTK_VDEC_DEFAULT_W	1280
#define MTK_VDEC_DEFAULT_H	720
#define MTK_VDEC_MAX_W		1920
#define MTK_VDEC_MAX_H		1088
#define MTK_VDEC_MAX_FRAME	SZ_2M
/*
 * R126: contiguous-buffer budget.  1080p NV12 is 3.1 MB, so a handful of
 * capture buffers already costs tens of MB of physically contiguous memory;
 * asking for VIDEO_MAX_FRAME (32) cannot succeed on this board.
 */
#define MTK_VDEC_MAX_BUFS	6

/*
 * R133: DPB pool.  The MC block writes and reads the 32x32 super-block layout,
 * so a reference picture can only live in a block-mode buffer.  Four slots is
 * the useful compromise on a 2 GB board: 1080p block-mode is ~3.2 MB per slot,
 * and a live P-frame stream in the tests needs two (current + one reference).
 * Allocation is best-effort - if only one slot fits, the driver keeps decoding
 * IDR-only streams exactly as before.
 */
/*
 * R135: DPB pool - and it is OPT-IN (tune[13] bit0).
 *
 * The first image that always allocated four 1080p block-mode slots (k260,
 * ~12.8 MB of contiguous DMA) hung the board during the plain six-stream IDR
 * regression, with the interrupt path disabled.  That points at the coherent
 * DMA zone: this board has already been seen failing 1.4/2 MB coherent
 * allocations under load, and starving it starves the display and USB DMA as
 * well.  Two slots (a current picture plus one reference, 6.4 MB at 1080p) and
 * an explicit knob keep the proven IDR path untouched until the P-frame
 * register program is validated - starting with a 320x240 stream whose slots
 * cost 115 KB each.
 */
/*
 * R138: the pool grew to four slots, but the *byte budget* is what actually
 * bounds it.  dpbres' register audit settled the two questions that made the
 * old two-slot limit look necessary:
 *
 *   - the MC/AVCVLD/AVCMV reference tables are indexed by reference-list
 *     position and the frame-reference hard limit is 16 (AVCMV P area is only
 *     16 x 8 bytes), so nothing about the hardware wants more than 16;
 *   - there is no "reference count" register at all (the counts live in
 *     AVCVLD+0x88 bits 17:13 / +0x98 bits 24:20 / +0x94), which the driver
 *     already programs.
 *
 * What the pool must still respect is the coherent-DMA zone: at 1080p a slot
 * is ~3.0 MB, so 3 slots fit the 10 MB budget and a fourth is only granted to
 * small pictures (320x240 slots cost 115 KB).  The budget is checked per slot
 * so a failed allocation just means fewer slots, never a failed job.
 */
#define MTK_VDEC_MAX_SLOTS	4
/*
 * R146: 16 MB, because the devicetree now reserves a 96 MB CMA region: a
 * 1080p slot is 3.1 MB and a two-reference stream needs four of them
 * (12.5 MB), which the old 10 MB budget could never grant.
 */
#define MTK_VDEC_SLOT_BUDGET	(16u * 1024 * 1024)	/* bytes, min 2 slots */
#define MTK_VDEC_MAX_REFS	V4L2_H264_REF_LIST_LEN	/* 32 */

struct mtk_vdec_slot {
	void		*cpu;
	dma_addr_t	dma;
	size_t		size;
	u64		ts;		/* capture-buffer timestamp it holds */
	u32		pic_num;	/* frame_num of the picture in it */
	bool		valid;
	bool		long_term;
};

struct mtk_vdec;

struct mtk_vdec_fmt {
	u32	fourcc;
	u32	type;
};

/*
 * Stateless decoding: user space parses the stream and passes SPS/PPS/slice
 * parameters through the V4L2 stateless H.264 controls, so the coded format is
 * H264_SLICE (annex-B start codes are still expected inside the buffer).
 */
static const struct mtk_vdec_fmt mtk_vdec_formats[] = {
	{ V4L2_PIX_FMT_H264_SLICE, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE },
	{ V4L2_PIX_FMT_NV12, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE },
};

struct mtk_vdec_ctx {
	struct v4l2_fh		fh;
	struct v4l2_m2m_ctx	*m2m_ctx;
	struct mtk_vdec		*vdec;
	struct v4l2_pix_format_mplane out_fmt;	/* H.264 slice bitstream */
	struct v4l2_pix_format_mplane cap_fmt;	/* NV12 */
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl	*ctrl_sps;
	struct v4l2_ctrl	*ctrl_pps;
	struct v4l2_ctrl	*ctrl_dpb;
	struct v4l2_ctrl	*ctrl_slice;
	unsigned int		jobs;		/* jobs run, for trace limiting */
};

struct mtk_vdec {
	struct device		*dev;
	void __iomem		*base;
	struct clk		*clk;
	struct clk		*clk_larb;	/* vdecsys SMI_LARB1 gate */
	struct device		*larb_dev;	/* smi_larb1, kept runtime-on */

	struct v4l2_device	v4l2_dev;
	struct video_device	vdev;
	struct v4l2_m2m_dev	*m2m_dev;
	/*
	 * R127: a stateless decoder has to be reachable from a media device.
	 * v4l2-compliance derives that from /sys/dev/char/81:N/device/mediaK, and
	 * the kernel only creates a mediaK node when a media_device wraps this
	 * video node.  v4l2-dev.c deliberately does not register an entity for
	 * VFL_DIR_M2M, so v4l2_m2m_register_media_controller() does it instead -
	 * same construction as the in-tree MTK VPU decoder.
	 */
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	struct media_device	mdev;
#endif
	struct mutex		lock;		/* serialise the device node */
	/*
	 * R143: which context owns the engine.
	 *
	 * Every decode-time register and buffer address (dst_vaddr, cur_slot,
	 * ref_dma[], bs_dma, the scratch pool) lives in this one struct, so two
	 * *streaming* contexts would write the same hardware state - that is what
	 * killed k263.  But V4L2 expects `open()` to succeed more than once
	 * (`v4l2-compliance` fails "second /dev/video0 open" otherwise, and that
	 * single failure cascades into the buffer tests), so opens are unlimited
	 * and the second context is refused at STREAMON instead, where it cannot
	 * corrupt anything.
	 */
	struct mtk_vdec_ctx	*engine_ctx;	/* streaming owner, or NULL */
	/*
	 * R143: a *separate* mutex for the ownership flag.
	 *
	 * vdec->lock is handed to video_device::lock, so the V4L2 core already
	 * holds it while it calls start_streaming()/release() - taking it again
	 * there deadlocks the task in D state (observed: a compliance run stuck in
	 * mtk_vdec_start_streaming+0x2c).
	 */
	struct mutex		engine_lock;
	struct dentry		*debugfs;
	struct regmap		*syscon;	/* vdecsys @0x16000000 */
	/*
	 * R114: this driver binds two DT nodes.  Only the VDEC one
	 * (0x16020000, 0x9000) can use the VDEC_* register helpers: they are
	 * expressed in the vendor's block notation and VDEC_ADDR() subtracts
	 * 0x20000, so running them against the VENC window (0x17002000, 0x1000)
	 * produces an out-of-mapping access - a bus abort during probe, which is
	 * exactly the "black screen with backlight, Linux never boots" hang.
	 */
	bool			is_vdec;
	resource_size_t		win_size;	/* bytes actually ioremapped */
	dma_addr_t		bs_dma;		/* bitstream as seen by the hardware */
	u32			bs_size;
	dma_addr_t		bs_base;	/* bitstream ring base (MC+0xa24) */
	/*
	 * R116: the two "wrapper" work buffers.  MC+0xa20 (RW_MC_VLD_WRAPPER) and
	 * MC+0xa24 (RW_MC_PP_WRAPPER) are *dram addresses of scratch areas*, not
	 * bitstream pointers: the vendor HAL programs them from
	 * u4VLDWrapperWrok / u4PPWrapperWrok, the VLD front end writes its per-MB
	 * decode info there and the MC block reads it back.  Stock Android on this
	 * phone uses 0x04900000 (PP) and 0x04a00000 (VLD) with the bitstream at
	 * 0x04b00000, i.e. 1 MiB each.  Programming them with bitstream addresses
	 * (the pre-R116 code) left the MC with nothing to consume - the picture
	 * never finished and AVCVLD reported only NO_NEXT_START_CODE.
	 */
	void			*vldwr_cpu;
	dma_addr_t		vldwr_dma;
	size_t			vldwr_size;
	void			*ppwr_cpu;
	dma_addr_t		ppwr_dma;
	size_t			ppwr_size;
	dma_addr_t		dst_dma;	/* frame buffer as seen by the hardware */
	void			*dst_vaddr;
	size_t			dst_size;	/* its size, for the dma_sync calls */
	/*
	 * R148: the geometry the *client* asked for in S_FMT(CAPTURE).
	 *
	 * The hardware always produces a macroblock-aligned picture (a 1080-line
	 * stream comes out as 1088), and the stateless UAPI has nowhere to put
	 * H.264 frame cropping - struct v4l2_ctrl_h264_sps ends at
	 * pic_height_in_map_units and flags.  So the visible size can only come
	 * from user space, and the de-tile publishes exactly that geometry
	 * (tightly packed, chroma right after the visible luma rows) instead of
	 * the padded one.  That is what makes a 1920x1080 stream a real
	 * 1920x1080 NV12 buffer.
	 */
	u32			dst_w;
	u32			dst_h;
	/*
	 * R125: the MC block writes macroblock-interleaved ("block mode")
	 * output - 32x32-luma super-blocks in super-block raster order, and
	 * inside a super-block the four macroblocks in TL, BL, TR, BR order,
	 * each a plain 16-row x 16-byte (luma) / 8-row x 16-byte interleaved
	 * U/V (chroma) raster.  A V4L2 capture buffer must hold ordinary raster
	 * NV12, so when the picture size is 32-aligned the decoder writes into
	 * this scratch buffer and the driver copies it out de-tiled.
	 */
	void			*blk_cpu;
	dma_addr_t		blk_dma;
	size_t			blk_size;
	bool			detile;
	/*
	 * Driver-owned coherent bounce buffers.  The m2m buffers come from
	 * vb2-dma-contig (possibly write-combined, and at whatever address the
	 * DMA allocator picked); the vendor userspace path always hands the VDEC
	 * *uncached* allocations from its own ion heap.  Bouncing through
	 * dma_alloc_coherent() removes both the coherency and the placement
	 * variables from the experiment.
	 */
	void			*bs_coh_cpu;
	dma_addr_t		bs_coh_dma;
	size_t			bs_coh_size;
	void			*fb_coh_cpu;
	dma_addr_t		fb_coh_dma;
	size_t			fb_coh_size;
	void			*mv_cpu;	/* motion-vector working buffer A */
	dma_addr_t		mv_dma;
	void			*mv_cpu2;	/* motion-vector working buffer B */
	dma_addr_t		mv_dma2;
	size_t			mv_size;
	/*
	 * R108: the "pred read" working buffer (VLDTOP+0x28 / AVCVLD+0x244).
	 * Stock Android has VLDTOP+0x28 = 0x03300000 while it decodes; the vendor
	 * HAL sizes it as mb_width * 5 * 16 bytes for a non-MBAFF CAVLC frame, so
	 * 16 KiB is plenty for 1080p.
	 */
	void			*pred_cpu;
	dma_addr_t		pred_dma;
	size_t			pred_size;
	u32			pic_w;
	u32			pic_h;
	u32			pic_profile;
	/*
	 * Reference picture bookkeeping: the MC block keeps the luma addresses
	 * of the three reference frames (MC+0x3dc/0x45c/0x4dc), and a P picture
	 * must see the previous one there.  R102 ground truth from stock Android
	 * shows all three holding the *current* frame for an IDR.
	 */
	dma_addr_t		ref_y[3];
	/*
	 * R133: DPB.  The MC block reads references in the same 32x32
	 * super-block layout it writes, so a V4L2 capture buffer (raster NV12)
	 * can never be a reference: every picture is decoded into one of these
	 * block-mode slots and the slot is de-tiled into the capture buffer
	 * afterwards.  A P picture programs MC+0x3dc+4i with the slot address of
	 * the picture its slice header names.
	 */
	struct mtk_vdec_slot	slots[MTK_VDEC_MAX_SLOTS];
	int			n_slots;
	u32			slot_w, slot_h;	/* picture size the slots were made for */
	int			cur_slot;	/* decode target of this picture, -1 none */
	u64			cur_ts;		/* capture-buffer timestamp of it */
	/* per-picture reference table (P pictures), filled from the controls */
	int			n_refs;
	dma_addr_t		ref_dma[MTK_VDEC_MAX_REFS];
	u32			ref_slot[MTK_VDEC_MAX_REFS];
	u32			ref_picnum[MTK_VDEC_MAX_REFS];
	u32			ref_longterm[MTK_VDEC_MAX_REFS];
	u32			poc;		/* picture order count of this picture */
	bool			use_dpb;	/* R135: slots/refs in use this picture */
	bool			dpb_enable;	/* R142: module parameter snapshot */
	bool			dpb_copy_enable;/* R142: module parameter snapshot */
	/*
	 * R139: "scratch -> slot copy" mode (tune[13] bit1).
	 *
	 * The first DPB image killed the board before it printed a single
	 * decstart line, i.e. at or before the job's first register program.
	 * The only thing that path does differently from the byte-exact IDR path
	 * is making the MC block *write* its block-mode output into a freshly
	 * allocated slot.  So this mode keeps the hardware on the proven scratch
	 * buffer and fills the slot with a CPU memcpy afterwards: only P pictures
	 * then make the hardware *read* a slot as a reference, which separates
	 * "write into a slot" from "read a slot" as the failure cause.
	 */
	bool			dpb_copy;
	bool			slots_prealloc;	/* pool exists, so no DMA alloc in a job */
	u32			par_88, par_68, par_90, par_94, par_98, par_9c;
	u32			par_a0, par_a4;
	u32			par_8c;		/* AVCVLD+0x8c[12:0] = first_mb_in_slice */
	/*
	 * R126: number of bits the entropy decoder has to skip before slice_data()
	 * starts, counted from the first bit of the window the VLD engine parks on
	 * (i.e. 24 start-code bits + the slice NAL from its header byte on).
	 * Comes from V4L2_CID_STATELESS_H264_SLICE_PARAMS::header_bit_size; the
	 * old hand-measured tune[3] path is kept as a fallback for A/B tests.
	 */
	u32			hdr_bits;
	bool			pic_idr;	/* current picture is an IDR */
	/*
	 * R128: picture-done interrupt.  The DT node already carries
	 * interrupts = <GIC_SPI 179 IRQ_TYPE_LEVEL_LOW>; the vendor kernel ISR
	 * gates on MISC+0xa4 bit16 (VDEC_DEC_DONE) and acknowledges through the
	 * very same register.  The line is kept disabled whenever no picture is
	 * in flight (IRQF_NO_AUTOEN) because the video domain is clock-gated
	 * between jobs: a level-triggered line stays asserted, and reading a
	 * gated register block hangs the AXI interconnect (the "black screen,
	 * no Linux" warm-boot failure).
	 */
	int			irq;
	bool			irq_enabled;
	unsigned int		irq_misses;	/* jobs that timed out on the line */
	/*
	 * R131/R132: per-picture interrupt bookkeeping.  The line is used by
	 * default since the seven-stream run completed byte-exact with exactly
	 * one DEC_DONE per picture; tune[12] bit1 forces the register poll back
	 * without a rebuild, and the storm guard masks a stuck level line by
	 * itself.
	 */
	u32			irq_events;	/* ISR entries for the current picture */
	bool			irq_done;	/* DEC_DONE seen for the current picture */
	bool			irq_storm;	/* line masked by the storm guard */
	struct completion	pic_done;
	atomic_t		irq_count;
	u32			irq_status;	/* MISC+0xa4 as the ISR saw it */
	/* live knobs, settable through debugfs "tune" (index 0..15) */
	u32			tune[16];
};

/* ------------------------------------------------------------------ power */

/* defined below; power_off() needs them to quiesce the block */
static u32 vdec_read(struct mtk_vdec *vdec, u32 blk, u32 off);
static void vdec_write(struct mtk_vdec *vdec, u32 blk, u32 off, u32 val);
static int mtk_vdec_hw_break(struct mtk_vdec *vdec);
static void mtk_vdec_dump_table(struct mtk_vdec *vdec, const char *tag);

static int mtk_vcodec_power_on(struct mtk_vdec *vdec)
{
	int ret;

	ret = pm_runtime_resume_and_get(vdec->dev);
	if (ret)
		return ret;

	/*
	 * The VDEC master port goes through SMI_LARB1 (0x16010000).  Two things
	 * have to be true for its reads/writes to complete: the
	 * CLK_VDEC_SMI_LARB1 gate must run (owned by the mtk-smi larb driver,
	 * which is runtime-PM driven in this tree) and that larb must be
	 * resumed.  On this board the larb sits *suspended* unless somebody asks
	 * for it, and with the gate off the VDEC's reads never complete -- the
	 * bit-shift engine cannot even find a start code.  Hold both while the
	 * codec is powered.
	 */
	if (vdec->larb_dev)
		pm_runtime_get_sync(vdec->larb_dev);

	ret = clk_prepare_enable(vdec->clk);
	if (ret) {
		if (vdec->larb_dev)
			pm_runtime_put(vdec->larb_dev);
		pm_runtime_put(vdec->dev);
		return ret;
	}

	ret = clk_prepare_enable(vdec->clk_larb);
	if (ret) {
		clk_disable_unprepare(vdec->clk);
		if (vdec->larb_dev)
			pm_runtime_put(vdec->larb_dev);
		pm_runtime_put(vdec->dev);
		return ret;
	}

	return 0;
}

static void mtk_vcodec_power_off(struct mtk_vdec *vdec)
{
	/*
	 * R128: the picture-done line has to be off before the domain is
	 * clock-gated.  A level-triggered line that is still asserted would keep
	 * the GIC firing, and the handler's register read with the clocks off
	 * hangs the AXI interconnect.  decstart() disarms in its normal path;
	 * this is the safety net for every other caller (debugfs, failed job).
	 */
	if (vdec->irq_enabled) {
		disable_irq(vdec->irq);
		vdec->irq_enabled = false;
	}
	/*
	 * R112: quiesce the block before the clocks go away.  The VDEC is an AXI
	 * master; if a picture program is still in flight when the domain is
	 * clock-gated, the interconnect can stay locked and the *next* warm boot
	 * (fastboot boot after a reboot, which does not power-cycle the SoC) hits
	 * a hung bus and the SPM watchdog resets the phone - the "black screen,
	 * no Linux" symptom.  Force the hardware break and reset the VLD front
	 * end while the block is still accessible.
	 */
	/*
	 * R114: only quiesce when this device really maps the VDEC window.  The
	 * VENC node shares this struct, and VLD_SW_RESET would land at
	 * 0x17003108 - 0x1108 past the end of its 0x1000 mapping.
	 */
	if (vdec->base && vdec->is_vdec &&
	    VDEC_ADDR(VDEC_BLK_VLD, VDEC_VLD_SW_RESET) + 4 <= vdec->win_size) {
		mtk_vdec_hw_break(vdec);
		vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x101);
		vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x0);
	}

	clk_disable_unprepare(vdec->clk);
	clk_disable_unprepare(vdec->clk_larb);
	if (vdec->larb_dev)
		pm_runtime_put(vdec->larb_dev);
	pm_runtime_put(vdec->dev);
}

static u32 vdec_read(struct mtk_vdec *vdec, u32 blk, u32 off)
{
	return readl(vdec->base + VDEC_ADDR(blk, off));
}

/*
 * Write one register and make sure it has landed before the next one: the
 * vendor userspace HAL does exactly this (writel + dsb sy) for every access, and
 * the VDEC state machine is sensitive to posted writes being reordered.
 */
static void vdec_write(struct mtk_vdec *vdec, u32 blk, u32 off, u32 val)
{
	writel(val, vdec->base + VDEC_ADDR(blk, off));
	/* barrier, not a delay: keep the ordering the vendor HAL relies on */
	wmb();
}

#define MTK_VDEC_POLL_TRIES	200	/* 200 * 100 us = 20 ms */
#define MTK_VDEC_POLL_US	100
/*
 * R128: budget for one picture.  On this SoC a 1080p H.264 picture completes in
 * single-digit milliseconds (measured through the status register), so 500 ms
 * only trips on a genuinely wedged engine - and a wedged VDEC must not hold the
 * m2m worker forever.
 */
#define MTK_VDEC_DONE_TIMEOUT_MS 500

/*
 * R131: interrupt-injection limits.  Four events per picture is already more
 * than a healthy decoder produces (one DEC_DONE); anything beyond that is a
 * stuck level line, and the line must be masked before it starves the box.
 */
#define MTK_VDEC_IRQ_LOG_EVENTS	4
#define MTK_VDEC_IRQ_MAX_EVENTS	16

static int mtk_vdec_wait_bits(struct mtk_vdec *vdec, u32 blk, u32 off,
			      u32 mask, u32 want, unsigned int tries)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < tries; i++) {
		val = vdec_read(vdec, blk, off);
		if ((val & mask) == want)
			return 0;
		udelay(MTK_VDEC_POLL_US);
	}

	return -ETIMEDOUT;
}

/*
 * Forced hardware break plus software reset, the same order the vendor kernel
 * uses (mtk_vdec_hw_break() in the per-SoC mtk_vcodec_dec_pm.c): request the
 * break, wait for "break done", then pulse VLD+0x108.
 */
static int mtk_vdec_hw_break(struct mtk_vdec *vdec)
{
	int ret;

	vdec_write(vdec, VDEC_BLK_MISC, VDEC_HW_BREAK,
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_HW_BREAK) |
		   VDEC_HW_BREAK_TRIGGER);

	ret = mtk_vdec_wait_bits(vdec, VDEC_BLK_MISC, VDEC_HW_BREAK_STATUS,
				 VDEC_HW_BREAK_DONE, VDEC_HW_BREAK_DONE,
				 MTK_VDEC_POLL_TRIES);

	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x1);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x0);

	return ret;
}

/*
 * Acknowledge a decoder interrupt: OR the pair (CFG, CLR) and then drop CLR
 * again, exactly as the vendor ISR does (MISC+0xa4, |= 0x11 then &= ~0x10).
 */
static void mtk_vdec_ack(struct mtk_vdec *vdec)
{
	u32 val;

	val = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG,
		   val | VDEC_IRQ_CFG | VDEC_IRQ_CLR);
	val = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG, val & ~VDEC_IRQ_CLR);
}

/*
 * R128/R131: picture-done interrupt handler.
 *
 * MISC+0xa4 is both the decoder status and the acknowledge register: bit16
 * (DEC_DONE) is the vendor ISR's completion gate, bits 0/4 are the two-step
 * acknowledge - the acknowledge therefore runs unconditionally so the
 * level-triggered line deasserts on every path.
 *
 * R131 hardening after the first on-hardware test wedged the kernel:
 *   * the number of events per picture is capped; on overflow the line is
 *     masked from the handler itself (disable_irq_nosync) and the job falls
 *     back to the register poll that is already running behind the completion
 *     wait.  A storm can therefore cost a warning, not the box;
 *   * the first few statuses of every picture are logged so the reason a
 *     level line stays asserted is visible in dmesg.
 */
static irqreturn_t mtk_vdec_isr(int irq, void *data)
{
	struct mtk_vdec *vdec = data;
	u32 status;

	if (!vdec->is_vdec)
		return IRQ_NONE;

	status = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
	vdec->irq_status = status;
	mtk_vdec_ack(vdec);

	vdec->irq_events++;
	if (vdec->irq_events <= MTK_VDEC_IRQ_LOG_EVENTS)
		dev_info(vdec->dev, "irq: event %u status 0x%08x\n",
			 vdec->irq_events, status);

	if (vdec->irq_events > MTK_VDEC_IRQ_MAX_EVENTS) {
		if (vdec->irq_enabled) {
			disable_irq_nosync(vdec->irq);
			vdec->irq_enabled = false;
			vdec->irq_storm = true;
		}
		return IRQ_HANDLED;
	}

	if (!(status & VDEC_DEC_DONE)) {
		dev_dbg_ratelimited(vdec->dev, "irq: status 0x%08x without dec_done\n",
				    status);
		return IRQ_HANDLED;
	}

	vdec->irq_done = true;
	atomic_inc(&vdec->irq_count);
	complete(&vdec->pic_done);

	return IRQ_HANDLED;
}

/* -------------------------------------------------------------- debugfs -- */

static int mtk_vcodec_summary_show(struct seq_file *s, void *unused)
{
	struct mtk_vdec *vdec = s->private;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	seq_printf(s, "window 0x%05x..0x%05x (%u bytes)\n",
		   VDEC_MAP_BASE, VDEC_MAP_BASE + VDEC_MAP_SIZE, VDEC_MAP_SIZE);

	seq_printf(s, "misc  [0x%05x]\n", VDEC_BLK_MISC);
	seq_printf(s, "  +0x00 = 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0000));
	seq_printf(s, "  +0x04 = 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0004));
	seq_printf(s, "  +0xa4 = 0x%08x (dec-done status)\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_00A4));
	seq_printf(s, "  +0x100 = 0x%08x (hw break trigger)\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0100));
	seq_printf(s, "  +0x104 = 0x%08x (hw break status)\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0104));

	seq_printf(s, "vld   [0x%05x] +0x108 = 0x%08x (software reset)\n",
		   VDEC_BLK_VLD,
		   vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_0108));

	mtk_vcodec_power_off(vdec);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_vcodec_summary);

static int mtk_vcodec_regs_show(struct seq_file *s, void *unused)
{
	struct mtk_vdec *vdec = s->private;
	unsigned int off;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	for (off = 0; off < VDEC_MAP_SIZE; off += 16)
		seq_printf(s, "%05x: %08x %08x %08x %08x\n",
			   off + VDEC_MAP_BASE,
			   readl(vdec->base + off + 0x0),
			   readl(vdec->base + off + 0x4),
			   readl(vdec->base + off + 0x8),
			   readl(vdec->base + off + 0xc));

	mtk_vcodec_power_off(vdec);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_vcodec_regs);

static int mtk_vcodec_nonzero_show(struct seq_file *s, void *unused)
{
	struct mtk_vdec *vdec = s->private;
	unsigned int off, n = 0;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	for (off = 0; off < VDEC_MAP_SIZE; off += 4) {
		u32 val = readl(vdec->base + off);

		if (!val)
			continue;
		seq_printf(s, "%05x: %08x\n", off + VDEC_MAP_BASE, val);
		n++;
	}
	seq_printf(s, "# %u non-zero words\n", n);

	mtk_vcodec_power_off(vdec);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_vcodec_nonzero);

/*
 * Vendor software reset (H264_HAL_ResetHW / mtk_vdec_hw_break):
 *   writel(0x1, vld + 0x108);  writel(0x0, vld + 0x108);
 * Triggered by writing "1" to this file.
 */
static ssize_t mtk_vcodec_soft_reset_write(struct file *file,
					   const char __user *ubuf,
					   size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	void __iomem *reset = vdec->base + VDEC_ADDR(VDEC_BLK_VLD,
						     VDEC_VLD_0108);
	u32 before, during, after;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	before = readl(reset);
	writel(0x1, reset);
	/* let the reset request reach the block before reading it back */
	wmb();
	during = readl(reset);
	udelay(10);
	writel(0x0, reset);
	/* same here: the clear must land before the final read */
	wmb();
	after = readl(reset);

	dev_info(vdec->dev,
		 "soft reset: vld+0x108 before=0x%08x while-set=0x%08x after=0x%08x, misc+0x0=0x%08x misc+0xa4=0x%08x\n",
		 before, during, after,
		 vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0000),
		 vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_00A4));

	mtk_vcodec_power_off(vdec);

	return len;
}

/*
 * Safe bring-up probe: power the block, request a hardware break, wait for the
 * engine to report idle, acknowledge a pending interrupt and dump the handshake
 * registers.  It never starts a picture, so it cannot wedge the engine; it only
 * exercises the handshakes the real per-picture program depends on.
 */
static ssize_t mtk_vcodec_bringup_write(struct file *file,
					const char __user *ubuf,
					size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	u32 a4_before, a4_after, f4_before, f4_after, brk_status;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	a4_before = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
	f4_before = vdec_read(vdec, VDEC_BLK_VLD, 0x00f4);

	ret = mtk_vdec_hw_break(vdec);
	brk_status = vdec_read(vdec, VDEC_BLK_MISC, VDEC_HW_BREAK_STATUS);
	f4_after = vdec_read(vdec, VDEC_BLK_VLD, 0x00f4);

	mtk_vdec_ack(vdec);
	a4_after = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);

	dev_info(vdec->dev,
		 "bringup: misc+0xa4 0x%08x -> 0x%08x, vld+0xf4 0x%08x -> 0x%08x, break_status 0x%08x (break wait %d)\n",
		 a4_before, a4_after, f4_before, f4_after, brk_status, ret);

	mtk_vcodec_power_off(vdec);

	return len;
}

/* ---- vdecsys (0x16000000, first 4 KiB) ------------------------------- */

static void mtk_vdec_sys_write(struct mtk_vdec *vdec, u32 off, u32 val)
{
	if (!vdec->syscon)
		return;

	/*
	 * Only set the requested bits: VDEC_SYS+0x00 reads 0x111 on a running
	 * system (bits 0/4/8), and the vendor HAL's plain "write 1" would clear
	 * the upper two.  We only ever pass 0x1 here, i.e. "assert".
	 */
	regmap_update_bits(vdec->syscon, off, val, val);
}

static u32 mtk_vdec_sys_read(struct mtk_vdec *vdec, u32 off)
{
	u32 val = 0;

	if (vdec->syscon)
		regmap_read(vdec->syscon, off, &val);

	return val;
}

/*
 * Vendor reset (H264_HAL_ResetHW, 21 accesses).  The accesses to MISC+0x000
 * (a masked OR whose mask is not recovered) and MISC+0x0c8/0x0cc (per-codec
 * literals) are left out on purpose; everything else is written in the vendor
 * order.  SYS+0x000/0x18 live in the vdecsys syscon, so they go through its
 * regmap.
 */
static void mtk_vdec_reset_hw(struct mtk_vdec *vdec)
{
	u32 val;

	vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_00F4);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x101);
	vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_00F4);

	mtk_vdec_sys_write(vdec, VDEC_SYS_0000, 0x1);

	val = vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_00F4);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00F4, val & ~0x1);

	mtk_vdec_sys_write(vdec, VDEC_SYS_0000, 0x1);

	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0084, 0x2);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0178, 0x60);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0160, 0x0065ff10);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00F4, 0x0);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0084, 0x2);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x0);

	mtk_vdec_sys_write(vdec, VDEC_SYS_0018, 0x1);

	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00EC, 0x1);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0004, 0x10);

	/* R106: the ResetHW accesses that were still missing */
	val = vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0000);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0000,
		   (val & 0xff400000) | VDEC_MISC_0000_OR);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00C8, 0x1f7);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00CC, 0x53220180);
}

/*
 * R106: one-line dump of everything that decides whether the VLD front end can
 * see the bitstream.  The point is to catch a truncated window register (the
 * vendor only ever programmed sub-128 MiB M4U addresses there) or a barrel
 * state that never moved past reset.
 */
static void mtk_vdec_dump_win(struct mtk_vdec *vdec, const char *tag)
{
	dev_info(vdec->dev,
		 "%s: vld b0=%08x b4=%08x b8=%08x 110=%08x 108=%08x c0=%08x 8c=%08x cc=%08x e8=%08x f4=%08x\n",
		 tag,
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00b0),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00b4),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00b8),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0110),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0108),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00c0),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x008c),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00cc),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00e8),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00f4));
	dev_info(vdec->dev,
		 "%s: avc 84=%08x 88=%08x 2c8=%08x 2d8=%08x 278=%08x | mc+24=%08x vldtop+54=%08x\n",
		 tag,
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0088),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x02c8),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x02d8),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278),
		 vdec_read(vdec, VDEC_BLK_MC, 0x0024),
		 vdec_read(vdec, VDEC_BLK_VLDTOP, 0x0054));
}

#define VDEC_BARREL_WINDOW	0x40000

/*
 * VLD bitstream window: H264_HAL_InitH264BarrelShift followed by
 * H264_HAL_InitH264BarrelShifterAlign.  VSTART/VEND are in 64-byte units and
 * the vendor adds 0x100 bytes of look-ahead to the end address; VLD+0x0b0 and
 * +0x110 carry the raw start/end.  Both wrappers are written twice on purpose,
 * that is what the vendor code does.
 */
static void mtk_vdec_barrel(struct mtk_vdec *vdec, dma_addr_t bs_dma,
			    u32 bs_size)
{
	u32 start = lower_32_bits(bs_dma);
	u32 end = start + bs_size + 0x100;
	u32 pred = lower_32_bits(vdec->pred_dma);
	u32 wptr = lower_32_bits(vdec->vldwr_dma);
	unsigned int i;
	u32 v;
	int fetch_ok = 0, f4_ok = 0, vbar_ok = 0;

	vdec_write(vdec, VDEC_BLK_MC, 0x0024, 6);
	vdec_write(vdec, VDEC_BLK_VLDTOP, 0x0054,
		   vdec_read(vdec, VDEC_BLK_VLDTOP, 0x0054) | 0x1);
	/*
	 * R117: vendor fgInitH264BarrelShift1() starts with
	 * RW_VLD_RDY_SWTICH (VLD+0xc0) = READY_TO_RISC_1 (1 << 18).
	 */
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_00C0, 1 << 18);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084, 0xae00e007);
	/* R108: pred-read working buffer (stock Android: VLDTOP+0x28 = 0x3300000) */
	vdec_write(vdec, VDEC_BLK_VLDTOP, 0x0028, pred);
	vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0244, pred);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_00B4, start >> 6);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_00B8, end >> 6);

	/*
	 * R117: fgH264VLDInitBarrelShifter(), MT6735 (chip version 115) branch.
	 * The important part is VLD+0x110 (WO_VLD_WPTR): it is the *write pointer*
	 * of the VLD wrapper, i.e. the DRAM address the front end writes its
	 * per-macroblock decode information to, and MC+0xa20 is the matching read
	 * pointer.  The pre-R117 code put the bitstream window end there, so the
	 * VLD had nowhere to store MB data, the MC block had nothing to consume
	 * and the picture never finished (only NO_NEXT_START_CODE reported).
	 */
	/* fgVDecAVCWaitVldFetchOk pre-wait: SRAMCTRL bit15 -> poll bit0 */
	v = vdec_read(vdec, VDEC_BLK_VLD, 0x00f4);
	if (v & 0x8000) {
		for (i = 0; i < 1000; i++) {
			if (vdec_read(vdec, VDEC_BLK_VLD, 0x00f4) & 0x1)
				break;
			udelay(10);
		}
	}

	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_WPTR, 0x1);	/* CLEAR_PROCESS_EN */
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_RPTR, start);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_RPTR, start);
	if (wptr)
		vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_WPTR, wptr);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_028C, 0x1);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x100);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_SW_RESET, 0x0);
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_00CC, 0x0);
	/* R108: start the fetch, then wait for it instead of racing it */
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_008C, 0x100000);	/* INIFET */
	for (i = 0; i < 4096; i++) {
		if (vdec_read(vdec, VDEC_BLK_VLD, 0x00e8) & 0x1)
			fetch_ok = 1;
		if (vdec_read(vdec, VDEC_BLK_VLD, 0x00f4) & 0x10000)
			f4_ok = 1;
		if (fetch_ok && f4_ok)
			break;
		udelay(10);
	}
	vdec_write(vdec, VDEC_BLK_VLD, VDEC_VLD_008C, 0x800000);	/* INIBR */
	for (i = 0; i < 4096; i++) {
		v = vdec_read(vdec, VDEC_BLK_VLD, 0x00ec);
		if ((v & 0x03000003) == 0x01000001) {
			vbar_ok = 1;
			break;
		}
		udelay(10);
	}
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_028C, 0x0);

	dev_info(vdec->dev,
		 "barrel: start=%08x end=%08x pred=%08x wptr=%08x fetch_ok=%d f4_ok=%d vbar=0x%08x (vld+e8=%08x vld+f4=%08x vld+ec=%08x)\n",
		 start, end, pred, wptr, fetch_ok, f4_ok, vbar_ok,
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00e8),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00f4),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00ec));

	/* R106: did the window registers take the value we asked for? */
	mtk_vdec_dump_win(vdec, "barrel-done");
}

/*
 * Start the hardware bit-shift engine: it scans the bitstream window forward to
 * the next 00 00 01 start code and parks the window there.  R102 oracle trace:
 *   AVCVLD+0x2d8 write 1 -> engine runs, read bit0 = busy (self-clearing)
 *   AVCVLD+0x2c8 read bit11 = "start code found"
 * The vendor library does this as the first step of the per-picture program,
 * right after the barrel window is configured; without it the slice data is
 * never located and the picture never completes.
 */
static int mtk_vdec_start_engine(struct mtk_vdec *vdec)
{
	unsigned int i;
	u32 peek, c8, left;
	int found;

	/*
	 * GetStartCode, exactly as the vendor HAL does it:
	 *   1. peek AVCVLD+0x000; if the top 24 bits are not 00 00 01 (or the
	 *      window still contains an emulation-prevention 0x03, 0x84 bit31),
	 *      write AVCVLD+0x2d8 = 1 and poll that same bit until it self-clears;
	 *   2. verify the result by peeking again - AVCVLD+0x2c8 bit11 is NOT the
	 *      "found" flag (it is RO_ALVD_FIND_03, a diagnostic).
	 * Then the HAL consumes start code + NAL header (32 bits) and the slice
	 * header through the same barrel, so tune[3] is the header bit length.
	 */
	peek = vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0000);
	if (((peek >> 8) & 0xffffff) != 0x000001 ||
	    (vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084) & BIT(31))) {
		vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D8, 0x1);
		for (i = 0; i < 200000; i++) {
			if (!(vdec_read(vdec, VDEC_BLK_AVCVLD,
					VDEC_AVCVLD_02D8) & 0x1))
				break;
			udelay(1);
		}
	}

	peek = vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0000);
	c8 = vdec_read(vdec, VDEC_BLK_AVCVLD, 0x02c8);
	found = ((peek >> 8) & 0xffffff) == 0x000001;

	dev_info(vdec->dev,
		 "engine: search iters=%u found=%d peek=%08x 2d8=%08x 2c8=%08x vld+110=%08x\n",
		 i, found, peek,
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D8), c8,
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0110));

	if (!found)
		return -EAGAIN;

	/*
	 * Consume start code + NAL header (32 bits) and the slice header.
	 *
	 * R122: the slice header is NOT 27 bits in general - it depends on
	 * frame_num/idr_pic_id/POC/deblocking/qp_delta.  Measured on three
	 * different streams (the reverse-engineered sample and two x264 ones), a
	 * Constrained-Baseline IDR with log2_max_frame_num=4 and
	 * pic_order_cnt_type=2 has a 30-bit header, i.e. slice_data() starts 62
	 * bits into the NAL.  The old 27-bit default started the entropy parse 3
	 * bits early: the picture decoded ~99% and then stopped with
	 * NO_NEXT_START_CODE and no AVLD_PIC_FINISH.  With 30 the same stream
	 * completes (AVLD_PIC_FINISH, RO_AVLD_COMPLETE, DEC_DONE, mbx/mby =
	 * mb_w-1/mb_h-1).
	 *
	 * R126: the value now comes from the standard control
	 * (header_bit_size, = bits from the NAL header byte to slice_data()),
	 * i.e. 24 + header_bit_size bits after the search parked the window on
	 * the start code.  tune[3] stays as a manual override.
	 */
	left = vdec->hdr_bits ? vdec->hdr_bits :
	       (vdec->tune[3] ? 32 + vdec->tune[3] : 62);
	while (left) {
		u32 n = left > 32 ? 32 : left;

		vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0004 * n);
		left -= n;
	}

	dev_info(vdec->dev,
		 "engine: advanced %u bits (hdr_bit_size=%u tune[3]=%u) -> peek=%08x shift=%u vld+110=%08x\n",
		 vdec->hdr_bits ? vdec->hdr_bits
				: (vdec->tune[3] ? 32 + vdec->tune[3] : 62),
		 vdec->hdr_bits ? vdec->hdr_bits - 24 : 0, vdec->tune[3],
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0000),
		 (vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084) >> 16) & 0x3f,
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0110));

	return 0;
}

/*
 * Debugfs "fetch": run the vendor reset and the barrel-shifter setup against the
 * last queued bitstream buffer and report the handshake registers.  It never
 * starts a picture (no AVCVLD+0x238 write), so it can only bang on the VLD front
 * end, which is the part we need to trust before the full program.
 */
static ssize_t mtk_vcodec_fetch_write(struct file *file,
				      const char __user *ubuf,
				      size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	u32 sys0, sys18, f4_before, f4_after, f4_poll, avc228;
	unsigned int i;
	int ret;

	if (!vdec->bs_dma) {
		dev_warn(vdec->dev, "fetch: queue a bitstream first\n");
		return len;
	}

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	sys0 = mtk_vdec_sys_read(vdec, VDEC_SYS_0000);
	sys18 = mtk_vdec_sys_read(vdec, VDEC_SYS_0018);
	f4_before = vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_00F4);

	mtk_vdec_reset_hw(vdec);
	mtk_vdec_barrel(vdec, vdec->bs_dma, vdec->bs_size);

	f4_after = vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_00F4);
	f4_poll = f4_after;
	for (i = 0; i < 2000 && !(f4_poll & 0x10000); i++) {
		udelay(100);
		f4_poll = vdec_read(vdec, VDEC_BLK_VLD, VDEC_VLD_00F4);
	}
	avc228 = vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0228);

	/*
	 * R106: also run the barrel/engine here, so the front end can be
	 * exercised without going through the V4L2 m2m path.
	 */
	{
		int eng;

		mtk_vdec_dump_win(vdec, "fetch-barrel");
		eng = mtk_vdec_start_engine(vdec);
		dev_info(vdec->dev, "fetch: engine %s\n",
			 eng ? "NO START CODE" : "ok");
	}

	dev_info(vdec->dev,
		 "fetch: bs %pad+%u, sys+00 0x%08x sys+18 0x%08x, vld+f4 0x%08x -> 0x%08x (poll 0x%08x after %u), avc+228 0x%08x\n",
		 &vdec->bs_dma, vdec->bs_size, sys0, sys18, f4_before, f4_after,
		 f4_poll, i, avc228);

	mtk_vdec_hw_break(vdec);
	mtk_vcodec_power_off(vdec);

	return len;
}

/*
 * R125: block-mode -> raster conversion.
 *
 * The MC block's output layout was measured on hardware with marker streams
 * (notes/round109-chroma-layout.md):
 *
 *   - the frame is cut into 32x32-luma (16x16-chroma) super-blocks written in
 *     super-block raster order;
 *   - inside a super-block the four macroblocks come in TL, BL, TR, BR order,
 *     for luma and chroma alike;
 *   - a luma MB is 16 rows of 16 bytes (plain raster);
 *   - a chroma MB is 8 rows of 16 bytes of interleaved U/V, i.e. exactly NV12
 *     order for that MB;
 *   - the chroma plane starts at w*h and each chroma super-block is 512 bytes.
 *
 * Verified on every one of the 8160 macroblocks of a 1920x1088 frame with
 * per-MB marker streams, and by matching the de-tiled frame byte for byte
 * against ffmpeg on a 1080p picture.
 */
static int mtk_vdec_blk_alloc(struct mtk_vdec *vdec, u32 w, u32 h)
{
	/*
	 * R126: block mode packs 32x32 luma super-blocks, so the scratch buffer
	 * has to cover the *padded* grid even when the picture height is not
	 * 32-aligned (1280x720 -> the picture occupies a 1280x736 grid).  The old
	 * size formula only worked for 32-aligned heights.
	 */
	size_t size = ALIGN((size_t)ALIGN(w, 32) * ALIGN(h, 32) * 3 / 2,
			    PAGE_SIZE);

	if (vdec->blk_cpu && vdec->blk_size >= size)
		return 0;

	if (vdec->blk_cpu) {
		dma_free_coherent(vdec->dev, vdec->blk_size, vdec->blk_cpu,
				  vdec->blk_dma);
		vdec->blk_cpu = NULL;
		vdec->blk_dma = 0;
		vdec->blk_size = 0;
	}
	vdec->blk_cpu = dma_alloc_coherent(vdec->dev, size, &vdec->blk_dma,
					   GFP_KERNEL);
	if (!vdec->blk_cpu) {
		vdec->blk_size = 0;
		return -ENOMEM;
	}
	vdec->blk_size = size;
	return 0;
}

/*
 * R133: DPB slots.
 *
 * A slot holds one picture in block-mode layout.  It is the decode target while
 * the picture is written, then stays valid as a reference until the client stops
 * naming its capture-buffer timestamp (or an IDR resets the sequence).
 */
static size_t mtk_vdec_slot_size(u32 w, u32 h)
{
	return ALIGN((size_t)ALIGN(w, 32) * ALIGN(h, 32) * 3 / 2, PAGE_SIZE);
}

static void mtk_vdec_slots_free(struct mtk_vdec *vdec)
{
	int i;

	for (i = 0; i < MTK_VDEC_MAX_SLOTS; i++) {
		if (vdec->slots[i].cpu)
			dma_free_coherent(vdec->dev, vdec->slots[i].size,
					  vdec->slots[i].cpu,
					  vdec->slots[i].dma);
		memset(&vdec->slots[i], 0, sizeof(vdec->slots[i]));
	}
	vdec->n_slots = 0;
	vdec->slot_w = 0;
	vdec->slot_h = 0;
	vdec->slots_prealloc = false;
}

static int mtk_vdec_slots_ensure(struct mtk_vdec *vdec, u32 w, u32 h)
{
	size_t size = mtk_vdec_slot_size(w, h);
	int i;

	if (vdec->n_slots && vdec->slot_w == w && vdec->slot_h == h)
		return 0;

	mtk_vdec_slots_free(vdec);

	for (i = 0; i < MTK_VDEC_MAX_SLOTS; i++) {
		void *cpu;

		/*
		 * R138: always grant the first two slots (a current picture plus
		 * one reference is the minimum useful pool); beyond that only
		 * allocate while the whole pool stays inside the budget.
		 *
		 * R141/R146: the budget used to be 10 MB *and* large pictures were
		 * capped at two slots, because the board only had the 32 MB
		 * CONFIG_CMA_SIZE_MBYTES default and the display owned most of it -
		 * a 1080p pool of three slots then starved the client's own
		 * REQBUFS and 1080p fell back to the IDR-only path.  The devicetree
		 * now reserves a 96 MB linux,cma region, so a 1080p pool can hold
		 * the four slots that a two-reference stream needs
		 * (4 x 3.1 MB = 12.5 MB).
		 */
		if (i >= 2 &&
		    (size_t)(i + 1) * size > (size_t)MTK_VDEC_SLOT_BUDGET)
			break;

		cpu = dma_alloc_coherent(vdec->dev, size,
					 &vdec->slots[i].dma, GFP_KERNEL);

		if (!cpu)
			break;
		vdec->slots[i].cpu = cpu;
		vdec->slots[i].size = size;
	}
	vdec->n_slots = i;
	vdec->slot_w = w;
	vdec->slot_h = h;
	vdec->slots_prealloc = i > 0;
	/*
	 * R143: a one-slot pool is worse than no pool.  A P picture needs its own
	 * slot *and* at least one reference slot; with a single slot slot_pick()
	 * has nothing free, falls back to slot 0 - the very reference the picture
	 * is predicted from - and the output is silently wrong.  On this board
	 * that is exactly what 1080p does (32 MB CMA, display and capture buffers
	 * already take most of it), so 1080p degrades to the IDR-only path on
	 * purpose instead of producing wrong pictures.
	 */
	if (i < 2) {
		if (i)
			dev_warn(vdec->dev,
				 "only %d DPB slot (%zu bytes) for %ux%u, need 2: keeping the IDR-only path\n",
				 i, size, w, h);
		mtk_vdec_slots_free(vdec);
		return -ENOMEM;
	}
	/*
	 * R139: the physical addresses are part of the evidence - a bad slot
	 * address would be the first thing to suspect if the hardware ever
	 * stalls on it.
	 */
	dev_info(vdec->dev,
		 "DPB: %d slot(s) of %zu bytes for %ux%u, dma=%pa %pa %pa %pa\n",
		 i, size, w, h, &vdec->slots[0].dma,
		 i > 1 ? &vdec->slots[1].dma : &vdec->slots[0].dma,
		 i > 2 ? &vdec->slots[2].dma : &vdec->slots[0].dma,
		 i > 3 ? &vdec->slots[3].dma : &vdec->slots[0].dma);
	return 0;
}

static int mtk_vdec_slot_find_ts(struct mtk_vdec *vdec, u64 ts)
{
	int i;

	for (i = 0; i < vdec->n_slots; i++)
		if (vdec->slots[i].valid && vdec->slots[i].ts == ts)
			return i;
	return -1;
}

/* pick the slot this picture is decoded into, never one it references */
static int mtk_vdec_slot_pick(struct mtk_vdec *vdec)
{
	int i, j;

	for (i = 0; i < vdec->n_slots; i++)
		if (!vdec->slots[i].valid)
			return i;

	for (i = 0; i < vdec->n_slots; i++) {
		bool used = false;

		for (j = 0; j < vdec->n_refs; j++)
			if ((int)vdec->ref_slot[j] == i)
				used = true;
		if (!used)
			return i;
	}
	return -1;
}

/*
 * R133: build the per-picture reference table the MC block reads.
 *
 * The UAPI contract: slice_params.ref_pic_list0[i].index indexes
 * decode_params.dpb[], and dpb[j].reference_ts is the timestamp of the capture
 * buffer that holds picture j.  The driver keeps the block-mode copy of every
 * decoded picture in a slot keyed by that timestamp, which is what
 * MC+0x3dc+4i has to point at (the vendor writes the raw physical address).
 */
static void mtk_vdec_dpb_prepare(struct mtk_vdec *vdec,
				 const struct v4l2_ctrl_h264_slice_params *sh,
				 const struct v4l2_ctrl_h264_decode_params *dp,
				 u64 ts, bool idr)
{
	int i;

	vdec->n_refs = 0;
	vdec->cur_slot = -1;
	vdec->cur_ts = ts;

	if (idr) {
		/* a new sequence: nothing decoded before it may be referenced */
		for (i = 0; i < MTK_VDEC_MAX_SLOTS; i++) {
			vdec->slots[i].valid = false;
			vdec->slots[i].ts = 0;
		}
	}

	if (sh && dp && !idr) {
		int n = min_t(int, sh->num_ref_idx_l0_active_minus1 + 1,
			      MTK_VDEC_MAX_REFS);

		for (i = 0; i < n; i++) {
			u8 idx = sh->ref_pic_list0[i].index;
			const struct v4l2_h264_dpb_entry *e;
			int slot;

			if (idx >= V4L2_H264_NUM_DPB_ENTRIES)
				continue;
			e = &dp->dpb[idx];
			if (!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
				continue;
			slot = mtk_vdec_slot_find_ts(vdec, e->reference_ts);
			if (slot < 0) {
				dev_warn_ratelimited(vdec->dev,
						     "ref[%d] dpb[%u] ts=%llu has no slot\n",
						     i, idx, e->reference_ts);
				continue;
			}
			vdec->ref_dma[vdec->n_refs] = vdec->slots[slot].dma;
			vdec->ref_slot[vdec->n_refs] = slot;
			vdec->ref_picnum[vdec->n_refs] = e->pic_num & 0x7ffff;
			vdec->ref_longterm[vdec->n_refs] =
				!!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM);
			vdec->n_refs++;
		}
	}

	if (vdec->n_slots) {
		vdec->cur_slot = mtk_vdec_slot_pick(vdec);
		if (vdec->cur_slot < 0) {
			/*
			 * Every slot is referenced by this picture: the pool is
			 * smaller than the stream's reference window.  Decoding
			 * into slot 0 corrupts one reference, so say so loudly
			 * instead of producing a silently wrong frame.
			 */
			dev_warn_ratelimited(vdec->dev,
					     "DPB exhausted (%d slots, %d refs), reusing slot 0\n",
					     vdec->n_slots, vdec->n_refs);
			vdec->cur_slot = 0;
		}
	}

	dev_info(vdec->dev, "dpb: idr=%d refs=%d slot=%d ts=%llu\n",
		 idr, vdec->n_refs, vdec->cur_slot, ts);
}

/*
 * Copy the block-mode picture into the raster NV12 capture buffer.
 *
 * R126: super-blocks are full 32x32 records even when the picture has an odd
 * macroblock row count (720 lines = 45 MB rows); the last super-block row simply
 * has its bottom half unused.  That is why the luma plane is padded to
 * ALIGN(w,32)*ALIGN(h,32) and the chroma plane starts exactly there - the same
 * value the driver programs into MC+0x55c.
 */
static void mtk_vdec_detile(struct mtk_vdec *vdec, const u8 *src)
{
	u8 *dst = vdec->dst_vaddr;
	u32 w = vdec->pic_w, h = vdec->pic_h;
	u32 mbw = w / 16, mbh = h / 16;
	u32 sbw = ALIGN(w, 32) / 32;
	u32 luma_size = ALIGN(w, 32) * ALIGN(h, 32);
	/*
	 * R148: destination geometry.  By default the coded (= aligned) size, but
	 * when the client asked for a cropped height in S_FMT(CAPTURE) this is
	 * the visible one: only dh rows are published and the chroma plane starts
	 * right after them.
	 */
	u32 dw = vdec->dst_w ? vdec->dst_w : w;
	u32 dh = vdec->dst_h ? vdec->dst_h : h;
	u32 dlsz = dw * dh;		/* raster destination chroma base */
	u32 ch = dh / 2;
	u32 mx, my, r;

	if (!src || !dst)
		return;

	for (my = 0; my < mbh; my++) {
		for (mx = 0; mx < mbw; mx++) {
			/* super-block origin and TL,BL,TR,BR slot inside it */
			u32 sb = (my / 2) * sbw + (mx / 2);
			u32 slot = ((mx & 1) << 1) | (my & 1);
			u32 mo = sb * 1024 + slot * 256;
			u32 cso = luma_size + sb * 512 + slot * 128;
			u32 dy = my * 16, dx = mx * 16;
			u32 cdy = my * 8;
			u32 len = min_t(u32, 16, dw > dx ? dw - dx : 0);

			if (!len)
				continue;
			for (r = 0; r < 16 && dy + r < dh; r++)
				memcpy(dst + (dy + r) * dw + dx,
				       src + mo + r * 16, len);

			for (r = 0; r < 8 && cdy + r < ch; r++)
				memcpy(dst + dlsz + (cdy + r) * dw + dx,
				       src + cso + r * 16, len);
		}
	}
}

/*
 * Per-picture program.
 *
 * R103: values and order now come from the stock-Android ground truth (a live
 * mmap of the vendor VDEC window while its own decoder was running), not from
 * the qemu oracle alone.  The oracle's stub-fed address fields were replaced by
 * the real formulas:
 *
 *   MISC+0x03c = luma base              MISC+0x040 = luma base + frame size
 *   MISC+0x054 = MV buffer A            MISC+0x058 = MV buffer B + MV size
 *   MC+0x0850  = (luma + frame size) >> 4
 *   MC+0x0854  = luma >> 4              MC+0x0858  = 1
 *   MC+0x0260  = mb_width  - 1          MC+0x0264  = mb_height - 1
 *   VLDTOP+0x6c = (w * h) >> 8
 *   MC+0x0a24  = bitstream buffer base  MC+0x0a20  = base + 1 MiB
 *   AVCVLD+0x084 = 0x8e00c007 | cabac ? 0x20002000 : 0
 */
static int mtk_vdec_decstart(struct mtk_vdec *vdec)
{
	u32 w = vdec->pic_w;
	u32 h = vdec->pic_h;
	u32 y;
	/*
	 * R126: the MC block packs the picture as full 32x32 super-blocks, so a
	 * picture with an odd macroblock row count still occupies the padded grid:
	 * 1280x720 is 45 MB rows, i.e. 23 super-block rows -> the luma plane is
	 * 1280*736 = 942080 bytes, not w*h = 921600.  MC+0x55c (the vendor's
	 * u4CAddrOffset, written from prCurrFBufInfo->u4DramPicSize) has to carry
	 * that padded luma size, otherwise the tail of the luma plane lands on top
	 * of the first chroma rows - measured on hardware: with w*h there, luma
	 * rows 0..703 were exact while the last MB row and 24 chroma rows were
	 * garbage.
	 */
	u32 pad_w = ALIGN(w, 32);
	u32 pad_h = ALIGN(h, 32);
	u32 luma_size = pad_w * pad_h;
	u32 c_off = ALIGN(luma_size, 4096);
	u32 fsize = ALIGN(luma_size * 3 / 2, 4096);
	u32 mb_w = w / 16;
	u32 mb_h = h / 16;
	u32 mv = lower_32_bits(vdec->mv_dma);
	u32 mv2 = lower_32_bits(vdec->mv_dma2);
	u32 bs = lower_32_bits(vdec->bs_dma);
	u32 vldwr = lower_32_bits(vdec->vldwr_dma);
	u32 ppwr = lower_32_bits(vdec->ppwr_dma);
	u32 avc84 = 0x8e9cc007;	/* R120: stock-Android steady state on this phone */
	u32 a4 = 0;
	u32 v;
	bool done = false;
	unsigned int irq_hits = 0;
	bool use_irq = false;
	const u8 *detile_src = NULL;
	int i = 0;

	if (!vdec->bs_dma || !vdec->dst_dma || !w || !h)
		return -EINVAL;

	/*
	 * R125: decode into the scratch buffer and de-tile into the capture
	 * buffer afterwards.
	 *
	 * R126: no longer restricted to 32-aligned *heights*: the de-tile walks
	 * the macroblock grid and clips, so 720 lines (45 MB rows) works.  Width
	 * still has to be 32-aligned because the super-block row stride is
	 * derived from it.
	 *
	 * R133: with a DPB pool the picture is decoded into the slot that
	 * mtk_vdec_dpb_prepare() picked - block mode, and exactly what later
	 * P pictures reference.  Without a pool the single scratch buffer is
	 * used, i.e. the IDR-only path that has been byte-exact since R126.
	 *
	 * R136: **no more "decode straight into the capture buffer" fallback.**
	 * The MC block only writes the 32x32 super-block layout, which is larger
	 * than raster NV12 whenever the picture is not exactly 32-aligned
	 * (1280x720 needs 1,413,120 bytes of block-mode but the capture buffer
	 * only has 1,382,400), so that fallback wrote past the end of a vb2
	 * buffer.  On this board the resulting corruption is exactly the
	 * "phone stops answering, only the watchdog recovers it" symptom we have
	 * been chasing.  Now the job is refused instead of corrupting memory.
	 */
	if (!vdec->dst_vaddr)
		return -EINVAL;

	vdec->detile = true;
	/*
	 * R139: with tune[13] bit1 the hardware never touches a slot: the picture
	 * is decoded into the proven scratch buffer and copied into the slot
	 * afterwards.  That keeps the first (IDR) picture on exactly the path that
	 * has been byte-exact since k258 and still lets P pictures reference a
	 * real block-mode copy.
	 */
	if (vdec->cur_slot >= 0 && !vdec->dpb_copy && !(w & 31)) {
		detile_src = vdec->slots[vdec->cur_slot].cpu;
		y = lower_32_bits(vdec->slots[vdec->cur_slot].dma);
	} else if (!(w & 31)) {
		if (mtk_vdec_blk_alloc(vdec, w, h)) {
			dev_warn_ratelimited(vdec->dev,
					     "no block-mode buffer for %ux%u (%zu bytes), refusing the picture\n",
					     w, h, mtk_vdec_slot_size(w, h));
			return -ENOMEM;
		}
		detile_src = vdec->blk_cpu;
		y = lower_32_bits(vdec->blk_dma);
	} else {
		/*
		 * Width not 32-aligned: the super-block row stride cannot be
		 * derived, so the de-tile has no defined layout.  Unsupported
		 * rather than silently wrong.
		 */
		dev_warn_ratelimited(vdec->dev,
				     "width %u is not 32-aligned, unsupported\n", w);
		return -EINVAL;
	}

	dev_info(vdec->dev,
		 "decstart: enter %ux%u y=0x%08x mv=0x%08x mv2=0x%08x bs=0x%08x+%u vldwr=0x%08x ppwr=0x%08x detile=%d slot=%d refs=%d copy=%d\n",
		 w, h, y, mv, mv2, bs, vdec->bs_size, vldwr, ppwr,
		 vdec->detile, vdec->cur_slot, vdec->n_refs, vdec->dpb_copy);

	/* R106: prove the bounce buffer really holds the bitstream. */
	if (vdec->bs_coh_cpu && vdec->bs_size >= 16) {
		const u8 *p = vdec->bs_coh_cpu;
		u32 sum = 0, k, lim = min_t(u32, vdec->bs_size, 4096);

		for (k = 0; k < lim; k++)
			sum += p[k];
		dev_info(vdec->dev,
			 "bs head %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x sum4k=%u size=%u\n",
			 p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7],
			 p[8], p[9], p[10], p[11], p[12], p[13], p[14],
			 p[15], sum, vdec->bs_size);
	}

	/* 1) subsystem clock request + reset, vendor order --------------------- */
	mtk_vdec_sys_write(vdec, VDEC_SYS_0000, 0x1);
	mtk_vdec_sys_write(vdec, VDEC_SYS_0018, 0x1);
	mtk_vdec_reset_hw(vdec);
	dev_info(vdec->dev, "decstart: st1 sys+reset done, sys+00=0x%08x\n",
		 mtk_vdec_sys_read(vdec, VDEC_SYS_0000));

	/* 2) VLD barrel-shifter / bitstream window ----------------------------- */
	/*
	 * R107: the VLD front end has to be pointed at the *slice* NAL, not at
	 * the head of the buffer.  The vendor library feeds one slice per window
	 * and its barrel starts at that slice's start code; with the window at
	 * the buffer head the engine parks on the SPS instead, and the picture
	 * program then decodes "from the SPS" and never completes.
	 */
	{
		u32 woff = 0;
		int j;

		if (vdec->bs_coh_cpu && vdec->bs_size > 8) {
			const u8 *p = vdec->bs_coh_cpu;
			int lim = (int)vdec->bs_size;

			for (j = 0; j + 3 < lim; j++) {
				u8 t;

				if (p[j] || p[j + 1] || p[j + 2] != 1)
					continue;
				t = p[j + 3] & 0x1f;
				if (t == 1 || t == 5) {
					woff = j;
					break;
				}
				j += 2;
			}
		}
		if (vdec->tune[4] && vdec->tune[4] < vdec->bs_size)
			woff = vdec->tune[4];
		if (vdec->tune[5] == 1)
			woff = 0;	/* experiment: window at the buffer head */

		dev_info(vdec->dev, "decstart: slice window off=%u/%u\n", woff,
			 vdec->bs_size);

		mtk_vdec_barrel(vdec, vdec->bs_dma + woff, vdec->bs_size - woff);
	}

	/*
	 * 2b) start the bit-shift engine and make it park on the first start
	 *     code of the slice (vendor: first access of the dpb phase).
	 */
	{
		int eng = mtk_vdec_start_engine(vdec);

		dev_info(vdec->dev,
			 "decstart: shift engine %s, avc+2d8=0x%08x avc+2c8=0x%08x vld+0xe8=0x%08x\n",
			 eng ? "NO START CODE" : "ok",
			 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D8),
			 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x02c8),
			 vdec_read(vdec, VDEC_BLK_VLD, 0x00e8));
	}

	/*
	 * 3) codec parameters: SPS, PPS, slice header -------------------------
	 *
	 * R121: RW_AVLD_CTRL is *not* written here any more.  The stock library
	 * writes it exactly twice per picture - once in the barrel init and once in
	 * vVDEC_HAL_H264_SetRegBeforeTrigDecode, both with 0xAE00E007 (0xAE80E007
	 * when the context wants error concealment) - and never with the 0x8e..c007
	 * value our reverse-engineered trace had.  The write now happens just
	 * before the kick.
	 */
	if (vdec->tune[0])		/* override for experiments */
		avc84 = vdec->tune[0];
	else
		avc84 = 0xae00e007;	/* vendor + stock-library value */

	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0088, vdec->par_88);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0068, vdec->par_68);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0090, vdec->par_90);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0094, vdec->par_94);

	/*
	 * R126: AVCVLD+0x8c[12:0] is first_mb_in_slice (vVDEC_HAL_H264_
	 * SetSHDRAVLD1 masks the slice-header word with 0x1fff and merges it
	 * here).  It used to come from tune[1] only, i.e. always 0.
	 */
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_008C,
		   (vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_008C) &
		    0xfffe0000) |
		   ((vdec->tune[1] ? vdec->tune[1] : vdec->par_8c) & 0x1fff));
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0098,
		   (vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0098) &
		    0x1fff) | (vdec->par_98 & 0xffffe000));
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_00A0, vdec->par_a0);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_00A4, vdec->par_a4);

	dev_info(vdec->dev, "decstart: st3 params done avc86/8c/98=0x%08x 0x%08x 0x%08x\n",
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0084),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x008c),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0098));

	/* 4) picture geometry -------------------------------------------------- */
	vdec_write(vdec, VDEC_BLK_MC, 0x0024, 6);
	vdec_write(vdec, VDEC_BLK_MC, 0x0090, 4);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_002C,
		   vdec_read(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_002C) |
		   0x80000000);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0040, 3);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0050, 0xffffffff);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0054,
		   vdec_read(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0054) | 0x1);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0058, 0xffffffff);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_006C, (w * h) >> 8);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0070,
		   ((h & 0xffff) << 16) | (w & 0xffff));
	/* R108: per-picture registers the oracle trace and LDVT source agree on */
	vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0290, 0x8000);	/* MC busy threshold */
	vdec_write(vdec, VDEC_BLK_VLD, 0x00c8, (w + 15) >> 4);	/* PIC_W_MB */
	vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0228, 0x1);		/* reset pic num */
	for (i = 0; i < 1000; i++) {
		if (!(vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0228) & 0x1))
			break;
		udelay(10);
	}

	dev_info(vdec->dev, "decstart: st4 geometry done mc+260/264=%08x %08x vld+c8=%08x\n",
		 vdec_read(vdec, VDEC_BLK_MC, 0x0260),
		 vdec_read(vdec, VDEC_BLK_MC, 0x0264),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00c8));

	/* 5) output frame descriptor ------------------------------------------ */
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_003C, y);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0040, y + fsize);
	/*
	 * R108: stock Android has real addresses here - MISC+0x54 = MV buffer A
	 * base (it reads 0x03400000 while decoding 1080p), MISC+0x58 = MV buffer
	 * B base + used size (0x04800000 + 0x7fa00).  The oracle stub had zeros
	 * because it had no buffers; the MC block writes the motion-vector
	 * workspace through these two registers, so zeroes stall the picture.
	 */
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0054, mv);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0058,
		   mv2 + ((ALIGN(h, 32) >> 4) * mb_w + 8) * 64);
	vdec_write(vdec, VDEC_BLK_MC, VDEC_MC_0850, (y + fsize) >> 4);
	vdec_write(vdec, VDEC_BLK_MC, VDEC_MC_0854, y >> 4);
	vdec_write(vdec, VDEC_BLK_MC, VDEC_MC_0858, 1);
	vdec_write(vdec, VDEC_BLK_MC, VDEC_MC_0224, y >> 9);
	vdec_write(vdec, VDEC_BLK_MC, VDEC_MC_0228, (y + c_off) >> 8);
	vdec_write(vdec, VDEC_BLK_MC, 0x055c, c_off);
	vdec_write(vdec, VDEC_BLK_MC, 0x0560, y);
	vdec_write(vdec, VDEC_BLK_MC, 0x0564, 0);
	vdec_write(vdec, VDEC_BLK_MC, 0x0220, 1);
	vdec_write(vdec, VDEC_BLK_MC, 0x0238, 3);
	vdec_write(vdec, VDEC_BLK_MC, 0x0260, mb_w - 1);
	vdec_write(vdec, VDEC_BLK_MC, 0x0264, mb_h - 1);
	vdec_write(vdec, VDEC_BLK_MC, 0x022c, w >> 4);
	vdec_write(vdec, VDEC_BLK_MC, 0x0980, w >> 4);
	vdec_write(vdec, VDEC_BLK_MC, 0x0208, w);
	vdec_write(vdec, VDEC_BLK_MC, 0x020c, h);
	vdec_write(vdec, VDEC_BLK_MC, 0x0250, 1);
	vdec_write(vdec, VDEC_BLK_MC, 0x05e4, 0x21000);
	vdec_write(vdec, VDEC_BLK_MC, 0x0768, 0x01000004);
	vdec_write(vdec, VDEC_BLK_MC, 0x0a24, ppwr);
	vdec_write(vdec, VDEC_BLK_MC, 0x0a20, vldwr);

	dev_info(vdec->dev, "decstart: st5 frame desc done misc+3c/40=%08x %08x mc+850=%08x\n",
		 vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_003C),
		 vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0040),
		 vdec_read(vdec, VDEC_BLK_MC, VDEC_MC_0850));

	/*
	 * 6) reference picture lists.
	 *
	 * The vendor fills *all 32 slots* of the three luma-address tables (the
	 * "_Extra" variants) with the current frame for an IDR, then a P picture
	 * writes the real reference address at the index it uses.  Omitting the
	 * fill leaves the tables at their reset value, which is what the MC
	 * block walks when it builds its predictor.
	 *
	 * R133: the references are now real - they come from the stateless
	 * controls (slice_params.ref_pic_list0 -> decode_params.dpb[] ->
	 * reference_ts -> block-mode slot).  Register map from the vendor HAL
	 * (vVDEC_HAL_H264_SetPRefPicListReg, vdec_hal_if_h264.c:792-925):
	 *
	 *   MC+0x3dc+4i      reference luma address, raw physical  [P5]
	 *   AVCVLD+0xa8+4i   long_term<<19 | pic_num                [P6]
	 *   AVCMV+0x000+8i   bit21(top field first) | long_term<<20 |
	 *                    (fbuf_idx << 23)                      [P7]
	 *   AVCMV+0x004+8i   same plus bit22 (bottom field word)    [P8]
	 *
	 * The table index is the *reference list position*, not the DPB index,
	 * exactly like cedrus' sram_array[i].
	 */
	{
		u32 fill = vdec->n_refs ? lower_32_bits(vdec->ref_dma[0]) : y;
		int k;

		for (k = 0; k < 32; k++) {
			/* MC 0x3dc/0x45c/0x4dc are 32 x u32 tables */
			vdec_write(vdec, VDEC_BLK_MC, 0x03dc + 4 * k, fill);
			vdec_write(vdec, VDEC_BLK_MC, 0x045c + 4 * k, fill);
			vdec_write(vdec, VDEC_BLK_MC, 0x04dc + 4 * k, fill);
			/* AVCMV ref-info table (8 bytes per reference) */
			vdec_write(vdec, VDEC_BLK_AVCMV, 0x0180 + 4 * k, 0);
			/* AVCVLD reorder tables: P0 / B0 / B1 */
			vdec_write(vdec, VDEC_BLK_AVCVLD, 0x00a8 + 4 * k, 0);
			vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0128 + 4 * k, 0);
			vdec_write(vdec, VDEC_BLK_AVCVLD, 0x01a8 + 4 * k, 0);
		}

		for (k = 0; k < vdec->n_refs; k++) {
			u32 lt = vdec->ref_longterm[k];
			u32 idx = vdec->ref_slot[k];

			vdec_write(vdec, VDEC_BLK_MC, 0x03dc + 4 * k,
				   lower_32_bits(vdec->ref_dma[k]));
			vdec_write(vdec, VDEC_BLK_AVCVLD, 0x00a8 + 4 * k,
				   (lt << 19) | (vdec->ref_picnum[k] & 0x7ffff));
			vdec_write(vdec, VDEC_BLK_AVCMV, 0x0000 + 8 * k,
				   BIT(21) | (lt << 20) | ((idx & 0x1ff) << 23));
			vdec_write(vdec, VDEC_BLK_AVCMV, 0x0004 + 8 * k,
				   BIT(21) | BIT(22) | (lt << 20) |
				   ((idx & 0x1ff) << 23));
		}

		/* field-reference bitmaps: every reference is a frame -> zero */
		vdec_write(vdec, VDEC_BLK_MC, 0x0564, 0);
		vdec_write(vdec, VDEC_BLK_MC, 0x0568, 0);
		vdec_write(vdec, VDEC_BLK_MC, 0x056c, 0);
	}

	dev_info(vdec->dev,
		 "decstart: st6 refs done n=%d mc+3dc=%08x avc+a8=%08x avcmv+0/4=%08x %08x\n",
		 vdec->n_refs,
		 vdec_read(vdec, VDEC_BLK_MC, 0x03dc),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x00a8),
		 vdec_read(vdec, VDEC_BLK_AVCMV, 0x0000),
		 vdec_read(vdec, VDEC_BLK_AVCMV, 0x0004));

	/* 7) motion-vector workspace and POC ---------------------------------- */
	vdec_write(vdec, VDEC_BLK_AVCMV, VDEC_AVCMV_020C, mv >> 4);
	vdec_write(vdec, VDEC_BLK_AVCMV, VDEC_AVCMV_0220, 0x420);
	/*
	 * R133: POC of the picture being decoded (P11).  It used to come from
	 * tune[2], which is 0 - correct for every IDR and wrong for every P
	 * picture.  decode_params carries the parsed counters.
	 */
	vdec_write(vdec, VDEC_BLK_AVCMV, 0x0200, vdec->poc & 0x3ffff);
	vdec_write(vdec, VDEC_BLK_AVCMV, 0x0204, vdec->poc & 0x3ffff);
	vdec_write(vdec, VDEC_BLK_AVCMV, 0x0208, vdec->poc & 0x3ffff);

	/*
	 * R138: this used to re-write AVCMV+0x20c/0x220 and then *overwrite* the
	 * three POC words with tune[2] (default 0).  The p320 test streams happen
	 * to carry poc_lsb = 0 in every picture, so P1/P2 still matched and the
	 * bug hid; any real stream with a non-zero pic_order_cnt_lsb would have
	 * been decoded with POC 0.  Keep the register program above and drop the
	 * duplicate - tune[2] is no longer part of the POC path.
	 */

	/* 8) AVC engine constants --------------------------------------------- */
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0280, 0xbfdfb0f7);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02C8, 0xf9040039);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D0, 0x103);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D4, 0xc210);
	vdec_write(vdec, VDEC_BLK_AVCVLD, 0x009c, vdec->par_9c);
	/* R109: only CABAC needs the context SRAM preload (Android: 0 for CAVLC) */
	if (vdec->par_90 & BIT(0))
		vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0234, 0x1);

	dev_info(vdec->dev, "decstart: st8 avc constants done avc84=%08x par9c=%08x\n",
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084), vdec->par_9c);

	/* 9) post-processing ---------------------------------------------------- */
	vdec_write(vdec, VDEC_BLK_PP, 0x0804,
		   vdec_read(vdec, VDEC_BLK_PP, 0x0804) | 0x10);
	vdec_write(vdec, VDEC_BLK_PP, 0x0c98, 0);

	/*
	 * R107: tail of the vendor program, in the vendor's exact order
	 * (oracle trace n=208..221).  The picture descriptor is re-written here,
	 * immediately before the kick, because the MC/AVC blocks evidently latch
	 * part of it at the trigger.
	 */
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_00F0, 3);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_006C, (w * h) >> 8);
	vdec_write(vdec, VDEC_BLK_VLDTOP, VDEC_VLDTOP_0050, 0xffffffff);
	vdec_write(vdec, VDEC_BLK_MC, 0x0a20, vldwr);
	vdec_write(vdec, VDEC_BLK_MC, 0x0a24, ppwr);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D0, 0x103);
	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02D4, 0xc210);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0028,
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0028) | 0x1);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_003C, y);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0040, y + fsize);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0054, mv);
	vdec_write(vdec, VDEC_BLK_MISC, VDEC_MISC_0058,
		   mv2 + ((ALIGN(h, 32) >> 4) * mb_w + 8) * 64);
	/*
	 * R110: LDVT pre-trigger extras - non-field-compact MC mode and wait for
	 * RO_AVLD_STALL (0x25c bit25) to clear before kicking the picture.
	 */
	vdec_write(vdec, VDEC_BLK_MC, 0x0920,
		   vdec_read(vdec, VDEC_BLK_MC, 0x0920) | 0x01000000);
	/*
	 * R118: the vendor writes RO_AVLD_TIMEOUT_THD (AVCVLD+0x268) = 0xffffffff
	 * right after the block reset (vVDecAVCResetHW / InitBarrelShifter).  It is
	 * writable despite the RO_ name; if it sits at 0 the VLD front end gives up
	 * on the picture before it starts.  We never wrote it.
	 */
	vdec_write(vdec, VDEC_BLK_AVCVLD, 0x0268, 0xffffffff);
	for (i = 0; i < 2000; i++) {
		if (!(vdec_read(vdec, VDEC_BLK_AVCVLD, 0x025c) & 0x02000000))
			break;
		udelay(10);
	}
	dev_info(vdec->dev, "decstart: avc+25c stall=0x%08x after %d poll(s)\n",
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x025c), i);
	/*
	 * R121: RW_AVLD_CTRL last, exactly where the stock library puts it
	 * (vVDEC_HAL_H264_SetRegBeforeTrigDecode, right before RW_AVLD_PROC = 1).
	 * tune[6] = 1 skips the write (A/B).
	 */
	if (vdec->tune[6] != 1)
		vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084, avc84);

	/* 10) go -------------------------------------------------------------- */
	/*
	 * R118: vendor vVDEC_HAL_H264_SetRegBeforeTrigDecode(): "Turn off find
	 * start code function" - RW_AVLD_RM03R (0x2c8) &= ~0x20 - immediately
	 * before RW_AVLD_PROC = 1.  With bit5 set the VLD keeps looking for the
	 * *next* start code instead of finishing the picture, which is exactly the
	 * "NO_NEXT_START_CODE, no AVLD_PIC_FINISH, MC never runs" we see.
	 * tune[7] = 1 keeps bit5 (A/B).
	 */
	/*
	 * R118: the "clear RM03R bit5" experiment is now controlled by tune and
	 * defaults OFF: the stock Android decoder on this very phone runs with
	 * 0xf9040039 (bit5 SET) while its pictures complete, so the vendor-source
	 * "turn off find start code" advice does not apply to the working binary.
	 */
	v = vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02C8);
	if (vdec->tune[7] == 1)
		vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02C8, v & ~0x20);
	dev_info(vdec->dev,
		 "decstart: pre-trigger avc+278=0x%08x avc+274=0x%08x avc+2c8=0x%08x(was 0x%08x) avc+268=0x%08x vld+110=0x%08x misc+c8/cc=%08x %08x\n",
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0274),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02C8), v,
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0268),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0110),
		 vdec_read(vdec, VDEC_BLK_MISC, 0x00c8),
		 vdec_read(vdec, VDEC_BLK_MISC, 0x00cc));
	/*
	 * R134: the picture-done interrupt is OPT-IN again (tune[12] bit0), and
	 * the default is the proven register poll.
	 *
	 * Why: two images that armed the line for the *first decode after boot*
	 * (k257 and k259) wedged the SoC hard enough that only the TOPRGU
	 * watchdog recovered it, and every such cold reset lands the phone in
	 * LK's power-off charging mode.  k258, where the same code only ran after
	 * the polling path had already completed a few jobs, decoded all seven
	 * streams byte-exact with one DEC_DONE per picture - so the handler is
	 * fine but the first-job interaction is not understood yet.  The
	 * post-mortem logs (/var/log/v168-klog.log, v168-trail.log) survive the
	 * reset and are the next thing to read before this default flips again.
	 */
	use_irq = vdec->irq > 0 && (vdec->tune[12] & 1);
	if (use_irq) {
		mtk_vdec_ack(vdec);
		reinit_completion(&vdec->pic_done);
		vdec->irq_events = 0;
		vdec->irq_done = false;
		vdec->irq_storm = false;
		irq_hits = (unsigned int)atomic_read(&vdec->irq_count);
		enable_irq(vdec->irq);
		vdec->irq_enabled = true;
	}

	/*
	 * R139: tune[15] bit0 = "program only, do not kick".  A safe probe: it
	 * writes the whole DPB picture program (including the slot addresses) and
	 * returns without triggering RW_AVLD_PROC, so a hang at this point means
	 * a register write stalls the bus rather than the decoder engine itself.
	 */
	if (vdec->tune[15] & 1) {
		dev_info(vdec->dev,
			 "decstart: no-kick (tune[15]) - program written, trigger skipped, slot=%d y=0x%08x\n",
			 vdec->cur_slot, y);
		if (vdec->irq_enabled) {
			disable_irq(vdec->irq);
			vdec->irq_enabled = false;
		}
		return 0;
	}

	/*
	 * R139: tune[15] bit1 = pause 3 s right before the kick, so the klog
	 * mirror (which flushes every 2 s) definitely contains the last lines
	 * above even if the next write hangs the machine.
	 */
	if (vdec->tune[15] & 2)
		msleep(3000);

	vdec_write(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0238, 0x1);
	dev_info(vdec->dev,
		 "decstart: st10 kicked, completion by %s (irq=%d)\n",
		 use_irq ? "irq" : "poll", vdec->irq);

	/*
	 * Picture completion: the vendor library reads AVCVLD+0x278 bit31
	 * (H264_HAL_DecPicComplete), the vendor kernel ISR reads MISC+0xa4
	 * bit16 (DEC_SUCCESS).
	 *
	 * R128/R131: with the interrupt opted in, sleep on the completion and
	 * keep the register poll as the fallback - it is also the authoritative
	 * status read for the trace line below.
	 */
	if (use_irq)
		done = wait_for_completion_timeout(&vdec->pic_done,
						   msecs_to_jiffies(MTK_VDEC_DONE_TIMEOUT_MS)) > 0;

	if (done) {
		a4 = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
	} else {
		for (i = 0; i < 2000; i++) {
			a4 = vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG);
			if ((a4 & VDEC_DEC_DONE) ||
			    (vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278) & BIT(31)))
				break;
			usleep_range(100, 200);
		}
		/*
		 * R128: a wrong or unroutable DT interrupt would otherwise cost
		 * the full timeout on every single picture.  Two misses and the
		 * driver stops sleeping on the line (the handler stays
		 * registered, it is simply never enabled again).
		 */
		if (use_irq && ++vdec->irq_misses >= 2) {
			dev_warn(vdec->dev,
				 "irq %d never fired (%u misses), using register polling\n",
				 vdec->irq, vdec->irq_misses);
			disable_irq(vdec->irq);
			vdec->irq_enabled = false;
			vdec->irq = 0;
		}
	}

	if (use_irq)
		dev_info(vdec->dev,
			 "decstart: irq %d: %u event(s), %u fire(s), last status 0x%08x, %s%s\n",
			 vdec->irq, vdec->irq_events,
			 (unsigned int)atomic_read(&vdec->irq_count) - irq_hits,
			 vdec->irq_status,
			 done ? "done by irq" : "timed out",
			 vdec->irq_storm ? " (STORM: line masked)" : "");

	dev_info(vdec->dev,
		 "decstart: %ux%u y=0x%08x fsize=0x%x mv=0x%08x mv2=0x%08x bs=0x%08x+%u gcon=0x%08x -> misc+0xa4=0x%08x avc+278=0x%08x avc+274=0x%08x avc+270=0x%08x avc+280=0x%08x after %d poll(s), vld+0xe8=0x%08x vld+110=0x%08x avc+84=0x%08x\n",
		 w, h, y, fsize, mv, mv2, bs, vdec->bs_size,
		 mtk_vdec_sys_read(vdec, VDEC_SYS_0000), a4,
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0274),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0270),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0280), i,
		 vdec_read(vdec, VDEC_BLK_VLD, 0x00e8),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0110),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084));

	/* R118: second line - everything that tells whether the MC block moved */
	dev_info(vdec->dev,
		 "decstart: mc mbx/mby=0x%08x/0x%08x mc+660=%08x avc+284=%08x avc+27c=%08x avc+25c=%08x avc+2c8=%08x misc+c8/cc/ec=%08x %08x %08x vld+108/10c=%08x %08x\n",
		 vdec_read(vdec, VDEC_BLK_MC, 0x0028),
		 vdec_read(vdec, VDEC_BLK_MC, 0x002c),
		 vdec_read(vdec, VDEC_BLK_MC, 0x0660),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0284),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x027c),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, 0x025c),
		 vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_02C8),
		 vdec_read(vdec, VDEC_BLK_MISC, 0x00c8),
		 vdec_read(vdec, VDEC_BLK_MISC, 0x00cc),
		 vdec_read(vdec, VDEC_BLK_MISC, 0x00ec),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x0108),
		 vdec_read(vdec, VDEC_BLK_VLD, 0x010c));

	if (vdec->dst_vaddr || detile_src) {
		const u8 *p = detile_src ? detile_src : vdec->dst_vaddr;
		u32 sum = 0;

		if (p) {
			for (i = 0; i < 256; i++)
				sum += p[i];
			dev_info(vdec->dev,
				 "decstart: luma[0..255] sum=%u head=%02x%02x%02x%02x %02x%02x%02x%02x (blkmode=%d)\n",
				 sum, p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7],
				 vdec->detile);
		}
	}
	if (vdec->bs_coh_cpu && vdec->bs_size >= 16) {
		const u8 *p = vdec->bs_coh_cpu;

		dev_info(vdec->dev,
			 "decstart: bs after %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
			 p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9],
			 p[10], p[11], p[12], p[13], p[14], p[15]);
	}

	{
		done = done || !!(a4 & VDEC_DEC_DONE) ||
		       !!(vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278) & BIT(31));

		if (done) {
			mtk_vdec_ack(vdec);
			/*
			 * R125: turn the MC block's block-mode output into the
			 * raster NV12 a V4L2 capture buffer has to contain.
			 */
			if (vdec->detile) {
				if (vdec->dst_vaddr)
					dma_sync_single_for_cpu(vdec->dev,
								vdec->dst_dma,
								vdec->dst_size,
								DMA_FROM_DEVICE);
				mtk_vdec_detile(vdec, detile_src);
				if (vdec->dst_vaddr)
					dma_sync_single_for_device(vdec->dev,
								   vdec->dst_dma,
								   vdec->dst_size,
								   DMA_FROM_DEVICE);
			}
			/*
			 * R141: lazily create the DPB pool *after* the first picture
			 * has been decoded into the proven scratch buffer.
			 *
			 * This is the only point in the driver's life where every
			 * constraint is satisfied at once: the client's capture buffers
			 * already exist (so CMA is not eaten by a pool the client still
			 * needs), the engine has just done a full picture (so a cold
			 * domain cannot be the trigger), and the picture in the scratch
			 * buffer is exactly the block-mode image a reference has to be.
			 */
			if (vdec->use_dpb && vdec->cur_slot < 0 &&
			    !vdec->slots_prealloc && vdec->blk_cpu) {
				if (!mtk_vdec_slots_ensure(vdec, w, h)) {
					int s = mtk_vdec_slot_pick(vdec);

					if (s >= 0 &&
					    vdec->blk_size >=
						    vdec->slots[s].size) {
						vdec->cur_slot = s;
						memcpy(vdec->slots[s].cpu,
						       vdec->blk_cpu,
						       vdec->slots[s].size);
						dev_info(vdec->dev,
							 "dpb: pool created lazily, picture published into slot %d\n",
							 s);
					}
				} else {
					dev_warn_ratelimited(vdec->dev,
							     "no DPB pool yet, this picture stays scratch-only\n");
				}
			}
			/*
			 * R133: the freshly decoded picture is now a valid
			 * reference, keyed by the capture-buffer timestamp the
			 * client will put into decode_params.dpb[].reference_ts.
			 */
			if (vdec->cur_slot >= 0) {
				struct mtk_vdec_slot *s =
					&vdec->slots[vdec->cur_slot];

				/*
				 * R139: copy mode - the hardware decoded into
				 * the scratch buffer, so publish the block-mode
				 * bytes into the slot now.  Same layout, same
				 * size, a plain memcpy.
				 */
				if (vdec->dpb_copy && vdec->blk_cpu &&
				    vdec->blk_size >= s->size) {
					memcpy(s->cpu, vdec->blk_cpu, s->size);
					dev_info(vdec->dev,
						 "dpb: copied %zu bytes scratch->slot %d\n",
						 s->size, vdec->cur_slot);
				}
				s->valid = true;
				s->ts = vdec->cur_ts;
				s->pic_num = vdec->par_a4 & 0x7ffff;
				s->long_term = false;
				dev_info(vdec->dev,
					 "dpb: slot %d now holds frame_num=%u ts=%llu\n",
					 vdec->cur_slot, s->pic_num, s->ts);
			}
			/* this frame becomes the reference for the next one */
			vdec->ref_y[2] = vdec->ref_y[1];
			vdec->ref_y[1] = vdec->ref_y[0];
			vdec->ref_y[0] = (vdec->cur_slot >= 0)
					 ? vdec->slots[vdec->cur_slot].dma
					 : (vdec->detile ? vdec->blk_dma
							 : vdec->dst_dma);
		} else {
			/* R119: full register snapshot for the Android diff */
			mtk_vdec_dump_table(vdec, "decfail");
			mtk_vdec_hw_break(vdec);
		}

		/*
		 * R128: disarm before the video domain is clock-gated.  A
		 * level-triggered line that stays asserted with the clocks off
		 * is an interrupt storm, and a register read in the handler
		 * would hang the interconnect.
		 */
		if (vdec->irq_enabled) {
			disable_irq(vdec->irq);
			vdec->irq_enabled = false;
		}

		return done ? 0 : -ETIMEDOUT;
	}
}

static ssize_t mtk_vcodec_decode_write(struct file *file,
				       const char __user *ubuf,
				       size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	ret = mtk_vdec_decstart(vdec);
	mtk_vcodec_power_off(vdec);

	return ret == 0 ? len : ret;
}
/*
 * Minimal "v1 v2 v3 ..." parser: the kernel does not export strtok_r() in this
 * tree, and debugfs input is a handful of numbers, so parse it by hand.
 */
static unsigned int mtk_vdec_parse_words(char *buf, unsigned long *out,
					 unsigned int max)
{
	unsigned int n = 0;
	char *p = buf;

	while (*p && n < max) {
		while (*p == ' ' || *p == '\t' || *p == '\n')
			p++;
		if (!*p)
			break;
		out[n++] = simple_strtoul(p, &p, 0);
	}

	return n;
}

/*
 * "tune" -- write up to 16 words into vdec->tune[] so an experiment can change
 * the uncertain register fields (AVCVLD+0x84 base, first_mb_in_slice, POC)
 * without rebuilding the kernel.  Example:
 *     echo "0x8e00c007 0 0" > /sys/kernel/debug/mtk-vdec/tune
 */
static ssize_t mtk_vcodec_tune_write(struct file *file,
				     const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	char buf[256];
	unsigned long vals[ARRAY_SIZE(vdec->tune)];
	unsigned int n, i;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = mtk_vdec_parse_words(buf, vals, ARRAY_SIZE(vals));
	for (i = 0; i < n; i++)
		vdec->tune[i] = vals[i];

	dev_info(vdec->dev, "tune: %u value(s) set\n", n);
	return len;
}

/*
 * "regwrite" -- raw register poke, "blk off val" hex triplets, e.g.
 *     echo "23000 238 1" > /sys/kernel/debug/mtk-vdec/regwrite
 * Blocks: 20000 MISC, 21000 VLD, 21800 VLDTOP, 22000 MC, 23000 AVCVLD,
 * 24000 AVCMV, 25000 PP (offsets are absolute-in-window like these).
 */
static ssize_t mtk_vcodec_regwrite_write(struct file *file,
					 const char __user *ubuf,
					 size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	char buf[512];
	unsigned long vals[48];
	unsigned int n, i;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = mtk_vdec_parse_words(buf, vals, ARRAY_SIZE(vals));

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	for (i = 0; i + 2 < n; i += 3) {
		writel((u32)vals[i + 2],
		       vdec->base + (u32)vals[i] + (u32)vals[i + 1] -
			       VDEC_MAP_BASE);
		wmb();
		dev_info(vdec->dev, "regwrite: +%05lx = 0x%08lx\n",
			 vals[i] + vals[i + 1], vals[i + 2]);
	}

	mtk_vcodec_power_off(vdec);

	return len;
}

/* "status" -- the handshake registers that tell whether the engine ran. */
static int mtk_vcodec_status_show(struct seq_file *s, void *unused)
{
	struct mtk_vdec *vdec = s->private;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	seq_printf(s, "gcon(sys+00) = 0x%08x (bit0 cken, bit4 hw_active, bit8)\n",
		   mtk_vdec_sys_read(vdec, VDEC_SYS_0000));
	seq_printf(s, "irq          = %d (%s), %s, fires %d, events %u, storm %d, last isr status 0x%08x\n",
		   vdec->irq, vdec->irq_enabled ? "armed" : "idle",
		   (vdec->tune[12] & 1) ? "opt-in ON (tune[12] bit0)"
					: "opt-in off, polling",
		   atomic_read(&vdec->irq_count), vdec->irq_events,
		   vdec->irq_storm, vdec->irq_status);
	seq_printf(s, "sys+18       = 0x%08x\n",
		   mtk_vdec_sys_read(vdec, VDEC_SYS_0018));
	seq_printf(s, "misc+0a4     = 0x%08x (bit16 dec_done)\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_IRQ_CFG_REG));
	seq_printf(s, "vld+0e8      = 0x%08x (bit0 fetch ok)\n",
		   vdec_read(vdec, VDEC_BLK_VLD, 0x00e8));
	seq_printf(s, "vld+0f4      = 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_VLD, 0x00f4));
	seq_printf(s, "avc+238      = 0x%08x (trigger, self-clearing)\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0238));
	seq_printf(s, "avc+278      = 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278));
	seq_printf(s, "mc+850/854/858 = 0x%08x 0x%08x 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_MC, VDEC_MC_0850),
		   vdec_read(vdec, VDEC_BLK_MC, VDEC_MC_0854),
		   vdec_read(vdec, VDEC_BLK_MC, VDEC_MC_0858));
	seq_printf(s, "misc+03c/040 = 0x%08x 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_003C),
		   vdec_read(vdec, VDEC_BLK_MISC, VDEC_MISC_0040));
	seq_printf(s, "avc+270/274  = 0x%08x 0x%08x (err msg / complete)\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0270),
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0274));
	seq_printf(s, "avc+278/27c  = 0x%08x 0x%08x (state_info / 2nd barl)\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0278),
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x027c));
	seq_printf(s, "avc+280/284  = 0x%08x 0x%08x (err mask / err acc)\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0280),
		   vdec_read(vdec, VDEC_BLK_AVCVLD, 0x0284));
	seq_printf(s, "avc+84       = 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_AVCVLD, VDEC_AVCVLD_0084));
	seq_printf(s, "mc+028/02c/064 = 0x%08x 0x%08x 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_MC, 0x0028),
		   vdec_read(vdec, VDEC_BLK_MC, 0x002c),
		   vdec_read(vdec, VDEC_BLK_MC, 0x0064));
	seq_printf(s, "vld+110/e8/ec = 0x%08x 0x%08x 0x%08x\n",
		   vdec_read(vdec, VDEC_BLK_VLD, 0x0110),
		   vdec_read(vdec, VDEC_BLK_VLD, 0x00e8),
		   vdec_read(vdec, VDEC_BLK_VLD, 0x00ec));

	mtk_vcodec_power_off(vdec);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_vcodec_status);

/*
 * R110: dump exactly the register set that was sampled on stock Android while
 * it decoded a frame (notes/round103-evidence/android-state-idr-1080p.txt), so
 * the two states can be diffed one-to-one.  Only offsets that are known to be
 * side-effect free are read - no AVCVLD+0x2d8, no AVCMV+0x100..0x10c, no
 * VP8/VP9 blocks.
 */
static const struct { u32 blk; u32 off; } mtk_vdec_cmp_regs[] = {
	{ VDEC_BLK_MISC, 0x000 }, { VDEC_BLK_MISC, 0x004 },
	{ VDEC_BLK_MISC, 0x028 }, { VDEC_BLK_MISC, 0x03c },
	{ VDEC_BLK_MISC, 0x040 }, { VDEC_BLK_MISC, 0x054 },
	{ VDEC_BLK_MISC, 0x058 }, { VDEC_BLK_MISC, 0x084 },
	{ VDEC_BLK_MISC, 0x0a4 }, { VDEC_BLK_MISC, 0x0c8 },
	{ VDEC_BLK_MISC, 0x0cc }, { VDEC_BLK_MISC, 0x0ec },
	{ VDEC_BLK_MISC, 0x0f0 }, { VDEC_BLK_MISC, 0x0f4 },
	{ VDEC_BLK_MISC, 0x160 }, { VDEC_BLK_MISC, 0x178 },
	{ VDEC_BLK_VLD, 0x08c }, { VDEC_BLK_VLD, 0x0b0 },
	{ VDEC_BLK_VLD, 0x0b4 }, { VDEC_BLK_VLD, 0x0b8 },
	{ VDEC_BLK_VLD, 0x0c0 }, { VDEC_BLK_VLD, 0x0cc },
	{ VDEC_BLK_VLD, 0x0e8 }, { VDEC_BLK_VLD, 0x0f4 },
	{ VDEC_BLK_VLD, 0x108 }, { VDEC_BLK_VLD, 0x110 },
	{ VDEC_BLK_VLDTOP, 0x028 }, { VDEC_BLK_VLDTOP, 0x02c },
	{ VDEC_BLK_VLDTOP, 0x040 }, { VDEC_BLK_VLDTOP, 0x050 },
	{ VDEC_BLK_VLDTOP, 0x054 }, { VDEC_BLK_VLDTOP, 0x058 },
	{ VDEC_BLK_VLDTOP, 0x068 }, { VDEC_BLK_VLDTOP, 0x06c },
	{ VDEC_BLK_VLDTOP, 0x070 }, { VDEC_BLK_VLDTOP, 0x094 },
	{ VDEC_BLK_MC, 0x024 }, { VDEC_BLK_MC, 0x090 },
	{ VDEC_BLK_MC, 0x208 }, { VDEC_BLK_MC, 0x20c },
	{ VDEC_BLK_MC, 0x220 }, { VDEC_BLK_MC, 0x224 },
	{ VDEC_BLK_MC, 0x228 }, { VDEC_BLK_MC, 0x238 },
	{ VDEC_BLK_MC, 0x250 }, { VDEC_BLK_MC, 0x260 },
	{ VDEC_BLK_MC, 0x264 }, { VDEC_BLK_MC, 0x3dc },
	{ VDEC_BLK_MC, 0x45c }, { VDEC_BLK_MC, 0x4dc },
	{ VDEC_BLK_MC, 0x55c }, { VDEC_BLK_MC, 0x560 },
	{ VDEC_BLK_MC, 0x564 }, { VDEC_BLK_MC, 0x5e4 },
	{ VDEC_BLK_MC, 0x768 }, { VDEC_BLK_MC, 0x850 },
	{ VDEC_BLK_MC, 0x854 }, { VDEC_BLK_MC, 0x858 },
	{ VDEC_BLK_MC, 0x980 }, { VDEC_BLK_MC, 0xa20 },
	{ VDEC_BLK_MC, 0xa24 }, { VDEC_BLK_MC, 0xa5c },
	{ VDEC_BLK_MC, 0xa60 }, { VDEC_BLK_MC, 0xae8 },
	{ VDEC_BLK_MC, 0xaec }, { VDEC_BLK_MC, 0xaf4 },
	{ VDEC_BLK_MC, 0xb38 }, { VDEC_BLK_MC, 0xb3c },
	{ VDEC_BLK_MC, 0xb40 }, { VDEC_BLK_MC, 0xb48 },
	{ VDEC_BLK_AVCVLD, 0x088 }, { VDEC_BLK_AVCVLD, 0x08c },
	{ VDEC_BLK_AVCVLD, 0x090 }, { VDEC_BLK_AVCVLD, 0x094 },
	{ VDEC_BLK_AVCVLD, 0x098 }, { VDEC_BLK_AVCVLD, 0x09c },
	{ VDEC_BLK_AVCVLD, 0x0a0 }, { VDEC_BLK_AVCVLD, 0x0a4 },
	{ VDEC_BLK_AVCVLD, 0x084 },
	{ VDEC_BLK_AVCVLD, 0x228 }, { VDEC_BLK_AVCVLD, 0x234 },
	{ VDEC_BLK_AVCVLD, 0x238 }, { VDEC_BLK_AVCVLD, 0x280 },
	{ VDEC_BLK_AVCVLD, 0x28c }, { VDEC_BLK_AVCVLD, 0x2c8 },
	{ VDEC_BLK_AVCVLD, 0x2d0 }, { VDEC_BLK_AVCVLD, 0x2d4 },
	{ VDEC_BLK_AVCMV, 0x200 }, { VDEC_BLK_AVCMV, 0x204 },
	{ VDEC_BLK_AVCMV, 0x208 }, { VDEC_BLK_AVCMV, 0x20c },
	{ VDEC_BLK_AVCMV, 0x220 },
	{ VDEC_BLK_PP, 0x804 }, { VDEC_BLK_PP, 0xc98 },
};

/*
 * R119: dump the same register set the debugfs "cmp" file reads, but from inside
 * the job while the block is still powered, so a failed picture can be compared
 * against the stock-Android steady-state dump register by register.
 */
static void mtk_vdec_dump_table(struct mtk_vdec *vdec, const char *tag)
{
	char line[256];
	unsigned int k;
	int n = 0;

	line[0] = 0;
	for (k = 0; k < ARRAY_SIZE(mtk_vdec_cmp_regs); k++) {
		n += scnprintf(line + n, sizeof(line) - n, "%05x %05x %08x | ",
			       mtk_vdec_cmp_regs[k].blk,
			       mtk_vdec_cmp_regs[k].off,
			       vdec_read(vdec, mtk_vdec_cmp_regs[k].blk,
					 mtk_vdec_cmp_regs[k].off));
		if (n > 150 || k + 1 == ARRAY_SIZE(mtk_vdec_cmp_regs)) {
			dev_info(vdec->dev, "%s: %s\n", tag, line);
			line[0] = 0;
			n = 0;
		}
	}
}

static int mtk_vcodec_cmp_show(struct seq_file *s, void *unused)
{
	struct mtk_vdec *vdec = s->private;
	unsigned int k;
	int ret;

	ret = mtk_vcodec_power_on(vdec);
	if (ret)
		return ret;

	for (k = 0; k < ARRAY_SIZE(mtk_vdec_cmp_regs); k++)
		seq_printf(s, "%05x %05x %08x\n",
			   mtk_vdec_cmp_regs[k].blk, mtk_vdec_cmp_regs[k].off,
			   vdec_read(vdec, mtk_vdec_cmp_regs[k].blk,
				     mtk_vdec_cmp_regs[k].off));

	mtk_vcodec_power_off(vdec);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_vcodec_cmp);

/*
 * R106: raw physical-register peek/poke through a private ioremap, so the
 * memory-path blocks can be inspected and poked from user space without
 * rebuilding the kernel:
 *     echo "10205210 8"       > /sys/kernel/debug/mtk-vdec/phys
 *     echo "10205210 00000000" > /sys/kernel/debug/mtk-vdec/physwrite
 * Restricted to the peripheral window 0x10000000..0x18000000.
 */
#define MTK_VDEC_PHYS_MIN	0x10000000u
#define MTK_VDEC_PHYS_MAX	0x18000000u

static ssize_t mtk_vcodec_phys_write(struct file *file,
				     const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	char buf[128];
	unsigned long vals[2];
	unsigned int n, i;
	void __iomem *m;
	u32 addr, cnt;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = mtk_vdec_parse_words(buf, vals, 2);
	if (n < 2)
		return -EINVAL;

	addr = (u32)vals[0] & ~3u;
	cnt = (u32)vals[1];
	if (addr < MTK_VDEC_PHYS_MIN || addr >= MTK_VDEC_PHYS_MAX)
		return -EINVAL;
	if (!cnt || cnt > 32)
		cnt = 32;

	m = ioremap(addr, cnt * 4);
	if (!m)
		return -ENOMEM;

	{
		char line[192];
		int o = 0;

		line[0] = '\0';
		for (i = 0; i < cnt && o < (int)sizeof(line) - 12; i++)
			o += snprintf(line + o, sizeof(line) - o, " %08x",
				      readl(m + i * 4));
		dev_info(vdec->dev, "phys %08x:%s\n", addr, line);
	}
	iounmap(m);

	return len;
}

static ssize_t mtk_vcodec_physwrite_write(struct file *file,
					  const char __user *ubuf,
					  size_t len, loff_t *ppos)
{
	struct mtk_vdec *vdec = file->private_data;
	char buf[128];
	unsigned long vals[2];
	unsigned int n;
	void __iomem *m;
	u32 addr, val;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = mtk_vdec_parse_words(buf, vals, 2);
	if (n < 2)
		return -EINVAL;

	addr = (u32)vals[0] & ~3u;
	val = (u32)vals[1];
	if (addr < MTK_VDEC_PHYS_MIN || addr >= MTK_VDEC_PHYS_MAX)
		return -EINVAL;

	m = ioremap(addr, 4);
	if (!m)
		return -ENOMEM;

	writel(val, m);
	wmb();
	dev_info(vdec->dev, "physwrite %08x = %08x (readback %08x)\n",
		 addr, val, readl(m));
	iounmap(m);

	return len;
}

static const struct file_operations mtk_vcodec_tune_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_tune_write,
};

static const struct file_operations mtk_vcodec_regwrite_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_regwrite_write,
};

static const struct file_operations mtk_vcodec_decode_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_decode_write,
};

static const struct file_operations mtk_vcodec_fetch_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_fetch_write,
};

static const struct file_operations mtk_vcodec_bringup_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_bringup_write,
};

static const struct file_operations mtk_vcodec_soft_reset_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_soft_reset_write,
};

static const struct file_operations mtk_vcodec_phys_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_phys_write,
};

static const struct file_operations mtk_vcodec_physwrite_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.write		= mtk_vcodec_physwrite_write,
};

static void mtk_vcodec_debugfs_init(struct mtk_vdec *vdec)
{
	vdec->debugfs = debugfs_create_dir("mtk-vdec", NULL);
	if (IS_ERR_OR_NULL(vdec->debugfs)) {
		vdec->debugfs = NULL;
		return;
	}

	debugfs_create_file("summary", 0444, vdec->debugfs, vdec,
			    &mtk_vcodec_summary_fops);
	debugfs_create_file("regs", 0444, vdec->debugfs, vdec,
			    &mtk_vcodec_regs_fops);
	debugfs_create_file("nonzero", 0444, vdec->debugfs, vdec,
			    &mtk_vcodec_nonzero_fops);
	debugfs_create_file("soft_reset", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_soft_reset_fops);
	debugfs_create_file("bringup", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_bringup_fops);
	debugfs_create_file("fetch", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_fetch_fops);
	debugfs_create_file("decode", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_decode_fops);
	debugfs_create_file("tune", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_tune_fops);
	debugfs_create_file("regwrite", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_regwrite_fops);
	debugfs_create_file("status", 0444, vdec->debugfs, vdec,
			    &mtk_vcodec_status_fops);
	debugfs_create_file("phys", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_phys_fops);
	debugfs_create_file("physwrite", 0200, vdec->debugfs, vdec,
			    &mtk_vcodec_physwrite_fops);
	debugfs_create_file("cmp", 0444, vdec->debugfs, vdec,
			    &mtk_vcodec_cmp_fops);
}

/* --------------------------------------------------------- format helpers */

static bool mtk_vdec_is_cap(u32 type)
{
	return type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
}

/*
 * video_ioctl2 hands us file->private_data, which is &ctx->fh, not the context
 * itself.  Note that this tree routes VIDIOC_G_FMT/VIDIOC_S_FMT through
 * v4l_g_fmt()/v4l_s_fmt(), and those wrappers invoke the *_mplane() operations
 * with a NULL fh (drivers/media/v4l2-core/v4l2-ioctl.c), so the context may
 * have to be recovered from the file handle instead.
 */
static struct mtk_vdec_ctx *mtk_vdec_ctx(struct file *file, void *priv)
{
	void *fh = priv;

	if (!fh)
		fh = file->private_data;
	if (!fh)
		return NULL;

	return container_of(fh, struct mtk_vdec_ctx, fh);
}

static const struct mtk_vdec_fmt *mtk_vdec_find_fmt(u32 fourcc, u32 type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_vdec_formats); i++)
		if (mtk_vdec_formats[i].fourcc == fourcc &&
		    mtk_vdec_formats[i].type == type)
			return &mtk_vdec_formats[i];

	return NULL;
}

static void mtk_vdec_set_default_fmt(struct v4l2_pix_format_mplane *fmt,
				     u32 type, u32 fourcc)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = MTK_VDEC_DEFAULT_W;
	fmt->height = MTK_VDEC_DEFAULT_H;
	fmt->pixelformat = fourcc;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_REC709;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_709;
	fmt->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_709;
	fmt->num_planes = 1;

	if (mtk_vdec_is_cap(type)) {
		fmt->plane_fmt[0].bytesperline = fmt->width;
		fmt->plane_fmt[0].sizeimage = fmt->width * fmt->height * 3 / 2;
	} else {
		fmt->plane_fmt[0].bytesperline = 0;
		fmt->plane_fmt[0].sizeimage = MTK_VDEC_MAX_FRAME;
	}
}

static void mtk_vdec_try_fmt(struct v4l2_pix_format_mplane *fmt, u32 type)
{
	const struct mtk_vdec_fmt *f =
		mtk_vdec_find_fmt(fmt->pixelformat, type);

	if (!f)
		f = mtk_vdec_is_cap(type) ? &mtk_vdec_formats[1]
					  : &mtk_vdec_formats[0];

	fmt->pixelformat = f->fourcc;
	fmt->num_planes = 1;
	fmt->field = V4L2_FIELD_NONE;

	fmt->width = clamp_t(u32, fmt->width, 16, MTK_VDEC_MAX_W);
	fmt->height = clamp_t(u32, fmt->height, 16, MTK_VDEC_MAX_H);
	fmt->width = ALIGN(fmt->width, 16);
	/*
	 * R148: do NOT align the CAPTURE height up.  It is the *visible* height
	 * the client parsed out of the SPS (frame cropping applied), and the
	 * driver de-tiles only that many rows with chroma packed right after
	 * them - so a 1920x1080 stream gets a genuine 1920x1080 buffer even
	 * though the hardware decodes 1088 rows.  The OUTPUT (bitstream) side
	 * keeps 16-line alignment, because there it describes the coded picture.
	 */
	if (!mtk_vdec_is_cap(type))
		fmt->height = ALIGN(fmt->height, 16);

	if (mtk_vdec_is_cap(type)) {
		u32 size = fmt->width * fmt->height * 3 / 2;

		fmt->plane_fmt[0].bytesperline = fmt->width;
		fmt->plane_fmt[0].sizeimage = max(fmt->plane_fmt[0].sizeimage,
						  size);
	} else {
		fmt->plane_fmt[0].bytesperline = 0;
		fmt->plane_fmt[0].sizeimage =
			clamp_t(u32, fmt->plane_fmt[0].sizeimage, 4096,
				MTK_VDEC_MAX_FRAME);
	}

	/*
	 * R126: a video format must never come back with "default" colorimetry.
	 * The bitstream itself carries the truth for a decoder (VUI), but the
	 * stateless UAPI has no way to hand it to us, so decode assumes the H.264
	 * default of limited-range BT.709 - same as the ffmpeg reference this
	 * driver is validated against.
	 */
	if (fmt->colorspace == V4L2_COLORSPACE_DEFAULT)
		fmt->colorspace = V4L2_COLORSPACE_REC709;
	if (fmt->ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT)
		fmt->ycbcr_enc = V4L2_YCBCR_ENC_709;
	if (fmt->quantization == V4L2_QUANTIZATION_DEFAULT)
		fmt->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	if (fmt->xfer_func == V4L2_XFER_FUNC_DEFAULT)
		fmt->xfer_func = V4L2_XFER_FUNC_709;
}

/* ------------------------------------------------------------- queue ops - */

static int mtk_vdec_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				unsigned int *num_planes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(q);
	const struct v4l2_pix_format_mplane *fmt =
		mtk_vdec_is_cap(q->type) ? &ctx->cap_fmt : &ctx->out_fmt;
	unsigned int size = fmt->plane_fmt[0].sizeimage;

	/*
	 * R126: cap the buffer count.  vb2-dma-contig allocates one physically
	 * contiguous block per buffer (3.1 MB for 1080p NV12, order 9), and a
	 * request for VIDEO_MAX_FRAME (32) buffers - exactly what
	 * v4l2-compliance's CREATE_BUFS test asks for - cannot be satisfied on a
	 * 2 GB phone: the allocator gives up, the queue ends up empty and the
	 * test reports a driver bug.  A stateless decoder never needs more than a
	 * DPB's worth, so report the real cap instead of failing.
	 */
	if (*num_buffers > MTK_VDEC_MAX_BUFS)
		*num_buffers = MTK_VDEC_MAX_BUFS;

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < size)
			return -EINVAL;
		return 0;
	}

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int mtk_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *fmt =
		mtk_vdec_is_cap(vb->vb2_queue->type) ? &ctx->cap_fmt
						    : &ctx->out_fmt;

	if (vb2_plane_size(vb, 0) < fmt->plane_fmt[0].sizeimage)
		return -EINVAL;

	return 0;
}

static void mtk_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

/*
 * R144: the Request API.
 *
 * A mainline stateless decoder has no picture state of its own: SPS, PPS, slice
 * and decode parameters arrive together with the access unit they describe.  The
 * V4L2 way to express that is a media request that owns the output buffer *and*
 * the controls for it, queued atomically - the pattern the in-tree MTK VPU
 * decoder, rkvdec and hantro all follow, and the only interface that cannot pair
 * a frame with another frame's parameters.  GStreamer's v4l2slh264dec refuses to
 * bind without V4L2_BUF_CAP_SUPPORTS_REQUESTS, which vb2 exports from
 * vb2_queue::supports_requests.
 *
 * The driver-side contract is four small pieces:
 *   - src_vq->supports_requests = true (OUTPUT queue only, see queue_init),
 *   - buf_out_validate, called once per buffer queued through a request,
 *   - buf_request_complete, called by vb2 when a buffer that was bound to a
 *     request gets canceled before the driver ever saw it,
 *   - apply/complete of the request's control handler around the job, which is
 *     what makes the stateless controls per-picture instead of global state.
 */
static int mtk_vdec_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	/* H.264 pictures are progressive; M2M wants an explicit field value. */
	vbuf->field = V4L2_FIELD_NONE;

	return 0;
}

static void mtk_vdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	/*
	 * NULL-safe: vb2 calls this for every buffer that was bound to a request
	 * and then canceled, and a buffer queued the classic way has no request.
	 */
	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

static int mtk_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(q);
	struct mtk_vdec *vdec = ctx->vdec;
	struct vb2_queue *other;

	/*
	 * R143: one *streaming* context at a time.
	 *
	 * The hardware program and every decode-time buffer address are per
	 * device, so a second streaming context would overwrite the first one's
	 * state.  Refusing here keeps `open()` unlimited (V4L2 expects that) while
	 * still making the impossible situation impossible.
	 */
	mutex_lock(&vdec->engine_lock);
	if (vdec->engine_ctx && vdec->engine_ctx != ctx) {
		mutex_unlock(&vdec->engine_lock);
		dev_warn_ratelimited(vdec->dev,
				     "engine busy: another context is streaming\n");
		return -EBUSY;
	}
	vdec->engine_ctx = ctx;
	mutex_unlock(&vdec->engine_lock);

	/*
	 * A decoder needs both queues running before a job can be scheduled; if
	 * the other queue is already streaming we may start submitting jobs.
	 */
	other = mtk_vdec_is_cap(q->type) ?
		v4l2_m2m_get_vq(ctx->m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) :
		v4l2_m2m_get_vq(ctx->m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (other && vb2_is_streaming(other))
		v4l2_m2m_try_schedule(ctx->m2m_ctx);

	return 0;
}

static void mtk_vdec_stop_streaming(struct vb2_queue *q)
{
	struct mtk_vdec_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	/*
	 * R126: one queue per call - draining both lists here would steal the
	 * other queue's buffers and return them to the wrong vb2 queue.
	 *
	 * Only buffers the driver actually owns (state ACTIVE) may be handed back
	 * with vb2_buffer_done(); a buffer queued while the queue was not
	 * streaming is still VB2_BUF_STATE_QUEUED and videobuf2 returns it to user
	 * space itself after we return.  Marking it done here tripped the state
	 * WARN inside vb2_buffer_done() on every close.
	 */
	if (q->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		while ((buf = v4l2_m2m_src_buf_remove(ctx->m2m_ctx))) {
			/*
			 * R144: a buffer that came in through a media request owns
			 * a control-handler object in that request; dropping the
			 * buffer without completing it leaves the request forever
			 * short of one object, so poll() on its fd never returns.
			 */
			v4l2_ctrl_request_complete(buf->vb2_buf.req_obj.req,
						   &ctx->ctrl_handler);
			if (buf->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		}
	} else {
		while ((buf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx))) {
			v4l2_ctrl_request_complete(buf->vb2_buf.req_obj.req,
						   &ctx->ctrl_handler);
			if (buf->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		}
	}
}

static const struct vb2_ops mtk_vdec_qops = {
	.queue_setup		= mtk_vdec_queue_setup,
	.buf_out_validate	= mtk_vdec_buf_out_validate,
	.buf_prepare		= mtk_vdec_buf_prepare,
	.buf_queue		= mtk_vdec_buf_queue,
	.buf_request_complete	= mtk_vdec_buf_request_complete,
	.start_streaming	= mtk_vdec_start_streaming,
	.stop_streaming		= mtk_vdec_stop_streaming,
};

static int mtk_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			       struct vb2_queue *dst_vq)
{
	struct mtk_vdec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &mtk_vdec_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->is_output = 1;
	src_vq->lock = &ctx->vdec->lock;
	src_vq->dev = ctx->vdec->dev;
	/*
	 * R144: request support lives on the OUTPUT queue: a request carries the
	 * coded picture plus the stateless controls that describe it.  The
	 * CAPTURE queue is the DPB side and stays driver-owned, which is also
	 * what the in-tree MTK VPU decoder does.
	 *
	 * Note the asymmetry: supports_requests *without* requires_requests.  A
	 * plain qbuf (no request fd) keeps working, which is what our own probe
	 * uses for the byte-exact regression tests; vb2 forbids mixing the two
	 * modes inside one stream (uses_qbuf / uses_requests), so a client picks
	 * one and keeps it.
	 */
	src_vq->supports_requests = true;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &mtk_vdec_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->is_output = 0;
	dst_vq->lock = &ctx->vdec->lock;
	dst_vq->dev = ctx->vdec->dev;

	return vb2_queue_init(dst_vq);
}

/* -------------------------------------------------------------- m2m job - */

static void mtk_vdec_device_run(void *priv)
{
	struct mtk_vdec_ctx *ctx = priv;
	struct mtk_vdec *v = ctx->vdec;
	int ret;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_decode_params *dp;
	struct v4l2_ctrl_h264_slice_params *sh = NULL;
	struct vb2_v4l2_buffer *src, *dst;
	struct vb2_buffer *vb;
	struct media_request *src_req = NULL;
	const u8 *buf;
	u32 len;

	src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);

	/*
	 * R115: stage markers.  A wrong picture program does not just fail - it
	 * can hang the AXI interconnect and take the whole phone down, so the
	 * only way to learn how far the job got is to print (and thereby push to
	 * the USB-serial console) one line per stage.  cmdline now carries
	 * console=ttyGS0 so these survive the crash on the host side.
	 */
	dev_info(v->dev, "job%u: enter device_run src=%p dst=%p\n",
		 ctx->jobs, src, dst);

	/*
	 * R144: stateless Request API.
	 *
	 * When the picture came in through a media request, its SPS/PPS/slice and
	 * decode-parameter controls live in that request, not in the handler's
	 * current values.  They have to be applied to the handler before the first
	 * ctrl is read below (dp is read two lines further down), and they have to
	 * be completed before the source buffer is handed back - that buffer
	 * completion is what wakes poll() on the request fd.  Both ends therefore
	 * stay inside this function: the driver programs and waits for the whole
	 * picture synchronously here.
	 */
	if (src) {
		src_req = src->vb2_buf.req_obj.req;
		if (src_req) {
			ret = v4l2_ctrl_request_setup(src_req,
						      &ctx->ctrl_handler);
			if (ret) {
				dev_err(v->dev,
					"job%u: request control setup failed: %d\n",
					ctx->jobs, ret);
				goto job_done;
			}
		}
	}

	/*
	 * R111: the decode-parameter control has to be resolved *before* the
	 * per-picture words are computed.  It used to be read only in the
	 * trailing debug print, so par_98/par_9c and pic_idr were built from an
	 * uninitialised pointer - which is why the driver programmed slice_type 5
	 * (P) for an IDR and left the reference tables 2/3 at zero.
	 */
	dp = ctx->ctrl_dpb && ctx->ctrl_dpb->p_cur.p ?
	     ctx->ctrl_dpb->p_cur.p_h264_decode_params : NULL;

	/*
	 * Hand the hardware driver-owned *coherent* buffers when the coherent
	 * pool could provide them; otherwise fall back to the vb2 buffers and
	 * make the cache state explicit with dma_sync calls.  The m2m buffers
	 * may be write-combined, so CPU writes can still sit in the WC buffer
	 * when the VDEC engine starts scanning -- the vendor userspace path
	 * always uses uncached ion memory instead.
	 */
	{
		void *sbuf = vb2_plane_vaddr(&src->vb2_buf, 0);
		dma_addr_t sdma =
			vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);

		len = vb2_get_plane_payload(&src->vb2_buf, 0);
		if (v->bs_coh_cpu && sbuf && len && len <= v->bs_coh_size) {
			/*
			 * R121: terminate the access unit with a dummy following start
			 * code.  The VLD front end detects "end of picture" by running
			 * into the *next* start code (AVCVLD+0x270 = NO_NEXT_START_CODE
			 * when it reaches the window end instead), and a bare single-NAL
			 * test stream like ours has none.  A real stream always has a
			 * following NAL, so this only recreates the vendor's situation.
			 * tune[8] = 1 disables it (A/B).
			 */
			memcpy(v->bs_coh_cpu, sbuf, len);
			if (v->tune[8] != 1 && len + 6 <= v->bs_coh_size) {
				u8 *p = (u8 *)v->bs_coh_cpu + len;

				p[0] = 0x00;
				p[1] = 0x00;
				p[2] = 0x01;
				p[3] = 0x09;	/* AUD NAL unit */
				p[4] = 0xa0;
				p[5] = 0x00;
				len += 5;
			}
			mb();
			v->bs_dma = v->bs_coh_dma;
			v->bs_size = len;
		} else {
			if (sbuf && len)
				dma_sync_single_for_device(v->dev, sdma, len,
							   DMA_TO_DEVICE);
			v->bs_dma = sdma;
			v->bs_size = len;
		}
		v->bs_base = v->bs_dma;

		if (v->fb_coh_cpu) {
			v->dst_dma = v->fb_coh_dma;
			v->dst_vaddr = v->fb_coh_cpu;
			v->dst_size = v->fb_coh_size;
			memset(v->fb_coh_cpu, 0, min_t(size_t, v->fb_coh_size,
						       SZ_4M));
			wmb();
		} else {
			/*
			 * R122: the cache maintenance must cover the whole CAPTURE
			 * buffer.  It used to pass fb_coh_size, which is 0 on this
			 * board, so neither the pre-decode invalidate nor the
			 * post-decode invalidate touched anything and the CPU read
			 * whatever stale cache lines were there - a "decoded" frame
			 * looked like uniform noise even when the picture completed.
			 */
			v->dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
			v->dst_vaddr = vb2_plane_vaddr(&dst->vb2_buf, 0);
			v->dst_size = vb2_plane_size(&dst->vb2_buf, 0);
			dma_sync_single_for_device(v->dev, v->dst_dma,
						   v->dst_size, DMA_FROM_DEVICE);
		}
	}
	if (ctx->ctrl_sps && ctx->ctrl_sps->p_cur.p) {
		const struct v4l2_ctrl_h264_sps *sps = ctx->ctrl_sps->p_cur.p_h264_sps;

		ctx->vdec->pic_w = (sps->pic_width_in_mbs_minus1 + 1) * 16;
		ctx->vdec->pic_h = (sps->pic_height_in_map_units_minus1 + 1) * 16 *
				   (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2);
		ctx->vdec->pic_profile = sps->profile_idc;

		/* AVCVLD+0x88: SPS fields, exactly as H264_HAL_SetSPSAVLD packs them */
		v->par_88 = (sps->chroma_format_idc & 0x3) |
			    ((sps->log2_max_frame_num_minus4 & 0xf) << 2) |
			    ((sps->pic_order_cnt_type & 0x3) << 6) |
			    ((sps->log2_max_pic_order_cnt_lsb_minus4 & 0xf) << 8) |
			    (!!(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO) << 12) |
			    ((sps->max_num_ref_frames & 0x1f) << 13) |
			    (!!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) << 18) |
			    (!!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD) << 19) |
			    (!!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) << 20) |
			    BIT(21);

		/* VLDTOP+0x68: picture size in macroblocks */
		v->par_68 = (sps->pic_width_in_mbs_minus1 & 0xffff) |
			    ((sps->pic_height_in_map_units_minus1 & 0xffff) << 16);

		/*
		 * R107: dump the SPS the stateless client handed us, so a UAPI
		 * struct mismatch (userspace built against an older
		 * v4l2_ctrl_h264_sps) shows up as a wrong word instead of a
		 * mysterious decode failure.
		 */
		dev_info(v->dev,
			 "sps: profile=%u chroma=%u log2fn=%u poc=%u log2poc=%u refs=%u delta0=%u flags=0x%x %ux%u par88=%08x\n",
			 sps->profile_idc, sps->chroma_format_idc,
			 sps->log2_max_frame_num_minus4, sps->pic_order_cnt_type,
			 sps->log2_max_pic_order_cnt_lsb_minus4,
			 sps->max_num_ref_frames,
			 !!(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO),
			 sps->flags, (sps->pic_width_in_mbs_minus1 + 1) * 16,
			 (sps->pic_height_in_map_units_minus1 + 1) * 16 *
			 (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2),
			 v->par_88);
		/*
		 * AVCVLD+0xa0: "2 * MaxFrameNum" for a frame picture.  Ground
		 * truth on a 1080p baseline stream shows 0x10 for
		 * log2_max_frame_num_minus4 = 0, i.e. 1 << (log2 + 4), not 2 <<.
		 */
		v->par_a0 = 1u << (sps->log2_max_frame_num_minus4 + 4);

		/*
		 * R148: publish into the geometry the client asked for.
		 *
		 * pic_w/pic_h are now the coded (= aligned) size from the SPS, so
		 * that is known here.  cap_fmt carries the visible size the client
		 * passed in S_FMT(CAPTURE) - usually the SPS size minus the H.264
		 * frame-cropping offsets, e.g. 1920x1080 for a coded 1920x1088.
		 * The de-tile writes exactly dst_h luma rows and puts chroma right
		 * after them, so the capture buffer really is 1920x1080.
		 *
		 * Two safety clamps: never larger than the coded picture, and never
		 * larger than the buffer the client allocated (a mismatch here must
		 * degrade to the coded geometry, not write past the vb2 plane).
		 */
		v->dst_w = min(ctx->cap_fmt.width, v->pic_w);
		v->dst_h = min(ctx->cap_fmt.height, v->pic_h);
		if (v->dst_w && v->dst_h && v->dst_size &&
		    (size_t)v->dst_w * v->dst_h * 3 / 2 > v->dst_size) {
			dev_warn_ratelimited(v->dev,
					     "capture %ux%u needs %zu bytes, plane has %zu: keeping the coded geometry\n",
					     v->dst_w, v->dst_h,
					     (size_t)v->dst_w * v->dst_h * 3 / 2,
					     v->dst_size);
			v->dst_w = v->pic_w;
			v->dst_h = v->pic_h;
		}
	}

	if (ctx->ctrl_pps && ctx->ctrl_pps->p_cur.p) {
		const struct v4l2_ctrl_h264_pps *pps = ctx->ctrl_pps->p_cur.p_h264_pps;
		s8 second = pps->second_chroma_qp_index_offset;

		/*
		 * R125: the hardware applies the "second" chroma QP offset to Cr
		 * unconditionally, but H.264 only defines it for 4:4:4 - for
		 * 4:2:0 Cr uses chroma_qp_index_offset exactly like Cb.  Left at
		 * the client's value (0 for a PPS without the high-profile
		 * extension) Cr is dequantised at QP+0 while Cb uses
		 * QP+chroma_qp_index_offset, and every Cr residual is scaled by
		 * 2^(offset/6): with the usual x264 offset of -2 that is 1.26x,
		 * which showed up as "U is byte-exact, V is 26% too contrasty".
		 */
		if (!ctx->ctrl_sps || !ctx->ctrl_sps->p_cur.p ||
		    ctx->ctrl_sps->p_cur.p_h264_sps->chroma_format_idc != 3)
			second = pps->chroma_qp_index_offset;

		/* AVCVLD+0x90: PPS fields (H264_HAL_SetPPSAVLD) */
		v->par_90 = !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) |
			    (!!(pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) << 1) |
			    (!!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) << 2) |
			    ((pps->weighted_bipred_idc & 0x3) << 3) |
			    ((pps->pic_init_qp_minus26 & 0x3f) << 5) |
			    ((pps->chroma_qp_index_offset & 0x1f) << 11) |
			    (!!(pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) << 16) |
			    (!!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED) << 17) |
			    (!!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) << 18) |
			    ((second & 0x1f) << 19);
		dev_info(v->dev,
			 "pps: qp=%d chroma=%d second=%d(used %d) dblk_present=%u t8x8=%u par90=%08x\n",
			 pps->pic_init_qp_minus26, pps->chroma_qp_index_offset,
			 pps->second_chroma_qp_index_offset, second,
			 !!(pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT),
			 !!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE),
			 v->par_90);

		/* AVCVLD+0x94: default active reference counts */
		v->par_94 = (pps->num_ref_idx_l0_default_active_minus1 & 0x1f) |
			    ((pps->num_ref_idx_l1_default_active_minus1 & 0x1f) << 5);
	}

	/*
	 * AVCVLD+0x98 / +0x8c: slice header words.
	 *
	 * R126: both now come from the stateless control, which is what the
	 * standard UAPI is for.  The vendor merge (vVDEC_HAL_H264_SetSHDRAVLD1)
	 * splits one 32-bit word across two registers:
	 *   +0x8c[12:0] = first_mb_in_slice
	 *   +0x98[16:13] slice_type | 17 field_pic | 18 bottom_field |
	 *                19 direct_sp | 24:20 ref_l0-1 | 29:25 ref_l1-1
	 * Stock Android on an I picture: +0x98 = 0x0020e000 (slice_type 7,
	 * ref_l0-1 = 2).
	 */
	{
		u32 idr = (dp && (dp->flags &
				  V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC));
		u32 slice_type, l0, l1;

		/*
		 * R126: a compound control always owns a payload once it exists -
		 * one the client never touched is simply all zeros.  header_bit_size
		 * can never be 0 for a real slice header (it covers at least the NAL
		 * header byte), so that is the "user space provided slice params"
		 * test; tune[] is the fallback while a client still does not send
		 * them.
		 */
		if (ctx->ctrl_slice && ctx->ctrl_slice->p_cur.p) {
			sh = ctx->ctrl_slice->p_cur.p_h264_slice_params;
			if (!sh->header_bit_size)
				sh = NULL;
		}

		slice_type = sh ? sh->slice_type : (idr ? 7 : 5);
		if (sh) {
			l0 = sh->num_ref_idx_l0_active_minus1 & 0x1f;
			l1 = sh->num_ref_idx_l1_active_minus1 & 0x1f;
		} else {
			l0 = ctx->ctrl_pps && ctx->ctrl_pps->p_cur.p ?
			     (ctx->ctrl_pps->p_cur.p_h264_pps->num_ref_idx_l0_default_active_minus1 & 0x1f) : 0;
			l1 = ctx->ctrl_pps && ctx->ctrl_pps->p_cur.p ?
			     (ctx->ctrl_pps->p_cur.p_h264_pps->num_ref_idx_l1_default_active_minus1 & 0x1f) : 0;
		}

		v->par_98 = ((slice_type & 0xf) << 13) | (l0 << 20) | (l1 << 25);
		v->par_8c = sh ? (sh->first_mb_in_slice & 0x1fff) : 0;

		/*
		 * Bits the entropy decoder must skip: the start code (24) plus
		 * the whole slice NAL up to slice_data().  header_bit_size is
		 * defined from the NAL header byte, so this is exact.
		 */
		v->hdr_bits = sh ? 24 + sh->header_bit_size : 0;
	}

	/*
	 * AVCVLD+0x9c: SHDR_2.  Layout is authoritative now (LDVT
	 * vVDEC_HAL_H264_SetSHDRAVLD2):
	 *   0..6 slice_qp_delta | 7..8 disable_deblocking_filter_idc |
	 *   9..12 slice_alpha_c0_offset_div2 | 13..16 slice_beta_offset_div2 |
	 *   17..18 nal_ref_idc | 19 is_IDR | 20..21 cabac_init_idc
	 * Stock Android on an IDR: 0x000e0079 (nal_ref_idc 3, idr, qp -3).
	 */
	{
		u32 nr = dp ? (dp->nal_ref_idc & 0x3) : 3;
		u32 idr = (dp && (dp->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC));

		v->par_9c = ((nr & 0x3) << 17) | (idr ? BIT(19) : 0);
		/*
		 * R123: the low 17 bits of AVCVLD+0x9c are the rest of the slice
		 * header: slice_qp_delta[6:0] | disable_deblocking_filter_idc[8:7]
		 * | slice_alpha_c0_offset_div2[12:9] |
		 * slice_beta_offset_div2[16:13].  Without the QP delta the hardware
		 * dequantises with pic_init_qp (23) instead of the real QP (5 on the
		 * x264 test streams, where slice_qp_delta is -18), which over-
		 * amplifies every residual and turns the picture into saturated
		 * stripes.
		 *
		 * R126: filled from the slice parameters (cabac_init_idc too);
		 * tune[9] still overrides the whole low half for A/B tests.
		 */
		if (sh)
			v->par_9c |= (sh->slice_qp_delta & 0x7f) |
				     ((sh->disable_deblocking_filter_idc & 0x3) << 7) |
				     ((sh->slice_alpha_c0_offset_div2 & 0xf) << 9) |
				     ((sh->slice_beta_offset_div2 & 0xf) << 13) |
				     ((sh->cabac_init_idc & 0x3) << 20);
		if (v->tune[9])
			v->par_9c |= v->tune[9] & 0x1ffff;
		v->pic_idr = !!idr;
		/* frame picture: A4 = frame_num */
		v->par_a4 = dp ? dp->frame_num : 0;
	}

	/*
	 * The register program is not implemented yet, but the stateless
	 * controls are wired up already: dump what user space handed us so the
	 * parsing side can be validated on real hardware.
	 */
	if (ctx->ctrl_sps && ctx->ctrl_sps->p_cur.p && ctx->jobs < 3) {
		sps = ctx->ctrl_sps->p_cur.p_h264_sps;
		vb = &src->vb2_buf;
		len = vb2_get_plane_payload(vb, 0);
		buf = vb2_plane_vaddr(vb, 0);
		dev_info(ctx->vdec->dev,
			 "job%u: bs=%u B %02x%02x%02x%02x sps profile=%u level=%u %ux%u cfi=%u frame_mbs_only=%u frame_num=%u idr=%u\n",
			 ctx->jobs, len,
			 buf && len > 0 ? buf[0] : 0, buf && len > 1 ? buf[1] : 0,
			 buf && len > 2 ? buf[2] : 0, buf && len > 3 ? buf[3] : 0,
			 sps->profile_idc, sps->level_idc,
			 (sps->pic_width_in_mbs_minus1 + 1) * 16,
			 (sps->pic_height_in_map_units_minus1 + 1) * 16 *
				(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ?
				 1 : 2),
			 sps->chroma_format_idc,
			 !!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY),
			 dp ? dp->frame_num : 0,
			 dp ? !!(dp->flags &
				 V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) : 0);
	}
	ctx->jobs++;

	/*
	 * R133/R135: DPB bookkeeping for this picture, before the register
	 * program is built.  Everything the MC block needs to know about the
	 * references comes from the stateless controls:
	 *
	 *   slice_params.ref_pic_list0[i].index -> decode_params.dpb[]
	 *   dpb[j].reference_ts                -> block-mode slot of that frame
	 *
	 * The slot this picture is decoded into becomes the next reference.
	 *
	 * R142: P frames are now ON by default - `tune[13] bit0` and the module
	 * parameter `dpb=0` both turn the DPB path *off* for A/B tests, which is
	 * the opposite sense of the flag used while the path was being brought up.
	 * The default configuration is the validated one: block-mode slot pool
	 * created lazily after the first picture, scratch->slot copy mode, P/N
	 * references read from the slots.
	 */
	v->use_dpb = v->dpb_enable && !(v->tune[13] & 1);
	/*
	 * R139: copy mode - never decode into a slot, copy the proven scratch
	 * picture in afterwards with the CPU.  `tune[13] bit1` and the module
	 * parameter `dpb_copy=0` select the direct-write variant instead.
	 */
	v->dpb_copy = v->dpb_copy_enable && !(v->tune[13] & 2);
	if (!v->use_dpb) {
		v->cur_slot = -1;
		v->n_refs = 0;
		v->poc = v->tune[2];	/* IDR: 0, same as before */
	} else {
		bool idr = dp && !!(dp->flags &
				    V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC);
		/*
		 * R137: the reference key is the *OUTPUT* buffer's timestamp.
		 *
		 * Both queues are V4L2_BUF_FLAG_TIMESTAMP_COPY, so for M2M the
		 * timestamp userspace puts on a CAPTURE buffer is discarded by
		 * videobuf2 (__copy_timestamp() only honours it when the queue is
		 * not TIMESTAMP_COPY); the metadata contract is that the driver
		 * copies the source timestamp onto the destination.  Taking it
		 * from dst made every slot key zero, which is exactly why the
		 * second P picture could not find its reference (dpb refs=0).
		 */
		u64 ts = src ? src->vb2_buf.timestamp : 0;

		v->poc = dp ? (u32)(dp->top_field_order_cnt & 0x3ffff) : 0;
		/*
		 * R139: the pool is allocated by S_FMT(CAPTURE), never inside a
		 * job.  The first DPB image died before printing anything, and
		 * the only DMA allocation on that path was here, in
		 * device_run(); if the sizes do not match the client's format we
		 * refuse the DPB path instead of allocating now.
		 */
		if (v->slots_prealloc && v->slot_w == v->pic_w &&
		    v->slot_h == v->pic_h) {
			mtk_vdec_dpb_prepare(v, sh, dp, ts, idr);
		} else {
			/*
			 * R141: no pool yet.  Either this is the first picture of
			 * the stream (the pool is created right after it decodes,
			 * see mtk_vdec_decstart) or the resolution changed and the
			 * old pool must go.  Either way the picture itself takes
			 * the proven scratch path and needs no reference, so this is
			 * the same program that has been byte-exact since k258.
			 */
			if (v->n_slots &&
			    (v->slot_w != v->pic_w || v->slot_h != v->pic_h)) {
				dev_info(v->dev,
					 "resolution %ux%u -> %ux%u, dropping the old DPB pool\n",
					 v->slot_w, v->slot_h, v->pic_w, v->pic_h);
				mtk_vdec_slots_free(v);
			}
			v->cur_slot = -1;
			v->n_refs = 0;
			v->cur_ts = ts;
			dev_info(v->dev,
				 "dpb: no pool yet, playing scratch-only (idr=%d)\n",
				 idr);
		}
	}

	/*
	 * Hardware programming is not implemented yet (see the file header).
	 * Failing the job keeps user space honest: no bogus frame is ever
	 * reported as decoded.
	 */
	/* run the picture program in the job context */
	dev_info(v->dev, "job%u: power_on\n", ctx->jobs);
	ret = mtk_vcodec_power_on(v);
	dev_info(v->dev, "job%u: power_on ret=%d\n", ctx->jobs, ret);
	if (!ret) {
		ret = mtk_vdec_decstart(v);
		dev_info(v->dev, "job%u: decstart ret=%d\n", ctx->jobs, ret);
		mtk_vcodec_power_off(v);
	}

	/* on success, publish the decoded frame into the CAPTURE buffer */
	if (!ret && v->fb_coh_cpu) {
		void *dbuf = vb2_plane_vaddr(&dst->vb2_buf, 0);
		size_t dsize = vb2_plane_size(&dst->vb2_buf, 0);

		if (dbuf && dsize)
			memcpy(dbuf, v->fb_coh_cpu,
			       min_t(size_t, dsize, v->fb_coh_size));
	}

	/*
	 * R137: hand the source buffer's metadata (timestamp, timecode, flags) to
	 * the capture buffer, which is what a TIMESTAMP_COPY M2M driver owes user
	 * space - without it every dequeued frame carried ts=0 and a client had
	 * no way to tell which picture it had received.
	 */
	if (src && dst && !ret)
		v4l2_m2m_buf_copy_metadata(src, dst);

job_done:
	/*
	 * R144: close the stateless control transaction opened above.  It has to
	 * happen before the buffers are marked done: completing the source buffer
	 * is what lets the media request reach "complete", and a request cannot be
	 * completed after one of its objects has already fired that transition.
	 */
	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);

	/*
	 * R126: dequeue the buffers *before* marking them done.  Leaving them in
	 * the m2m lists and calling v4l2_m2m_buf_done() on the same buffer twice
	 * (once here, once from stop_streaming at release time) is what produced
	 * "WARNING at vb2_buffer_done+0x2a4" on every close: the second call sees
	 * a buffer that is no longer VB2_BUF_STATE_ACTIVE.  This helper removes
	 * both buffers, marks them done and finishes the job in one step.
	 */
	v4l2_m2m_buf_done_and_job_finish(v->m2m_dev, ctx->m2m_ctx,
					 ret ? VB2_BUF_STATE_ERROR
					     : VB2_BUF_STATE_DONE);
}

static const struct v4l2_m2m_ops mtk_vdec_m2m_ops = {
	.device_run	= mtk_vdec_device_run,
};

/* --------------------------------------------------------------- ioctls -- */

static int mtk_vdec_querycap(struct file *file, void *priv,
			     struct v4l2_capability *cap)
{
	struct mtk_vdec *vdec = video_drvdata(file);

	strscpy(cap->driver, MTK_VDEC_DRIVER_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6735 VDEC", sizeof(cap->card));
	/*
	 * R128: v4l2-compliance compares this against the media device's
	 * bus_info, which the media core fills from dev_name() of the VDEC
	 * platform device ("16020000.vdec").  Reporting the driver name here
	 * made the two disagree and was the last warning pair in --mode basic.
	 */
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(vdec->dev));

	return 0;
}

static int mtk_vdec_enum_fmt(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(mtk_vdec_formats); i++) {
		if (mtk_vdec_formats[i].type != f->type)
			continue;
		if (n == f->index) {
			f->pixelformat = mtk_vdec_formats[i].fourcc;
			f->flags = 0;
			return 0;
		}
		n++;
	}

	return -EINVAL;
}

static int mtk_vdec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_vdec_ctx *ctx = mtk_vdec_ctx(file, priv);

	if (!ctx)
		return -EINVAL;


	switch (f->type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
		f->fmt.pix_mp = ctx->out_fmt;
		return 0;
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
		f->fmt.pix_mp = ctx->cap_fmt;
		/* R126: keep the colour description in sync with the bitstream side */
		f->fmt.pix_mp.colorspace = ctx->out_fmt.colorspace;
		f->fmt.pix_mp.ycbcr_enc = ctx->out_fmt.ycbcr_enc;
		f->fmt.pix_mp.quantization = ctx->out_fmt.quantization;
		f->fmt.pix_mp.xfer_func = ctx->out_fmt.xfer_func;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mtk_vdec_try_fmt_ioctl(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	mtk_vdec_try_fmt(&f->fmt.pix_mp, f->type);

	return 0;
}

static int mtk_vdec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_vdec_ctx *ctx = mtk_vdec_ctx(file, priv);
	struct vb2_queue *vq;

	if (f->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	if (!ctx)
		return -EINVAL;

	vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	if (!vq)
		return -EINVAL;
	if (vb2_is_busy(vq))
		return -EBUSY;

	mtk_vdec_try_fmt(&f->fmt.pix_mp, f->type);

	if (mtk_vdec_is_cap(f->type)) {
		/*
		 * R126: v4l2-compliance sets a colorimetry on the OUTPUT format
		 * and then requires the CAPTURE format to report the same one.
		 * A stateless decoder has no other source for that information,
		 * so the capture side simply inherits it.
		 */
		f->fmt.pix_mp.colorspace = ctx->out_fmt.colorspace;
		f->fmt.pix_mp.ycbcr_enc = ctx->out_fmt.ycbcr_enc;
		f->fmt.pix_mp.quantization = ctx->out_fmt.quantization;
		f->fmt.pix_mp.xfer_func = ctx->out_fmt.xfer_func;
		ctx->cap_fmt = f->fmt.pix_mp;
		/*
		 * R141: the pool is NOT allocated here any more.
		 *
		 * Two independent reasons, both measured on the phone:
		 *  - a pool taken at S_FMT is taken *before* the client's capture
		 *    buffers, and on this board CMA is only 32 MB in total, so the
		 *    1080p REQBUFS that followed came back -ENOMEM;
		 *  - the k265 image died in the cold-boot path when the format call
		 *    allocated a pool that the IDR-only path never used.
		 * The pool is now created lazily, right after the first picture has
		 * been decoded (see mtk_vdec_decstart): by then the client's buffers
		 * exist, the engine is powered and warm, and the first picture of any
		 * stream is an IDR - which never needs a reference.
		 */
		dev_info(ctx->vdec->dev,
			 "s_fmt: %ux%u, DPB %s (tune13=0x%x), pool deferred\n",
			 f->fmt.pix_mp.width, f->fmt.pix_mp.height,
			 ctx->vdec->dpb_enable &&
				 !(ctx->vdec->tune[13] & 1) ? "on" : "off",
			 ctx->vdec->tune[13]);
	} else {
		ctx->out_fmt = f->fmt.pix_mp;
	}

	return 0;
}

/* -------------------------------------------------------------- controls -- */

/*
 * Stateless H.264: the parameters of every picture come from user space as
 * standard V4L2 controls, exactly like the in-tree MTK VPU decoder does, so the
 * register program can be derived from spec-defined syntax elements instead of
 * a private ioctl ABI.
 */
static const u32 mtk_vdec_ctrls[] = {
	V4L2_CID_STATELESS_H264_SPS,
	V4L2_CID_STATELESS_H264_PPS,
	V4L2_CID_STATELESS_H264_SCALING_MATRIX,
	V4L2_CID_STATELESS_H264_DECODE_PARAMS,
	V4L2_CID_STATELESS_H264_DECODE_MODE,
	V4L2_CID_STATELESS_H264_START_CODE,
	V4L2_CID_STATELESS_H264_SLICE_PARAMS,
	V4L2_CID_MPEG_VIDEO_H264_PROFILE,
	V4L2_CID_MPEG_VIDEO_H264_LEVEL,
};

static int mtk_vdec_ctrl_init(struct mtk_vdec_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrl_handler;
	struct v4l2_ctrl_config cfg;
	struct v4l2_ctrl *ctrl;
	unsigned int i;

	v4l2_ctrl_handler_init(hdl, ARRAY_SIZE(mtk_vdec_ctrls));

	for (i = 0; i < ARRAY_SIZE(mtk_vdec_ctrls); i++) {
		memset(&cfg, 0, sizeof(cfg));
		cfg.id = mtk_vdec_ctrls[i];
		/*
		 * R145: give DECODE_MODE/START_CODE a real range.
		 *
		 * v4l2_ctrl_fill() types both as plain integers but leaves
		 * min = max = 0, so a client that sets START_CODE to
		 * V4L2_STATELESS_H264_START_CODE_ANNEX_B (1) - the value this
		 * driver actually parses, and the one GStreamer and ffmpeg send -
		 * fails with ERANGE on the very first frame.  The stateless H.264
		 * spec defaults to Annex-B for V4L2_PIX_FMT_H264_SLICE, so that is
		 * the default here too.
		 */
		if (cfg.id == V4L2_CID_STATELESS_H264_DECODE_MODE) {
			cfg.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED;
			cfg.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED;
		} else if (cfg.id == V4L2_CID_STATELESS_H264_START_CODE) {
			cfg.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B;
			cfg.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B;
		}
		/*
		 * No cfg.step here: v4l2_ctrl_fill() types both of these as menus,
		 * and v4l2_ctrl_new_custom() WARNs on a menu with a non-zero step
		 * (it fired once per open, 50 times per boot, before this was
		 * removed).  For a menu the range is min..max of indices.
		 */
		ctrl = v4l2_ctrl_new_custom(hdl, &cfg, NULL);
		if (!ctrl)
			break;

		if (cfg.id == V4L2_CID_STATELESS_H264_SPS)
			ctx->ctrl_sps = ctrl;
		else if (cfg.id == V4L2_CID_STATELESS_H264_PPS)
			ctx->ctrl_pps = ctrl;
		else if (cfg.id == V4L2_CID_STATELESS_H264_DECODE_PARAMS)
			ctx->ctrl_dpb = ctrl;
		else if (cfg.id == V4L2_CID_STATELESS_H264_SLICE_PARAMS)
			ctx->ctrl_slice = ctrl;
	}

	if (hdl->error) {
		v4l2_ctrl_handler_free(hdl);
		return hdl->error;
	}

	ctx->fh.ctrl_handler = hdl;

	return 0;
}

static const struct v4l2_ioctl_ops mtk_vdec_ioctl_ops = {
	.vidioc_querycap		= mtk_vdec_querycap,

	.vidioc_enum_fmt_vid_cap	= mtk_vdec_enum_fmt,
	.vidioc_enum_fmt_vid_out	= mtk_vdec_enum_fmt,

	.vidioc_g_fmt_vid_cap_mplane	= mtk_vdec_g_fmt,
	.vidioc_g_fmt_vid_out_mplane	= mtk_vdec_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= mtk_vdec_try_fmt_ioctl,
	.vidioc_try_fmt_vid_out_mplane	= mtk_vdec_try_fmt_ioctl,
	.vidioc_s_fmt_vid_cap_mplane	= mtk_vdec_s_fmt,
	.vidioc_s_fmt_vid_out_mplane	= mtk_vdec_s_fmt,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ------------------------------------------------------------- file ops -- */

static int mtk_vdec_open(struct file *file)
{
	struct mtk_vdec *vdec = video_drvdata(file);
	struct mtk_vdec_ctx *ctx;
	int ret;

	/*
	 * R143: unlimited opens, one streaming owner.
	 *
	 * V4L2 (and v4l2-compliance's "second open" test) expects open() to
	 * succeed more than once; the exclusive part is enforced at STREAMON in
	 * mtk_vdec_start_streaming(), which is the point where a second context
	 * would actually start writing the shared register program.
	 */
	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->vdec = vdec;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);

	ret = mtk_vdec_ctrl_init(ctx);
	if (ret) {
		v4l2_fh_del(&ctx->fh, file);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}

	mtk_vdec_set_default_fmt(&ctx->out_fmt,
				 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
				 V4L2_PIX_FMT_H264_SLICE);
	mtk_vdec_set_default_fmt(&ctx->cap_fmt,
				 V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
				 V4L2_PIX_FMT_NV12);

	ctx->m2m_ctx = v4l2_m2m_ctx_init(vdec->m2m_dev, ctx,
					 mtk_vdec_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		v4l2_fh_del(&ctx->fh, file);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}

	/*
	 * The m2m ioctl helpers resolve the context through v4l2_fh::m2m_ctx,
	 * so the back link has to be established here -- without it the
	 * helpers hand a NULL queue to vb2 and the kernel oopses.
	 */
	ctx->fh.m2m_ctx = ctx->m2m_ctx;

	return 0;
}

static int mtk_vdec_release(struct file *file)
{
	struct mtk_vdec_ctx *ctx = container_of(file->private_data,
						struct mtk_vdec_ctx, fh);
	struct mtk_vdec *vdec = ctx->vdec;

	/* R143: a context that still owns the engine hands it back */
	mutex_lock(&vdec->engine_lock);
	if (vdec->engine_ctx == ctx)
		vdec->engine_ctx = NULL;
	mutex_unlock(&vdec->engine_lock);

	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations mtk_vdec_fops = {
	.owner		= THIS_MODULE,
	.open		= mtk_vdec_open,
	.release	= mtk_vdec_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* ---------------------------------------------------------------- probe -- */

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
/*
 * R144: media-device operations that turn this node into a request-capable
 * stateless decoder.
 *
 * v4l2_device_supports_requests() tests exactly one thing - that the media
 * device has an ops->req_queue - and from then on the V4L2 core serialises
 * STREAMON/STREAMOFF/REQBUFS/release against request queueing for us.  Request
 * *allocation* needs nothing here: media_request_alloc() falls back to a plain
 * kzalloc when req_alloc is unset, and this driver keeps no per-request state of
 * its own (the buffer carries the request pointer).
 *
 * req_queue is the M2M helper: it walks the request's objects, queues the
 * buffers (which reaches our buf_queue -> v4l2_m2m_buf_queue) and finally calls
 * v4l2_m2m_try_schedule().  req_validate has to accept the request first, and it
 * is the only place where "one request == one picture" can be enforced.
 */
static int mtk_vdec_request_validate(struct media_request *req)
{
	unsigned int count = vb2_request_buffer_cnt(req);

	/*
	 * A stateless decoder programs one picture per job.  Zero buffers means
	 * there is nothing to decode; two would mean two pictures sharing one set
	 * of SPS/PPS/slice controls, i.e. the second frame would be decoded with
	 * the first one's parameters.  Refuse instead of guessing.
	 */
	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;

	/* Prepares the buffers (buf_prepare + plane checks) for the queue. */
	return vb2_request_validate(req);
}

static const struct media_device_ops mtk_vdec_media_ops = {
	.req_validate	= mtk_vdec_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};
#endif

static int mtk_vcodec_venc_probe(struct mtk_vdec *vdec)
{
	struct device *dev = vdec->dev;

	/*
	 * R114: no register access at probe time.  This used to power the VEN
	 * domain on and read 4 VENC registers, then mtk_vcodec_power_off()
	 * quiesced "the VDEC" through helpers that assume the 0x16020000 window -
	 * against the VENC mapping (0x17002000, 0x1000) that is an out-of-range
	 * bus access during probe and the boot died before the initramfs could
	 * start (black screen + backlight, no USB, SPM watchdog reset).
	 * Identification is deferred to the first real job.
	 */
	dev_info(dev, "VENC node present; probe is inert (no register access)\n");

	return 0;
}

static int mtk_vdec_register_device(struct mtk_vdec *vdec)
{
	int ret;

	ret = v4l2_device_register(vdec->dev, &vdec->v4l2_dev);
	if (ret)
		return dev_err_probe(vdec->dev, ret,
				     "cannot register v4l2_device\n");

	vdec->m2m_dev = v4l2_m2m_init(&mtk_vdec_m2m_ops);
	if (IS_ERR(vdec->m2m_dev)) {
		ret = PTR_ERR(vdec->m2m_dev);
		dev_err(vdec->dev, "cannot init m2m: %d\n", ret);
		goto err_v4l2;
	}

	strscpy(vdec->vdev.name, MTK_VDEC_DRIVER_NAME, sizeof(vdec->vdev.name));
	vdec->vdev.v4l2_dev = &vdec->v4l2_dev;
	vdec->vdev.fops = &mtk_vdec_fops;
	vdec->vdev.ioctl_ops = &mtk_vdec_ioctl_ops;
	vdec->vdev.lock = &vdec->lock;
	vdec->vdev.release = video_device_release_empty;
	vdec->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	vdec->vdev.vfl_dir = VFL_DIR_M2M;
	video_set_drvdata(&vdec->vdev, vdec);

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	/*
	 * R127: media device first, so that video_register_device() already sees
	 * v4l2_dev.mdev.  mdev.dev must be the very device that owns the video
	 * node (our platform device), otherwise the mediaK symlink in sysfs does
	 * not point at it and v4l2-compliance still reports has_media = false.
	 */
	vdec->mdev.dev = vdec->dev;
	media_device_init(&vdec->mdev);
	/*
	 * R144: the ops make media_request_alloc() and the Request API ioctls
	 * work, and v4l2_device_supports_requests() true for this v4l2_device.
	 */
	vdec->mdev.ops = &mtk_vdec_media_ops;
	vdec->v4l2_dev.mdev = &vdec->mdev;
#endif

	ret = video_register_device(&vdec->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(vdec->dev, "cannot register video device: %d\n", ret);
		goto err_cleanup;
	}

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
	/*
	 * The M2M core exposes the video node as a media entity with a sink and a
	 * source pad plus the proc function; that is what makes the node show up
	 * in the media topology (and what a userspace pipeline needs to find it).
	 */
	ret = v4l2_m2m_register_media_controller(vdec->m2m_dev, &vdec->vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		dev_err(vdec->dev, "cannot register media controller: %d\n", ret);
		goto err_video;
	}

	ret = media_device_register(&vdec->mdev);
	if (ret) {
		dev_err(vdec->dev, "cannot register media device: %d\n", ret);
		goto err_mc;
	}
#endif

	return 0;

#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
err_mc:
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
err_video:
	video_unregister_device(&vdec->vdev);
err_cleanup:
	media_device_cleanup(&vdec->mdev);
#else
err_cleanup:
#endif
	v4l2_m2m_release(vdec->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vdec->v4l2_dev);
	return ret;
}

static int mtk_vcodec_mt6735_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vdec *vdec;
	int ret;

	vdec = devm_kzalloc(dev, sizeof(*vdec), GFP_KERNEL);
	if (!vdec)
		return -ENOMEM;

	vdec->dev = dev;
	mutex_init(&vdec->lock);
	mutex_init(&vdec->engine_lock);

	vdec->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vdec->base))
		return dev_err_probe(dev, PTR_ERR(vdec->base),
				     "cannot map registers\n");

	/*
	 * R114: which window is this?  The VDEC block lives at 0x16020000 with a
	 * 0x9000 window; VDEC_ADDR() is expressed relative to it.  The VENC node
	 * (0x17002000, 0x1000) is described by the same DT today only so that the
	 * encoder line has a node to grow into - the probe must not run any VDEC
	 * helper against it (see the is_vdec comment in struct mtk_vdec).
	 */
	vdec->is_vdec = of_device_is_compatible(dev->of_node,
						"mediatek,mt6737-vdec") ||
			of_device_is_compatible(dev->of_node,
						"mediatek,mt6735-vdec");
	{
		struct resource *res = platform_get_resource(pdev,
							     IORESOURCE_MEM, 0);

		vdec->win_size = res ? resource_size(res) : 0;
	}

	if (!vdec->is_vdec)
		return mtk_vcodec_venc_probe(vdec);

	/* R142: snapshot the module parameters for this instance */
	vdec->dpb_enable = dpb_enable;
	vdec->dpb_copy_enable = dpb_copy_enable;
	dev_info(dev, "DPB path: %s, reference publishing: %s\n",
		 vdec->dpb_enable ? "enabled" : "disabled",
		 vdec->dpb_copy_enable ? "scratch->slot copy" : "direct slot write");

	vdec->syscon = syscon_regmap_lookup_by_compatible("mediatek,mt6735-vdecsys");
	if (IS_ERR(vdec->syscon)) {
		dev_warn(dev, "no vdecsys syscon (%ld), SYS writes disabled\n",
			 PTR_ERR(vdec->syscon));
		vdec->syscon = NULL;
	}

	vdec->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(vdec->clk))
		return dev_err_probe(dev, PTR_ERR(vdec->clk),
				     "no block clock\n");

	/* optional second clock: the SMI_LARB1 gate inside vdecsys */
	vdec->clk_larb = devm_clk_get_optional(dev, "larb");
	if (IS_ERR(vdec->clk_larb))
		return dev_err_probe(dev, PTR_ERR(vdec->clk_larb),
				     "bad larb clock\n");

	/*
	 * R128: picture-done interrupt.  The VDEC's own line is GIC SPI 179 on
	 * this SoC and the DT node carries
	 *     interrupts = <GIC_SPI 179 IRQ_TYPE_LEVEL_LOW>;
	 * The handler is registered NO_AUTOEN: the video domain is clock-gated
	 * between pictures, and a level-triggered line cannot be serviced there.
	 * Without the line the job still completes through the register poll, so
	 * a missing/failed request degrades instead of failing the probe.
	 */
	vdec->irq = platform_get_irq_optional(pdev, 0);
	if (vdec->irq <= 0) {
		dev_info(dev, "no picture-done irq (%d), polling completion\n",
			 vdec->irq);
		vdec->irq = 0;
	} else {
		init_completion(&vdec->pic_done);
		ret = devm_request_irq(dev, vdec->irq, mtk_vdec_isr,
				       IRQF_NO_AUTOEN, "mtk-vdec", vdec);
		if (ret) {
			dev_warn(dev,
				 "irq %d request failed (%d), polling completion\n",
				 vdec->irq, ret);
			vdec->irq = 0;
		} else {
			dev_info(dev, "irq %d acquired (disabled until a job runs)\n",
				 vdec->irq);
		}
	}

	vdec->mv_size = SZ_1M;
	vdec->mv_cpu = dma_alloc_coherent(dev, vdec->mv_size, &vdec->mv_dma,
					  GFP_KERNEL);
	if (!vdec->mv_cpu)
		return dev_err_probe(dev, -ENOMEM, "no MV buffer\n");
	/*
	 * The vendor program fills two motion-vector workspaces: MISC+0x54 is
	 * the base that MV+0x20c also points at, MISC+0x58 is the *end* of the
	 * second one (stock Android on a 1080p stream: 0x3400000 and
	 * 0x4800000 + 0x7fa00).
	 */
	vdec->mv_cpu2 = dma_alloc_coherent(dev, vdec->mv_size, &vdec->mv_dma2,
					   GFP_KERNEL);
	if (!vdec->mv_cpu2)
		return dev_err_probe(dev, -ENOMEM, "no second MV buffer\n");

	/* R108: pred-read working buffer (VLDTOP+0x28) */
	vdec->pred_size = SZ_16K;
	vdec->pred_cpu = dma_alloc_coherent(dev, vdec->pred_size, &vdec->pred_dma,
					    GFP_KERNEL);
	if (!vdec->pred_cpu)
		return dev_err_probe(dev, -ENOMEM, "no pred buffer\n");

	/*
	 * R116: VLD / PP wrapper work buffers (MC+0xa20 / MC+0xa24).  These are
	 * scratch DRAM the VLD front end writes per-MB decode info into and the MC
	 * reads back; stock Android puts them at 0x04900000 / 0x04a00000 with the
	 * bitstream at 0x04b00000, so 1 MiB each.
	 */
	vdec->vldwr_size = SZ_1M;
	vdec->vldwr_cpu = dma_alloc_coherent(dev, vdec->vldwr_size,
					     &vdec->vldwr_dma, GFP_KERNEL);
	if (!vdec->vldwr_cpu) {
		dev_warn(dev, "no VLD wrapper buffer\n");
		vdec->vldwr_size = 0;
	}
	vdec->ppwr_size = SZ_1M;
	vdec->ppwr_cpu = dma_alloc_coherent(dev, vdec->ppwr_size,
					    &vdec->ppwr_dma, GFP_KERNEL);
	if (!vdec->ppwr_cpu) {
		dev_warn(dev, "no PP wrapper buffer\n");
		vdec->ppwr_size = 0;
	}

	/* bounce buffers: bitstream (2 MiB) and one 1080p NV12 frame (4 MiB) */
	vdec->bs_coh_size = MTK_VDEC_MAX_FRAME;
	vdec->bs_coh_cpu = dma_alloc_coherent(dev, vdec->bs_coh_size,
					      &vdec->bs_coh_dma, GFP_KERNEL);
	if (!vdec->bs_coh_cpu)
		dev_warn(dev, "no coherent bitstream buffer, using vb2 buffers\n");
	/*
	 * The DMA pool on this board is small: a coherent *frame* buffer starves
	 * vb2's CAPTURE allocations (REQBUFS -> ENOMEM).  The frame keeps using
	 * the vb2 buffer plus explicit dma_sync calls; only the bitstream is
	 * bounced, because "shift engine cannot find a start code" is exactly the
	 * symptom of the CPU-written bitstream not being visible to the VDEC.
	 */
	vdec->fb_coh_size = 0;
	vdec->fb_coh_cpu = NULL;

	/*
	 * SMI_LARB1 is the VDEC's path to DRAM.  Its clock is owned by the
	 * mtk-smi larb driver, which is runtime-PM driven in this tree, so hold
	 * a reference on it for as long as the codec is powered.
	 */
	{
		struct device_node *np;

		np = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
		if (np) {
			struct platform_device *larb_pdev =
				of_find_device_by_node(np);

			if (larb_pdev)
				vdec->larb_dev = &larb_pdev->dev;
			else
				dev_warn(dev, "larb node found but no device\n");
			of_node_put(np);
		} else {
			dev_warn(dev, "no mediatek,larb phandle\n");
		}
	}

	platform_set_drvdata(pdev, vdec);

	pm_runtime_enable(dev);

	/*
	 * R113: do NOT touch the VDEC registers at probe time.  The block may have
	 * been left mid-picture by a previous warm boot (the port boots with
	 * `fastboot boot`, and a reboot does not power-cycle the SoC); a read to a
	 * wedged VDEC master hangs the interconnect and the SPM watchdog resets the
	 * phone - the "black screen, no Linux" symptom.  Everything the driver
	 * needs is discovered when a job actually powers the block.
	 */
	dev_info(dev, "window 0x%x..0x%x mapped (no probe-time register access)\n",
		 VDEC_PHYS_BASE + VDEC_MAP_BASE,
		 VDEC_PHYS_BASE + VDEC_MAP_BASE + VDEC_MAP_SIZE);

	mtk_vcodec_debugfs_init(vdec);

	ret = mtk_vdec_register_device(vdec);
	if (ret)
		return ret;

	dev_info(dev, "ready: /dev/video%d, H.264 -> NV12\n", vdec->vdev.num);

	return 0;
}

static void mtk_vcodec_mt6735_remove(struct platform_device *pdev)
{
	struct mtk_vdec *vdec = platform_get_drvdata(pdev);

	if (!vdec)
		return;

	if (video_is_registered(&vdec->vdev)) {
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
		/* R127: tear the media topology down in reverse order */
		media_device_unregister(&vdec->mdev);
		v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
#endif
		video_unregister_device(&vdec->vdev);
		v4l2_m2m_release(vdec->m2m_dev);
		v4l2_device_unregister(&vdec->v4l2_dev);
#if IS_ENABLED(CONFIG_MEDIA_CONTROLLER)
		media_device_cleanup(&vdec->mdev);
#endif
	}

	if (vdec->mv_cpu)
		dma_free_coherent(vdec->dev, vdec->mv_size, vdec->mv_cpu,
				  vdec->mv_dma);
	if (vdec->mv_cpu2)
		dma_free_coherent(vdec->dev, vdec->mv_size, vdec->mv_cpu2,
				  vdec->mv_dma2);
	if (vdec->pred_cpu)
		dma_free_coherent(vdec->dev, vdec->pred_size, vdec->pred_cpu,
				  vdec->pred_dma);
	if (vdec->vldwr_cpu)
		dma_free_coherent(vdec->dev, vdec->vldwr_size, vdec->vldwr_cpu,
				  vdec->vldwr_dma);
	if (vdec->ppwr_cpu)
		dma_free_coherent(vdec->dev, vdec->ppwr_size, vdec->ppwr_cpu,
				  vdec->ppwr_dma);
	if (vdec->bs_coh_cpu)
		dma_free_coherent(vdec->dev, vdec->bs_coh_size, vdec->bs_coh_cpu,
				  vdec->bs_coh_dma);
	if (vdec->fb_coh_cpu)
		dma_free_coherent(vdec->dev, vdec->fb_coh_size, vdec->fb_coh_cpu,
				  vdec->fb_coh_dma);
	if (vdec->blk_cpu)
		dma_free_coherent(vdec->dev, vdec->blk_size, vdec->blk_cpu,
				  vdec->blk_dma);
	mtk_vdec_slots_free(vdec);
	if (vdec->larb_dev)
		put_device(vdec->larb_dev);

	debugfs_remove_recursive(vdec->debugfs);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_vcodec_mt6735_of_match[] = {
	{ .compatible = "mediatek,mt6737-vdec" },
	{ .compatible = "mediatek,mt6735-vdec" },
	{ .compatible = "mediatek,mt6735-venc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_vcodec_mt6735_of_match);

static struct platform_driver mtk_vcodec_mt6735_driver = {
	.probe	= mtk_vcodec_mt6735_probe,
	.remove	= mtk_vcodec_mt6735_remove,
	.driver	= {
		.name		= "mtk-vcodec-mt6735",
		.of_match_table	= mtk_vcodec_mt6735_of_match,
	},
};
module_platform_driver(mtk_vcodec_mt6735_driver);

MODULE_DESCRIPTION("MediaTek MT6735 VDEC driver (V4L2 mem2mem skeleton)");
MODULE_LICENSE("GPL");
