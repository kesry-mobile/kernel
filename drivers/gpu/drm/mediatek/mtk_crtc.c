// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/mailbox_controller.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>

#include <asm/barrier.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_drm_drv.h"
#include "mtk_plane.h"

/*
 * struct mtk_crtc - MediaTek specific crtc structure.
 * @base: crtc object.
 * @enabled: records whether crtc_enable succeeded
 * @planes: array of 4 drm_plane structures, one for each overlay plane
 * @pending_planes: whether any plane has pending changes to be applied
 * @mmsys_dev: pointer to the mmsys device for configuration registers
 * @mutex: handle to one of the ten disp_mutex streams
 * @ddp_comp_nr: number of components in ddp_comp
 * @ddp_comp: array of pointers the mtk_ddp_comp structures used by this crtc
 *
 * TODO: Needs update: this header is missing a bunch of member descriptions.
 */
struct mtk_crtc {
	struct drm_crtc			base;
	bool				enabled;

	bool				pending_needs_vblank;
	struct drm_pending_vblank_event	*event;

	struct drm_plane		*planes;
	unsigned int			layer_nr;
	bool				pending_planes;
	bool				pending_async_planes;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_client		cmdq_client;
	struct cmdq_pkt			cmdq_handle;
	u32				cmdq_event;
	u32				cmdq_vblank_cnt;
	wait_queue_head_t		cb_blocking_queue;
#endif

	struct device			*mmsys_dev;
	struct mtk_drm_private		*mmsys_priv;
	struct device			*dma_dev;
	struct mtk_mutex		*mutex;
	unsigned int			ddp_comp_nr;
	unsigned int			num_conn_routes;
	const struct mtk_drm_route	*conn_routes;

	/* lock for display hardware access */
	struct mutex			hw_lock;
	bool				config_updating;
	/* lock for config_updating to cmd buffer */
	spinlock_t			config_lock;

	struct mtk_ddp_comp		*ddp_comp[];
};

struct mtk_crtc_state {
	struct drm_crtc_state		base;

	bool				pending_config;
	unsigned int			pending_width;
	unsigned int			pending_height;
	unsigned int			pending_vrefresh;
};

static inline struct mtk_crtc *to_mtk_crtc(struct drm_crtc *c)
{
	return container_of(c, struct mtk_crtc, base);
}

static inline struct mtk_crtc_state *to_mtk_crtc_state(struct drm_crtc_state *s)
{
	return container_of(s, struct mtk_crtc_state, base);
}

static void mtk_crtc_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;

	if (mtk_crtc->event) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, mtk_crtc->event);
		drm_crtc_vblank_put(crtc);
		mtk_crtc->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

/* PORT(v168) ROUND 43: observation channel.  This is the OVL frame-done
 * callback, i.e. the only place that proves the display pipeline produced a
 * frame.  It runs in hard-IRQ context with the DDP clocks held by the enabled
 * CRTC, so it is a safe place to touch a display register.  The timestamp is
 * what matters for the boot race: the failing boot is "no frame-done within
 * 100 ms of the first commit".
 */
static unsigned int v168_flip_n;
static unsigned long v168_flip_first_j;

/* PORT(v168) ROUND 44d: set when a frame-done actually delivers an event we were
 * waiting for.  That is the only proof the DDP is producing frames, and it is
 * what keeps the heal away from a working pipeline.  (The old "v168_flip_n == 0"
 * test was defeated by the spurious frame-done that LK's leftover OVL INTSTA can
 * raise - i65 - and k108's "first flush only" test left every later commit
 * unprotected - i67/i70/i78.)
 */
static bool v168_pipeline_ok;

static void mtk_drm_finish_page_flip(struct mtk_crtc *mtk_crtc)
{
	unsigned long flags;

	v168_flip_n++;
	if (v168_flip_n == 1)
		v168_flip_first_j = jiffies;
	if (v168_flip_n <= 8)
		pr_info("V168-DDP-FLIP n=%u msecs=%u first_msecs=%u enabled=%d\n",
			v168_flip_n, jiffies_to_msecs(jiffies),
			v168_flip_first_j ? jiffies_to_msecs(v168_flip_first_j) : 0,
			mtk_crtc->enabled);

	drm_crtc_handle_vblank(&mtk_crtc->base);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan)
		return;
#endif

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (!mtk_crtc->config_updating && mtk_crtc->pending_needs_vblank) {
		/* PORT(v168) ROUND 44d: a real frame-done delivered an armed event
		 * => the pipeline works; the heal must never touch it again.
		 */
		v168_pipeline_ok = true;
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);
}

/* PORT(v168) ROUND 43 fix: see the round note in the patch script.
 * A commit whose vblank event never arrives must not be able to hold
 * console_lock (fbcon takeover) for the full 10 s dependency timeout: that is
 * what starves PID 1 and lets the hardware watchdog reset the phone.
 */
static struct delayed_work v168_event_watchdog;
static struct mtk_crtc *v168_event_watchdog_crtc;
static unsigned int v168_event_watchdog_flip;
static bool v168_event_watchdog_ready;

/* PORT(v168) ROUND 44: repair the "DDP up but not a single frame" state.
 *
 * Same sequence as the tail of mtk_crtc_ddp_hw_init(), i.e. every stage that
 * the first commit already went through, but re-run in place: the clocks and
 * the runtime-PM reference stay exactly as hw_init left them, and the mmsys
 * routing is deliberately *not* touched (it reads back correct in the failing
 * state - i46 - so re-routing cannot be the problem).
 *
 * Only the DSI needs more than start(); mtk_dsi_ddp_start() is mtk_dsi_poweron()
 * (clocks/PHY/timing registers), while the video stream itself is started by the
 * bridge enable, so v168_dsi_rekick() finishes the job.
 */
void v168_dsi_rekick(void);
void mtk_plane_refresh_pending(struct drm_plane *plane);
/* PORT(v168) ROUND 45: display-heal telemetry, implemented in mtk_dsi.c. */
void v168_dsi_probe_hs(const char *why);
void v168_dsi_deep_restart(void);
/* mtk_crtc_ddp_config() is defined further down (the frame-done IRQ uses it) */
static void mtk_crtc_ddp_config(struct drm_crtc *crtc,
				struct cmdq_pkt *cmdq_handle);

#define V168_HEAL_MAX 4

/* PORT(v168) ROUND 44c: set by the first mtk_crtc_atomic_flush() of a boot. */
static bool v168_first_flush_done;

static unsigned int v168_heal_attempts;

/* PORT(v168) ROUND 194: the heal budget exists to stop an endless restart loop
 * during one boot bring-up, not to limit recovery for the lifetime of the boot:
 * every real stall (compositor blank/exit) gets a fresh budget.
 */
static void v168_heal_reset(void)
{
	v168_heal_attempts = 0;
}

/* PORT(v168) ROUND 97: the give-up branch runs on every commit after the heal
 * exhausted its attempts (~4/s with a desktop retrying).  Log it once: the
 * flood used to overwrite the whole ring buffer, i.e. exactly the boot log the
 * next diagnosis needs.
 */
static bool v168_heal_gave_up_reported;

/* PORT(v168) ROUND 45: the DSI/PHY power cycle is a one-shot last resort - it
 * must not run on every following stuck commit.
 */
static bool v168_deep_done;

static void v168_restart_pipeline(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct mtk_crtc_state *st;
	unsigned int width, height, vrefresh;
	int i;

	if (WARN_ON(!crtc->state))
		return;

	width = crtc->state->adjusted_mode.hdisplay;
	height = crtc->state->adjusted_mode.vdisplay;
	vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);

	/*
	 * PORT(v168) ROUND 45: a stuck block ignores every register write, so
	 * without this block reset the restart below is a no-op (measured: with
	 * the reset first, re-programming the OVL makes it scan again at ~60 Hz;
	 * without it, nothing changes at all).  The mutex is not reset on
	 * purpose: its MOD/SOF registers are written only by
	 * mtk_crtc_ddp_hw_init(), which this path does not re-run, and the mmsys
	 * routing survives the reset (measured).
	 */
	mtk_mmsys_disp_cold_reset(mtk_crtc->mmsys_dev);

	mtk_mutex_disable(mtk_crtc->mutex);
	mtk_mutex_enable(mtk_crtc->mutex);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		if (i == 1)
			mtk_ddp_comp_bgclr_in_on(mtk_crtc->ddp_comp[i]);

		mtk_ddp_comp_config(mtk_crtc->ddp_comp[i], width, height,
				    vrefresh, MTK_MAX_BPC, NULL);
		mtk_ddp_comp_start(mtk_crtc->ddp_comp[i]);
	}

	/* PORT(v168) ROUND 44: the reason this heal exists.  The failing boot is
	 * "OVL SRC_CON == 0", i.e. the layer config of the bring-up commit never
	 * reached the hardware; with no layer the OVL scans nothing and never
	 * raises a frame-done.  Re-derive every layer from the state DRM still
	 * holds and write it - the same call the frame-done IRQ path makes
	 * (mtk_crtc_ddp_irq) for configs that are still pending.
	 */
	st = to_mtk_crtc_state(crtc->state);
	for (i = 0; i < mtk_crtc->layer_nr; i++)
		mtk_plane_refresh_pending(&mtk_crtc->planes[i]);
	/* the block size was written by the loop above; do not let a stale
	 * pending_config() overwrite it with zeros.
	 */
	st->pending_config = false;
	mtk_crtc->pending_async_planes = false;
	mtk_crtc->pending_planes = true;
	mtk_crtc_ddp_config(crtc, NULL);

	v168_dsi_rekick();
}

static void v168_event_watchdog_fn(struct work_struct *work)
{
	struct mtk_crtc *mtk_crtc = v168_event_watchdog_crtc;

	if (!mtk_crtc || !mtk_crtc->enabled)
		return;
	/* the DDP has delivered frames for an armed event: it works, so a late
	 * signal here just means this commit finished - nothing to repair.
	 */
	if (v168_pipeline_ok)
		return;
	/* frames started flowing since the commit was armed */
	if (v168_flip_n != v168_event_watchdog_flip)
		return;
	if (!mtk_crtc->event)
		return;

	if (v168_heal_attempts < V168_HEAL_MAX) {
		v168_heal_attempts++;
		pr_warn("V168-DDP-HEAL attempt=%u: no frame-done has ever been produced %u ms after the commit armed a vblank event -> restarting the DDP path\n",
			v168_heal_attempts, 250);
		/* PORT(v168) ROUND 45: the first heal runs in exactly the state
		 * this round is about - one HS transfer here says whether the
		 * DSI still completes a command at all.
		 */
		if (v168_heal_attempts == 1)
			v168_dsi_probe_hs("pre-heal1");
		v168_restart_pipeline(mtk_crtc);
		pr_warn("V168-DDP-HEAL attempt=%u done (flip_n=%u)\n",
			v168_heal_attempts, v168_flip_n);
	} else {
		if (!v168_heal_gave_up_reported) {
			v168_heal_gave_up_reported = true;
			pr_warn("V168-DDP-HEAL gave up after %u restarts -> completing the event early (was flip_n=%u); display is dead this boot, see notes/round97 (further commits stay silent)\n",
				v168_heal_attempts, v168_flip_n);
		}
		/* PORT(v168) ROUND 45: the in-place restarts cannot touch the
		 * DSI's power state, and with it the MIPI TX PLL.  Do that once.
		 */
		if (!v168_deep_done) {
			v168_deep_done = true;
			v168_dsi_deep_restart();
		}
	}

	mtk_crtc_finish_page_flip(mtk_crtc);
}

static void mtk_crtc_arm_event_watchdog(struct mtk_crtc *mtk_crtc)
{
	if (!v168_event_watchdog_ready) {
		INIT_DELAYED_WORK(&v168_event_watchdog, v168_event_watchdog_fn);
		v168_event_watchdog_ready = true;
	}

	v168_event_watchdog_crtc = mtk_crtc;
	v168_event_watchdog_flip = v168_flip_n;
	schedule_delayed_work(&v168_event_watchdog, msecs_to_jiffies(250));
}

/* PORT(v168) ROUND 194: last-resort completion of a page-flip event.
 *
 * mtk_crtc->event is consumed only by the DDP frame-done interrupt, and this
 * board can stop delivering that interrupt completely (last layer switched
 * off, DSI stopped, DDP wedged) while the CRTC still reports "enabled".  An
 * event left behind is not a cosmetic problem: the next atomic commit waits
 * for its flip_done for 10 s per object inside
 * drm_atomic_helper_wait_for_dependencies(), and for the fbdev restore commit
 * on the last close() that happens with console_lock held.
 *
 * Completing the event here bounds that to V168_FLIP_GUARD_MS and, together
 * with the immediate programming above, lets the very next commit bring the
 * pipeline back to life without any help from the interrupt.  This is the same
 * degradation DRM itself applies to a CRTC that has no_vblank.
 */
#define V168_FLIP_GUARD_MS	1000

static struct delayed_work v168_flip_guard;
static struct mtk_crtc *v168_flip_guard_crtc;
static struct drm_pending_vblank_event *v168_flip_guard_event;
static unsigned int v168_flip_guard_flip;
static bool v168_flip_guard_rearmed;
static bool v168_flip_guard_ready;

/* defined below the heal counters it resets */
static void v168_heal_reset(void);

static void v168_flip_guard_fn(struct work_struct *work)
{
	struct mtk_crtc *mtk_crtc = v168_flip_guard_crtc;
	unsigned long flags;
	bool stale;

	if (!mtk_crtc)
		return;

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	stale = mtk_crtc->event && mtk_crtc->event == v168_flip_guard_event;
	if (stale)
		mtk_crtc->pending_needs_vblank = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	if (!stale)
		return;

	if (mtk_crtc->enabled && v168_flip_n == v168_flip_guard_flip) {
		if (!v168_flip_guard_rearmed) {
			/* Not a single frame since this commit armed its event.
			 * Measured cause: the OVL frame-done enable bit is 0 while
			 * RDMA/OVL/DSI still run (the layer-off path clears it),
			 * and re-arming it restores 60 fps immediately - so try
			 * that first and give the pipeline one more period.
			 */
			v168_flip_guard_rearmed = true;
			pr_info("V168-DDP-FLIPGUARD no frame-done %u ms after arming the vblank event (flip_n=%u pending_planes=%d) -> re-arming the OVL frame-done interrupt\n",
				V168_FLIP_GUARD_MS, v168_flip_n,
				mtk_crtc->pending_planes);
			mtk_ddp_comp_enable_vblank(mtk_crtc->ddp_comp[0]);
			schedule_delayed_work(&v168_flip_guard,
					      msecs_to_jiffies(100));
			return;
		}

		/* Re-arming did not help: re-program the whole path from the state
		 * DRM still holds (the sequence the boot-time heal uses).
		 */
		v168_heal_reset();
		pr_info("V168-DDP-FLIPGUARD still no frame-done (flip_n=%u pending_planes=%d) -> restarting the DDP path\n",
			v168_flip_n, mtk_crtc->pending_planes);
		v168_restart_pipeline(mtk_crtc);
	} else {
		pr_info("V168-DDP-FLIPGUARD frame-done arrived too late (flip_n=%u) -> completing the event in software\n",
			v168_flip_n);
	}

	mtk_crtc_finish_page_flip(mtk_crtc);
}

/* Called from mtk_crtc_atomic_flush() with mtk_crtc->event already armed. */
static void mtk_crtc_arm_flip_guard(struct mtk_crtc *mtk_crtc)
{
	if (!mtk_crtc->event)
		return;

	if (!v168_flip_guard_ready) {
		INIT_DELAYED_WORK(&v168_flip_guard, v168_flip_guard_fn);
		v168_flip_guard_ready = true;
	}

	v168_flip_guard_crtc = mtk_crtc;
	v168_flip_guard_event = mtk_crtc->event;
	v168_flip_guard_flip = v168_flip_n;
	v168_flip_guard_rearmed = false;
	schedule_delayed_work(&v168_flip_guard,
			      msecs_to_jiffies(V168_FLIP_GUARD_MS));
}

/*
 * PORT(v168) ROUND 194: local copy of drm_atomic_helper_wait_for_vblanks()
 * without its WARN_ON.
 *
 * The wait is still needed: it is what keeps the previous framebuffer from
 * being released while the hardware may still be scanning it out.  What is
 * wrong for this board is the warning - the only vblank source here is the OVL
 * frame-done interrupt, and the OVL stops raising it as soon as nothing is
 * being scanned out (compositor DPMS off / exit), so "no vblank within 100 ms"
 * is the expected outcome there, not a driver bug.  Genuine stalls are reported
 * by v168_flip_guard_fn() and the event path instead.
 */
static void v168_wait_for_vblanks(struct drm_device *dev,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc *crtc;
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	unsigned int crtc_mask = 0;
	int i, ret;

	/* Legacy cursor ioctls are completely unsynced. */
	if (state->legacy_cursor_update)
		return;

	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state, new_crtc_state, i) {
		/*
		 * PORT(v168) ROUND 197c: wait for every CRTC that stays active,
		 * even when no_vblank claims the commit needs no frame.  Measured
		 * on k411: skipping that wait let userspace free a plane buffer
		 * before the frame-done interrupt had programmed its replacement,
		 * and OVL kept reading the freed buffer - exactly 10
		 * "mtk-iommu ... fault type=0x5 ... read" entries per compositor
		 * stop (k405, which had no such skip, measured 0).  A CRTC that is
		 * being turned off is still skipped: its hardware is stopped
		 * synchronously in atomic_disable().
		 */
		if (!new_crtc_state->active)
			continue;

		ret = drm_crtc_vblank_get(crtc);
		if (ret != 0)
			continue;

		crtc_mask |= drm_crtc_mask(crtc);
		state->crtcs[i].last_vblank_count = drm_crtc_vblank_count(crtc);
	}

	for_each_old_crtc_in_state(state, crtc, old_crtc_state, i) {
		wait_queue_head_t *queue = drm_crtc_vblank_waitqueue(crtc);

		if (!(crtc_mask & drm_crtc_mask(crtc)))
			continue;

		wait_event_timeout(*queue,
				   state->crtcs[i].last_vblank_count !=
					drm_crtc_vblank_count(crtc),
				   msecs_to_jiffies(100));

		drm_crtc_vblank_put(crtc);
	}
}

/*
 * PORT(v168) ROUND 194: this SoC needs the runtime-PM commit tail
 * (drm_atomic_helper_commit_tail_rpm: modeset enables before plane updates) but
 * a quiet vblank wait.  Everything else is the helper's own sequence.
 */
void mtk_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;

	drm_atomic_helper_commit_modeset_disables(dev, state);
	drm_atomic_helper_commit_modeset_enables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);

	drm_atomic_helper_fake_vblank(state);

	drm_atomic_helper_commit_hw_done(state);

	v168_wait_for_vblanks(dev, state);

	drm_atomic_helper_cleanup_planes(dev, state);
}

static void mtk_crtc_destroy(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

	if (v168_flip_guard_ready)
		cancel_delayed_work_sync(&v168_flip_guard);
	if (v168_event_watchdog_ready)
		cancel_delayed_work_sync(&v168_event_watchdog);

	mtk_mutex_put(mtk_crtc->mutex);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan) {
		cmdq_pkt_destroy(&mtk_crtc->cmdq_client, &mtk_crtc->cmdq_handle);
		mbox_free_channel(mtk_crtc->cmdq_client.chan);
		mtk_crtc->cmdq_client.chan = NULL;
	}
#endif

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp;

		comp = mtk_crtc->ddp_comp[i];
		/* The connector route slot is empty until the first enable */
		if (!comp)
			continue;

		mtk_ddp_comp_unregister_vblank_cb(comp);
	}

	drm_crtc_cleanup(crtc);
}

static void mtk_crtc_reset(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	if (crtc->state) {
		__drm_atomic_helper_crtc_destroy_state(crtc->state);
		kfree(to_mtk_crtc_state(crtc->state));
	}
	crtc->state = NULL;

	state = kzalloc_obj(*state);
	if (state)
		__drm_atomic_helper_crtc_reset(crtc, &state->base);
}

static struct drm_crtc_state *mtk_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state;

	state = kmalloc_obj(*state);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);

	WARN_ON(state->base.crtc != crtc);
	state->base.crtc = crtc;
	state->pending_config = false;

	return &state->base;
}

static void mtk_crtc_destroy_state(struct drm_crtc *crtc,
				   struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_mtk_crtc_state(state));
}

static enum drm_mode_status
mtk_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	enum drm_mode_status status = MODE_OK;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		status = mtk_ddp_comp_mode_valid(mtk_crtc->ddp_comp[i], mode);
		if (status != MODE_OK)
			break;
	}
	return status;
}

static bool mtk_crtc_mode_fixup(struct drm_crtc *crtc,
				const struct drm_display_mode *mode,
				struct drm_display_mode *adjusted_mode)
{
	/* Nothing to do here, but this callback is mandatory. */
	return true;
}

static void mtk_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct mtk_crtc_state *state = to_mtk_crtc_state(crtc->state);

	state->pending_width = crtc->mode.hdisplay;
	state->pending_height = crtc->mode.vdisplay;
	state->pending_vrefresh = drm_mode_vrefresh(&crtc->mode);
	wmb();	/* Make sure the above parameters are set before update */
	state->pending_config = true;
}

static int mtk_crtc_ddp_clk_enable(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *dev = mtk_crtc->base.dev;
	int ret;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_ddp_comp_clk_enable(mtk_crtc->ddp_comp[i]);
		if (ret) {
			drm_err(dev, "Failed to enable clock %d: %d\n", i, ret);
			goto err;
		}
	}

	return 0;
err:
	while (--i >= 0)
		mtk_ddp_comp_clk_disable(mtk_crtc->ddp_comp[i]);
	return ret;
}

static void mtk_crtc_ddp_clk_disable(struct mtk_crtc *mtk_crtc)
{
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		mtk_ddp_comp_clk_disable(mtk_crtc->ddp_comp[i]);
}

static
struct mtk_ddp_comp *mtk_ddp_comp_for_plane(struct drm_crtc *crtc,
					    struct drm_plane *plane,
					    unsigned int *local_layer)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp;
	int i, count = 0;
	unsigned int local_index = plane - mtk_crtc->planes;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		comp = mtk_crtc->ddp_comp[i];
		if (local_index < (count + mtk_ddp_comp_layer_nr(comp))) {
			*local_layer = local_index - count;
			return comp;
		}
		count += mtk_ddp_comp_layer_nr(comp);
	}

	WARN(1, "Failed to find component for plane %d\n", plane->index);
	return NULL;
}

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
static void ddp_cmdq_cb(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct cmdq_client *cmdq_cl = container_of(cl, struct cmdq_client, client);
	struct mtk_crtc *mtk_crtc = container_of(cmdq_cl, struct mtk_crtc, cmdq_client);
	struct mtk_crtc_state *state;
	unsigned int i;
	unsigned long flags;

	/* release GCE HW usage and start autosuspend */
	pm_runtime_mark_last_busy(cmdq_cl->chan->mbox->dev);
	pm_runtime_put_autosuspend(cmdq_cl->chan->mbox->dev);

	if (data->sta < 0)
		return;

	state = to_mtk_crtc_state(mtk_crtc->base.state);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	if (mtk_crtc->config_updating)
		goto ddp_cmdq_cb_out;

	state->pending_config = false;

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.config = false;
		}
		mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			plane_state->pending.async_config = false;
		}
		mtk_crtc->pending_async_planes = false;
	}

ddp_cmdq_cb_out:

	if (mtk_crtc->pending_needs_vblank) {
		mtk_crtc_finish_page_flip(mtk_crtc);
		mtk_crtc->pending_needs_vblank = false;
	}

	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	mtk_crtc->cmdq_vblank_cnt = 0;
	wake_up(&mtk_crtc->cb_blocking_queue);
}
#endif

static int mtk_crtc_ddp_hw_init(struct mtk_crtc *mtk_crtc)
{
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_connector_list_iter conn_iter;
	struct drm_device *dev = mtk_crtc->base.dev;
	unsigned int width, height, vrefresh, bpc = MTK_MAX_BPC;
	int ret;
	int i;

	if (WARN_ON(!crtc->state))
		return -EINVAL;

	width = crtc->state->adjusted_mode.hdisplay;
	height = crtc->state->adjusted_mode.vdisplay;
	vrefresh = drm_mode_vrefresh(&crtc->state->adjusted_mode);

	drm_for_each_encoder(encoder, crtc->dev) {
		if (encoder->crtc != crtc)
			continue;

		drm_connector_list_iter_begin(crtc->dev, &conn_iter);
		drm_for_each_connector_iter(connector, &conn_iter) {
			if (connector->encoder != encoder)
				continue;
			if (connector->display_info.bpc != 0 &&
			    bpc > connector->display_info.bpc)
				bpc = connector->display_info.bpc;
		}
		drm_connector_list_iter_end(&conn_iter);
	}

	ret = pm_runtime_resume_and_get(crtc->dev->dev);
	if (ret < 0) {
		drm_err(dev, "Failed to enable power domain: %d\n", ret);
		return ret;
	}

	ret = mtk_mutex_prepare(mtk_crtc->mutex);
	if (ret < 0) {
		drm_err(dev, "Failed to enable mutex clock: %d\n", ret);
		goto err_pm_runtime_put;
	}

	ret = mtk_crtc_ddp_clk_enable(mtk_crtc);
	if (ret < 0) {
		drm_err(dev, "Failed to enable component clocks: %d\n", ret);
		goto err_mutex_unprepare;
	}

	/*
	 * PORT(v168) ROUND 45: do not inherit the display block state the
	 * bootloader left behind.  A block whose flow-control state machine never
	 * started cannot be started by register writes - only by this reset - and
	 * this is the first moment where the block reset is safe: the DIS power
	 * domain and the component clocks are on exactly here (writing mmsys
	 * earlier hangs the AXI bus, see the note in mtk6735.dtsi).  Everything
	 * wiped by the reset (mmsys routing, mutex MOD/SOF, OVL/RDMA/DITHER
	 * config) is programmed again by the code that follows.
	 */
	mtk_mmsys_disp_cold_reset(mtk_crtc->mmsys_dev);

	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_connect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					  mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_connect(mtk_crtc->mmsys_dev,
					      mtk_crtc->ddp_comp[i]->id,
					      mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_add_comp(mtk_crtc->mutex,
					   mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_add(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_add_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
	mtk_mutex_enable(mtk_crtc->mutex);

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[i];

		if (i == 1)
			mtk_ddp_comp_bgclr_in_on(comp);

		mtk_ddp_comp_config(comp, width, height, vrefresh, bpc, NULL);
		mtk_ddp_comp_start(comp);
	}

	/* Initially configure all planes */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;
		struct mtk_ddp_comp *comp;
		unsigned int local_layer;

		plane_state = to_mtk_plane_state(plane->state);

		/* should not enable layer before crtc enabled */
		plane_state->pending.enable = false;
		comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
		if (comp)
			mtk_ddp_comp_layer_config(comp, local_layer,
						  plane_state, NULL);
	}

	pr_info("V168-DDP-HW-INIT ok msecs=%u comps=%d %ux%u@%u\n",
		jiffies_to_msecs(jiffies), mtk_crtc->ddp_comp_nr,
		width, height, vrefresh);

	return 0;

err_mutex_unprepare:
	mtk_mutex_unprepare(mtk_crtc->mutex);
err_pm_runtime_put:
	pm_runtime_put(crtc->dev->dev);
	return ret;
}

static void mtk_crtc_ddp_hw_fini(struct mtk_crtc *mtk_crtc)
{
	struct drm_device *drm = mtk_crtc->base.dev;
	struct drm_crtc *crtc = &mtk_crtc->base;
	unsigned long flags;
	int i;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		mtk_ddp_comp_stop(mtk_crtc->ddp_comp[i]);
		if (i == 1)
			mtk_ddp_comp_bgclr_in_off(mtk_crtc->ddp_comp[i]);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
	mtk_mutex_disable(mtk_crtc->mutex);
	for (i = 0; i < mtk_crtc->ddp_comp_nr - 1; i++) {
		if (!mtk_ddp_comp_disconnect(mtk_crtc->ddp_comp[i], mtk_crtc->mmsys_dev,
					     mtk_crtc->ddp_comp[i + 1]->id))
			mtk_mmsys_ddp_disconnect(mtk_crtc->mmsys_dev,
						 mtk_crtc->ddp_comp[i]->id,
						 mtk_crtc->ddp_comp[i + 1]->id);
		if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
			mtk_mutex_remove_comp(mtk_crtc->mutex,
					      mtk_crtc->ddp_comp[i]->id);
	}
	if (!mtk_ddp_comp_remove(mtk_crtc->ddp_comp[i], mtk_crtc->mutex))
		mtk_mutex_remove_comp(mtk_crtc->mutex, mtk_crtc->ddp_comp[i]->id);
	mtk_crtc_ddp_clk_disable(mtk_crtc);
	mtk_mutex_unprepare(mtk_crtc->mutex);

	pm_runtime_put(drm->dev);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void mtk_crtc_ddp_config(struct drm_crtc *crtc,
				struct cmdq_pkt *cmdq_handle)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_crtc_state *state = to_mtk_crtc_state(mtk_crtc->base.state);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	unsigned int i;
	unsigned int local_layer;

	/*
	 * TODO: instead of updating the registers here, we should prepare
	 * working registers in atomic_commit and let the hardware command
	 * queue update module registers on vblank.
	 */
	if (state->pending_config) {
		mtk_ddp_comp_config(comp, state->pending_width,
				    state->pending_height,
				    state->pending_vrefresh, 0,
				    cmdq_handle);

		if (!cmdq_handle)
			state->pending_config = false;
	}

	drm_dbg_driver(crtc->dev,
		       "V168-DDP-CFG pending_config=%d pending_planes=%d pending_async=%d\n",
		       state->pending_config, mtk_crtc->pending_planes,
		       mtk_crtc->pending_async_planes);

	if (mtk_crtc->pending_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			drm_dbg_driver(crtc->dev,
				       "V168-DDP-CFG layer=%u config=%d enable=%d dirty=%d\n",
				       i, plane_state->pending.config,
				       plane_state->pending.enable,
				       plane_state->pending.dirty);

			if (!plane_state->pending.config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_planes = false;
	}

	if (mtk_crtc->pending_async_planes) {
		for (i = 0; i < mtk_crtc->layer_nr; i++) {
			struct drm_plane *plane = &mtk_crtc->planes[i];
			struct mtk_plane_state *plane_state;

			plane_state = to_mtk_plane_state(plane->state);

			if (!plane_state->pending.async_config)
				continue;

			comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);

			if (comp)
				mtk_ddp_comp_layer_config(comp, local_layer,
							  plane_state,
							  cmdq_handle);
			if (!cmdq_handle)
				plane_state->pending.async_config = false;
		}

		if (!cmdq_handle)
			mtk_crtc->pending_async_planes = false;
	}
}

static void mtk_crtc_update_config(struct mtk_crtc *mtk_crtc, bool needs_vblank)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct cmdq_pkt *cmdq_handle = &mtk_crtc->cmdq_handle;
#endif
	struct drm_crtc *crtc = &mtk_crtc->base;
	struct mtk_drm_private *priv = crtc->dev->dev_private;
	unsigned int pending_planes = 0, pending_async_planes = 0;
	int i;
	unsigned long flags;

	mutex_lock(&mtk_crtc->hw_lock);

	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = true;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

	if (needs_vblank)
		mtk_crtc->pending_needs_vblank = true;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		if (plane_state->pending.dirty) {
			plane_state->pending.config = true;
			plane_state->pending.dirty = false;
			pending_planes |= BIT(i);
		} else if (plane_state->pending.async_dirty) {
			plane_state->pending.async_config = true;
			plane_state->pending.async_dirty = false;
			pending_async_planes |= BIT(i);
		}
	}
	if (pending_planes)
		mtk_crtc->pending_planes = true;
	if (pending_async_planes)
		mtk_crtc->pending_async_planes = true;

	/*
	 * PORT(v168) ROUND 194: the register writes stay in the frame-done callback
	 * on purpose (docs/37).
	 *
	 * k402 tried to program this SoC from the commit path instead; measured
	 * result: RDMA0_CTRL reads back 0 after the first blank, OVL INTEN is armed
	 * but no frame-done is ever raised again, and every flip can then only be
	 * completed by the software guard - writing the layer registers outside the
	 * interrupt does not restart the RDMA.  So the proven interrupt-driven path
	 * stays, and a stall is repaired by v168_flip_guard_fn() instead.
	 */
	if (priv->data->shadow_register) {
		mtk_mutex_acquire(mtk_crtc->mutex);
		mtk_crtc_ddp_config(crtc, NULL);
		mtk_mutex_release(mtk_crtc->mutex);
	}
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	if (mtk_crtc->cmdq_client.chan) {
		mbox_flush(mtk_crtc->cmdq_client.chan, 2000);
		cmdq_handle->cmd_buf_size = 0;
		cmdq_pkt_clear_event(cmdq_handle, mtk_crtc->cmdq_event);
		cmdq_pkt_wfe(cmdq_handle, mtk_crtc->cmdq_event, false);
		mtk_crtc_ddp_config(crtc, cmdq_handle);
		cmdq_pkt_eoc(cmdq_handle);
		dma_sync_single_for_device(mtk_crtc->cmdq_client.chan->mbox->dev,
					   cmdq_handle->pa_base,
					   cmdq_handle->cmd_buf_size,
					   DMA_TO_DEVICE);
		/*
		 * CMDQ command should execute in next 3 vblank.
		 * One vblank interrupt before send message (occasionally)
		 * and one vblank interrupt after cmdq done,
		 * so it's timeout after 3 vblank interrupt.
		 * If it fail to execute in next 3 vblank, timeout happen.
		 */
		mtk_crtc->cmdq_vblank_cnt = 3;

		spin_lock_irqsave(&mtk_crtc->config_lock, flags);
		mtk_crtc->config_updating = false;
		spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

		if (pm_runtime_resume_and_get(mtk_crtc->cmdq_client.chan->mbox->dev) < 0)
			goto update_config_out;

		mbox_send_message(mtk_crtc->cmdq_client.chan, cmdq_handle);
		mbox_client_txdone(mtk_crtc->cmdq_client.chan, 0);
		goto update_config_out;
	}
#endif
	spin_lock_irqsave(&mtk_crtc->config_lock, flags);
	mtk_crtc->config_updating = false;
	spin_unlock_irqrestore(&mtk_crtc->config_lock, flags);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
update_config_out:
#endif
	mutex_unlock(&mtk_crtc->hw_lock);
}

static void mtk_crtc_ddp_irq(void *data)
{
	struct drm_crtc *crtc = data;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv = crtc->dev->dev_private;

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct drm_device *dev = mtk_crtc->base.dev;
	if (!priv->data->shadow_register && !mtk_crtc->cmdq_client.chan)
		mtk_crtc_ddp_config(crtc, NULL);
	else if (mtk_crtc->cmdq_vblank_cnt > 0 && --mtk_crtc->cmdq_vblank_cnt == 0)
		drm_err(dev, "mtk_crtc %d CMDQ execute command timeout!\n",
			drm_crtc_index(&mtk_crtc->base));
#else
	if (!priv->data->shadow_register)
		mtk_crtc_ddp_config(crtc, NULL);
#endif
	mtk_drm_finish_page_flip(mtk_crtc);
}

/*
 * PORT(v168) ROUND 195: the OVL frame-done interrupt is this board's only
 * vblank source *and* the only context that programs the DDP (no CMDQ, no
 * shadow_register), so it must not be tied to DRM's vblank-user refcount.
 *
 * Measured failure mode with the old gating: as soon as no page flip was
 * pending, DRM dropped the reference, the interrupt was switched off, and the
 * DDP stopped being programmed altogether - the next commit never reached the
 * hardware, and after a blank (RDMA0_CTRL reads back 0) nothing could bring the
 * path back: the commit that would re-enable the layer only writes its
 * registers from that very interrupt (journal boot -1: 10 s stalls per object;
 * k402/k403: guard fires once per second, no frame-done at all).
 *
 * The interrupt is therefore enabled for the whole time the CRTC is on
 * (mtk_crtc_atomic_enable / _disable) and these two hooks only keep DRM's own
 * bookkeeping happy.
 */
static int mtk_crtc_enable_vblank(struct drm_crtc *crtc)
{
	pr_debug("V168-DDP-VBLANK enable (serviced from atomic_enable)\n");
	return 0;
}

static void mtk_crtc_disable_vblank(struct drm_crtc *crtc)
{
	pr_debug("V168-DDP-VBLANK disable (flip_n=%u)\n", v168_flip_n);
}

static void mtk_crtc_update_output(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	int crtc_index = drm_crtc_index(crtc);
	int i;
	struct device *dev;
	struct drm_crtc_state *crtc_state = state->crtcs[crtc_index].new_state;
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_drm_private *priv;
	unsigned int encoder_mask = crtc_state->encoder_mask;

	if (!mtk_crtc->num_conn_routes)
		return;

	priv = mtk_crtc->mmsys_priv;
	dev = priv->dev;

	for (i = 0; i < mtk_crtc->num_conn_routes; i++) {
		unsigned int comp_id = mtk_crtc->conn_routes[i].route_ddp;
		struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

		if (comp->encoder_index >= 0 &&
		    (encoder_mask & BIT(comp->encoder_index))) {
			mtk_crtc->ddp_comp[mtk_crtc->ddp_comp_nr - 1] = comp;
			dev_dbg(dev, "Add comp_id: %d at path index %d\n",
				comp->id, mtk_crtc->ddp_comp_nr - 1);
			break;
		}
	}
}

int mtk_crtc_plane_check(struct drm_crtc *crtc, struct drm_plane *plane,
			 struct mtk_plane_state *state)
{
	unsigned int local_layer;
	struct mtk_ddp_comp *comp;

	comp = mtk_ddp_comp_for_plane(crtc, plane, &local_layer);
	if (comp)
		return mtk_ddp_comp_layer_check(comp, local_layer, state);
	return 0;
}

void mtk_crtc_plane_disable(struct drm_crtc *crtc, struct drm_plane *plane)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_plane_state *plane_state = to_mtk_plane_state(plane->state);
	int i;

	/* no need to wait for disabling the plane by CPU */
	if (!mtk_crtc->cmdq_client.chan)
		return;

	if (!mtk_crtc->enabled)
		return;

	/* set pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *mtk_plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *mtk_plane_state = to_mtk_plane_state(mtk_plane->state);

		if (mtk_plane->index == plane->index) {
			memcpy(mtk_plane_state, plane_state, sizeof(*plane_state));
			break;
		}
	}
	mtk_crtc_update_config(mtk_crtc, false);

	/* wait for planes to be disabled by CMDQ */
	wait_event_timeout(mtk_crtc->cb_blocking_queue,
			   mtk_crtc->cmdq_vblank_cnt == 0,
			   msecs_to_jiffies(500));
#endif
}

void mtk_crtc_async_update(struct drm_crtc *crtc, struct drm_plane *plane,
			   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);

	if (!mtk_crtc->enabled)
		return;

	mtk_crtc_update_config(mtk_crtc, false);
}

static void mtk_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;
	int ret;

	pr_debug("V168-TRACE mtk_crtc_atomic_enable enter\n");
	pr_info("V168-DDP-ENABLE enter msecs=%u flip_n=%u\n",
		jiffies_to_msecs(jiffies), v168_flip_n);

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);

	ret = mtk_ddp_comp_power_on(comp);
	if (ret < 0) {
		DRM_DEV_ERROR(comp->dev, "Failed to enable power domain: %d\n", ret);
		return;
	}

	mtk_crtc_update_output(crtc, state);

	ret = mtk_crtc_ddp_hw_init(mtk_crtc);
	if (ret) {
		pr_err("V168-DDP-ENABLE hw_init FAILED ret=%d - CRTC stays off, no vblank, no frame-done\n",
		       ret);
		mtk_ddp_comp_power_off(comp);
		return;
	}

	drm_crtc_vblank_on(crtc);
	/* PORT(v168) ROUND 195: the frame-done interrupt stays on for as long as
	 * the CRTC is enabled - it is the DDP's only programming context.
	 */
	mtk_ddp_comp_enable_vblank(comp);
	mtk_crtc->enabled = true;
	pr_info("V168-DDP-ENABLE ok msecs=%u flip_n=%u\n",
		jiffies_to_msecs(jiffies), v168_flip_n);
}

static void mtk_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[0];
	struct drm_device *dev = mtk_crtc->base.dev;
	int i;

	drm_dbg_driver(dev, "%s %d\n", __func__, crtc->base.id);
	if (!mtk_crtc->enabled)
		return;

	/* Set all pending plane state to disabled */
	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		struct drm_plane *plane = &mtk_crtc->planes[i];
		struct mtk_plane_state *plane_state;

		plane_state = to_mtk_plane_state(plane->state);
		plane_state->pending.enable = false;
		plane_state->pending.config = true;
	}
	mtk_crtc->pending_planes = true;

	mtk_crtc_update_config(mtk_crtc, false);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	/* Wait for planes to be disabled by cmdq */
	if (mtk_crtc->cmdq_client.chan)
		wait_event_timeout(mtk_crtc->cb_blocking_queue,
				   mtk_crtc->cmdq_vblank_cnt == 0,
				   msecs_to_jiffies(500));
#endif
	/*
	 * PORT(v168) ROUND 35: wait one frame time for the DDP to drain the
	 * plane-disable writes above.
	 *
	 * This used to be drm_crtc_wait_one_vblank(), but the atomic helpers
	 * disable the panel bridge -- and with it the DSI output that is the
	 * mutex's frame-end (EOF) source -- *before* they disable this CRTC
	 * (drm_atomic_helper_disable_outputs()), so no frame-end interrupt can
	 * arrive here any more: the wait always burned its full timeout and
	 * WARNed ("vblank wait timed out on crtc 0", drm_vblank.c:1320), which
	 * is exactly what the pstore console record of a clean reboot shows.
	 * A frame is 1/59 s, so sleeping for 20 ms still guarantees that the
	 * hardware finished the frame it was in, without depending on an
	 * interrupt that cannot come.
	 */
	msleep(20);

	/* PORT(v168) ROUND 195: stop the interrupt before the hw goes away, and
	 * only here (the vblank refcount must not switch it off).
	 */
	mtk_ddp_comp_disable_vblank(comp);
	drm_crtc_vblank_off(crtc);
	mtk_crtc_ddp_hw_fini(mtk_crtc);
	mtk_ddp_comp_power_off(comp);

	mtk_crtc->enabled = false;
}

static int mtk_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_property_blob *gamma_lut = crtc_state->gamma_lut;

	if (gamma_lut && drm_color_lut_size(gamma_lut) != crtc->gamma_size)
		return -EINVAL;

	return 0;
}

static void mtk_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct mtk_crtc_state *mtk_crtc_state = to_mtk_crtc_state(crtc_state);
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	struct drm_device *dev = mtk_crtc->base.dev;
	unsigned long flags;

	pr_debug("V168-TRACE mtk_crtc_atomic_begin enter\n");

	/* PORT(v168) ROUND 43d: the commit's input state.  "needs_modeset=0"
	 * together with "self_enabled=0" is the failing-boot signature: the DRM
	 * core believes the CRTC is already on (so it never calls atomic_enable
	 * -> no hw_init -> no vblank_on -> the 100 ms vblank wait can never
	 * succeed), while the driver never enabled anything.
	 */
	drm_dbg_driver(dev,
		       "V168-DDP-BEGIN active=%d enable=%d needs_modeset=%d mode_changed=%d conn_changed=%d self_enabled=%d flip_n=%u\n",
		       crtc_state->active, crtc_state->enable,
		       drm_atomic_crtc_needs_modeset(crtc_state),
		       crtc_state->mode_changed, crtc_state->connectors_changed,
		       mtk_crtc->enabled, v168_flip_n);

	/* PORT(v168) ROUND 196: the DDP is programmed only from the OVL frame-done
	 * interrupt, and the layer-off path of this driver clears its enable bit
	 * (measured: INTEN reads back 0 after a compositor stop, while RDMA and
	 * DSI are still running; writing 0x2 restores 60 fps instantly).  Re-arm
	 * it on every commit so a cleared bit can never outlive the next one.
	 */
	if (mtk_crtc->enabled)
		mtk_ddp_comp_enable_vblank(mtk_crtc->ddp_comp[0]);

	if (mtk_crtc->event && mtk_crtc_state->base.event) {
		/*
		 * PORT(v168) ROUND 35: the previous commit's frame end never
		 * arrived.  This board has no CMDQ channel, so the OVL frame-done
		 * interrupt is the only consumer of mtk_crtc->event, and the DSI
		 * engine is stopped and restarted around every DSI transfer
		 * (mtk_dsi.c: mtk_dsi_host_transfer(), used by the panel's init
		 * and suspend sequences), which can lose one.
		 *
		 * Dropping the stale event (the old behaviour, plus the drm_err
		 * below) leaves the commit that owns it waiting the full 10 s
		 * flip_done timeout in drm_atomic_helper_wait_for_dependencies(),
		 * which freezes the whole UI; completing it here degrades that to
		 * a hiccup.
		 */
		drm_dbg_driver(dev, "completing stale event\n");
		mtk_crtc_finish_page_flip(mtk_crtc);
	}

	if (mtk_crtc_state->base.event) {
		mtk_crtc_state->base.event->pipe = drm_crtc_index(crtc);
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		mtk_crtc->event = mtk_crtc_state->base.event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

		mtk_crtc_state->base.event = NULL;
	}
}

/* PORT(v168) ROUND 197: does this CRTC still have an enabled plane with a
 * framebuffer?  If not, the OVL has nothing to scan out and - measured on this
 * board - it stops raising frame-done entirely, so DRM must be told that this
 * commit cannot produce a vblank (crtc_state->no_vblank), otherwise the flip
 * event of such a commit can only be completed by a timeout.
 */
static bool v168_crtc_scans_out(struct drm_crtc *crtc)
{
	struct drm_plane *plane;

	drm_for_each_plane_mask(plane, crtc->dev, crtc->state->plane_mask) {
		if (plane->state->fb)
			return true;
	}

	return false;
}

static void mtk_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct mtk_crtc *mtk_crtc = to_mtk_crtc(crtc);
	int i;

	pr_debug("V168-TRACE mtk_crtc_atomic_flush enter\n");

	drm_dbg_driver(crtc->dev,
		       "V168-DDP-FLUSH active=%d enable=%d needs_modeset=%d self_enabled=%d flip_n=%u\n",
		       crtc->state->active, crtc->state->enable,
		       drm_atomic_crtc_needs_modeset(crtc->state),
		       mtk_crtc->enabled, v168_flip_n);

	if (crtc->state->color_mgmt_changed)
		for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
			mtk_ddp_gamma_set(mtk_crtc->ddp_comp[i], crtc->state);
			mtk_ddp_ctm_set(mtk_crtc->ddp_comp[i], crtc->state);
		}
	/* PORT(v168) ROUND 197: tell DRM when this commit cannot produce a
	 * vblank.  drm_atomic_helper_fake_vblank() then completes its flip event
	 * in software (the documented mechanism, used by writeback and PSR
	 * drivers as well), instead of leaving it to our timer.
	 */
	crtc->state->no_vblank = !v168_crtc_scans_out(crtc);

	mtk_crtc_update_config(mtk_crtc, !!mtk_crtc->event);

	/* PORT(v168) ROUND 194: last resort for a commit that *does* scan out but
	 * still gets no frame-done (stalled programming path) - see
	 * v168_flip_guard_fn().  Commits without scan-out are already covered by
	 * no_vblank above, so the guard will find no event left to complete.
	 */
	mtk_crtc_arm_flip_guard(mtk_crtc);

	/* PORT(v168) ROUND 44c: do not wait for a frame-done to write the FIRST
	 * config of a boot.
	 *
	 * mtk_crtc_update_config() only marks the config; with CMDQ off and
	 * shadow_register false the write happens in mtk_crtc_ddp_irq(), i.e. at
	 * the next frame-done - but the OVL needs the layer this very config
	 * enables before it can complete a frame.  Dependency loop, and the
	 * whole bring-up then waits 10 s for flip_done inside console_lock.
	 * Healthy boots only escaped because a frame-done happened to arrive in
	 * that window anyway (LK left the pipeline running) - that is the
	 * intermittency this removes.
	 */
	if (!v168_first_flush_done) {
		v168_first_flush_done = true;

		drm_dbg_driver(crtc->dev,
		       "V168-DDP-FIRSTFLUSH applying the bring-up config immediately flip_n=%u\n",
		       v168_flip_n);
		mtk_crtc_ddp_config(crtc, NULL);

		/* Boot-bring-up only: if this very commit's event still has not
		 * been delivered 250 ms later, the DDP really is stuck - repair
		 * it (mtk_crtc.c) instead of letting the next commit wait 10 s
		 * with console_lock held.
		 */
	}

	/* PORT(v168) ROUND 44d: every commit carrying a page-flip event is
	 * protected while the DDP has never delivered a frame - the bring-up one by
	 * the immediate write above, the ones behind it by this watchdog, so that a
	 * stuck commit can never hold console_lock for the full 10 s dependency
	 * timeout (the k105 behaviour that keeps PID 1 alive).
	 */
	if (mtk_crtc->event && !v168_pipeline_ok)
		mtk_crtc_arm_event_watchdog(mtk_crtc);
}

static const struct drm_crtc_funcs mtk_crtc_funcs = {
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= drm_atomic_helper_page_flip,
	.destroy		= mtk_crtc_destroy,
	.reset			= mtk_crtc_reset,
	.atomic_duplicate_state	= mtk_crtc_duplicate_state,
	.atomic_destroy_state	= mtk_crtc_destroy_state,
	.enable_vblank		= mtk_crtc_enable_vblank,
	.disable_vblank		= mtk_crtc_disable_vblank,
};

static const struct drm_crtc_helper_funcs mtk_crtc_helper_funcs = {
	.mode_fixup	= mtk_crtc_mode_fixup,
	.mode_set_nofb	= mtk_crtc_mode_set_nofb,
	.mode_valid	= mtk_crtc_mode_valid,
	.atomic_check	= mtk_crtc_atomic_check,
	.atomic_begin	= mtk_crtc_atomic_begin,
	.atomic_flush	= mtk_crtc_atomic_flush,
	.atomic_enable	= mtk_crtc_atomic_enable,
	.atomic_disable	= mtk_crtc_atomic_disable,
};

static int mtk_crtc_init(struct drm_device *drm, struct mtk_crtc *mtk_crtc,
			 unsigned int pipe)
{
	struct drm_plane *primary = NULL;
	struct drm_plane *cursor = NULL;
	int i, ret;

	for (i = 0; i < mtk_crtc->layer_nr; i++) {
		if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_PRIMARY)
			primary = &mtk_crtc->planes[i];
		else if (mtk_crtc->planes[i].type == DRM_PLANE_TYPE_CURSOR)
			cursor = &mtk_crtc->planes[i];
	}

	ret = drm_crtc_init_with_planes(drm, &mtk_crtc->base, primary, cursor,
					&mtk_crtc_funcs, NULL);
	if (ret)
		goto err_cleanup_crtc;

	drm_crtc_helper_add(&mtk_crtc->base, &mtk_crtc_helper_funcs);

	return 0;

err_cleanup_crtc:
	drm_crtc_cleanup(&mtk_crtc->base);
	return ret;
}

static int mtk_crtc_num_comp_planes(struct mtk_crtc *mtk_crtc, int comp_idx)
{
	struct mtk_ddp_comp *comp;

	if (comp_idx > 1)
		return 0;

	comp = mtk_crtc->ddp_comp[comp_idx];
	if (!comp->funcs)
		return 0;

	if (comp_idx == 1 && !comp->funcs->bgclr_in_on)
		return 0;

	return mtk_ddp_comp_layer_nr(comp);
}

static inline
enum drm_plane_type mtk_crtc_plane_type(unsigned int plane_idx,
					unsigned int num_planes)
{
	if (plane_idx == 0)
		return DRM_PLANE_TYPE_PRIMARY;
	else if (plane_idx == (num_planes - 1))
		return DRM_PLANE_TYPE_CURSOR;
	else
		return DRM_PLANE_TYPE_OVERLAY;

}

static int mtk_crtc_init_comp_planes(struct drm_device *drm_dev,
				     struct mtk_crtc *mtk_crtc,
				     int comp_idx, int pipe)
{
	int num_planes = mtk_crtc_num_comp_planes(mtk_crtc, comp_idx);
	struct mtk_ddp_comp *comp = mtk_crtc->ddp_comp[comp_idx];
	int i, ret;

	for (i = 0; i < num_planes; i++) {
		ret = mtk_plane_init(drm_dev,
				&mtk_crtc->planes[mtk_crtc->layer_nr],
				BIT(pipe),
				mtk_crtc_plane_type(mtk_crtc->layer_nr, num_planes),
				mtk_ddp_comp_supported_rotations(comp),
				mtk_ddp_comp_get_blend_modes(comp),
				mtk_ddp_comp_get_formats(comp),
				mtk_ddp_comp_get_num_formats(comp),
				mtk_ddp_comp_is_afbc_supported(comp), i);
		if (ret)
			return ret;

		mtk_crtc->layer_nr++;
	}
	return 0;
}

struct device *mtk_crtc_dma_dev_get(struct drm_crtc *crtc)
{
	struct mtk_crtc *mtk_crtc = NULL;

	if (!crtc)
		return NULL;

	mtk_crtc = to_mtk_crtc(crtc);
	if (!mtk_crtc)
		return NULL;

	return mtk_crtc->dma_dev;
}

int mtk_crtc_create(struct drm_device *drm_dev, const unsigned int *path,
		    unsigned int path_len, int priv_data_index,
		    const struct mtk_drm_route *conn_routes,
		    unsigned int num_conn_routes)
{
	struct mtk_drm_private *priv = drm_dev->dev_private;
	struct device *dev = drm_dev->dev;
	struct mtk_crtc *mtk_crtc;
	unsigned int num_comp_planes = 0;
	int ret;
	int i;
	bool has_ctm = false;
	uint gamma_lut_size = 0;
	struct drm_crtc *tmp;
	int crtc_i = 0;

	if (!path)
		return 0;

	priv = priv->all_drm_private[priv_data_index];

	drm_for_each_crtc(tmp, drm_dev)
		crtc_i++;

	for (i = 0; i < path_len; i++) {
		enum mtk_ddp_comp_id comp_id = path[i];
		struct device_node *node;
		struct mtk_ddp_comp *comp;

		node = priv->comp_node[comp_id];
		comp = &priv->ddp_comp[comp_id];

		/* Not all drm components have a DTS device node, such as ovl_adaptor,
		 * which is the drm bring up sub driver
		 */
		if (!node && comp_id != DDP_COMPONENT_DRM_OVL_ADAPTOR) {
			dev_info(dev,
				"Not creating crtc %d because component %d is disabled or missing\n",
				crtc_i, comp_id);
			return 0;
		}

		if (!comp->dev) {
			dev_err(dev, "Component %pOF not initialized\n", node);
			return -ENODEV;
		}
	}

	mtk_crtc = devm_kzalloc(dev,
				struct_size(mtk_crtc, ddp_comp, path_len + (conn_routes ? 1 : 0)),
				GFP_KERNEL);
	if (!mtk_crtc)
		return -ENOMEM;

	mtk_crtc->ddp_comp_nr = path_len;
	mtk_crtc->mmsys_dev = priv->mmsys_dev;
	mtk_crtc->mmsys_priv = priv;

	mtk_crtc->mutex = mtk_mutex_get(priv->mutex_dev);
	if (IS_ERR(mtk_crtc->mutex)) {
		ret = PTR_ERR(mtk_crtc->mutex);
		dev_err(dev, "Failed to get mutex: %d\n", ret);
		return ret;
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		unsigned int comp_id = path[i];
		struct mtk_ddp_comp *comp;

		comp = &priv->ddp_comp[comp_id];
		mtk_crtc->ddp_comp[i] = comp;

		if (comp->funcs) {
			if (comp->funcs->gamma_set && comp->funcs->gamma_get_lut_size) {
				unsigned int lut_sz = mtk_ddp_gamma_get_lut_size(comp);

				if (lut_sz)
					gamma_lut_size = lut_sz;
			}

			if (comp->funcs->ctm_set)
				has_ctm = true;
		}

		mtk_ddp_comp_register_vblank_cb(comp, mtk_crtc_ddp_irq,
						&mtk_crtc->base);
	}

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++)
		num_comp_planes += mtk_crtc_num_comp_planes(mtk_crtc, i);

	mtk_crtc->planes = devm_kcalloc(dev, num_comp_planes,
					sizeof(struct drm_plane), GFP_KERNEL);
	if (!mtk_crtc->planes)
		return -ENOMEM;

	for (i = 0; i < mtk_crtc->ddp_comp_nr; i++) {
		ret = mtk_crtc_init_comp_planes(drm_dev, mtk_crtc, i, crtc_i);
		if (ret)
			return ret;
	}

	/*
	 * Default to use the first component as the dma dev.
	 * In the case of ovl_adaptor sub driver, it needs to use the
	 * dma_dev_get function to get representative dma dev.
	 */
	mtk_crtc->dma_dev = mtk_ddp_comp_dma_dev_get(&priv->ddp_comp[path[0]]);

	ret = mtk_crtc_init(drm_dev, mtk_crtc, crtc_i);
	if (ret < 0)
		return ret;

	if (gamma_lut_size)
		drm_mode_crtc_set_gamma_size(&mtk_crtc->base, gamma_lut_size);
	drm_crtc_enable_color_mgmt(&mtk_crtc->base, 0, has_ctm, gamma_lut_size);
	mutex_init(&mtk_crtc->hw_lock);
	spin_lock_init(&mtk_crtc->config_lock);

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	i = priv->mbox_index++;
	mtk_crtc->cmdq_client.client.dev = mtk_crtc->mmsys_dev;
	mtk_crtc->cmdq_client.client.tx_block = false;
	mtk_crtc->cmdq_client.client.knows_txdone = true;
	mtk_crtc->cmdq_client.client.rx_callback = ddp_cmdq_cb;
	mtk_crtc->cmdq_client.chan =
			mbox_request_channel(&mtk_crtc->cmdq_client.client, i);
	if (IS_ERR(mtk_crtc->cmdq_client.chan)) {
		dev_dbg(dev, "mtk_crtc %d failed to create mailbox client, writing register by CPU now\n",
			drm_crtc_index(&mtk_crtc->base));
		mtk_crtc->cmdq_client.chan = NULL;
	}

	if (mtk_crtc->cmdq_client.chan) {
		ret = of_property_read_u32_index(priv->mutex_node,
						 "mediatek,gce-events",
						 i,
						 &mtk_crtc->cmdq_event);
		if (ret) {
			dev_dbg(dev, "mtk_crtc %d failed to get mediatek,gce-events property\n",
				drm_crtc_index(&mtk_crtc->base));
			mbox_free_channel(mtk_crtc->cmdq_client.chan);
			mtk_crtc->cmdq_client.chan = NULL;
		} else {
			ret = cmdq_pkt_create(&mtk_crtc->cmdq_client,
					      &mtk_crtc->cmdq_handle,
					      PAGE_SIZE);
			if (ret) {
				dev_dbg(dev, "mtk_crtc %d failed to create cmdq packet\n",
					drm_crtc_index(&mtk_crtc->base));
				mbox_free_channel(mtk_crtc->cmdq_client.chan);
				mtk_crtc->cmdq_client.chan = NULL;
			}
		}

		/* for sending blocking cmd in crtc disable */
		init_waitqueue_head(&mtk_crtc->cb_blocking_queue);
	}
#endif

	if (conn_routes) {
		for (i = 0; i < num_conn_routes; i++) {
			unsigned int comp_id = conn_routes[i].route_ddp;
			struct device_node *node = priv->comp_node[comp_id];
			struct mtk_ddp_comp *comp = &priv->ddp_comp[comp_id];

			if (!comp->dev) {
				dev_dbg(dev, "comp_id:%d, Component %pOF not initialized\n",
					comp_id, node);
				/* mark encoder_index to -1, if route comp device is not enabled */
				comp->encoder_index = -1;
				continue;
			}

			mtk_ddp_comp_encoder_index_set(&priv->ddp_comp[comp_id]);
		}

		mtk_crtc->num_conn_routes = num_conn_routes;
		mtk_crtc->conn_routes = conn_routes;

		/* increase ddp_comp_nr at the end of mtk_crtc_create */
		mtk_crtc->ddp_comp_nr++;
	}

	return 0;
}
