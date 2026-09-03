// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <linux/align.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/kconfig.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_module.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "afk.h"
#include "av.h"
#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "parser.h"
#include "trace.h"

#define APPLE_DCP_COPROC_CPU_CONTROL	 0x44
#define APPLE_DCP_COPROC_CPU_CONTROL_RUN BIT(4)

#define DCP_BOOT_TIMEOUT msecs_to_jiffies(1000)

static bool show_notch;
module_param(show_notch, bool, 0644);
MODULE_PARM_DESC(show_notch, "Use the full display height and shows the notch");

bool hdmi_audio;
module_param(hdmi_audio, bool, 0644);
MODULE_PARM_DESC(hdmi_audio, "Enable unstable HDMI audio support");

static bool unstable_edid = true;
module_param(unstable_edid, bool, 0644);
MODULE_PARM_DESC(unstable_edid, "Enable unstable EDID retrival support");

bool force_vrr;
module_param(force_vrr, bool, 0644);
MODULE_PARM_DESC(force_vrr, "Always enable Adaptive Sync/ProMotion on supported displays");

ulong swap_flags1;
module_param(swap_flags1, ulong, 0644);
MODULE_PARM_DESC(swap_flags1, "Value for the unknown flags1 word of every swap request "
		 "(macOS traces show 0x861202; 0 = what the driver always sent)");

ulong swap_flags2;
module_param(swap_flags2, ulong, 0644);
MODULE_PARM_DESC(swap_flags2, "Value for the unknown flags2 word of every swap request "
		 "(macOS traces show 0x4; 0 = what the driver always sent)");

bool prop_log;
module_param(prop_log, bool, 0644);
MODULE_PARM_DESC(prop_log, "Log the firmware's property queries and announcements");

bool panel_vrr_all;
module_param(panel_vrr_all, bool, 0444);
MODULE_PARM_DESC(panel_vrr_all, "Flag every timing of the j314/j316 panel as adaptive-sync capable "
		 "(not only 120 Hz), so force_vrr programs minRR in the 60/50/48 Hz timings too; "
		 "evaluated when the firmware sends the mode list, so set it on the kernel command line");

uint swap_info_dump;
module_param(swap_info_dump, uint, 0644);
MODULE_PARM_DESC(swap_info_dump, "Hex-dump the firmware's swap_info blob for the next N completed "
		 "swaps (with the system counter at completion), to locate its presentation timestamp");

uint vrr_media_rate;
module_param(vrr_media_rate, uint, 0644);
MODULE_PARM_DESC(vrr_media_rate, "mediaTargetRate for the adaptive sync parameter, 16.16 fixed "
		 "point (50 Hz = 3276800), 0 = none; applied at the next modeset of a VRR mode");

uint vrr_min_hz;
module_param(vrr_min_hz, uint, 0644);
MODULE_PARM_DESC(vrr_min_hz, "Override the minimum refresh rate programmed for adaptive sync "
		 "(0 = the sink's range from the firmware or EDID); takes effect at the next modeset");

int vrr_ts = 1;
module_param(vrr_ts, int, 0644);
MODULE_PARM_DESC(vrr_ts, "Swap timestamp scheme for VRR: 0 = PR #477 (CLOCK_MONOTONIC scaled, "
		 "stale ts2), 1 = system counter, all three = now, 2 = ts3 one frame ahead, "
		 "3 = ts2 and ts3 one frame ahead, 4 = ts2=ts3=next grid slot after vrr_lead_us, "
		 "5 = ts2=now ts3=grid slot, 6 = ts2=grid slot ts3=slot+step, "
		 "7 = ts2=frame period (duration) ts3=grid slot");

uint vrr_lead_us = 3000;
module_param(vrr_lead_us, uint, 0644);
MODULE_PARM_DESC(vrr_lead_us, "Minimum lead time in microseconds between a swap submission and the "
		 "presentation slot it is scheduled for (schemes 4-7)");

/* copied and simplified from drm_vblank.c */
static void send_vblank_event(struct drm_device *dev,
		struct drm_pending_vblank_event *e,
		u64 seq, ktime_t now)
{
	struct timespec64 tv;

	if (e->event.base.type != DRM_EVENT_FLIP_COMPLETE)
		return;

	tv = ktime_to_timespec64(now);
	e->event.vbl.sequence = seq;
	/*
		* e->event is a user space structure, with hardcoded unsigned
		* 32-bit seconds/microseconds. This is safe as we always use
		* monotonic timestamps since linux-4.15
		*/
	e->event.vbl.tv_sec = tv.tv_sec;
	e->event.vbl.tv_usec = tv.tv_nsec / 1000;

	/*
	 * Use the same timestamp for any associated fence signal to avoid
	 * mismatch in timestamps for vsync & fence events triggered by the
	 * same HW event. Frameworks like SurfaceFlinger in Android expects the
	 * retire-fence timestamp to match exactly with HW vsync as it uses it
	 * for its software vsync modeling.
	 */
	drm_send_event_timestamp_locked(dev, &e->base, now);
}

/**
 * dcp_crtc_send_page_flip_event - helper to send vblank event after pageflip
 *
 * Compensate for unknown slack between page flip and arrival of the
 * swap_complete callback. Minimal observed duration on DCP with HDMI output
 * was around 2.3 ms. If the fb swap was submitted closer to the expected
 * swap_complete it gets a penalty of one frame duration. This is on the border
 * of unreasonable considering that Apple advertises support for 240 Hz (frame
 * duration of 4.167 ms).
 * It is unreasonable considering kwin's kms commit scheduling. Kwin commits
 * 1.5 ms + the mode's vblank time before the expected next page flip
 * completion. This results in presenting at half the display's rate for HDMI
 * outputs.
 * This might be a difference between dcp and dcpext.
 */
static void dcp_crtc_send_page_flip_event(struct apple_crtc *crtc,
					  struct drm_pending_vblank_event *e,
					  ktime_t now, ktime_t start)
{
	struct drm_device *dev = crtc->base.dev;
	u64 seq;
	unsigned int pipe = drm_crtc_index(&crtc->base);
	ktime_t flip;

	seq = 0;
	if (start != KTIME_MIN) {
		s64 delta = ktime_us_delta(now, start);
		if (delta <= 500)
			flip = now;
		else if (delta >= 2500)
			flip = ktime_sub_us(now, 1000);
		else
			flip = ktime_sub_us(now, (delta - 500) / 2);
	} else {
		flip = now;
	}
	e->pipe = pipe;
	send_vblank_event(dev, e, seq, flip);
}

/* HACK: moved here to avoid circular dependency between apple_drv and dcp */
void dcp_drm_crtc_vblank(struct apple_crtc *crtc)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	if (crtc->event) {
		drm_crtc_send_vblank_event(&crtc->base, crtc->event);
		crtc->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
}

void dcp_drm_crtc_page_flip(struct apple_dcp *dcp, ktime_t now)
{
	unsigned long flags;
	struct apple_crtc *crtc = dcp->crtc;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	if (crtc->event) {
		if (crtc->event->event.base.type == DRM_EVENT_FLIP_COMPLETE)
			dcp_crtc_send_page_flip_event(crtc, crtc->event, now, dcp->swap_start);
		else
			drm_crtc_send_vblank_event(&crtc->base, crtc->event);
		crtc->event = NULL;
		dcp->swap_start = KTIME_MIN;
	}
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
}

void dcp_set_dimensions(struct apple_dcp *dcp)
{
	int i;
	int width_mm = dcp->width_mm;
	int height_mm = dcp->height_mm;

	if (width_mm == 0 || height_mm == 0) {
		width_mm = dcp->panel.width_mm;
		height_mm = dcp->panel.height_mm;
	}

	/* Set the connector info */
	if (dcp->connector) {
		struct drm_connector *connector = &dcp->connector->base;

		mutex_lock(&connector->dev->mode_config.mutex);
		connector->display_info.width_mm = width_mm;
		connector->display_info.height_mm = height_mm;
		mutex_unlock(&connector->dev->mode_config.mutex);
	}

	/*
	 * Fix up any probed modes. Modes are created when parsing
	 * TimingElements, dimensions are calculated when parsing
	 * DisplayAttributes, and TimingElements may be sent first
	 */
	for (i = 0; i < dcp->nr_modes; ++i) {
		dcp->modes[i].mode.width_mm = width_mm;
		dcp->modes[i].mode.height_mm = height_mm;
	}
}

bool dcp_has_panel(struct apple_dcp *dcp)
{
	return dcp->panel.width_mm > 0;
}

int dcp_set_crc(struct drm_crtc *crtc, bool enabled)
{
	struct apple_crtc *ac = to_apple_crtc(crtc);
	struct apple_dcp *dcp = platform_get_drvdata(ac->dcp);

	dcp->crc_enabled = enabled;

	return 0;
}

/*
 * Helper to send a DRM vblank event. We do not know how call swap_submit_dcp
 * without surfaces. To avoid timeouts in drm_atomic_helper_wait_for_vblanks
 * send a vblank event via a workqueue.
 */
static void dcp_delayed_vblank(struct work_struct *work)
{
	struct apple_dcp *dcp;

	dcp = container_of(work, struct apple_dcp, vblank_wq);
	mdelay(5);
	dcp_drm_crtc_vblank(dcp->crtc);
}

static void dcp_recv_msg(void *cookie, u8 endpoint, u64 message)
{
	struct apple_dcp *dcp = cookie;

	trace_dcp_recv_msg(dcp, endpoint, message);

	switch (endpoint) {
	case IOMFB_ENDPOINT:
		return iomfb_recv_msg(dcp, message);
	case AV_ENDPOINT:
		afk_receive_message(dcp->avep, message);
		return;
	case SYSTEM_ENDPOINT:
		afk_receive_message(dcp->systemep, message);
		return;
	case DISP0_ENDPOINT:
		afk_receive_message(dcp->ibootep, message);
		return;
	case DPAVSERV_ENDPOINT:
		afk_receive_message(dcp->dcpavservep, message);
		return;
	case DPTX_ENDPOINT:
		afk_receive_message(dcp->dptxep, message);
		return;
	default:
		WARN(endpoint, "unknown DCP endpoint %hhu\n", endpoint);
	}
}

static void dcp_rtk_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_dcp *dcp = cookie;

	dcp->crashed = true;
	dcp->vrr_enabled = false;
	dcp->adaptive_sync_rate = 0;
	dcp->adaptive_sync_media = 0;
	dev_err(dcp->dev, "DCP has crashed\n");
	if (dcp->connector) {
		dcp->connector->connected = 0;
		dcp_connector_invalidate_edid(dcp->connector);
		schedule_work(&dcp->connector->hotplug_wq);
	}
	complete(&dcp->start_done);
}

static int dcp_rtk_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp *dcp = cookie;

	if (bfr->iova) {
		struct iommu_domain *domain =
			iommu_get_domain_for_dev(dcp->dev);
		phys_addr_t phy_addr;

		if (!domain)
			return -ENOMEM;

		// TODO: get map from device-tree
		phy_addr = iommu_iova_to_phys(domain, bfr->iova);
		if (!phy_addr)
			return -ENOMEM;

		// TODO: verify phy_addr, cache attribute
		bfr->buffer = memremap(phy_addr, bfr->size, MEMREMAP_WB);
		if (!bfr->buffer)
			return -ENOMEM;

		bfr->is_mapped = true;
		dev_info(dcp->dev,
			 "shmem_setup: iova: %lx -> pa: %lx -> iomem: %lx\n",
			 (uintptr_t)bfr->iova, (uintptr_t)phy_addr,
			 (uintptr_t)bfr->buffer);
	} else {
		bfr->buffer = dma_alloc_coherent(dcp->dev, bfr->size,
						 &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;

		dev_info(dcp->dev, "shmem_setup: iova: %lx, buffer: %lx\n",
			 (uintptr_t)bfr->iova, (uintptr_t)bfr->buffer);
	}

	return 0;
}

static void dcp_rtk_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp *dcp = cookie;

	if (bfr->is_mapped)
		memunmap(bfr->buffer);
	else
		dma_free_coherent(dcp->dev, bfr->size, bfr->buffer, bfr->iova);
}

static struct apple_rtkit_ops rtkit_ops = {
	.crashed = dcp_rtk_crashed,
	.recv_message = dcp_recv_msg,
	.shmem_setup = dcp_rtk_shmem_setup,
	.shmem_destroy = dcp_rtk_shmem_destroy,
};

void dcp_send_message(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	trace_dcp_send_msg(dcp, endpoint, message);
	apple_rtkit_send_message(dcp->rtk, endpoint, message, NULL,
				 true);
}

int dcp_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct platform_device *pdev = to_apple_crtc(crtc)->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	struct drm_crtc_state *crtc_state;
	bool needs_modeset;

	if (dcp->crashed)
		return -EINVAL;

	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	needs_modeset = drm_atomic_crtc_needs_modeset(crtc_state) || !dcp->valid_mode;
	if (!needs_modeset && !dcp->connector->connected) {
		dev_err(dcp->dev, "crtc_atomic_check: disconnected but no modeset\n");
		return -EINVAL;
	}

	return 0;
}

int dcp_get_connector_type(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return (dcp->connector_type);
}

#define DPTX_CONNECT_TIMEOUT msecs_to_jiffies(2000)

/*
 * Display pipe pool.
 *
 * t600x has two external display pipes (dcpext0 and dcpext1) but three
 * Type-C ports plus the built-in HDMI, so the pipe a Type-C display gets
 * cannot be a property of the device tree. Every dcp instance with dynamic
 * DP PHYs registers here; an out-of-band hotplug arriving at any of the
 * connectors is arbitrated over the whole pool instead of being handled by
 * the instance the Type-C connector happens to point at in DT.
 *
 * Instances without a fixed output (dcpext1) are kept at the head of the
 * list and handed out first. An instance that also drives a fixed output
 * (dcpext0, the DP-to-HDMI converter) goes to the tail and is only lent
 * out while that output is idle: HDMI keeps absolute priority.
 *
 * @dcp_pool_lock serializes arbitration and protects ->pool_node and
 * ->pool_source of every member. It nests outside the per-instance
 * hpd_mutex and is never held across a connect or disconnect.
 */
#define DCP_POOL_MAX_PIPES 4
static LIST_HEAD(dcp_pool);
static DEFINE_MUTEX(dcp_pool_lock);

/*
 * Map the fwnode of a Type-C connector to one of our candidate DP PHYs by
 * following the connector's SuperSpeed lanes endpoint (port 1) to the
 * atcphy node it is wired to.
 */
static int dcp_dptx_phy_from_source(struct apple_dcp *dcp,
				    struct fwnode_handle *source)
{
	struct device_node *conn, *remote;
	unsigned int i;
	int idx = -1;

	if (!source || !dcp->num_dp_phys)
		return -1;

	conn = to_of_node(source);
	if (!conn)
		return -1;

	remote = of_graph_get_remote_node(conn, 1, 0);
	if (!remote)
		return -1;

	for (i = 0; i < dcp->num_dp_phys; i++) {
		if (dcp->dp_phys[i]->dev.of_node == remote) {
			idx = i;
			break;
		}
	}
	of_node_put(remote);

	return idx;
}

/* true while this pipe is lent out to a Type-C source */
static bool dcp_pool_is_lent(struct apple_dcp *dcp)
{
	bool lent;

	if (!dcp->num_dp_phys)
		return false;

	mutex_lock(&dcp_pool_lock);
	lent = dcp->pool_source != NULL;
	mutex_unlock(&dcp_pool_lock);

	return lent;
}

/*
 * Is the fixed output of this pipe (the DP-to-HDMI converter) in use? Only
 * meaningful for a pool member which has one; such a pipe must not be lent
 * out while HDMI is plugged in.
 *
 * The HPD line is the only thing asked. Every connect on the fixed path
 * happens after that line has read high, so it covers an established HDMI
 * link as well, and unlike dptxport[].connected it also drops back to
 * false when the cable is pulled: that flag survives a falling HPD edge
 * (dcp_dp2hdmi_hpd() ignores it) and is only cleared through
 * dcp_poweroff(), which never runs if the CRTC was never enabled.
 *
 * Asking the pipe state instead would also mean taking its hpd_mutex under
 * dcp_pool_lock, which dcp_dptx_connect() holds across firmware calls with
 * second-scale timeouts.
 */
static bool dcp_pool_fixed_output_busy(struct apple_dcp *dcp)
{
	if (!dcp->static_phy)
		return false;

	/* No HPD line to ask: assume the fixed output owns the pipe. */
	if (!dcp->hdmi_hpd)
		return true;

	return gpiod_get_value_cansleep(dcp->hdmi_hpd);
}

/*
 * Pick and claim a pipe for @source. Returns the owning instance with the
 * PHY index to use in @phy_idx, or an ERR_PTR: -ENODEV if no pipe can
 * reach the source at all, -EBUSY if every pipe that can is taken.
 *
 * A source that already owns a pipe keeps it, which makes repeated connect
 * events idempotent and guarantees that the matching disconnect finds the
 * same pipe. Because each Type-C connector maps to exactly one atcphy, and
 * a source is claimed by at most one pipe, two pipes can never end up
 * driving the same PHY.
 *
 * @claimed tells the caller whether this call created the claim, so that a
 * failed connect only releases a pipe it took itself and never one that
 * already carried a working display.
 */
static struct apple_dcp *dcp_pool_claim(struct fwnode_handle *source,
					int *phy_idx, bool *claimed)
{
	struct fwnode_handle *stale = NULL;
	struct apple_dcp *dcp, *found = NULL;
	bool reachable = false;
	int idx = -1;

	*claimed = false;

	/* Without a source there is nothing to arbitrate on. */
	if (!source)
		return ERR_PTR(-ENODEV);

	mutex_lock(&dcp_pool_lock);

	list_for_each_entry(dcp, &dcp_pool, pool_node) {
		if (dcp->pool_source != source)
			continue;
		idx = dcp_dptx_phy_from_source(dcp, source);
		if (idx < 0) {
			/*
			 * The owner can no longer resolve the source. Drop
			 * the claim instead of returning an error with the
			 * pipe and the fwnode reference still held.
			 */
			stale = dcp->pool_source;
			dcp->pool_source = NULL;
		} else {
			found = dcp;
		}
		goto out;
	}

	list_for_each_entry(dcp, &dcp_pool, pool_node) {
		int i = dcp_dptx_phy_from_source(dcp, source);

		if (i < 0)
			continue;
		reachable = true;

		if (dcp->pool_source || dcp_pool_fixed_output_busy(dcp))
			continue;

		dcp->pool_source = fwnode_handle_get(source);
		found = dcp;
		idx = i;
		*claimed = true;
		break;
	}

out:
	mutex_unlock(&dcp_pool_lock);

	fwnode_handle_put(stale);

	if (!found)
		return ERR_PTR(reachable ? -EBUSY : -ENODEV);

	*phy_idx = idx;
	return found;
}

/* Return the pipe currently lent to @source, or NULL. */
static struct apple_dcp *dcp_pool_owner(struct fwnode_handle *source)
{
	struct apple_dcp *dcp, *owner = NULL;

	if (!source)
		return NULL;

	mutex_lock(&dcp_pool_lock);
	list_for_each_entry(dcp, &dcp_pool, pool_node) {
		if (dcp->pool_source == source) {
			owner = dcp;
			break;
		}
	}
	mutex_unlock(&dcp_pool_lock);

	return owner;
}

/*
 * The pool pipe that currently has a link up, or NULL. Used to aim an
 * event which carries no usable source at something better than "whichever
 * instance the event arrived at".
 *
 * The membership snapshot is taken under dcp_pool_lock and the per-pipe
 * state is read after dropping it: hpd_mutex must never be taken under
 * dcp_pool_lock.
 */
static struct apple_dcp *dcp_pool_connected_pipe(void)
{
	struct apple_dcp *pipes[DCP_POOL_MAX_PIPES];
	struct apple_dcp *dcp;
	unsigned int n = 0, i;

	mutex_lock(&dcp_pool_lock);
	list_for_each_entry(dcp, &dcp_pool, pool_node) {
		if (n == ARRAY_SIZE(pipes))
			break;
		pipes[n++] = dcp;
	}
	mutex_unlock(&dcp_pool_lock);

	for (i = 0; i < n; i++) {
		bool connected;

		mutex_lock(&pipes[i]->hpd_mutex);
		connected = pipes[i]->dptxport[0].connected;
		mutex_unlock(&pipes[i]->hpd_mutex);

		if (connected)
			return pipes[i];
	}

	return NULL;
}

/*
 * Give @dcp back to the pool if @source still owns it. A NULL @source
 * releases whatever the pipe holds. Returns true if a claim was dropped.
 */
static bool dcp_pool_release(struct apple_dcp *dcp, struct fwnode_handle *source)
{
	struct fwnode_handle *released = NULL;

	if (!dcp->num_dp_phys)
		return false;

	mutex_lock(&dcp_pool_lock);
	if (dcp->pool_source && (!source || dcp->pool_source == source)) {
		released = dcp->pool_source;
		dcp->pool_source = NULL;
	}
	mutex_unlock(&dcp_pool_lock);

	fwnode_handle_put(released);

	return released != NULL;
}

static void dcp_pool_del(void *data)
{
	struct apple_dcp *dcp = data;

	dcp_pool_release(dcp, NULL);

	mutex_lock(&dcp_pool_lock);
	list_del(&dcp->pool_node);
	mutex_unlock(&dcp_pool_lock);
}

static int dcp_pool_add(struct apple_dcp *dcp)
{
	mutex_lock(&dcp_pool_lock);
	/*
	 * Priority order: pipes without a fixed output first, the HDMI pipe
	 * last, so a Type-C display only lands on it when nothing else is
	 * free.
	 */
	if (dcp->static_phy)
		list_add_tail(&dcp->pool_node, &dcp_pool);
	else
		list_add(&dcp->pool_node, &dcp_pool);
	mutex_unlock(&dcp_pool_lock);

	return devm_add_action_or_reset(dcp->dev, dcp_pool_del, dcp);
}

/* Re-establish the fixed output's crossbar route. Caller holds hpd_mutex. */
static void dcp_restore_static_xbar(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->xbar || dcp->static_xbar_on)
		return;

	ret = mux_control_select(dcp->xbar, dcp->mux_index);
	if (ret)
		dev_warn(dcp->dev, "failed to restore fixed dp-xbar route: %d\n",
			 ret);
	else
		dcp->static_xbar_on = true;
}

static int dcp_dptx_connect(struct apple_dcp *dcp, u32 port, int phy_idx)
{
	unsigned long time_left;
	int ret = 0;

	if (!dcp->phy) {
		dev_warn(dcp->dev, "dcp_dptx_connect: missing phy\n");
		return -ENODEV;
	}
	dev_info(dcp->dev, "%s(port=%d)\n", __func__, port);

	mutex_lock(&dcp->hpd_mutex);
	if (!dcp->dptxport[port].enabled) {
		dev_warn(dcp->dev, "dcp_dptx_connect: dptx service for port %d not enabled\n", port);
		ret = -ENODEV;
		goto out_unlock;
	}

	if (dcp->dptxport[port].connected)
		goto out_unlock;

	if (phy_idx >= 0) {
		if (phy_idx >= dcp->num_dp_phys) {
			dev_warn(dcp->dev, "dcp_dptx_connect: no source phy\n");
			ret = -ENODEV;
			goto out_unlock;
		}
		/*
		 * Never drive this pipe's dispext input from two crossbars:
		 * park the fixed output's route while a Type-C PHY uses it.
		 * Safe because the pool only lends the pipe out while the
		 * fixed output is idle.
		 */
		if (dcp->static_xbar_on) {
			mux_control_deselect(dcp->xbar);
			dcp->static_xbar_on = false;
		}

		ret = mux_control_try_select(dcp->dp_xbars[phy_idx],
					     dcp->mux_index);
		if (ret < 0) {
			dev_warn(dcp->dev, "dcp_dptx_connect: xbar claim failed: %d\n",
				 ret);
			dcp_restore_static_xbar(dcp);
			goto out_unlock;
		}
		dcp->active_dp_phy = phy_idx;
		dcp->phy = dcp->dp_phys[phy_idx];
		dcp->dptx_phy = dcp->dp_phy_ids[phy_idx];
		dev_info(dcp->dev, "dcp_dptx_connect: using atcphy%u\n",
			 dcp->dptx_phy);
	} else if (dcp->num_dp_phys) {
		/*
		 * Connect on the fixed output of a pipe that is also a pool
		 * member: restore the PHY and firmware PHY index a previous
		 * dynamic connect overwrote.
		 */
		if (!dcp->static_phy) {
			dev_warn(dcp->dev, "dcp_dptx_connect: no source phy\n");
			ret = -ENODEV;
			goto out_unlock;
		}
		dcp->phy = dcp->static_phy;
		dcp->dptx_phy = dcp->static_dptx_phy;
	}

	/*
	 * A link is about to come up on this pipe and the sink behind it may
	 * be a different display than the last one. Anything cached from that
	 * one is stale from here on, whether or not its disconnect was ever
	 * seen (an event aimed at another pipe, a swap across suspend, a
	 * connect which was refused with -EBUSY): force the probe which
	 * follows this connect to read the EDID from the firmware again.
	 */
	dcp_connector_invalidate_edid(dcp->connector);

	reinit_completion(&dcp->dptxport[port].linkcfg_completion);
	dcp->dptxport[port].atcphy = dcp->phy;
	dptxport_connect(dcp->dptxport[port].service, 0, dcp->dptx_phy, dcp->dptx_die);
	dptxport_request_display(dcp->dptxport[port].service);
	dcp->dptxport[port].connected = true;

	mutex_unlock(&dcp->hpd_mutex);
	time_left = wait_for_completion_timeout(&dcp->dptxport[port].linkcfg_completion,
				    DPTX_CONNECT_TIMEOUT);
	if (!time_left)
		dev_warn(dcp->dev, "dcp_dptx_connect: port %d link config timed out\n",
			 port);
	else
		dev_dbg(dcp->dev, "dcp_dptx_connect: waited %d ms for link\n",
			jiffies_to_msecs(DPTX_CONNECT_TIMEOUT - time_left));

	usleep_range(5, 10);

	/*
	 * A Type-C display needs HPD forced no matter which pipe it landed
	 * on; the fixed DP-to-HDMI output keeps its connector-type rule.
	 */
	if (phy_idx >= 0 || dcp->connector_type == DRM_MODE_CONNECTOR_DisplayPort)
		dptxport_set_hpd(dcp->dptxport[port].service, true);

	if (dcp->avep)
		av_service_connect(dcp);

	return 0;

out_unlock:
	mutex_unlock(&dcp->hpd_mutex);
	return ret;
}

static void disconnected_hpd_event(struct apple_connector *con)
{
	if (con && con->connected) {
		con->connected = 0;
		/*
		 * Clearing the flag here means the firmware's own hotplug
		 * callback later sees no change and never queues
		 * connector->hotplug_wq, so dcp_hotplug() - the only other
		 * place which drops the EDID - does not run for this
		 * disconnect. Drop it here or the next display on this
		 * connector inherits this one's identity.
		 */
		dcp_connector_invalidate_edid(con);
		drm_kms_helper_connector_hotplug_event(&con->base);
	}
}

static int dcp_dptx_disconnect(struct apple_dcp *dcp, u32 port)
{
	dev_info(dcp->dev, "%s(port=%d)\n", __func__, port);

	mutex_lock(&dcp->hpd_mutex);
	if (dcp->dptxport[port].enabled && dcp->dptxport[port].connected) {
		dptxport_release_display(dcp->dptxport[port].service);
		dcp->dptxport[port].connected = false;
	}
	if (dcp->num_dp_phys && dcp->active_dp_phy >= 0) {
		mux_control_deselect(dcp->dp_xbars[dcp->active_dp_phy]);
		dcp->active_dp_phy = -1;
		dcp_restore_static_xbar(dcp);
	}
	mutex_unlock(&dcp->hpd_mutex);

	return 0;
}

int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port,
			 struct fwnode_handle *source)
{
	struct apple_dcp *entry = platform_get_drvdata(pdev);
	struct apple_dcp *dcp;
	bool claimed;
	int phy_idx, ret;

	if (!entry->num_dp_phys)
		return dcp_dptx_connect(entry, port, -1);

	dcp = dcp_pool_claim(source, &phy_idx, &claimed);
	if (IS_ERR(dcp)) {
		if (PTR_ERR(dcp) == -EBUSY)
			dev_warn(entry->dev,
				 "no free display pipe for %pfwP: both external pipes are in use (max 2 external displays), replug to retry\n",
				 source);
		else
			dev_warn(entry->dev,
				 "oob connect from unknown source, ignored\n");
		return PTR_ERR(dcp);
	}

	if (dcp != entry)
		dev_info(entry->dev, "handing %pfwP over to %s\n", source,
			 dev_name(dcp->dev));

	ret = dcp_dptx_connect(dcp, port, phy_idx);
	/*
	 * Only hand back a pipe this call took. A failed re-connect for a
	 * source that already owned one must not release a live display.
	 */
	if (ret && claimed)
		dcp_pool_release(dcp, source);

	return ret;
}

int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port,
			    struct fwnode_handle *source)
{
	struct apple_dcp *entry = platform_get_drvdata(pdev);
	struct apple_dcp *dcp = entry;
	int ret;

	if (entry->num_dp_phys) {
		struct apple_dcp *owner = dcp_pool_owner(source);

		if (owner) {
			dcp = owner;
		} else if (dcp_dptx_phy_from_source(entry, source) >= 0) {
			/*
			 * A source we can resolve but which holds no pipe:
			 * either it never got one or it was already released.
			 * Nothing to tear down.
			 */
			return 0;
		} else {
			/*
			 * No usable source. Tearing down the pipe the event
			 * happened to arrive at would kill an unrelated
			 * display and leave a claimed-but-disconnected pipe
			 * behind, so aim at whichever pool pipe has a link
			 * up - and do nothing if none has.
			 */
			dcp = dcp_pool_connected_pipe();
			if (!dcp)
				return 0;
		}
	}

	disconnected_hpd_event(dcp->connector);

	if (dcp->avep)
		av_service_disconnect(dcp);

	if (dcp->dptxport[port].enabled)
		dptxport_set_hpd(dcp->dptxport[port].service, false);

	ret = dcp_dptx_disconnect(dcp, port);

	/* Only give the pipe back once it is actually torn down. */
	if (dcp_pool_release(dcp, source) && dcp->static_phy && dcp->hdmi_hpd &&
	    gpiod_get_value_cansleep(dcp->hdmi_hpd)) {
		/*
		 * HDMI was plugged in while this pipe was lent out, so its
		 * HPD edge was refused. Pick it up now that the pipe is free.
		 */
		dev_info(dcp->dev, "pipe released, taking over pending HDMI connect\n");
		dcp_dptx_connect(dcp, 0, -1);
	}

	return ret;
}

static irqreturn_t dcp_dp2hdmi_hpd(int irq, void *data)
{
	struct apple_dcp *dcp = data;
	bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);

	/* do nothing on disconnect and trust that dcp detects it itself.
	 * Parallel disconnect HPDs result drm disabling the CRTC even when it
	 * should not.
	 * The interrupt should be changed to rising but for now the disconnect
	 * IRQs might be helpful for debugging.
	 */
	dev_info(dcp->dev, "DP2HDMI HPD irq, connected:%d\n", connected);

	if (connected) {
		msleep(500);
		connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		dev_info(dcp->dev, "DP2HDMI HPD irq, 500ms debounce: connected:%d\n", connected);
	}

	if (!connected)
		return IRQ_HANDLED;

	/*
	 * HDMI has priority on this pipe, but v1 does not steal it back from
	 * a Type-C display that is already using it.
	 */
	if (dcp_pool_is_lent(dcp)) {
		dev_warn(dcp->dev,
			 "HDMI connected but this pipe drives a Type-C display; unplug it to use HDMI\n");
		return IRQ_HANDLED;
	}

	dcp_dptx_connect(dcp, 0, -1);

	return IRQ_HANDLED;
}

void dcp_link(struct platform_device *pdev, struct apple_crtc *crtc,
	      struct apple_connector *connector)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	dcp->crtc = crtc;
	dcp->connector = connector;
}


bool dcp_fw_compat_is_12_x(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fw_compat == DCP_FIRMWARE_V_12_3;
}

unsigned long* dcp_get_iomfb_surfaces(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->iomfb_surfaces;
}

int dcp_start(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	int ret;

	init_completion(&dcp->start_done);

	/* start RTKit endpoints */
	ret = systemep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "Failed to start system endpoint: %d\n", ret);

	if (unstable_edid && !dcp_has_panel(dcp)) {
		ret = dpavservep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start DPAVSERV endpoint: %d",
				 ret);
	}

	if (dcp->phy && dcp->fw_compat >= DCP_FIRMWARE_V_13_5) {
		ret = ibootep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start IBOOT endpoint: %d\n",
				 ret);

		ret = dptxep_init(dcp);
		if (ret) {
			dev_warn(dcp->dev, "Failed to start DPTX endpoint: %d\n",
				 ret);
#ifdef DCP_DPTX_DISCONNECT_ON_INIT
		/*
		 * This disconnect / connect cycle on init is only necessary
		 * when using dcp0 on j473, j474s and presumedly j475c.
		 * Since dcp0 is not used at the moment let's avoid this
		 * since it is possibly the cause for startup issues.
		 */
		} else if (dcp->dptxport[0].enabled) {
			bool connected;
			/* force disconnect on start - necessary if the display
			 * is already up from m1n1
			 */
			dptxport_set_hpd(dcp->dptxport[0].service, false);
			dptxport_release_display(dcp->dptxport[0].service);
			usleep_range(10 * USEC_PER_MSEC, 25 * USEC_PER_MSEC);

			connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
			dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

			// necessary on j473/j474 but not on j314c
			if (connected)
				dcp_dptx_connect(dcp, 0, -1);
#endif
		}
	} else if (dcp->phy) {
		dev_warn(dcp->dev, "OS firmware incompatible with dptxport EP\n");
	}
	ret = iomfb_start_rtkit(dcp);
	if (ret)
		dev_err(dcp->dev, "Failed to start IOMFB endpoint: %d\n", ret);

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	if (hdmi_audio) {
		ret = avep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start AV endpoint: %d", ret);
		ret = 0;
	}
#endif

	return ret;
}

static void _dcp_poweroff(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_poweroff_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_poweroff_v13_3(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

static int dcp_enable_dp2hdmi_hpd(struct apple_dcp *dcp)
{
	// check HPD state before enabling the edge triggered IRQ
	if (dcp->hdmi_hpd && !dcp_pool_is_lent(dcp)) {
		bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

		if (connected)
			dcp_dptx_connect(dcp, 0, -1);
		else
			_dcp_poweroff(dcp);
	}

	if (dcp->hdmi_hpd_irq)
		enable_irq(dcp->hdmi_hpd_irq);

	return 0;
}

int dcp_wait_ready(struct platform_device *pdev, u64 timeout)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	int ret;

	if (dcp->crashed)
		return -ENODEV;
	if (dcp->active)
		return dcp_enable_dp2hdmi_hpd(dcp);
	if (timeout <= 0)
		return -ETIMEDOUT;

	ret = wait_for_completion_timeout(&dcp->start_done, timeout);
	if (ret < 0)
		return ret;

	if (dcp->crashed)
		return -ENODEV;

	if (dcp->active)
		dcp_enable_dp2hdmi_hpd(dcp);

	return dcp->active ? 0 : -ETIMEDOUT;
}

static void __maybe_unused dcp_sleep(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_sleep_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_sleep_v13_3(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

void dcp_poweron(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp->hdmi_hpd && !dcp_pool_is_lent(dcp)) {
		bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

		if (connected)
			dcp_dptx_connect(dcp, 0, -1);
	}

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_poweron_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_poweron_v13_3(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}

	if (dcp->avep)
		av_service_connect(dcp);
}

void dcp_poweroff(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp->avep)
		av_service_disconnect(dcp);

	_dcp_poweroff(dcp);

	/*
	 * While the pipe is lent to a Type-C display the HDMI HPD line says
	 * nothing about it; tearing the link down here would kill a working
	 * display. The oob disconnect handles that case.
	 */
	if (dcp->hdmi_hpd && !dcp_pool_is_lent(dcp)) {
		bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		if (!connected) {
			disconnected_hpd_event(dcp->connector);
			dcp_dptx_disconnect(dcp, 0);
		}
	}
}

static void dcp_work_register_backlight(struct work_struct *work)
{
	int ret;
	struct apple_dcp *dcp;

	dcp = container_of(work, struct apple_dcp, bl_register_wq);

	mutex_lock(&dcp->bl_register_mutex);
	if (dcp->brightness.bl_dev)
		goto out_unlock;

	/* try to register backlight device, */
	ret = dcp_backlight_register(dcp);
	if (ret) {
		dev_err(dcp->dev, "Unable to register backlight device\n");
		dcp->brightness.maximum = 0;
	}

out_unlock:
	mutex_unlock(&dcp->bl_register_mutex);
}

static void dcp_work_update_backlight(struct work_struct *work)
{
	struct apple_dcp *dcp;

	dcp = container_of(work, struct apple_dcp, bl_update_wq);

	dcp_backlight_update(dcp);
}

static int dcp_create_piodma_iommu_dev(struct apple_dcp *dcp)
{
	int ret;
	struct device_node *node __free(device_node) = of_get_child_by_name(dcp->dev->of_node, "piodma");

	if (!node)
		return dev_err_probe(dcp->dev, -ENODEV,
				     "Failed to get piodma child DT node\n");

	dcp->piodma = of_platform_device_create(node, NULL, dcp->dev);
	if (!dcp->piodma)
		return dev_err_probe(dcp->dev, -ENODEV, "Failed to create piodma pdev for %pOF\n", node);

	ret = dma_set_mask_and_coherent(&dcp->piodma->dev, DMA_BIT_MASK(42));
	if (ret)
		goto err_destroy_pdev;

	ret = of_dma_configure(&dcp->piodma->dev, node, true);
	if (ret) {
		ret = dev_err_probe(dcp->dev, ret,
			"Failed to configure IOMMU child DMA\n");
		goto err_destroy_pdev;
	}

	dcp->iommu_dom = iommu_get_domain_for_dev(&dcp->piodma->dev);
	if (IS_ERR(dcp->iommu_dom)) {
		ret = dev_err_probe(dcp->dev, PTR_ERR(dcp->iommu_dom),
				    "Failed to get default iommu domain for "
				    "piodma device\n");
		dcp->iommu_dom = NULL;
		goto err_destroy_pdev;
	}

	return 0;
err_destroy_pdev:
	of_platform_device_destroy(&dcp->piodma->dev, NULL);
	return ret;
}

static int dcp_get_bw_scratch_reg(struct apple_dcp *dcp, u32 expected)
{
	struct of_phandle_args ph_args;
	u32 addr_idx, disp_idx, offset;
	int ret;

	ret = of_parse_phandle_with_args(dcp->dev->of_node, "apple,bw-scratch",
				   "#apple,bw-scratch-cells", 0, &ph_args);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to read 'apple,bw-scratch': %d\n", ret);
		return ret;
	}

	if (ph_args.args_count != 3) {
		dev_err(dcp->dev, "Unexpected 'apple,bw-scratch' arg count %d\n",
			ph_args.args_count);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	addr_idx = ph_args.args[0];
	disp_idx = ph_args.args[1];
	offset = ph_args.args[2];

	if (disp_idx != expected || disp_idx >= MAX_DISP_REGISTERS) {
		dev_err(dcp->dev, "Unexpected disp_reg value in 'apple,bw-scratch': %d\n",
			disp_idx);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	ret = of_address_to_resource(ph_args.np, addr_idx, &dcp->disp_bw_scratch_res);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to get 'apple,bw-scratch' resource %d from %pOF\n",
			addr_idx, ph_args.np);
		goto err_of_node_put;
	}
	if (offset > resource_size(&dcp->disp_bw_scratch_res) - 4) {
		ret = -EINVAL;
		goto err_of_node_put;
	}

	dcp->disp_registers[disp_idx] = &dcp->disp_bw_scratch_res;
	dcp->disp_bw_scratch_index = disp_idx;
	dcp->disp_bw_scratch_offset = offset;
	ret = 0;

err_of_node_put:
	of_node_put(ph_args.np);
	return ret;
}

static int dcp_get_bw_doorbell_reg(struct apple_dcp *dcp, u32 expected)
{
	struct of_phandle_args ph_args;
	u32 addr_idx, disp_idx;
	int ret;

	ret = of_parse_phandle_with_args(dcp->dev->of_node, "apple,bw-doorbell",
				   "#apple,bw-doorbell-cells", 0, &ph_args);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to read 'apple,bw-doorbell': %d\n", ret);
		return ret;
	}

	if (ph_args.args_count != 2) {
		dev_err(dcp->dev, "Unexpected 'apple,bw-doorbell' arg count %d\n",
			ph_args.args_count);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	addr_idx = ph_args.args[0];
	disp_idx = ph_args.args[1];

	if (disp_idx != expected || disp_idx >= MAX_DISP_REGISTERS) {
		dev_err(dcp->dev, "Unexpected disp_reg value in 'apple,bw-doorbell': %d\n",
			disp_idx);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	ret = of_address_to_resource(ph_args.np, addr_idx, &dcp->disp_bw_doorbell_res);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to get 'apple,bw-doorbell' resource %d from %pOF\n",
			addr_idx, ph_args.np);
		goto err_of_node_put;
	}
	dcp->disp_bw_doorbell_index = disp_idx;
	dcp->disp_registers[disp_idx] = &dcp->disp_bw_doorbell_res;
	ret = 0;

err_of_node_put:
	of_node_put(ph_args.np);
	return ret;
}

static int dcp_get_disp_regs(struct apple_dcp *dcp)
{
	struct platform_device *pdev = to_platform_device(dcp->dev);
	int count = pdev->num_resources - 1;
	int i, ret;

	if (count <= 0 || count > MAX_DISP_REGISTERS)
		return -EINVAL;

	for (i = 0; i < count; ++i) {
		dcp->disp_registers[i] =
			platform_get_resource(pdev, IORESOURCE_MEM, 1 + i);
	}

	/* load pmgr bandwidth scratch resource and offset */
	ret = dcp_get_bw_scratch_reg(dcp, count);
	if (ret < 0)
		return ret;
	count += 1;

	/* load pmgr bandwidth doorbell resource if present (only on t8103) */
	if (of_property_present(dcp->dev->of_node, "apple,bw-doorbell")) {
		ret = dcp_get_bw_doorbell_reg(dcp, count);
		if (ret < 0)
			return ret;
		count += 1;
	}

	dcp->nr_disp_registers = count;
	return 0;
}

#define DCP_FW_VERSION_MIN_LEN	3
#define DCP_FW_VERSION_MAX_LEN	5
#define DCP_FW_VERSION_STR_LEN	(DCP_FW_VERSION_MAX_LEN * 4)

static int dcp_read_fw_version(struct device *dev, const char *name,
			       char *version_str)
{
	u32 ver[DCP_FW_VERSION_MAX_LEN];
	int len_str;
	int len;

	len = of_property_read_variable_u32_array(dev->of_node, name, ver,
						  DCP_FW_VERSION_MIN_LEN,
						  DCP_FW_VERSION_MAX_LEN);

	switch (len) {
	case 3:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d", ver[0], ver[1], ver[2]);
		break;
	case 4:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d.%d", ver[0], ver[1], ver[2],
				    ver[3]);
		break;
	case 5:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d.%d.%d", ver[0], ver[1], ver[2],
				    ver[3], ver[4]);
		break;
	default:
		len_str = strscpy(version_str, "UNKNOWN",
				  DCP_FW_VERSION_STR_LEN);
		if (len >= 0)
			len = -EOVERFLOW;
		break;
	}

	if (len_str >= DCP_FW_VERSION_STR_LEN)
		dev_warn(dev, "'%s' truncated: '%s'\n", name, version_str);

	return len;
}

static enum dcp_firmware_version dcp_check_firmware_version(struct device *dev)
{
	char compat_str[DCP_FW_VERSION_STR_LEN];
	char fw_str[DCP_FW_VERSION_STR_LEN];
	int ret;

	/* firmware version is just informative */
	dcp_read_fw_version(dev, "apple,firmware-version", fw_str);

	ret = dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
	if (ret < 0) {
		dev_err(dev, "Could not read 'apple,firmware-compat': %d\n", ret);
		return DCP_FIRMWARE_UNKNOWN;
	}

	if (strncmp(compat_str, "12.3.0", sizeof(compat_str)) == 0)
		return DCP_FIRMWARE_V_12_3;
	/*
	 * m1n1 reports firmware version 13.5 as compatible with 13.3. This is
	 * only true for the iomfb endpoint. The interface for the dptx-port
	 * endpoint changed between 13.3 and 13.5. The driver will only support
	 * firmware 13.5. Check the actual firmware version for compat version
	 * 13.3 until m1n1 reports 13.5 as "firmware-compat".
	 */
	else if ((strncmp(compat_str, "13.3.0", sizeof(compat_str)) == 0) &&
		 (strncmp(fw_str, "13.5.0", sizeof(compat_str)) == 0))
		return DCP_FIRMWARE_V_13_5;
	else if (strncmp(compat_str, "13.5.0", sizeof(compat_str)) == 0)
		return DCP_FIRMWARE_V_13_5;

	dev_err(dev, "DCP firmware-compat %s (FW: %s) is not supported\n",
		compat_str, fw_str);

	return DCP_FIRMWARE_UNKNOWN;
}

static int dcp_comp_bind(struct device *dev, struct device *main, void *data)
{
	struct device_node *panel_np;
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	u32 cpu_ctrl;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(42));
	if (ret)
		return ret;

	dcp->coproc_reg = devm_platform_ioremap_resource_byname(to_platform_device(dev), "coproc");
	if (IS_ERR(dcp->coproc_reg))
		return PTR_ERR(dcp->coproc_reg);

	of_property_read_u32(dev->of_node, "apple,dcp-index",
					   &dcp->index);
	of_property_read_u32(dev->of_node, "apple,dptx-phy",
					   &dcp->dptx_phy);
	of_property_read_u32(dev->of_node, "apple,dptx-die",
					   &dcp->dptx_die);
	/*
	 * Remember the firmware PHY index of the fixed output: a dynamic
	 * connect overwrites dptx_phy with the Type-C PHY it picked and the
	 * fixed output has to be able to get its own back.
	 */
	dcp->static_dptx_phy = dcp->dptx_phy;
	if (dcp->index || dcp->dptx_phy || dcp->dptx_die)
		dev_info(dev, "DCP index:%u dptx target phy: %u dptx die: %u\n",
			 dcp->index, dcp->dptx_phy, dcp->dptx_die);

	if (!show_notch)
		ret = of_property_read_u32(dev->of_node, "apple,notch-height",
					   &dcp->notch_height);

	if (dcp->notch_height > MAX_NOTCH_HEIGHT)
		dcp->notch_height = MAX_NOTCH_HEIGHT;
	if (dcp->notch_height > 0)
		dev_info(dev, "Detected display with notch of %u pixel\n", dcp->notch_height);

	/* initialize brightness scale to a sensible default to avoid divide by 0*/
	dcp->brightness.scale = 65536;
	panel_np = of_get_compatible_child(dev->of_node, "apple,panel-mini-led");
	if (panel_np)
		dcp->panel.has_mini_led = true;
	else
		panel_np = of_get_compatible_child(dev->of_node, "apple,panel");

	if (panel_np) {
		const char height_prop[2][16] = { "adj-height-mm", "height-mm" };

		if (of_device_is_available(panel_np)) {
			ret = of_property_read_u32(panel_np, "apple,max-brightness",
						   &dcp->brightness.maximum);
			if (ret)
				dev_err(dev, "Missing property 'apple,max-brightness'\n");
		}

		of_property_read_u32(panel_np, "width-mm", &dcp->panel.width_mm);
		/* use adjusted height as long as the notch is hidden */
		of_property_read_u32(panel_np, height_prop[!dcp->notch_height],
				     &dcp->panel.height_mm);

		of_node_put(panel_np);
		dcp->connector_type = DRM_MODE_CONNECTOR_eDP;
		INIT_WORK(&dcp->bl_register_wq, dcp_work_register_backlight);
		mutex_init(&dcp->bl_register_mutex);
		INIT_WORK(&dcp->bl_update_wq, dcp_work_update_backlight);
	} else if (of_property_match_string(dev->of_node, "apple,connector-type", "HDMI-A") >= 0)
		dcp->connector_type = DRM_MODE_CONNECTOR_HDMIA;
	else if (of_property_match_string(dev->of_node, "apple,connector-type", "DP") >= 0)
		dcp->connector_type = DRM_MODE_CONNECTOR_DisplayPort;
	else if (of_property_match_string(dev->of_node, "apple,connector-type", "USB-C") >= 0)
		dcp->connector_type = DRM_MODE_CONNECTOR_USB;
	else
		dcp->connector_type = DRM_MODE_CONNECTOR_Unknown;

	ret = dcp_create_piodma_iommu_dev(dcp);
	if (ret || !dcp->iommu_dom)
		return dev_err_probe(dev, ret,
				"Failed to created PIODMA iommu child device");

	ret = dcp_get_disp_regs(dcp);
	if (ret) {
		dev_err(dev, "failed to find display registers\n");
		return ret;
	}

	dcp->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(dcp->clk))
		return dev_err_probe(dev, PTR_ERR(dcp->clk),
				     "Unable to find clock\n");

	bitmap_zero(dcp->memdesc_map, DCP_MAX_MAPPINGS);
	// TDOD: mem_desc IDs start at 1, for simplicity just skip '0' entry
	set_bit(0, dcp->memdesc_map);

	INIT_WORK(&dcp->vblank_wq, dcp_delayed_vblank);

	dcp->swapped_out_fbs =
		(struct list_head)LIST_HEAD_INIT(dcp->swapped_out_fbs);

	cpu_ctrl =
		readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	writel_relaxed(cpu_ctrl | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);

	dcp->rtk = devm_apple_rtkit_init(dev, dcp, "mbox", 0, &rtkit_ops);
	if (IS_ERR(dcp->rtk))
		return dev_err_probe(dev, PTR_ERR(dcp->rtk),
				     "Failed to initialize RTKit\n");

	ret = apple_rtkit_wake(dcp->rtk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to boot RTKit: %d\n", ret);
	return ret;
}

/*
 * We need to shutdown DCP before tearing down the display subsystem. Otherwise
 * the DCP will crash and briefly flash a green screen of death.
 */
static void dcp_comp_unbind(struct device *dev, struct device *main, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (!dcp)
		return;

	if (dcp->hdmi_hpd_irq)
		disable_irq(dcp->hdmi_hpd_irq);

	typec_mux_put(dcp->typec_mux);

	if (dcp->avep) {
		av_service_disconnect(dcp);
		afk_shutdown(dcp->avep);
		dcp->avep = NULL;
	}

	if (dcp->dptxep) {
		afk_shutdown(dcp->dptxep);
		dcp->dptxep = NULL;
	}

	if (dcp->ibootep) {
		afk_shutdown(dcp->ibootep);
		dcp->ibootep = NULL;
	}

	if (dcp->systemep) {
		afk_shutdown(dcp->systemep);
		dcp->systemep = NULL;
	}

	if (dcp->dcpavservep) {
		afk_shutdown(dcp->dcpavservep);
		dcp->dcpavservep = NULL;
	}

	if (dcp->shmem)
		iomfb_shutdown(dcp);

	if (dcp->piodma) {
		dcp->iommu_dom = NULL;
		of_platform_device_destroy(&dcp->piodma->dev, NULL);
		dcp->piodma = NULL;
	}

	if (dcp->connector_type == DRM_MODE_CONNECTOR_eDP) {
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
	}
	cancel_work_sync(&dcp->vblank_wq);

	devm_clk_put(dev, dcp->clk);
	dcp->clk = NULL;
}

static const struct component_ops dcp_comp_ops = {
	.bind	= dcp_comp_bind,
	.unbind	= dcp_comp_unbind,
};

/*
 * Presentation counter for userspace rate matching: the driver does not use
 * the DRM vblank machinery, so this is the only non-root view of how often
 * the panel is fed. /sys/devices/platform/soc/<dcp>/swap_count
 */
static ssize_t swap_count_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%llu\n", READ_ONCE(dcp->swap_count));
}
static DEVICE_ATTR_RO(swap_count);

static struct attribute *dcp_attrs[] = {
	&dev_attr_swap_count.attr,
	NULL,
};
ATTRIBUTE_GROUPS(dcp);

static int dcp_platform_probe(struct platform_device *pdev)
{
	enum dcp_firmware_version fw_compat;
	struct device *dev = &pdev->dev;
	struct apple_dcp *dcp;
	int surf, num_surfs;
	unsigned int i;
	u32 surf_en;
	u32 mux_index;

	fw_compat = dcp_check_firmware_version(dev);
	if (fw_compat == DCP_FIRMWARE_UNKNOWN)
		return -ENODEV;

	/* Check for "apple,bw-scratch" to avoid probing appledrm with outdated
	 * device trees. This prevents replacing simpledrm and ending up without
	 * display.
	 */
	if (!of_property_present(dev->of_node, "apple,bw-scratch"))
		return dev_err_probe(dev, -ENODEV, "Incompatible devicetree! "
			"Use devicetree matching this kernel.\n");

	dcp = devm_kzalloc(dev, sizeof(*dcp), GFP_KERNEL);
	if (!dcp)
		return -ENOMEM;

	dcp->fw_compat = fw_compat;
	dcp->dev = dev;
	dcp->hw = *(struct apple_dcp_hw_data *)of_device_get_match_data(dev);
	/*
	 * Initialized here rather than in the component bind: the pool
	 * publishes this instance at the end of probe and arbitration for
	 * another port may reach into it before it is ever bound.
	 */
	mutex_init(&dcp->hpd_mutex);

	platform_set_drvdata(pdev, dcp);

	dcp->phy = devm_phy_optional_get(dev, "dp-phy");
	if (IS_ERR(dcp->phy)) {
		dev_err(dev, "Failed to get dp-phy: %ld\n", PTR_ERR(dcp->phy));
		return PTR_ERR(dcp->phy);
	}

	dcp->static_phy = dcp->phy;
	dcp->active_dp_phy = -1;

	/*
	 * Dynamic PHY selection: "dp-phy0" ... "dp-phyN". These may coexist
	 * with a static "dp-phy": dcpext0 drives the fixed DP-to-HDMI
	 * converter and joins the Type-C pipe pool as the fallback pipe.
	 */
	for (i = 0; i < DCP_MAX_DP_PHYS; i++) {
		char name[8];
		struct phy *phy;
		int id;

		snprintf(name, sizeof(name), "dp-phy%u", i);
		phy = devm_phy_optional_get(dev, name);
		if (IS_ERR(phy))
			return PTR_ERR(phy);
		if (!phy)
			break;

		id = of_alias_get_id(phy->dev.of_node, "atcphy");
		if (id < 0) {
			dev_err(dev, "no atcphy alias for %s\n", name);
			return id;
		}
		dcp->dp_phys[i] = phy;
		dcp->dp_phy_ids[i] = id;
	}
	dcp->num_dp_phys = i;
	if (dcp->num_dp_phys) {
		if (!dcp->phy)
			dcp->phy = dcp->dp_phys[0];
		dev_info(dev, "dynamic DP PHY selection over %u phys\n",
			 dcp->num_dp_phys);
	}

	bitmap_zero(dcp->iomfb_surfaces, DCP_MAX_PLANES);
	if (!of_property_present(dev->of_node, "apple,iomfb-surfaces"))
		num_surfs = 0;
	else
		num_surfs = of_property_count_elems_of_size(dev->of_node,
						    "apple,iomfb-surfaces",
						    sizeof(u32));

	if (num_surfs == 0 || num_surfs == -ENODATA) {
		set_bit(0, dcp->iomfb_surfaces);
		set_bit(1, dcp->iomfb_surfaces);
	} else if (num_surfs < 0) {
		return num_surfs;
	} else if (num_surfs > DCP_MAX_PLANES) {
		dev_err(dev, "Number of iomfb-surfaces (%d) exceeds DCP_MAX_PLANES\n",
			num_surfs);
		return -EINVAL;
	}

	surf = 0;
	of_property_for_each_u32(dev->of_node, "apple,iomfb-surfaces", surf_en) {
		if (surf_en)
			set_bit(surf, dcp->iomfb_surfaces);
		surf++;
	}

	if (dcp->phy) {
		int ret;
		/*
		 * Request DP2HDMI related GPIOs as optional for DP-altmode
		 * compatibility. J180D misses a dp2hdmi-pwren GPIO in the
		 * template ADT. TODO: check device ADT
		 */
		dcp->hdmi_hpd = devm_gpiod_get_optional(dev, "hdmi-hpd", GPIOD_IN);
		if (IS_ERR(dcp->hdmi_hpd))
			return PTR_ERR(dcp->hdmi_hpd);
		if (dcp->hdmi_hpd) {
			int irq = gpiod_to_irq(dcp->hdmi_hpd);
			if (irq < 0) {
				dev_err(dev, "failed to translate HDMI hpd GPIO to IRQ\n");
				return irq;
			}
			dcp->hdmi_hpd_irq = irq;

			ret = devm_request_threaded_irq(dev, dcp->hdmi_hpd_irq,
						NULL, dcp_dp2hdmi_hpd,
						IRQF_ONESHOT | IRQF_NO_AUTOEN |
						IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
						"dp2hdmi-hpd-irq", dcp);
			if (ret < 0) {
				dev_err(dev, "failed to request HDMI hpd irq %d: %d\n",
					irq, ret);
				return ret;
			}
		}

		/*
		 * Power DP2HDMI on as it is required for the HPD irq.
		 * TODO: check if one is sufficient for the hpd to save power
		 *       on battery powered Macbooks.
		 */
		dcp->hdmi_pwren = devm_gpiod_get_optional(dev, "hdmi-pwren", GPIOD_OUT_HIGH);
		if (IS_ERR(dcp->hdmi_pwren))
			return PTR_ERR(dcp->hdmi_pwren);

		dcp->dp2hdmi_pwren = devm_gpiod_get_optional(dev, "dp2hdmi-pwren", GPIOD_OUT_HIGH);
		if (IS_ERR(dcp->dp2hdmi_pwren))
			return PTR_ERR(dcp->dp2hdmi_pwren);

		ret = of_property_read_u32(dev->of_node, "mux-index", &mux_index);
		if (ret && dcp->num_dp_phys) {
			dev_err(dev, "dynamic DP phys require mux-index\n");
			return -EINVAL;
		}
		if (!ret)
			dcp->mux_index = mux_index;

		/*
		 * The dispext target is a property of the pipe, so the same
		 * mux-index applies to the fixed route below and to every
		 * crossbar claimed for a Type-C source.
		 */
		if (!ret && dcp->num_dp_phys) {
			/* dynamic: one crossbar mux per candidate PHY,
			 * claimed/released per hotplug event */
			for (i = 0; i < dcp->num_dp_phys; i++) {
				char name[10];

				snprintf(name, sizeof(name), "dp-xbar%u", i);
				dcp->dp_xbars[i] = devm_mux_control_get(dev, name);
				if (IS_ERR(dcp->dp_xbars[i])) {
					dev_err(dev, "Failed to get %s: %ld\n",
						name, PTR_ERR(dcp->dp_xbars[i]));
					return PTR_ERR(dcp->dp_xbars[i]);
				}
			}
		}
		if (!ret && dcp->static_phy) {
			dcp->xbar = devm_mux_control_get(dev, "dp-xbar");
			if (IS_ERR(dcp->xbar)) {
				dev_err(dev, "Failed to get dp-xbar: %ld\n", PTR_ERR(dcp->xbar));
				return PTR_ERR(dcp->xbar);
			}
			ret = mux_control_select(dcp->xbar, mux_index);
			if (ret)
				dev_warn(dev, "mux_control_select failed: %d\n", ret);
			else
				dcp->static_xbar_on = true;

			/*
			 * Switch atcphy to DP-only. should move to a Macbook Pro
			 * 14-/16-inch specific DP-to-HDMI drm_bridge.
			 */
			dcp->typec_mux = fwnode_typec_mux_get(dev_fwnode(dcp->dev));
			if (!IS_ERR_OR_NULL(dcp->typec_mux)) {
				struct typec_altmode alt = {
					.svid = USB_TYPEC_DP_SID,
				};
				struct typec_mux_state state = {
					.alt = &alt,
					.mode = TYPEC_DP_STATE_C,
				};
				int ret = typec_mux_set(dcp->typec_mux, &state);
				dev_info(dev, "typec_mux_set() returned: %d\n", ret);
			} else {
				dev_info(dev, "fwnode_typec_mux_get() returned: %ld\n",
						IS_ERR(dcp->typec_mux) ? PTR_ERR(dcp->typec_mux) : 0);
				dcp->typec_mux = NULL;
			}
		}
	}

	if (dcp->num_dp_phys) {
		int ret = dcp_pool_add(dcp);

		if (ret)
			return ret;
	}

	return component_add(&pdev->dev, &dcp_comp_ops);
}

static void dcp_platform_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &dcp_comp_ops);
}

static void dcp_platform_shutdown(struct platform_device *pdev)
{
	component_del(&pdev->dev, &dcp_comp_ops);
}

static int dcp_platform_suspend(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (dcp->avep)
		av_service_disconnect(dcp);

	if (dcp->hdmi_hpd_irq) {
		disable_irq(dcp->hdmi_hpd_irq);
		/*
		 * A pipe lent to a Type-C display suspends like a pure
		 * Type-C pipe: the crossbar route and the pool claim are
		 * kept so that resume restores the link and a disconnect
		 * arriving later still finds its owner.
		 */
		if (!dcp_pool_is_lent(dcp)) {
			disconnected_hpd_event(dcp->connector);
			dcp_dptx_disconnect(dcp, 0);
		}
	}
	/*
	 * Set the device as a wakeup device, which forces its power
	 * domains to stay on. We need this as we do not support full
	 * shutdown properly yet.
	 */
	device_set_wakeup_path(dev);

	return 0;
}

static int dcp_platform_resume(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (dcp->hdmi_hpd_irq)
		enable_irq(dcp->hdmi_hpd_irq);

	if (dcp->avep)
		av_service_connect(dcp);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dcp_platform_pm_ops,
				dcp_platform_suspend, dcp_platform_resume);


static const struct apple_dcp_hw_data apple_dcp_hw_t6020 = {
	.num_dptx_ports = 1,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8112 = {
	.num_dptx_ports = 2,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcp = {
	.num_dptx_ports = 0,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcpext = {
	.num_dptx_ports = 2,
};

static const struct of_device_id of_match[] = {
	{ .compatible = "apple,t6020-dcp", .data = &apple_dcp_hw_t6020,  },
	{ .compatible = "apple,t8112-dcp", .data = &apple_dcp_hw_t8112,  },
	{ .compatible = "apple,dcp",       .data = &apple_dcp_hw_dcp,    },
	{ .compatible = "apple,dcpext",    .data = &apple_dcp_hw_dcpext, },
	{}
};
MODULE_DEVICE_TABLE(of, of_match);

static struct platform_driver apple_platform_driver = {
	.probe		= dcp_platform_probe,
	.remove		= dcp_platform_remove,
	.shutdown	= dcp_platform_shutdown,
	.driver	= {
		.name = "apple-dcp",
		.of_match_table	= of_match,
		.pm = pm_sleep_ptr(&dcp_platform_pm_ops),
		.dev_groups = dcp_groups,
	},
};

void __init dcp_register(void)
{
	platform_driver_register(&apple_platform_driver);
}

void __exit dcp_unregister(void)
{
	platform_driver_unregister(&apple_platform_driver);
}
