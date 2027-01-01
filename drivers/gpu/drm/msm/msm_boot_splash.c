// SPDX-License-Identifier: GPL-2.0-only
/*
 * Seamless ABL continuous-splash -> DRM KMS -> SurfaceFlinger handoff.
 *
 * Reads the bootloader splash image preserved in /reserved-memory/cont_splash_region,
 * commits it to the primary DRM connector at its preferred mode (e.g. 1600x2560@120Hz),
 * and releases the splash buffer automatically on the first userspace atomic commit
 * (SurfaceFlinger / Skyward Recovery) so the panel stays active with zero modeset blanking.
 */

#include <linux/atomic.h>
#include <linux/dma-buf.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_client.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>

#include "msm_gem.h"
#include "msm_kms.h"

struct msm_boot_splash {
	struct drm_client_dev client;
	struct drm_client_buffer *buffer;
	struct drm_framebuffer *fb;
	struct work_struct cleanup_work;
};

static struct msm_boot_splash *g_active_splash;
static unsigned long g_splash_suppress_until;

bool msm_boot_splash_is_active(void)
{
	if (!READ_ONCE(g_active_splash) || system_state != SYSTEM_RUNNING)
		return false;
	if (time_after(jiffies, READ_ONCE(g_splash_suppress_until)))
		return false;
	return true;
}
EXPORT_SYMBOL_GPL(msm_boot_splash_is_active);

static bool msm_boot_splash_fb_is_blank(struct drm_framebuffer *fb)
{
	struct drm_gem_object *obj = fb->obj[0];
	struct iosys_map map = IOSYS_MAP_INIT_VADDR(NULL);
	bool is_dmabuf = false;
	void *vaddr = NULL;
	size_t size, start, end, off;
	u64 first = 0;
	bool linear = (fb->modifier == DRM_FORMAT_MOD_LINEAR);
	bool blank = true;

	if (!obj || obj->size < 65536)
		return false;

	if (obj->import_attach && obj->import_attach->dmabuf) {
		if (dma_buf_vmap_unlocked(obj->import_attach->dmabuf, &map))
			return false;
		if (map.is_iomem || !map.vaddr) {
			dma_buf_vunmap_unlocked(obj->import_attach->dmabuf, &map);
			return false;
		}
		vaddr = map.vaddr;
		is_dmabuf = true;
	} else {
		vaddr = msm_gem_get_vaddr(obj);
		if (IS_ERR_OR_NULL(vaddr))
			return false;
	}

	size = obj->size;
	start = (size / 4) & ~7UL;
	end = ((size * 3) / 4) & ~7UL;
	first = *(const u64 *)((const u8 *)vaddr + start);

	for (off = start; off + 8 <= end; off += 1024) {
		u64 val = *(const u64 *)((const u8 *)vaddr + off);
		if (linear) {
			if ((val & 0x00ffffff00ffffffULL) != 0) {
				blank = false;
				break;
			}
		} else {
			if (val != first) {
				blank = false;
				break;
			}
		}
	}

	if (is_dmabuf)
		dma_buf_vunmap_unlocked(obj->import_attach->dmabuf, &map);
	else
		msm_gem_put_vaddr(obj);

	return blank;
}

void msm_boot_splash_suppress_blank(struct drm_atomic_state *state)
{
	struct msm_boot_splash *splash = READ_ONCE(g_active_splash);
	struct drm_crtc *crtc;
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_connector *conn;
	struct drm_connector_state *old_conn_state, *new_conn_state;
	struct drm_plane *plane;
	struct drm_plane_state *old_plane_state, *new_plane_state;
	bool suppressed = false;
	int i;

	if (likely(!splash) || system_state != SYSTEM_RUNNING)
		return;
	if (time_after(jiffies, READ_ONCE(g_splash_suppress_until)))
		return;

	for_each_new_plane_in_state(state, plane, new_plane_state, i) {
		if (new_plane_state->fb && new_plane_state->fb != splash->fb) {
			if (!msm_boot_splash_fb_is_blank(new_plane_state->fb))
				return;
			drm_info_once(state->dev,
				      "boot_splash: holding splash over blank userspace FB (fmt=%p4cc mod=0x%llx)\n",
				      &new_plane_state->fb->format->format,
				      new_plane_state->fb->modifier);
		}
	}

	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state, new_crtc_state, i) {
		if (old_crtc_state->active && !new_crtc_state->active) {
			new_crtc_state->active = true;
			if (!new_crtc_state->enable) {
				new_crtc_state->enable = true;
				if (drm_atomic_set_mode_for_crtc(new_crtc_state, &old_crtc_state->mode))
					return;
			}
			suppressed = true;
		}
	}

	if (suppressed) {
		for_each_oldnew_connector_in_state(state, conn, old_conn_state, new_conn_state, i) {
			if (old_conn_state->crtc && !new_conn_state->crtc)
				if (drm_atomic_set_crtc_for_connector(new_conn_state, old_conn_state->crtc))
					return;
		}
		drm_info_once(state->dev,
			      "boot_splash: suppressed early blank during userspace handoff\n");
	}

	for_each_oldnew_plane_in_state(state, plane, old_plane_state, new_plane_state, i) {
		if (old_plane_state->fb == splash->fb &&
		    new_plane_state->fb != splash->fb) {
			if (!drm_atomic_set_crtc_for_plane(new_plane_state, old_plane_state->crtc)) {
				drm_atomic_set_fb_for_plane(new_plane_state, splash->fb);
				new_plane_state->src_x = old_plane_state->src_x;
				new_plane_state->src_y = old_plane_state->src_y;
				new_plane_state->src_w = old_plane_state->src_w;
				new_plane_state->src_h = old_plane_state->src_h;
				new_plane_state->crtc_x = old_plane_state->crtc_x;
				new_plane_state->crtc_y = old_plane_state->crtc_y;
				new_plane_state->crtc_w = old_plane_state->crtc_w;
				new_plane_state->crtc_h = old_plane_state->crtc_h;
			}
		}
	}
}

static void msm_boot_splash_cleanup_work(struct work_struct *work)
{
	struct msm_boot_splash *splash =
		container_of(work, struct msm_boot_splash, cleanup_work);

	if (splash->buffer) {
		drm_client_framebuffer_delete(splash->buffer);
		splash->buffer = NULL;
	}
	drm_client_release(&splash->client);
	kfree(splash);
}


void msm_boot_splash_on_commit(struct drm_atomic_state *state)
{
	struct msm_boot_splash *splash = READ_ONCE(g_active_splash);
	struct drm_plane *plane;
	struct drm_plane_state *new_plane_state;
	int i;

	if (likely(!splash))
		return;

	for_each_new_plane_in_state(state, plane, new_plane_state, i) {
		if (new_plane_state->fb && new_plane_state->fb != splash->fb) {
			if (cmpxchg(&g_active_splash, splash, NULL) == splash) {
				drm_info(state->dev,
					 "boot_splash: handed off to userspace FB, releasing splash buffer\n");
				schedule_work(&splash->cleanup_work);
			}
			return;
		}
	}
}

static bool buf_has_nonzero(const u8 *buf, size_t start, size_t end)
{
	size_t i;

	for (i = start; i + 8 <= end; i += 64) {
		if (*(const u64 *)(buf + i) != 0)
			return true;
	}
	return false;
}

void msm_boot_splash_init(struct drm_device *ddev)
{
	struct device_node *np;
	struct resource res;
	size_t res_size, need_24, need_32;
	u8 *src_va;
	struct msm_boot_splash *splash;
	struct drm_mode_set *modeset, *target = NULL;
	struct drm_display_mode *mode;
	struct iosys_map map;
	u32 w, h, y, x;
	bool is_24bit;
	int ret;

	np = of_find_node_by_path("/reserved-memory/cont_splash_region");
	if (!np)
		return;

	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return;

	res_size = resource_size(&res);
	src_va = memremap(res.start, res_size, MEMREMAP_WB);
	if (!src_va)
		return;

	splash = kzalloc(sizeof(*splash), GFP_KERNEL);
	if (!splash) {
		memunmap(src_va);
		return;
	}
	INIT_WORK(&splash->cleanup_work, msm_boot_splash_cleanup_work);

	ret = drm_client_init(ddev, &splash->client, "msm-boot-splash", NULL);
	if (ret) {
		kfree(splash);
		memunmap(src_va);
		return;
	}

	ret = drm_client_modeset_probe(&splash->client, 0, 0);
	if (ret)
		goto err_release;

	mutex_lock(&splash->client.modeset_mutex);
	drm_client_for_each_modeset(modeset, &splash->client) {
		if (modeset->mode && modeset->num_connectors > 0) {
			target = modeset;
			break;
		}
	}
	mutex_unlock(&splash->client.modeset_mutex);

	if (!target)
		goto err_release;

	mode = target->mode;
	w = mode->hdisplay;
	h = mode->vdisplay;
	need_24 = (size_t)w * h * 3;
	need_32 = (size_t)w * h * 4;
	if (res_size < need_24 || !buf_has_nonzero(src_va, 0, need_24)) {
		drm_info(ddev, "boot_splash: cont_splash_region empty or too small, skipping\n");
		goto err_release;
	}

	is_24bit = (res_size < need_32) || !buf_has_nonzero(src_va, need_24, need_32);

	splash->buffer = drm_client_framebuffer_create(&splash->client, w, h,
						       DRM_FORMAT_XRGB8888);
	if (IS_ERR(splash->buffer)) {
		splash->buffer = NULL;
		goto err_release;
	}
	splash->fb = splash->buffer->fb;

	ret = drm_client_buffer_vmap(splash->buffer, &map);
	if (ret)
		goto err_fb;

	if (is_24bit) {
		u32 pitch = splash->fb->pitches[0];
		for (y = 0; y < h; y++) {
			const u8 *srow = src_va + (size_t)y * w * 3;
			u32 *drow = (u32 *)((u8 *)map.vaddr + (size_t)y * pitch);
			for (x = 0; x < w; x++) {
				u32 b = srow[x * 3 + 0];
				u32 g = srow[x * 3 + 1];
				u32 r = srow[x * 3 + 2];
				drow[x] = 0xff000000U | (r << 16) | (g << 8) | b;
			}
		}
	} else {
		u32 pitch = splash->fb->pitches[0];
		for (y = 0; y < h; y++)
			memcpy((u8 *)map.vaddr + (size_t)y * pitch,
			       src_va + (size_t)y * w * 4, (size_t)w * 4);
	}
	drm_client_buffer_vunmap(splash->buffer);
	memunmap(src_va);
	src_va = NULL;

	mutex_lock(&splash->client.modeset_mutex);
	target->fb = splash->fb;
	mutex_unlock(&splash->client.modeset_mutex);

	ret = drm_client_modeset_commit(&splash->client);
	if (ret) {
		drm_warn(ddev, "boot_splash: modeset commit failed (%d)\n", ret);
		goto err_fb;
	}

	WRITE_ONCE(g_splash_suppress_until, jiffies + msecs_to_jiffies(30000));
	smp_wmb();
	xchg(&g_active_splash, splash);
	drm_info(ddev, "boot_splash: ABL splash handed off (%ux%u@%dHz, %s)\n",
		 w, h, drm_mode_vrefresh(mode), is_24bit ? "BGR888" : "XRGB8888");
	return;

err_fb:
	if (splash->buffer) {
		drm_client_framebuffer_delete(splash->buffer);
		splash->buffer = NULL;
	}
err_release:
	drm_client_release(&splash->client);
	kfree(splash);
	if (src_va)
		memunmap(src_va);
}
