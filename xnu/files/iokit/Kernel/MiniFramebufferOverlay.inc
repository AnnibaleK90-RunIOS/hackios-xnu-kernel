/*
 * fb_overlay=1: a small performance monitor drawn into the scanout after the
 * frame's layers.  The pixels under it are kept in ordinary memory by
 * MiniFramebufferMirror.h, because reading the write-combined panel memory for
 * every blended pixel would cost more than the overlay itself.
 */

#include <machine/machine_routines.h>
#include "MiniFramebufferOverlayRender.inc"

static TUNABLE(uint32_t, gFBOverlay, "fb_overlay", 0);

extern "C" bool ml_cpu_idle_time(int cpu_id, uint64_t * idle);
extern "C" void annibale_cpufreq_stats(uint32_t mhz[2], int32_t tenths[2]);
extern "C" void annibale_gpu_busy_total(uint64_t * microseconds);
extern "C" void annibale_gpu_speed(uint32_t * mhz, uint32_t * changes);
extern "C" bool annibale_gpu_temperature(int32_t * tenths);
extern "C" int annibale_battery_temperature(void);
extern "C" int annibale_sensors_accel_xyz(int32_t xyz[3], uint64_t * received_at);
extern uint64_t max_mem;
extern unsigned int vm_page_free_count, vm_page_pageable_external_count;

static unsigned
fb_overlay_target(void)
{
	return flip.ready ? (unsigned)(flip.shown ^ 1) : 0;
}

static bool
fb_overlay_allocate(IOMobileFramebuffer * fb)
{
	struct fb_overlay_state * overlay = &fb->fOverlay;
	/* Both flip buffers need their own underlying pixels even when allocation precedes the flip engine. */
	if (!overlay->supported || overlay->prepared) {
		return overlay->prepared;
	}
	if (overlay->pixels == NULL) {
		overlay->pixels = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
	}
	if (overlay->rotated == NULL) {
		overlay->rotated = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
	}
	for (unsigned target = 0; target < 2; target++) {
		if (overlay->shadow[target] == NULL) {
			overlay->shadow[target] = IONew(uint32_t, FB_OVERLAY_WIDTH * FB_OVERLAY_HEIGHT);
		}
	}
	overlay->prepared = overlay->pixels != NULL && overlay->rotated != NULL;
	for (unsigned target = 0; target < 2; target++) {
		overlay->prepared = overlay->prepared && overlay->shadow[target] != NULL;
	}
	if (!overlay->prepared) {
		IOLog("MiniIOMobileFramebuffer: fb_overlay: no memory for the performance overlay\n");
	}
	return overlay->prepared;
}

void
IOMobileFramebuffer::overlayStart(void)
{
	bzero(&fOverlay, sizeof(fOverlay));
	nanoseconds_to_absolutetime(250 * NSEC_PER_MSEC, &fOverlay.sample_period);
	nanoseconds_to_absolutetime(3ull * NSEC_PER_SEC, &fOverlay.orientation_timeout);
	fOverlay.supported = fPanelWidth >= FB_OVERLAY_HEIGHT + 48 && fPanelHeight >= FB_OVERLAY_WIDTH + 48;
	if (!fOverlay.supported) {
		return;
	}
	fOverlay.motion_orientation = FB_OVERLAY_ORIENTATION_PORTRAIT;
	fOverlay.enabled = gFBOverlay != 0;
	if (fOverlay.enabled) {
		fb_overlay_allocate(this);
	}
}

static void
fb_overlay_restore_buffer(uint8_t *base, uint32_t row_bytes,
    const struct fb_overlay_layout *old, const uint32_t *shadow)
{
	for (uint32_t row = 0; row < old->height; row++) {
		uint32_t *scanout = (uint32_t *)(base + (size_t)(old->y0 + row) * row_bytes) + old->x0;

		memcpy(scanout, shadow + row * old->width, old->width * sizeof(uint32_t));
	}
}

static uint32_t
fb_overlay_motion_orientation(struct fb_overlay_state * overlay)
{
	int32_t xyz[3] = { 0 };
	uint64_t received_at = 0;
	int32_t x, y, ax, ay;

	if (annibale_sensors_accel_xyz(xyz, &received_at) != 0 ||
	    mach_absolute_time() - received_at > overlay->orientation_timeout) {
		return overlay->motion_orientation;
	}
	x = xyz[0];
	y = xyz[1];
	ax = x < 0 ? -x : x;
	ay = y < 0 ? -y : y;
	/* SSC uses the phone's Android axes: +x is the right edge and +y the top edge. */
	if (ax >= 6500 && ax * 3 >= ay * 4) {
		return x > 0 ? FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT : FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT;
	}
	if (ay >= 6500 && ay * 3 >= ax * 4) {
		return FB_OVERLAY_ORIENTATION_PORTRAIT;
	}
	return overlay->motion_orientation;
}

static uint32_t
fb_overlay_effective_orientation(struct fb_overlay_state * overlay, uint64_t now)
{
	uint32_t orientation = overlay->interface_orientation;

	if (overlay->interface_at != 0 && now - overlay->interface_at < overlay->orientation_timeout) {
		return orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT ||
		    orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT ? orientation : FB_OVERLAY_ORIENTATION_PORTRAIT;
	}
	return overlay->motion_orientation;
}

/* Presenter only, before any drawing thread starts on a frame. */
void
IOMobileFramebuffer::overlayPrepareMirror(void)
{
	unsigned target;
	uint64_t now;

	if (!fOverlay.prepared) {
		return;
	}
	target = fb_overlay_target();
	now = mach_absolute_time();
	fOverlay.layout = fb_overlay_layout_for(fPanelWidth, fPanelHeight,
	    fIsland.h != 0 ? (uint32_t)(fIsland.y0 + fIsland.h) : 0,
	    fb_overlay_effective_orientation(&fOverlay, now));
	if (fOverlay.drawn[target] &&
	    (!fOverlay.enabled || !fb_overlay_layout_same(&fOverlay.target_layout[target], &fOverlay.layout))) {
		fOverlay.restore[target] = true;
	}
	/* Restore stale overlay pixels on the off-screen target before layers draw so the mirror can track the new layout directly. */
	if (fOverlay.restore[target]) {
		if (fOverlay.valid[target] && fBase != NULL) {
			fb_overlay_restore_buffer(fBase, fRowBytes, &fOverlay.target_layout[target], fOverlay.shadow[target]);
		}
		fOverlay.restore[target] = false;
		fOverlay.drawn[target] = false;
		fOverlay.valid[target] = false;
	}
	if (!fOverlay.enabled) {
		fOverlay.mirror.pixels = NULL;
		return;
	}
	fOverlay.mirror.pixels = fOverlay.shadow[target];
	fOverlay.mirror.x0 = (int32_t)fOverlay.layout.x0;
	fOverlay.mirror.y0 = (int32_t)fOverlay.layout.y0;
	fOverlay.mirror.width = fOverlay.layout.width;
	fOverlay.mirror.height = fOverlay.layout.height;
}

struct fb_pixel_mirror *
IOMobileFramebuffer::overlayMirror(void)
{
	return fOverlay.prepared && fOverlay.enabled && fOverlay.mirror.pixels != NULL ? &fOverlay.mirror : NULL;
}

void
IOMobileFramebuffer::overlayMarkMirrorValid(int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
	if (!fOverlay.prepared || !fOverlay.enabled || fOverlay.mirror.pixels == NULL) {
		return;
	}
	if (x0 <= fOverlay.mirror.x0 && y0 <= fOverlay.mirror.y0 &&
	    x1 >= fOverlay.mirror.x0 + (int32_t)fOverlay.mirror.width &&
	    y1 >= fOverlay.mirror.y0 + (int32_t)fOverlay.mirror.height) {
		fOverlay.valid[fb_overlay_target()] = true;
	}
}

void
IOMobileFramebuffer::overlayNoteFrame(uint32_t microseconds, uint64_t frame_at)
{
	fb_overlay_frame_record(&fOverlay.frames, microseconds, micros(frame_at));
}

static void
fb_overlay_prime_counters(struct fb_overlay_state * overlay)
{
	const ml_topology_info_t * topology = ml_get_topology_info();
	uint32_t cpus = topology != NULL ? topology->num_cpus : 0;

	if (cpus > FB_OVERLAY_MAX_CPUS) {
		cpus = FB_OVERLAY_MAX_CPUS;
	}
	for (uint32_t cpu = 0; cpu < cpus; cpu++) {
		overlay->cpu_idle_valid[cpu] = ml_cpu_idle_time((int)cpu, &overlay->cpu_idle[cpu]);
	}
	annibale_gpu_busy_total(&overlay->last_gpu_us);
}

void
IOMobileFramebuffer::overlaySample(uint64_t now)
{
	struct fb_overlay_metrics * metrics = &fOverlay.metrics;
	uint64_t span, span_ns, gpu_us;
	uint32_t cpu_mhz[2], changes;
	int32_t cpu_tenths[2], gpu_tenths;

	if (fOverlay.sample_at != 0 && now - fOverlay.sample_at < fOverlay.sample_period) {
		return;
	}
	/* Only poll the accelerometer fallback at the 250 ms cadence and only when orientd is absent or stale. */
	if (fOverlay.interface_at == 0 || now - fOverlay.interface_at >= fOverlay.orientation_timeout) {
		fOverlay.motion_orientation = fb_overlay_motion_orientation(&fOverlay);
	}
	if (fOverlay.sample_at == 0) {
		fb_overlay_prime_counters(&fOverlay);
		fOverlay.sample_at = now;
		fOverlay.generation++;
		return;
	}
	span = now - fOverlay.sample_at;
	if (span == 0) {
		return;
	}

	const ml_topology_info_t * topology = ml_get_topology_info();
	uint32_t cpus = topology != NULL ? topology->num_cpus : 0;
	uint64_t active = 0, possible = 0;

	if (cpus > FB_OVERLAY_MAX_CPUS) {
		cpus = FB_OVERLAY_MAX_CPUS;
	}
	for (uint32_t cpu = 0; cpu < cpus; cpu++) {
		uint64_t idle = 0;

		if (!ml_cpu_idle_time((int)cpu, &idle)) {
			fOverlay.cpu_idle_valid[cpu] = false;
			continue;
		}
		if (fOverlay.cpu_idle_valid[cpu]) {
			uint64_t idle_span = idle >= fOverlay.cpu_idle[cpu] ? idle - fOverlay.cpu_idle[cpu] : 0;

			if (idle_span > span) {
				idle_span = span;
			}
			active += span - idle_span;
			possible += span;
		}
		fOverlay.cpu_idle[cpu] = idle;
		fOverlay.cpu_idle_valid[cpu] = true;
	}
	metrics->cpu_pct = possible != 0 ? (uint32_t)(active * 100 / possible) : 0;

	annibale_gpu_busy_total(&gpu_us);
	absolutetime_to_nanoseconds(span, &span_ns);
	if (gpu_us >= fOverlay.last_gpu_us && span_ns >= 1000) {
		uint64_t span_us = span_ns / 1000;
		metrics->gpu_pct = (uint32_t)((gpu_us - fOverlay.last_gpu_us) * 100 / span_us);
		if (metrics->gpu_pct > 100) {
			metrics->gpu_pct = 100;
		}
	} else {
		metrics->gpu_pct = 0;
	}
	fOverlay.last_gpu_us = gpu_us;

	annibale_cpufreq_stats(cpu_mhz, cpu_tenths);
	metrics->cpu0_mhz = cpu_mhz[0];
	metrics->cpu1_mhz = cpu_mhz[1];
	metrics->cpu_c = -1000;
	for (unsigned domain = 0; domain < 2; domain++) {
		if (cpu_tenths[domain] > -1000 && (metrics->cpu_c == -1000 || cpu_tenths[domain] / 10 > metrics->cpu_c)) {
			metrics->cpu_c = cpu_tenths[domain] / 10;
		}
	}
	annibale_gpu_speed(&metrics->gpu_mhz, &changes);
	metrics->gpu_c = annibale_gpu_temperature(&gpu_tenths) ? gpu_tenths / 10 : -1000;
	metrics->battery_c = annibale_battery_temperature();
	if (metrics->battery_c <= -273) {
		metrics->battery_c = -1000;
	}

	/* memorystatus_available_pages starts at UINT32_MAX and ml_get_machine_mem() truncates K90's 12 GiB window. */
	uint64_t memory_total = max_mem;
	uint64_t memory_reusable = ((uint64_t)vm_page_free_count + vm_page_pageable_external_count) * PAGE_SIZE;
	uint64_t memory_used = memory_total > memory_reusable ? memory_total - memory_reusable : 0;
	metrics->mem_used_mb = (uint32_t)(memory_used >> 20);
	metrics->mem_pct = memory_total != 0 ? (uint32_t)(memory_used * 100 / memory_total) : 0;

	metrics->fps_x100 = fb_overlay_fps_window_x100(&fOverlay.frames, micros(now));
	fOverlay.fps_history[fOverlay.fps_history_next] = metrics->fps_x100;
	fOverlay.fps_history_next = (fOverlay.fps_history_next + 1) % FB_OVERLAY_FRAMES;
	if (fOverlay.fps_history_count < FB_OVERLAY_FRAMES) {
		fOverlay.fps_history_count++;
	}
	fOverlay.sample_at = now;
	fOverlay.generation++;
}

static void
fb_overlay_make_input(IOMobileFramebuffer * fb, struct fb_overlay_render_input * input)
{
	struct fb_overlay_state * overlay = &fb->fOverlay;
	uint32_t start = overlay->fps_history_count == FB_OVERLAY_FRAMES ? overlay->fps_history_next : 0;

	bzero(input, sizeof(*input));
	input->fps_x100 = overlay->metrics.fps_x100;
	input->cpu_pct = overlay->metrics.cpu_pct;
	input->gpu_pct = overlay->metrics.gpu_pct;
	input->mem_pct = overlay->metrics.mem_pct;
	input->cpu0_mhz = overlay->metrics.cpu0_mhz;
	input->cpu1_mhz = overlay->metrics.cpu1_mhz;
	input->gpu_mhz = overlay->metrics.gpu_mhz;
	input->mem_used_mb = overlay->metrics.mem_used_mb;
	input->cpu_c = overlay->metrics.cpu_c;
	input->gpu_c = overlay->metrics.gpu_c;
	input->battery_c = overlay->metrics.battery_c;
	input->chart_count = overlay->fps_history_count;
	for (uint32_t index = 0; index < overlay->fps_history_count; index++) {
		input->chart_fps_x100[index] = overlay->fps_history[(start + index) % FB_OVERLAY_FRAMES];
	}
}

void
IOMobileFramebuffer::overlayAfterLayers(void)
{
	struct fb_overlay_render_input input;
	const struct fb_overlay_layout *layout;
	uint32_t rowbuf[FB_OVERLAY_WIDTH];
	unsigned target;

	if (!fOverlay.prepared || !fOverlay.enabled || dpuScale.active) {
		return;
	}
	/* Never force a flip on an unchanged frame: the off-screen target still holds the prior frame. */
	if (flip.ready && !flip.drew) {
		return;
	}
	target = fb_overlay_target();
	overlaySample(mach_absolute_time());
	layout = &fOverlay.layout;
	if (!fOverlay.valid[target]) {
		for (uint32_t row = 0; row < layout->height; row++) {
			const uint32_t * scanout = (const uint32_t *)(fBase + (layout->y0 + row) * fRowBytes) + layout->x0;

			memcpy(fOverlay.shadow[target] + row * layout->width, scanout,
			    layout->width * sizeof(uint32_t));
		}
		fOverlay.valid[target] = true;
	}
	if (fOverlay.rendered != fOverlay.generation) {
		fb_overlay_make_input(this, &input);
		fb_overlay_render(fOverlay.pixels, FB_OVERLAY_WIDTH, FB_OVERLAY_HEIGHT, &input);
		fOverlay.rendered = fOverlay.generation;
	}
	const uint32_t *panel_pixels = fOverlay.pixels;
	if (layout->rotation != FB_OVERLAY_ROTATE_NONE) {
		if (fOverlay.rotated_generation != fOverlay.generation || fOverlay.rotated_rotation != layout->rotation) {
			for (uint32_t row = 0; row < layout->height; row++) {
				for (uint32_t column = 0; column < layout->width; column++) {
					uint32_t sx, sy;

					fb_overlay_source_coords(layout->rotation, column, row, &sx, &sy);
					fOverlay.rotated[row * layout->width + column] = fOverlay.pixels[sy * FB_OVERLAY_WIDTH + sx];
				}
			}
			fOverlay.rotated_generation = fOverlay.generation;
			fOverlay.rotated_rotation = layout->rotation;
		}
		panel_pixels = fOverlay.rotated;
	}
	for (uint32_t row = 0; row < layout->height; row++) {
		uint32_t * scanout = (uint32_t *)(fBase + (layout->y0 + row) * fRowBytes) + layout->x0;
		const uint32_t * under = fOverlay.shadow[target] + row * layout->width;
		const uint32_t * over = panel_pixels + row * layout->width;

		fb_pixel_src_over_opaque_row(rowbuf, under, over, layout->width);
		memcpy(scanout, rowbuf, layout->width * sizeof(uint32_t));
	}
	fOverlay.target_layout[target] = *layout;
	fOverlay.drawn[target] = true;
}

/* Called with fLock held. */
void
IOMobileFramebuffer::overlaySetEnabled(bool enabled)
{
	if (enabled && !fb_overlay_allocate(this)) {
		fOverlay.enabled = false;
		return;
	}
	if (fOverlay.enabled == enabled) {
		return;
	}
	fOverlay.enabled = enabled;
	if (enabled) {
		fOverlay.restore[0] = fOverlay.restore[1] = false;
		fOverlay.valid[0] = fOverlay.valid[1] = false;
		fOverlay.generation++;
	} else {
		unsigned shown = flip.ready ? (unsigned)flip.shown : 0;
		uint8_t *shown_base = flip.ready ? flip.va[shown] : fBase;

		/* Restore the currently scanned-out buffer in place so disabling takes effect immediately even when idle. */
		if (shown_base != NULL && fOverlay.drawn[shown] && fOverlay.valid[shown]) {
			fb_overlay_restore_buffer(shown_base, fRowBytes, &fOverlay.target_layout[shown], fOverlay.shadow[shown]);
			fOverlay.drawn[shown] = false;
			fOverlay.valid[shown] = false;
			fOverlay.restore[shown] = false;
		} else {
			fOverlay.restore[shown] = fOverlay.drawn[shown];
		}
		if (flip.ready) {
			unsigned other = shown ^ 1;
			fOverlay.restore[other] = fOverlay.drawn[other];
		} else {
			fOverlay.restore[1] = false;
		}
	}
}


/* Called with fLock held. */
void
IOMobileFramebuffer::overlaySetInterfaceOrientation(uint32_t orientation)
{
	if (orientation > FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		return;
	}
	fOverlay.interface_orientation = orientation;
	fOverlay.interface_at = orientation != 0 ? mach_absolute_time() : 0;
}
