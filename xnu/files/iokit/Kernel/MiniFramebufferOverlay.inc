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
	nanoseconds_to_absolutetime(FB_OVERLAY_FRAME_STALE_MS * NSEC_PER_MSEC, &fOverlay.frame_stale);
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
	const struct fb_overlay_layout *capture;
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
	    !fb_overlay_layout_same(&fOverlay.target_layout[target], &fOverlay.layout)) {
		fOverlay.restore[target] = true;
	}
	capture = fOverlay.restore[target] ? &fOverlay.target_layout[target] : &fOverlay.layout;
	fOverlay.mirror.pixels = fOverlay.shadow[target];
	fOverlay.mirror.x0 = (int32_t)capture->x0;
	fOverlay.mirror.y0 = (int32_t)capture->y0;
	fOverlay.mirror.width = capture->width;
	fOverlay.mirror.height = capture->height;
}

struct fb_pixel_mirror *
IOMobileFramebuffer::overlayMirror(void)
{
	return fOverlay.prepared && fOverlay.mirror.pixels != NULL &&
	       (fOverlay.enabled || fOverlay.restore[0] || fOverlay.restore[1]) ? &fOverlay.mirror : NULL;
}

void
IOMobileFramebuffer::overlayNoteFrame(uint32_t microseconds, uint64_t frame_at)
{
	if (microseconds > 1000000) {
		microseconds = 1000000;
	}
	fb_overlay_frame_record(fOverlay.frame_us, &fOverlay.frame_next, &fOverlay.frame_count,
	    &fOverlay.frame_pause_streak, microseconds);
	fOverlay.last_frame_at = frame_at;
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

	fOverlay.motion_orientation = fb_overlay_motion_orientation(&fOverlay);
	if (fOverlay.sample_at != 0 && now - fOverlay.sample_at < fOverlay.sample_period) {
		return;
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
			uint64_t idle_span = idle - fOverlay.cpu_idle[cpu];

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

	if (fOverlay.last_frame_at != 0 && now >= fOverlay.last_frame_at &&
	    now - fOverlay.last_frame_at > fOverlay.frame_stale) {
		fOverlay.frame_next = 0;
		fOverlay.frame_count = 0;
		fOverlay.frame_pause_streak = 0;
	}
	metrics->fps_x100 = fb_overlay_fps_x100(fOverlay.frame_us, fOverlay.frame_count);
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
	unsigned target;

	if (!fOverlay.prepared) {
		return;
	}
	target = fb_overlay_target();
	if (fOverlay.restore[target]) {
		const struct fb_overlay_layout *old = &fOverlay.target_layout[target];

		if (fOverlay.valid[target]) {
			int32_t rows0 = (int32_t)old->y0;
			int32_t rows1 = (int32_t)(old->y0 + old->height);

			for (uint32_t row = 0; row < old->height; row++) {
				uint32_t * scanout = (uint32_t *)(fBase + (old->y0 + row) * fRowBytes) + old->x0;

				memcpy(scanout, fOverlay.shadow[target] + row * old->width,
				    old->width * sizeof(uint32_t));
			}
			flip_band(&rows0, &rows1, rows0, rows1);
		}
		fOverlay.restore[target] = false;
		fOverlay.drawn[target] = false;
		fOverlay.valid[target] = false;
	}
	if (!fOverlay.enabled) {
		return;
	}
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

		for (uint32_t column = 0; column < layout->width; column++) {
			scanout[column] = fb_pixel_src_over_opaque(under[column], over[column]);
		}
	}
	{
		int32_t rows0 = (int32_t)layout->y0;
		int32_t rows1 = (int32_t)(layout->y0 + layout->height);

		flip_band(&rows0, &rows1, rows0, rows1);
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
		fOverlay.generation++;
	} else {
		for (unsigned target = 0; target < 2; target++) {
			fOverlay.restore[target] = fOverlay.drawn[target];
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
