/* State for the optional in-compositor performance overlay. */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "MiniFramebufferMirror.h"

#define FB_OVERLAY_WIDTH        440u
#define FB_OVERLAY_HEIGHT       150u
#define FB_OVERLAY_FRAMES       48u
#define FB_OVERLAY_FRAME_RING   128u
#define FB_OVERLAY_MAX_CPUS     16u

#define FB_OVERLAY_ORIENTATION_PORTRAIT         1u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT  3u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT   4u

#define FB_OVERLAY_ROTATE_NONE  0u
#define FB_OVERLAY_ROTATE_CCW   1u
#define FB_OVERLAY_ROTATE_CW    2u

/* A single gap >= 250 ms starts a new animation burst; 100..249 ms hitches and low-rate refreshes stay counted. */
#define FB_OVERLAY_FRAME_PAUSE_US       250000u
#define FB_OVERLAY_FPS_WINDOW_US        500000u
#define FB_OVERLAY_FPS_LONG_WINDOW_US   1000000u
#define FB_OVERLAY_FRAME_STALE_US       500000u

struct fb_overlay_frame_ring {
	uint64_t at_us[FB_OVERLAY_FRAME_RING];
	uint32_t interval_us[FB_OVERLAY_FRAME_RING];
	uint32_t next;
	uint32_t count;
	uint32_t pause_streak;
	uint64_t last_frame_us;
};

static inline bool
fb_overlay_frame_interval_live(uint32_t microseconds)
{
	return microseconds != 0 && microseconds < FB_OVERLAY_FRAME_PAUSE_US;
}

static inline void
fb_overlay_frame_record(struct fb_overlay_frame_ring *ring, uint32_t microseconds, uint64_t at_us)
{
	if (microseconds == 0) {
		return;
	}
	if (microseconds > FB_OVERLAY_FPS_LONG_WINDOW_US) {
		microseconds = FB_OVERLAY_FPS_LONG_WINDOW_US;
	}
	ring->last_frame_us = at_us;
	if (fb_overlay_frame_interval_live(microseconds)) {
		ring->pause_streak = 0;
	} else {
		ring->pause_streak++;
		if (ring->pause_streak < 2) {
			return;
		}
		if (ring->pause_streak == 2) {
			ring->next = 0;
			ring->count = 0;
		}
	}
	ring->at_us[ring->next] = at_us;
	ring->interval_us[ring->next] = microseconds;
	ring->next = (ring->next + 1) % FB_OVERLAY_FRAME_RING;
	if (ring->count < FB_OVERLAY_FRAME_RING) {
		ring->count++;
	}
}

static inline uint32_t
fb_overlay_fps_window_x100(const struct fb_overlay_frame_ring *ring, uint64_t now_us)
{
	uint64_t total_short = 0, total_long = 0;
	uint32_t count_short = 0, count_long = 0;

	if (ring->count == 0 || ring->last_frame_us == 0 || now_us < ring->last_frame_us) {
		return 0;
	}
	uint64_t idle_us = now_us - ring->last_frame_us;
	if (idle_us > FB_OVERLAY_FPS_LONG_WINDOW_US ||
	    (ring->pause_streak < 2 && idle_us > FB_OVERLAY_FRAME_STALE_US)) {
		return 0;
	}
	uint32_t limit = ring->count <= FB_OVERLAY_FRAME_RING ? ring->count : FB_OVERLAY_FRAME_RING;
	for (uint32_t offset = 1; offset <= limit; offset++) {
		uint32_t idx = (ring->next + FB_OVERLAY_FRAME_RING - offset) % FB_OVERLAY_FRAME_RING;
		uint64_t ts = ring->at_us[idx];

		if (ts > now_us) {
			continue;
		}
		uint64_t age = now_us - ts;
		if (age > FB_OVERLAY_FPS_LONG_WINDOW_US) {
			break;
		}
		total_long += ring->interval_us[idx];
		count_long++;
		if (age <= FB_OVERLAY_FPS_WINDOW_US) {
			total_short += ring->interval_us[idx];
			count_short++;
		}
	}
	uint32_t count = count_short != 0 ? count_short : count_long;
	uint64_t total = count_short != 0 ? total_short : total_long;
	if (count == 0 || total == 0) {
		return 0;
	}
	uint64_t fps = (uint64_t)count * 100000000ull / total;
	return fps > 99900 ? 99900 : (uint32_t)fps;
}

struct fb_overlay_layout {
	uint32_t x0, y0;
	uint32_t width, height;
	uint32_t rotation;
};

struct fb_overlay_metrics {
	uint32_t fps_x100;
	uint32_t cpu_pct;
	uint32_t gpu_pct;
	uint32_t mem_pct;
	uint32_t cpu0_mhz;
	uint32_t cpu1_mhz;
	uint32_t gpu_mhz;
	uint32_t mem_used_mb;
	int32_t cpu_c;
	int32_t gpu_c;
	int32_t battery_c;
};

struct fb_overlay_state {
	uint32_t *pixels;
	uint32_t *rotated;
	uint32_t *shadow[2];
	bool supported;
	bool enabled;
	bool prepared;
	bool valid[2];
	bool restore[2];
	struct fb_overlay_layout layout;
	struct fb_overlay_layout target_layout[2];
	uint32_t interface_orientation;
	uint64_t interface_at;
	uint64_t orientation_timeout;
	uint32_t motion_orientation;
	uint32_t generation;
	uint32_t rendered;
	uint32_t rotated_generation;
	uint32_t rotated_rotation;
	bool drawn[2];
	struct fb_pixel_mirror mirror;
	uint64_t sample_at;
	uint64_t sample_period;
	uint64_t last_gpu_us;
	uint64_t cpu_idle[FB_OVERLAY_MAX_CPUS];
	bool cpu_idle_valid[FB_OVERLAY_MAX_CPUS];
	struct fb_overlay_frame_ring frames;
	uint32_t fps_history[FB_OVERLAY_FRAMES];
	uint32_t fps_history_next;
	uint32_t fps_history_count;
	struct fb_overlay_metrics metrics;
};
