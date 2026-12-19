/* State for the optional in-compositor performance overlay. */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "MiniFramebufferMirror.h"

#define FB_OVERLAY_WIDTH        440u
#define FB_OVERLAY_HEIGHT       150u
#define FB_OVERLAY_FRAMES       48u
#define FB_OVERLAY_MAX_CPUS     16u

#define FB_OVERLAY_ORIENTATION_PORTRAIT         1u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT  3u
#define FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT   4u

#define FB_OVERLAY_ROTATE_NONE  0u
#define FB_OVERLAY_ROTATE_CCW   1u
#define FB_OVERLAY_ROTATE_CW    2u

#define FB_OVERLAY_FRAME_PAUSE_US   90000u
#define FB_OVERLAY_FRAME_STALE_MS   500u

static inline bool
fb_overlay_frame_interval_live(uint32_t microseconds)
{
	return microseconds != 0 && microseconds < FB_OVERLAY_FRAME_PAUSE_US;
}

static inline void
fb_overlay_frame_record(uint32_t intervals[FB_OVERLAY_FRAMES], uint32_t *next, uint32_t *count,
    uint32_t *pause_streak, uint32_t microseconds)
{
	if (fb_overlay_frame_interval_live(microseconds)) {
		*pause_streak = 0;
	} else {
		if (microseconds < FB_OVERLAY_FRAME_PAUSE_US) {
			*pause_streak = 0;
			return;
		}
		(*pause_streak)++;
		if (*pause_streak < 2) {
			return;
		}
		if (*pause_streak == 2) {
			*next = 0;
			*count = 0;
		}
	}
	intervals[*next] = microseconds;
	*next = (*next + 1) % FB_OVERLAY_FRAMES;
	if (*count < FB_OVERLAY_FRAMES) {
		(*count)++;
	}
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
	uint32_t frame_us[FB_OVERLAY_FRAMES];
	uint32_t frame_next;
	uint32_t frame_count;
	uint32_t frame_pause_streak;
	uint32_t fps_history[FB_OVERLAY_FRAMES];
	uint32_t fps_history_next;
	uint32_t fps_history_count;
	uint64_t last_frame_at;
	uint64_t frame_stale;
	struct fb_overlay_metrics metrics;
};
