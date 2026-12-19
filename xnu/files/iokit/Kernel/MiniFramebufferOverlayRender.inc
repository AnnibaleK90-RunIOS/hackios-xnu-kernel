/*
 * Pure rendering for the performance overlay.  This file has no kernel
 * dependencies so the host test can compile it directly.
 */

#include <stdint.h>
#include <string.h>
#include "MiniFramebufferOverlay.h"

#define FB_OVERLAY_RENDER_WIDTH   FB_OVERLAY_WIDTH
#define FB_OVERLAY_RENDER_HEIGHT  FB_OVERLAY_HEIGHT
#define FB_OVERLAY_RENDER_FRAMES  FB_OVERLAY_FRAMES

struct fb_overlay_render_input {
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
	uint32_t chart_fps_x100[FB_OVERLAY_RENDER_FRAMES];
	uint32_t chart_count;
};


static inline bool
fb_overlay_layout_same(const struct fb_overlay_layout *a, const struct fb_overlay_layout *b)
{
	return a->x0 == b->x0 && a->y0 == b->y0 && a->width == b->width &&
	    a->height == b->height && a->rotation == b->rotation;
}

/* Positions are in the panel-native scanout. landscapeRight content reaches that scanout turned
 * clockwise; its visual top-right corner is the scanout's lower-right. landscapeLeft is the
 * mirror case in the upper-left. The unrotated panel bitmap is always 440x150. */
static inline struct fb_overlay_layout
fb_overlay_layout_for(uint32_t panel_width, uint32_t panel_height, uint32_t island_bottom, uint32_t orientation)
{
	struct fb_overlay_layout layout = { 0, 0, FB_OVERLAY_WIDTH, FB_OVERLAY_HEIGHT, FB_OVERLAY_ROTATE_NONE };
	const uint32_t margin = 24;

	if (orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT) {
		layout.width = FB_OVERLAY_HEIGHT;
		layout.height = FB_OVERLAY_WIDTH;
		layout.rotation = FB_OVERLAY_ROTATE_CW;
		layout.x0 = panel_width > margin + layout.width ? panel_width - margin - layout.width : 0;
		layout.y0 = panel_height > margin + layout.height ? panel_height - margin - layout.height : 0;
		return layout;
	}
	if (orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		layout.width = FB_OVERLAY_HEIGHT;
		layout.height = FB_OVERLAY_WIDTH;
		layout.rotation = FB_OVERLAY_ROTATE_CCW;
		layout.x0 = margin;
		layout.y0 = margin;
		return layout;
	}

	layout.x0 = panel_width > margin + layout.width ? panel_width - margin - layout.width : 0;
	layout.y0 = island_bottom != 0 ? island_bottom + 14 : 112;
	if (layout.y0 < 96) {
		layout.y0 = 96;
	}
	if (panel_height > margin + layout.height && layout.y0 + layout.height > panel_height - margin) {
		layout.y0 = panel_height - margin - layout.height;
	}
	return layout;
}

static inline void
fb_overlay_source_coords(uint32_t rotation, uint32_t x, uint32_t y, uint32_t *sx, uint32_t *sy)
{
	if (rotation == FB_OVERLAY_ROTATE_CCW) {
		*sx = FB_OVERLAY_WIDTH - 1 - y;
		*sy = x;
	} else if (rotation == FB_OVERLAY_ROTATE_CW) {
		*sx = y;
		*sy = FB_OVERLAY_HEIGHT - 1 - x;
	} else {
		*sx = x;
		*sy = y;
	}
}

static inline uint32_t
fb_overlay_premultiply(uint32_t rgb, uint32_t alpha)
{
	uint32_t r = ((rgb >> 16) & 0xff) * alpha;
	uint32_t g = ((rgb >> 8) & 0xff) * alpha;
	uint32_t b = (rgb & 0xff) * alpha;

	return (alpha << 24) | (((r + 127) / 255) << 16) |
	    (((g + 127) / 255) << 8) | ((b + 127) / 255);
}

static void
fb_overlay_put(uint32_t *out, uint32_t width, uint32_t height, int32_t x, int32_t y, uint32_t pixel)
{
	if (x >= 0 && y >= 0 && x < (int32_t)width && y < (int32_t)height) {
		uint32_t index = (uint32_t)y * width + (uint32_t)x;
		out[index] = fb_pixel_src_over(out[index], pixel);
	}
}

static void
fb_overlay_fill_rect(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, int32_t w, int32_t h, uint32_t pixel)
{
	int32_t xx, yy;

	for (yy = y; yy < y + h; yy++) {
		for (xx = x; xx < x + w; xx++) {
			fb_overlay_put(out, width, height, xx, yy, pixel);
		}
	}
}

static bool
fb_overlay_inside_round(int32_t x, int32_t y, int32_t w, int32_t h, int32_t radius)
{
	int32_t cx, cy, dx, dy;

	if (x < 0 || y < 0 || x >= w || y >= h) {
		return false;
	}
	if ((x >= radius && x < w - radius) || (y >= radius && y < h - radius)) {
		return true;
	}
	cx = x < radius ? radius - 1 : w - radius;
	cy = y < radius ? radius - 1 : h - radius;
	dx = x - cx;
	dy = y - cy;
	return dx * dx + dy * dy <= radius * radius;
}

static void
fb_overlay_fill_round(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x0, int32_t y0, int32_t w, int32_t h, int32_t radius, uint32_t pixel)
{
	int32_t x, y;

	for (y = 0; y < h; y++) {
		for (x = 0; x < w; x++) {
			if (fb_overlay_inside_round(x, y, w, h, radius)) {
				fb_overlay_put(out, width, height, x0 + x, y0 + y, pixel);
			}
		}
	}
}

/* A compact five-by-seven font; lowercase input is folded to uppercase. */
static const char *fb_overlay_glyph_0[] = { "01110", "10001", "10011", "10101", "11001", "10001", "01110" };
static const char *fb_overlay_glyph_1[] = { "00100", "01100", "00100", "00100", "00100", "00100", "01110" };
static const char *fb_overlay_glyph_2[] = { "01110", "10001", "00001", "00010", "00100", "01000", "11111" };
static const char *fb_overlay_glyph_3[] = { "11110", "00001", "00001", "01110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_4[] = { "00010", "00110", "01010", "10010", "11111", "00010", "00010" };
static const char *fb_overlay_glyph_5[] = { "11111", "10000", "10000", "11110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_6[] = { "01110", "10000", "10000", "11110", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_7[] = { "11111", "00001", "00010", "00100", "01000", "01000", "01000" };
static const char *fb_overlay_glyph_8[] = { "01110", "10001", "10001", "01110", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_9[] = { "01110", "10001", "10001", "01111", "00001", "00001", "01110" };
static const char *fb_overlay_glyph_A[] = { "01110", "10001", "10001", "11111", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_B[] = { "11110", "10001", "10001", "11110", "10001", "10001", "11110" };
static const char *fb_overlay_glyph_C[] = { "01110", "10001", "10000", "10000", "10000", "10001", "01110" };
static const char *fb_overlay_glyph_E[] = { "11111", "10000", "10000", "11110", "10000", "10000", "11111" };
static const char *fb_overlay_glyph_F[] = { "11111", "10000", "10000", "11110", "10000", "10000", "10000" };
static const char *fb_overlay_glyph_G[] = { "01110", "10001", "10000", "10111", "10001", "10001", "01111" };
static const char *fb_overlay_glyph_M[] = { "10001", "11011", "10101", "10101", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_P[] = { "11110", "10001", "10001", "11110", "10000", "10000", "10000" };
static const char *fb_overlay_glyph_R[] = { "11110", "10001", "10001", "11110", "10100", "10010", "10001" };
static const char *fb_overlay_glyph_S[] = { "01111", "10000", "10000", "01110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_T[] = { "11111", "00100", "00100", "00100", "00100", "00100", "00100" };
static const char *fb_overlay_glyph_U[] = { "10001", "10001", "10001", "10001", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_percent[] = { "11001", "11010", "00010", "00100", "01000", "01011", "10011" };
static const char *fb_overlay_glyph_dot[] = { "00000", "00000", "00000", "00000", "00000", "01100", "01100" };
static const char *fb_overlay_glyph_minus[] = { "00000", "00000", "00000", "11111", "00000", "00000", "00000" };
static const char *fb_overlay_glyph_slash[] = { "00001", "00010", "00010", "00100", "01000", "01000", "10000" };

struct fb_overlay_glyph_entry {
	char character;
	const char **rows;
};

static const struct fb_overlay_glyph_entry fb_overlay_glyphs[] = {
	{ '0', fb_overlay_glyph_0 }, { '1', fb_overlay_glyph_1 },
	{ '2', fb_overlay_glyph_2 }, { '3', fb_overlay_glyph_3 },
	{ '4', fb_overlay_glyph_4 }, { '5', fb_overlay_glyph_5 },
	{ '6', fb_overlay_glyph_6 }, { '7', fb_overlay_glyph_7 },
	{ '8', fb_overlay_glyph_8 }, { '9', fb_overlay_glyph_9 },
	{ 'A', fb_overlay_glyph_A }, { 'B', fb_overlay_glyph_B },
	{ 'C', fb_overlay_glyph_C }, { 'E', fb_overlay_glyph_E },
	{ 'F', fb_overlay_glyph_F }, { 'G', fb_overlay_glyph_G },
	{ 'M', fb_overlay_glyph_M }, { 'P', fb_overlay_glyph_P },
	{ 'R', fb_overlay_glyph_R }, { 'S', fb_overlay_glyph_S },
	{ 'T', fb_overlay_glyph_T }, { 'U', fb_overlay_glyph_U },
	{ '%', fb_overlay_glyph_percent }, { '.', fb_overlay_glyph_dot },
	{ '-', fb_overlay_glyph_minus }, { '/', fb_overlay_glyph_slash },
};

static const char **
fb_overlay_glyph(char character)
{
	uint32_t index;

	if (character >= 'a' && character <= 'z') {
		character = (char)(character - 'a' + 'A');
	}
	for (index = 0; index < sizeof(fb_overlay_glyphs) / sizeof(fb_overlay_glyphs[0]); index++) {
		if (fb_overlay_glyphs[index].character == character) {
			return fb_overlay_glyphs[index].rows;
		}
	}
	return NULL;
}

static void
fb_overlay_text(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, uint32_t scale, const char *text, uint32_t rgb, uint32_t alpha)
{
	uint32_t pixel = fb_overlay_premultiply(rgb, alpha);
	int32_t cursor = x;

	while (*text != '\0') {
		const char **rows = fb_overlay_glyph(*text);
		uint32_t row, column;

		if (rows != NULL) {
			for (row = 0; row < 7; row++) {
				for (column = 0; column < 5; column++) {
					if (rows[row][column] == '1') {
						fb_overlay_fill_rect(out, width, height,
						    cursor + (int32_t)(column * scale), y + (int32_t)(row * scale),
						    (int32_t)scale, (int32_t)scale, pixel);
					}
				}
			}
		}
		cursor += (int32_t)(6 * scale);
		text++;
	}
}

static uint32_t
fb_overlay_load_rgb(uint32_t percent)
{
	if (percent >= 90) {
		return 0xff6b5f;
	}
	if (percent >= 70) {
		return 0xffb84d;
	}
	return 0x76e39b;
}

static uint32_t
fb_overlay_chart_rgb(uint32_t fps_x100)
{
	if (fps_x100 < 4500) {
		return 0xff6b5f;
	}
	if (fps_x100 < 8500) {
		return 0xffc95c;
	}
	return 0x76e39b;
}

static void
fb_overlay_format_freq(char *text, size_t size, uint32_t mhz)
{
	if (mhz == 0) {
		snprintf(text, size, "--");
	} else if (mhz >= 1000) {
		snprintf(text, size, "%u.%uG", mhz / 1000, (mhz % 1000) / 100);
	} else {
		snprintf(text, size, "%uM", mhz);
	}
}

static void
fb_overlay_format_temp(char *text, size_t size, int32_t celsius)
{
	if (celsius <= -1000) {
		snprintf(text, size, "--C");
	} else {
		snprintf(text, size, "%dC", celsius);
	}
}

static void
fb_overlay_bar(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, int32_t w, uint32_t percent)
{
	uint32_t fill;

	if (percent > 100) {
		percent = 100;
	}
	fb_overlay_fill_round(out, width, height, x, y, w, 8, 4,
	    fb_overlay_premultiply(0x526070, 105));
	fill = (uint32_t)((w * (int32_t)percent) / 100);
	if (fill != 0) {
		fb_overlay_fill_round(out, width, height, x, y, (int32_t)fill, 8, 4,
		    fb_overlay_premultiply(fb_overlay_load_rgb(percent), 235));
	}
}

static void
fb_overlay_render_chart(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input, int32_t x, int32_t y, int32_t w, int32_t h)
{
	uint32_t count = input->chart_count;
	uint32_t index;

	fb_overlay_fill_round(out, width, height, x, y, w, h, 6,
	    fb_overlay_premultiply(0x26313f, 125));
	/* Reference lines at 30, 60 and 90 fps across the 0..120 fps range. */
	for (index = 0; index < 3; index++) {
		uint32_t ref_fps = (index + 1u) * 3000u;
		int32_t gy = y + h - 3 - (int32_t)((ref_fps * (uint32_t)(h - 5)) / 12000u);
		int32_t dot;

		for (dot = x + 5; dot < x + w - 5; dot += 5) {
			fb_overlay_put(out, width, height, dot, gy,
			    fb_overlay_premultiply(0x9ba8ba, 70));
		}
	}
	if (count > FB_OVERLAY_RENDER_FRAMES) {
		count = FB_OVERLAY_RENDER_FRAMES;
	}
	if (count == 0) {
		return;
	}
	for (index = 0; index < count; index++) {
		uint32_t fps = input->chart_fps_x100[index];
		uint32_t inner_w = w - 12;
		uint32_t slot = index + FB_OVERLAY_RENDER_FRAMES - count;
		int32_t bx = x + 6 + (int32_t)(slot * inner_w / FB_OVERLAY_RENDER_FRAMES);
		int32_t step = (int32_t)(inner_w / FB_OVERLAY_RENDER_FRAMES);
		int32_t bar_w = step > 4 ? step - 3 : step - 1;
		uint32_t clamped = fps > 12000u ? 12000u : fps;
		int32_t bar_h = fps == 0 ? 1 : 2 + (int32_t)((clamped * (uint32_t)(h - 5)) / 12000u);

		if (bar_w < 1) {
			bar_w = 1;
		}
		fb_overlay_fill_rect(out, width, height,
		    bx, y + h - 2 - bar_h, bar_w, bar_h,
		    fb_overlay_premultiply(fps == 0 ? 0x526070 : fb_overlay_chart_rgb(fps), fps == 0 ? 140 : 245));
	}
}

static void
fb_overlay_render_card_bg(uint32_t *out, uint32_t width, uint32_t height)
{
	const int32_t w = (int32_t)width, h = (int32_t)height, r = 16;
	const uint32_t base_px = fb_overlay_premultiply(0x060a12, 176);
	const uint32_t top_px = fb_pixel_src_over(base_px, fb_overlay_premultiply(0xffffff, 8));
	const uint32_t border_px = fb_overlay_premultiply(0x91a8bf, 105);

	memset(out, 0, width * height * sizeof(*out));
	for (int32_t y = 0; y < h; y++) {
		uint32_t *row = out + (uint32_t)y * width;
		uint32_t fill = y < h / 2 ? top_px : base_px;

		if (y >= r && y < h - r) {
			row[0] = border_px;
			for (int32_t x = 1; x < w - 1; x++) {
				row[x] = fill;
			}
			row[w - 1] = border_px;
			continue;
		}
		for (int32_t x = 0; x < w; x++) {
			if (x >= r && x < w - r) {
				row[x] = (y == 0 || y == h - 1) ? border_px : fill;
				continue;
			}
			if (!fb_overlay_inside_round(x, y, w, h, r)) {
				continue;
			}
			bool inner = x >= 1 && y >= 1 &&
			    fb_overlay_inside_round(x - 1, y - 1, w - 2, h - 2, r - 1);
			row[x] = inner ? fill : border_px;
		}
	}
}

static void
fb_overlay_render(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input)
{
	char fps_text[12], temp_text[32], line[16], detail[16];
	char cpu_temp[8], gpu_temp[8], battery_temp[8];
	static const int32_t columns[3] = { 18, 160, 302 };

	if (width != FB_OVERLAY_RENDER_WIDTH || height != FB_OVERLAY_RENDER_HEIGHT) {
		return;
	}
	fb_overlay_render_card_bg(out, width, height);

	snprintf(fps_text, sizeof(fps_text), "%u", (input->fps_x100 + 50) / 100);
	fb_overlay_text(out, width, height, 18, 9, 2, "FPS", 0x8da0b5, 235);
	fb_overlay_text(out, width, height, 18, 27, 6, fps_text, 0xf4f8fc, 255);
	fb_overlay_text(out, width, height, 130, 49, 3, "/120", 0x687c91, 225);

	fb_overlay_render_chart(out, width, height, input, 238, 14, 184, 44);
	fb_overlay_format_temp(cpu_temp, sizeof(cpu_temp), input->cpu_c);
	fb_overlay_format_temp(gpu_temp, sizeof(gpu_temp), input->gpu_c);
	fb_overlay_format_temp(battery_temp, sizeof(battery_temp), input->battery_c);
	char *unit = strchr(cpu_temp, 'C');
	if (unit != NULL) {
		*unit = '\0';
	}
	unit = strchr(gpu_temp, 'C');
	if (unit != NULL) {
		*unit = '\0';
	}
	snprintf(temp_text, sizeof(temp_text), "TEMP %s/%s/%s", cpu_temp, gpu_temp, battery_temp);
	fb_overlay_text(out, width, height, 238, 66, 2, temp_text, 0xaebdcd, 225);

	snprintf(line, sizeof(line), "CPU %u%%", input->cpu_pct);
	fb_overlay_text(out, width, height, columns[0], 84, 2, line, 0xdce6f2, 240);
	snprintf(line, sizeof(line), "GPU %u%%", input->gpu_pct);
	fb_overlay_text(out, width, height, columns[1], 84, 2, line, 0xdce6f2, 240);
	snprintf(line, sizeof(line), "MEM %u%%", input->mem_pct);
	fb_overlay_text(out, width, height, columns[2], 84, 2, line, 0xdce6f2, 240);
	fb_overlay_bar(out, width, height, columns[0], 107, 112, input->cpu_pct);
	fb_overlay_bar(out, width, height, columns[1], 107, 112, input->gpu_pct);
	fb_overlay_bar(out, width, height, columns[2], 107, 112, input->mem_pct);

	if (input->cpu0_mhz != 0 && input->cpu1_mhz != 0) {
		snprintf(detail, sizeof(detail), "%u.%u/%u.%u", input->cpu0_mhz / 1000, (input->cpu0_mhz % 1000) / 100,
		    input->cpu1_mhz / 1000, (input->cpu1_mhz % 1000) / 100);
	} else {
		fb_overlay_format_freq(detail, sizeof(detail),
		input->cpu0_mhz > input->cpu1_mhz ? input->cpu0_mhz : input->cpu1_mhz);
	}
	fb_overlay_text(out, width, height, columns[0], 124, 2, detail, 0xaebdcd, 225);
	fb_overlay_format_freq(detail, sizeof(detail), input->gpu_mhz);
	fb_overlay_text(out, width, height, columns[1], 124, 2, detail, 0xaebdcd, 225);
	snprintf(detail, sizeof(detail), "%u.%uG", (input->mem_used_mb * 10 / 1024) / 10,
	    (input->mem_used_mb * 10 / 1024) % 10);
	fb_overlay_text(out, width, height, columns[2], 124, 2, detail, 0xaebdcd, 225);
}
