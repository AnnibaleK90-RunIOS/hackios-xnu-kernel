/*
 * A small copy of the panel pixels under the performance overlay.
 * The panel itself is write-combined, so compositing code records the
 * pixels it produces here while writing the scanout normally.
 */
#pragma once

#include <stdint.h>
#include <string.h>


/* Premultiplied srcOver in BGRA8888: out = src + dst * (255 - srcA) / 255. */
static inline uint32_t
fb_pixel_src_over(uint32_t dst, uint32_t src)
{
	uint32_t sa = src >> 24;

	if (sa == 0u) {
		return dst;
	}
	if (sa == 255u) {
		return src;
	}
	uint32_t inverse = 255u - sa;
	uint32_t sr = (src >> 16) & 0xffu, sg = (src >> 8) & 0xffu, sb = src & 0xffu;
	uint32_t dr = (dst >> 16) & 0xffu, dg = (dst >> 8) & 0xffu, db = dst & 0xffu, da = dst >> 24;
	uint32_t outr = sr + (dr * inverse + 127u) / 255u;
	uint32_t outg = sg + (dg * inverse + 127u) / 255u;
	uint32_t outb = sb + (db * inverse + 127u) / 255u;
	uint32_t outa = sa + (da * inverse + 127u) / 255u;

	if (outr > 255u) outr = 255u;
	if (outg > 255u) outg = 255u;
	if (outb > 255u) outb = 255u;
	if (outa > 255u) outa = 255u;
	return outb | (outg << 8) | (outr << 16) | (outa << 24);
}

static inline uint32_t
fb_pixel_src_over_opaque(uint32_t dst, uint32_t src)
{
	uint32_t sa = src >> 24;

	if (sa == 0u) {
		return dst;
	}
	if (sa == 255u) {
		return src;
	}
	uint32_t inverse = 255u - sa;
	uint32_t sr = (src >> 16) & 0xffu, sg = (src >> 8) & 0xffu, sb = src & 0xffu;
	uint32_t dr = (dst >> 16) & 0xffu, dg = (dst >> 8) & 0xffu, db = dst & 0xffu;
	uint32_t outr = sr + (dr * inverse + 127u) / 255u;
	uint32_t outg = sg + (dg * inverse + 127u) / 255u;
	uint32_t outb = sb + (db * inverse + 127u) / 255u;

	return outb | (outg << 8) | (outr << 16) | 0xff000000u;
}

struct fb_pixel_mirror {
	uint32_t *pixels;
	int32_t x0, y0;
	uint32_t width, height;
};

static inline void
fb_pixel_mirror_store(struct fb_pixel_mirror *mirror, int32_t x, int32_t y, uint32_t pixel)
{
	uint32_t column, row;

	if (mirror == NULL || mirror->pixels == NULL) {
		return;
	}
	column = (uint32_t)(x - mirror->x0);
	row = (uint32_t)(y - mirror->y0);
	if (column < mirror->width && row < mirror->height) {
		mirror->pixels[row * mirror->width + column] = pixel;
	}
}

static inline void
fb_pixel_mirror_row(struct fb_pixel_mirror *mirror, int32_t y, const uint32_t *source,
    int32_t x0, uint32_t count)
{
	int64_t first, last;

	if (mirror == NULL || mirror->pixels == NULL || source == NULL ||
	    y < mirror->y0 || y >= mirror->y0 + (int32_t)mirror->height) {
		return;
	}
	first = x0 > mirror->x0 ? x0 : mirror->x0;
	last = (int64_t)x0 + count;
	if (last > (int64_t)mirror->x0 + mirror->width) {
		last = (int64_t)mirror->x0 + mirror->width;
	}
	if (first < last) {
		uint32_t column = (uint32_t)(first - mirror->x0);
		uint32_t row = (uint32_t)(y - mirror->y0);

		memcpy(mirror->pixels + row * mirror->width + column,
		    source + (first - x0), (size_t)(last - first) * sizeof(uint32_t));
	}
}

static inline void
fb_pixel_mirror_clear(struct fb_pixel_mirror *mirror, int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
	int64_t first, last;
	int32_t y;

	if (mirror == NULL || mirror->pixels == NULL) {
		return;
	}
	first = x0 > mirror->x0 ? x0 : mirror->x0;
	last = x1 < mirror->x0 + (int32_t)mirror->width ? x1 : mirror->x0 + (int32_t)mirror->width;
	if (first >= last) {
		return;
	}
	if (y0 < mirror->y0) {
		y0 = mirror->y0;
	}
	if (y1 > mirror->y0 + (int32_t)mirror->height) {
		y1 = mirror->y0 + (int32_t)mirror->height;
	}
	for (y = y0; y < y1; y++) {
		uint32_t column = (uint32_t)(first - mirror->x0);
		uint32_t row = (uint32_t)(y - mirror->y0);

		memset(mirror->pixels + row * mirror->width + column, 0,
		    (size_t)(last - first) * sizeof(uint32_t));
	}
}
