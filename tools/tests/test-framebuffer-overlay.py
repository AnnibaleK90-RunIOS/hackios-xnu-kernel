#!/usr/bin/env python3
"""Host ASan+UBSan unit test for the framebuffer performance overlay renderer and pixel mirror."""

import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KERNEL_DIR = os.path.join(ROOT, "xnu", "files", "iokit", "Kernel")

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "MiniFramebufferMirror.h"
#include "MiniFramebufferOverlayRender.inc"

static uint32_t channel(uint32_t px, unsigned shift) {
    return (px >> shift) & 0xffu;
}

static void test_frame_stats(void) {
    struct fb_overlay_frame_ring ring = {};
    uint64_t t = 1000000ull;

    assert(fb_overlay_fps_window_x100(&ring, t) == 0);
    assert(fb_overlay_frame_interval_live(8333));
    assert(fb_overlay_frame_interval_live(120000));
    assert(fb_overlay_frame_interval_live(249999));
    assert(!fb_overlay_frame_interval_live(250000));
    assert(!fb_overlay_frame_interval_live(0));

    /* 120 fps steady burst over 500 ms */
    for (unsigned i = 0; i < 60; i++) {
        t += 8333;
        fb_overlay_frame_record(&ring, 8333, t);
    }
    uint32_t fps120 = fb_overlay_fps_window_x100(&ring, t);
    assert(fps120 >= 11990 && fps120 <= 12010);

    /* Stale after > 500 ms with no new frame */
    assert(fb_overlay_fps_window_x100(&ring, t + 500001) == 0);
}

static void test_frame_window_and_pauses(void) {
    struct fb_overlay_frame_ring ring = {};
    uint64_t t = 2000000ull;

    /* 10 fps sustained (100 ms intervals) stays accurately reported as 10 fps */
    for (unsigned i = 0; i < 10; i++) {
        t += 100000;
        fb_overlay_frame_record(&ring, 100000, t);
    }
    assert(fb_overlay_fps_window_x100(&ring, t) == 1000);

    /* Switching from 10 fps to 120 fps recovers completely within 500 ms (no 4.8 s tail) */
    for (unsigned i = 0; i < 61; i++) {
        t += 8333;
        fb_overlay_frame_record(&ring, 8333, t);
    }
    uint32_t recovered = fb_overlay_fps_window_x100(&ring, t);
    assert(recovered >= 11990 && recovered <= 12010);

    /* Single 120 ms hitch during 30 fps gameplay IS counted (not silently hidden) */
    memset(&ring, 0, sizeof(ring));
    t = 5000000ull;
    for (unsigned i = 0; i < 12; i++) {
        t += 33333;
        fb_overlay_frame_record(&ring, 33333, t);
    }
    t += 120000;
    fb_overlay_frame_record(&ring, 120000, t);
    uint32_t with_hitch = fb_overlay_fps_window_x100(&ring, t);
    assert(with_hitch > 2000 && with_hitch < 2700);

    /* Single >= 250 ms idle gap starts a fresh gesture burst without dragging FPS down */
    memset(&ring, 0, sizeof(ring));
    t = 9000000ull;
    fb_overlay_frame_record(&ring, 800000, t);
    assert(ring.count == 0 && ring.pause_streak == 1);
    t += 8333;
    fb_overlay_frame_record(&ring, 8333, t);
    assert(ring.count == 1 && ring.pause_streak == 0);
    assert(fb_overlay_fps_window_x100(&ring, t) >= 11990);

    /* Consecutive >= 250 ms intervals (sustained ~3.3 fps) report low rate via 1 s fallback window */
    t += 300000;
    fb_overlay_frame_record(&ring, 300000, t);
    t += 300000;
    fb_overlay_frame_record(&ring, 300000, t);
    uint32_t slow = fb_overlay_fps_window_x100(&ring, t);
    assert(slow >= 330 && slow <= 340);
}

static void test_opaque_blend(void) {
    uint32_t state = 0x12345678u;
    uint32_t under[153], over[153], out[153];

    for (unsigned i = 0; i < 10000; i++) {
        state = state * 1664525u + 1013904223u;
        uint32_t dst = 0xff000000u | (state & 0xffffffu);
        state = state * 1664525u + 1013904223u;
        uint32_t src = state;
        uint32_t alpha = (i % 17 == 0) ? 0u : (i % 19 == 0) ? 255u : (src >> 24);
        uint32_t r = ((src >> 16) & 0xffu) * alpha / 255u;
        uint32_t g = ((src >> 8) & 0xffu) * alpha / 255u;
        uint32_t b = (src & 0xffu) * alpha / 255u;

        src = (alpha << 24) | (r << 16) | (g << 8) | b;
        assert(fb_pixel_src_over_opaque(dst, src) == fb_pixel_src_over(dst, src));
        if (i < 153) {
            under[i] = dst;
            over[i] = src;
        }
    }
    fb_pixel_src_over_opaque_row(out, under, over, 153);
    for (unsigned i = 0; i < 153; i++) {
        assert(out[i] == fb_pixel_src_over(under[i], over[i]));
    }
}

static void test_mirror_clipping(void) {
    uint32_t backing[12];
    uint32_t source[8];
    struct fb_pixel_mirror mirror = {
        .pixels = backing, .x0 = 10, .y0 = 5, .width = 4, .height = 3
    };

    for (unsigned i = 0; i < 12; i++) backing[i] = 0xdead0000u + i;
    for (unsigned i = 0; i < 8; i++) source[i] = 0x1000u + i;
    fb_pixel_mirror_row(&mirror, 5, source, 8, 8);
    for (unsigned i = 0; i < 4; i++) {
        assert(backing[i] == source[i + 2]);
    }
    fb_pixel_mirror_row(&mirror, 4, source, 8, 8);
    fb_pixel_mirror_store(&mirror, 9, 5, 0xffffu);
    fb_pixel_mirror_store(&mirror, 14, 5, 0xffffu);
    fb_pixel_mirror_store(&mirror, 10, 4, 0xffffu);
    for (unsigned i = 0; i < 4; i++) {
        assert(backing[i] == source[i + 2]);
    }

    fb_pixel_mirror_clear(&mirror, 12, 5, 20, 7);
    for (unsigned i = 0; i < 4; i++) {
        bool cleared = i >= 2;
        assert((backing[i] == 0) == cleared);
        assert((backing[4 + i] == 0) == cleared);
        assert(backing[8 + i] == 0xdead0000u + 8 + i);
    }
}


static void test_layout_rotation(void) {
    struct fb_overlay_layout portrait = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_PORTRAIT);
    struct fb_overlay_layout right = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT);
    struct fb_overlay_layout left = fb_overlay_layout_for(1156, 2510, 152,
        FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT);
    uint32_t sx = 0, sy = 0;

    assert(portrait.x0 == 692 && portrait.y0 == 166);
    assert(portrait.width == 440 && portrait.height == 150);
    assert(portrait.rotation == FB_OVERLAY_ROTATE_NONE);
    assert(right.x0 == 982 && right.y0 == 2046);
    assert(right.width == 150 && right.height == 440);
    assert(right.rotation == FB_OVERLAY_ROTATE_CW);
    assert(left.x0 == 24 && left.y0 == 24);
    assert(left.width == 150 && left.height == 440);
    assert(left.rotation == FB_OVERLAY_ROTATE_CCW);
    assert(!fb_overlay_layout_same(&portrait, &right));

    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 0, 0, &sx, &sy);
    assert(sx == 439 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CCW, 0, 439, &sx, &sy);
    assert(sx == 0 && sy == 0);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 0, 0, &sx, &sy);
    assert(sx == 0 && sy == 149);
    fb_overlay_source_coords(FB_OVERLAY_ROTATE_CW, 149, 439, &sx, &sy);
    assert(sx == 439 && sy == 0);
}

static void fill_input(struct fb_overlay_render_input *input, uint32_t chart_fps) {
    memset(input, 0, sizeof(*input));
    input->fps_x100 = 11730;
    input->cpu_pct = 42;
    input->gpu_pct = 68;
    input->mem_pct = 71;
    input->cpu0_mhz = 3500;
    input->cpu1_mhz = 4300;
    input->gpu_mhz = 680;
    input->mem_used_mb = 9300;
    input->cpu_c = 58;
    input->gpu_c = 52;
    input->battery_c = 35;
    input->chart_count = FB_OVERLAY_RENDER_FRAMES;
    for (uint32_t i = 0; i < FB_OVERLAY_RENDER_FRAMES; i++) {
        input->chart_fps_x100[i] = chart_fps;
    }
}

static unsigned count_where(const uint32_t *pixels, int x0, int y0, int x1, int y1,
    bool bright_green, bool bright_red, bool opaque) {
    unsigned count = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            uint32_t px = pixels[y * FB_OVERLAY_RENDER_WIDTH + x];
            uint32_t r = channel(px, 16), g = channel(px, 8), a = channel(px, 24);
            count += (!bright_green || (g > r + 20 && g > 50)) &&
                (!bright_red || (r > g + 20 && r > 50)) && (!opaque || a == 255);
        }
    }
    return count;
}

static void test_render(void) {
    uint32_t *pixels = new uint32_t[FB_OVERLAY_RENDER_WIDTH * FB_OVERLAY_RENDER_HEIGHT];
    struct fb_overlay_render_input input;

    fill_input(&input, 12000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    assert(channel(pixels[0], 24) == 0);
    assert(channel(pixels[75 * FB_OVERLAY_RENDER_WIDTH + 220], 24) > 100);
    assert(count_where(pixels, 18, 8, 135, 50, false, false, true) > 80);
    unsigned green_120 = count_where(pixels, 244, 16, 416, 56, true, false, false);
    assert(green_120 > 120);

    fill_input(&input, 6000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned yellow_60 = count_where(pixels, 244, 16, 416, 56, false, false, false);
    assert(yellow_60 > 0);

    fill_input(&input, 3000);
    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH, FB_OVERLAY_RENDER_HEIGHT, &input);
    unsigned red_30 = count_where(pixels, 244, 16, 416, 56, false, true, false);
    assert(red_30 > 120);
    /* 30 fps should occupy a clearly visible band (~1/4 height), far shorter than 120 fps */
    assert(red_30 * 2 < green_120);

    fb_overlay_render(pixels, FB_OVERLAY_RENDER_WIDTH - 1, FB_OVERLAY_RENDER_HEIGHT, &input);
    delete[] pixels;
}

int main(void) {
    test_frame_stats();
    test_frame_window_and_pauses();
    test_opaque_blend();
    test_mirror_clipping();
    test_layout_rotation();
    test_render();
    puts("MiniFramebufferOverlay host test: frame statistics, mirror clipping, rotation layout, and renderer passed");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="fb-overlay-test-") as tmp:
        src = os.path.join(tmp, "overlay.cpp")
        exe = os.path.join(tmp, "overlay")
        with open(src, "w", encoding="utf-8") as f:
            f.write(HARNESS)
        cmd = [
            "clang++", "-std=c++17", "-O1", "-g",
            "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            f"-I{KERNEL_DIR}", src, "-o", exe,
        ]
        subprocess.run(cmd, check=True)
        res = subprocess.run([exe], capture_output=True, text=True)
        if res.returncode != 0:
            sys.stderr.write(res.stdout + res.stderr)
            return 1
        print(res.stdout.strip())
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
