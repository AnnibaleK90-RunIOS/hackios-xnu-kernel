#!/usr/bin/env python3
"""Host tests for the resting Dynamic Island mask (MiniFramebufferIsland.h) and where the driver applies it.

1. The header alone (C, ASan+UBSan): the 1206x2622 display's island at 415,42, 376x110, radius 55; none
   on 1125x2436; a grid pixel's middle is sample_at()'s, taken from MiniFramebufferRows.inc; on the panel
   (1156x2510) and on the fb_dpu_scale copy (1206x2622) every pixel's cover is within 8/255 (half a
   step of 16 samples a side) of a floating-point reference sampled 64x64, and the box, symmetry, area, top and side edges hold; BGRA
   and l10r arithmetic; a hole rectangle given at build time (synthetic values, test only) joins the
   island; what a frame's island rows cost on this host.
2. The header builds for arm64 freestanding with general registers only (no floating point), as C and C++.
3. The driver: MiniFramebufferRows.inc, including drawLayer(), in the harness of
   test-fb-flip-rows.py. One-layer frames, double-buffered and drawing only changed rows, equal a whole
   redraw with the island applied once; a frame of several layers leaves it to islandPanel() and equals
   the one-layer frame; the fb_dpu_scale copy gets it in display pixels (BGRA and l10r); the surface is
   never written.
Mutations: drawRows()'s call dropped; its one-layer guard dropped; the copy's mask dropped.
"""
import importlib.util
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
KERNEL = ROOT / "xnu/files/iokit/Kernel"
ISLAND_H = KERNEL / "MiniFramebufferIsland.h"
ROWS_INC = KERNEL / "MiniFramebufferRows.inc"

HEADER_HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "MiniFramebufferIsland.h"

__SAMPLE_AT__

#define Q FB_ISLAND_Q

static double ref_in(double l, double t, double r, double b, double x, double y) {
    double rad = (r - l < b - t ? r - l : b - t) / 2, dx = 0, dy = 0;
    if (r <= l || x < l || x > r || y < t || y > b) return 0;
    if (x < l + rad) dx = l + rad - x; else if (x > r - rad) dx = x - (r - rad);
    if (y < t + rad) dy = t + rad - y; else if (y > b - rad) dy = y - (b - rad);
    return dx * dx + dy * dy <= rad * rad;
}

/* floating-point reference: grid pixel (gx, gy) of gw x gh over 1206 x 2622, 64 x 64 samples */
static double ref_cover(uint32_t gw, uint32_t gh, int gx, int gy) {
    const double W = 1206, H = 2622;
    double hl = FB_ISLAND_HOLE_LEFT * W / 1156.0, ht = FB_ISLAND_HOLE_TOP * H / 2510.0;
    double hr = FB_ISLAND_HOLE_RIGHT * W / 1156.0, hb = FB_ISLAND_HOLE_BOTTOM * H / 2510.0;
    int n = 0;
    for (int v = 0; v < 64; v++) {
        double y = (gy + (v + 0.5) / 64) * H / gh;
        for (int u = 0; u < 64; u++) {
            double x = (gx + (u + 0.5) / 64) * W / gw;
            n += ref_in(415, 42, 791, 152, x, y) || ref_in(hl, ht, hr, hb, x, y);
        }
    }
    return n * 255.0 / 4096;
}

static struct fb_island_mask build(uint32_t gw, uint32_t gh) {
    struct fb_island_shape s;
    struct fb_island_mask m;
    int32_t x0, y0, w, h;
    assert(fb_island_shape_for_display(1206, 2622, &s));
    assert(fb_island_box(&s, 1206, 2622, gw, gh, &x0, &y0, &w, &h));
    uint8_t *store = (uint8_t *)calloc((size_t)(fb_island_bytes(w, h) + 7) / 8, 8);
    fb_island_build(&m, &s, 1206, 2622, gw, gh, x0, y0, w, h, store);
    return m;
}

static int cov(const struct fb_island_mask *m, int gx, int gy) {
    if (gx < m->x0 || gy < m->y0 || gx >= m->x0 + m->w || gy >= m->y0 + m->h) return 0;
    return m->cover[(size_t)(gy - m->y0) * m->w + (gx - m->x0)];
}

/* every pixel of the box (and a ring outside it) against the reference, to half a step of 16 samples a
 * side (255 / 32); spans consistent with cover */
static void check_against_reference(const struct fb_island_mask *m, const char *label) {
    int worst = 0;
    for (int gy = m->y0 - 2; gy < m->y0 + m->h + 2; gy++) {
        for (int gx = m->x0 - 2; gx < m->x0 + m->w + 2; gx++) {
            int d = abs(cov(m, gx, gy) - (int)lround(ref_cover(m->gw, m->gh, gx, gy)));
            worst = d > worst ? d : worst;
            if (d > 8) {
                fprintf(stderr, "FAIL %s: cover(%d,%d) %d, reference %.1f\n", label, gx, gy, cov(m, gx, gy),
                    ref_cover(m->gw, m->gh, gx, gy));
                exit(1);
            }
        }
    }
    for (int r = 0; r < m->h; r++) {
        const uint16_t *sp = m->span + 4 * r;
        const uint8_t *row = m->cover + (size_t)r * m->w;
        assert(sp[0] <= sp[2] && sp[2] <= sp[3] && sp[3] <= sp[1] && sp[1] <= m->w);
        for (int x = 0; x < m->w; x++) {
            if (x < sp[0] || x >= sp[1]) assert(row[x] == 0);
            if (x >= sp[2] && x < sp[3]) assert(row[x] == 255);
        }
    }
    printf("  [PASS] %s: box %d,%d %dx%d on %ux%u, worst |cover - reference| %d of 255\n", label, m->x0, m->y0,
        m->w, m->h, m->gw, m->gh, worst);
}

static void test_geometry(void) {
    struct fb_island_shape s;
    assert(fb_island_shape_for_display(1206, 2622, &s));
    assert(s.island.l == 415 * Q && s.island.t == 42 * Q && s.island.r == 791 * Q && s.island.b == 152 * Q);
    assert(s.island.radius == 55 * Q);
    assert(!fb_island_shape_for_display(1125, 2436, &s));
    assert(!fb_island_shape_for_display(1156, 2510, &s));
    /* the samples of a grid pixel sit evenly about the middle the scaling gives it: sample_at() + 128 in
     * 256ths, wherever sample_at() is not clamped (to a unit of Q / 256 for its truncation, 2 for ours) */
    const int64_t dims[2][2] = { { 1206, 1156 }, { 2622, 2510 } };
    for (int d = 0; d < 2; d++) {
        int64_t in = dims[d][0], n = dims[d][1];
        for (int64_t i = 0; i < n; i++) {
            int64_t at = sample_at(i, in, n);
            if (at <= 0 || at >= (in - 1) * 256) continue;
            for (int64_t u = 0; u < FB_ISLAND_SUB / 2; u++) {
                int64_t pair = fb_island_sample(i, u, in, n) + fb_island_sample(i, FB_ISLAND_SUB - 1 - u, in, n);
                assert(llabs(pair - 2 * (at + 128) * (Q / 256)) <= 2 * (Q / 256) + 2);
            }
        }
    }
    printf("  [PASS] geometry 415,42 376x110 r55 on 1206x2622 only; samples centred on sample_at() + 128\n");
}

#ifndef HOLE_TEST
static void test_panel(void) {
    struct fb_island_mask m = build(1156, 2510);
    assert(m.x0 == 397 && m.y0 == 40 && m.w == 362 && m.h == 106);
    check_against_reference(&m, "panel");
    assert(cov(&m, 578, 93) == 255 && cov(&m, 397, 40) == 0);
    /* top edge at display row 42 = panel 40.2: row 40 mostly, row 41 wholly */
    assert(cov(&m, 578, 40) > 180 && cov(&m, 578, 40) < 225 && cov(&m, 578, 41) == 255);
    /* side edge at display column 415 = panel 397.8, cap middle display row 97 = panel 92.9 */
    assert(cov(&m, 397, 93) > 25 && cov(&m, 397, 93) < 80 && cov(&m, 398, 93) > 240);
    /* mirrored about the panel's middle (column 578 = display 603) */
    for (int y = m.y0; y < m.y0 + m.h; y++)
        for (int x = m.x0; x < m.x0 + m.w; x++) assert(abs(cov(&m, x, y) - cov(&m, 1155 - x, y)) <= 2);
    /* outward from the middle the cover never grows */
    for (int x = 578; x > m.x0; x--) assert(cov(&m, x - 1, 93) <= cov(&m, x, 93));
    for (int y = 93; y > m.y0; y--) assert(cov(&m, 578, y - 1) <= cov(&m, 578, y));
    double sum = 0, area = (376.0 - 110) * 110 + 3.14159265358979323846 * 55 * 55;
    long full = 0, part = 0;
    for (int i = 0; i < m.w * m.h; i++) {
        sum += m.cover[i] / 255.0;
        full += m.cover[i] == 255;
        part += m.cover[i] != 0 && m.cover[i] != 255;
    }
    area *= (1156.0 / 1206) * (2510.0 / 2622);
    assert(fabs(sum - area) / area < 0.002);
    printf("  [PASS] panel edges, symmetry, area %.1f of %.1f; %ld black pixels, %ld edge pixels in %d rows\n", sum,
        area, full, part, m.h);

    /* BGRA: an edge pixel keeps 255 - cover of each channel, alpha kept; l10r the same in 10 bits */
    assert(fb_island_dim(0xffffffffu, 255 - 51, false) == 0xffcccccc);
    assert(fb_island_dim(0x80102030u, 0, false) == 0x80000000u);
    assert(fb_island_dim(0xffffffffu, 255, true) == 0xffffffffu);
    assert(fb_island_dim(0xffffffffu, 0, true) == 0xc0000000u);
    assert(fb_island_dim(0xffffffffu, 128, true) == (0xc0000000u | 514u << 20 | 514u << 10 | 514u));
    uint32_t *rows = (uint32_t *)malloc((size_t)m.h * 1156 * 4);
    for (int i = 0; i < m.h * 1156; i++) rows[i] = 0xffffffffu;
    for (int y = m.y0; y < m.y0 + m.h; y++) fb_island_row(&m, y, rows + (size_t)(y - m.y0) * 1156, false);
    for (int y = m.y0; y < m.y0 + m.h; y++)
        for (int x = 0; x < 1156; x++) {
            uint32_t keep = 255u - (uint32_t)cov(&m, x, y);
            assert(rows[(size_t)(y - m.y0) * 1156 + x] == (0xff000000u | keep << 16 | keep << 8 | keep));
        }
    /* a row outside the box is left alone */
    rows[0] = 0x12345678u;
    fb_island_row(&m, m.y0 + m.h, rows, false);
    fb_island_row(&m, m.y0 - 1, rows, false);
    assert(rows[0] == 0x12345678u);

    /* what the island rows of one frame cost here */
    struct timespec t0, t1;
    const int frames = 4000;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int f = 0; f < frames; f++) {
        for (int i = 0; i < m.h * 1156; i += 64) rows[i] = 0xffffffffu - (uint32_t)f;
        for (int y = m.y0; y < m.y0 + m.h; y++) fb_island_row(&m, y, rows + (size_t)(y - m.y0) * 1156, false);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double us = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / 1e3 / frames;
    printf("  [PASS] BGRA and l10r arithmetic; island rows of a frame %.1f us on this host (%d x %d box)\n", us, m.w,
        m.h);
    free(rows);
}

static void test_copy(void) {
    struct fb_island_mask m = build(1206, 2622);
    assert(m.x0 == 415 && m.y0 == 42 && m.w == 376 && m.h == 110);
    check_against_reference(&m, "dpu-scale copy");
    assert(cov(&m, 603, 42) == 255 && cov(&m, 603, 151) == 255 && cov(&m, 415, 97) >= 250);
    for (int y = m.y0; y < m.y0 + m.h; y++)
        for (int x = m.x0; x < m.x0 + m.w; x++) assert(cov(&m, x, y) == cov(&m, 1205 - x, y));
    printf("  [PASS] copy grid exact on the display's pixels and mirrored\n");
}
#else
static void test_hole(void) {
    struct fb_island_mask m = build(1156, 2510);
    check_against_reference(&m, "panel with a hole");
    assert(m.y0 >= FB_ISLAND_HOLE_TOP - 1 && m.y0 <= FB_ISLAND_HOLE_TOP && m.x0 == 397 && m.h > 106);
    assert(cov(&m, 578, 20) == 255 && cov(&m, 578, 41) == 255 && cov(&m, 540, 13) == 0);
    long sum = 0;
    for (int i = 0; i < m.w * m.h; i++) sum += m.cover[i];
    printf("  [PASS] a hole reaching above the island joins it (box from row %d, %ld of cover)\n", m.y0, sum);
}
#endif

int main(void) {
    test_geometry();
#ifndef HOLE_TEST
    test_panel();
    test_copy();
#else
    test_hole();
#endif
    printf("MiniFramebufferIsland header tests: PASS\n");
    return 0;
}
'''

FREESTANDING_TU = r'''
#include "MiniFramebufferIsland.h"
void island_use(struct fb_island_mask *m, uint8_t *store, uint32_t *row);
void island_use(struct fb_island_mask *m, uint8_t *store, uint32_t *row) {
    struct fb_island_shape s;
    int32_t x0, y0, w, h;
    if (fb_island_shape_for_display(1206, 2622, &s) && fb_island_box(&s, 1206, 2622, 1156, 2510, &x0, &y0, &w, &h)) {
        fb_island_build(m, &s, 1206, 2622, 1156, 2510, x0, y0, w, h, store);
        fb_island_row(m, y0, row, false);
        fb_island_row(m, y0, row, true);
    }
}
'''

DRIVER_MAIN = r'''
static uint64_t surface_hash(const MiniIOSurface *s) {
    uint64_t h = 0xcbf29ce484222325ull, w;
    for (size_t i = 0; i + 8 <= (size_t)s->info.height * s->info.bytesPerRow; i += 8) {
        memcpy(&w, s->buf + i, 8);
        h = (h ^ w) * 0x100000001b3ull;
    }
    return h;
}

int main(void) {
    const uint32_t W = 1206, H = 2622, PW = 1156, PH = 2510;
    IOMobileFramebuffer fb, ref;
    fb.fWidth = ref.fWidth = W;
    fb.fHeight = ref.fHeight = H;
    fb.fPanelWidth = ref.fPanelWidth = PW;
    fb.fPanelHeight = ref.fPanelHeight = PH;
    fb.fRowBytes = ref.fRowBytes = PW * 4;
    fb.fColumn = IONew(uint32_t, PW);
    fb.fColumnWeight = IONew(uint16_t, PW);
    ref.fColumn = IONew(uint32_t, PW);
    ref.fColumnWeight = IONew(uint16_t, PW);
    fb.islandMask(&fb.fIsland, PW, PH);
    ref.islandMask(&ref.fIsland, PW, PH);
    assert(fb.fIsland.x0 == 397 && fb.fIsland.y0 == 40 && fb.fIsland.w == 362 && fb.fIsland.h == 106);

    uint8_t *bufA = (uint8_t *)calloc(PH, fb.fRowBytes);
    uint8_t *bufB = (uint8_t *)calloc(PH, fb.fRowBytes);
    uint8_t *expected = (uint8_t *)calloc(PH, fb.fRowBytes);
    memset(bufA, 0xaa, (size_t)PH * fb.fRowBytes);
    flip.va[0] = bufA;
    flip.va[1] = bufB;
    flip.rows = PH;
    flip.shown = 0;
    flip.ready = true;
    flip.drew = false;
    flip.stale0 = 0;
    flip.stale1 = (int32_t)PH;
    flip.band0 = INT32_MAX;
    flip.band1 = INT32_MIN;

    MiniIOSurface surf;
    surf.info.width = W;
    surf.info.height = H;
    surf.info.bytesPerRow = W * 4;
    surf.info.pixelFormat = FOURCC('B', 'G', 'R', 'A');
    surf.buf = (uint8_t *)calloc(H, surf.info.bytesPerRow);
    int32_t full[4] = { 0, 0, (int32_t)W, (int32_t)H };
    const size_t middle = (size_t)93 * PW + 578, edge = (size_t)93 * PW + 397;

    auto compare = [&](const char *label) {
        const uint8_t *shown = flip.va[flip.shown];
        assert((((const uint32_t *)expected)[middle] & 0xffffffu) == 0);
        if (memcmp(shown, expected, (size_t)PH * fb.fRowBytes) != 0) {
            for (uint32_t y = 0; y < PH; y++)
                if (memcmp(shown + (size_t)y * fb.fRowBytes, expected + (size_t)y * fb.fRowBytes, fb.fRowBytes) != 0) {
                    fprintf(stderr, "MISMATCH at %s panel row %u\n", label, y);
                    exit(1);
                }
        }
    };
    auto step = [&](uint64_t dtMs, const char *label) {
        uint64_t before = surface_hash(&surf);
        gNowNs += dtMs * NSEC_PER_MSEC;
        fb.fBase = flip_target(fb.fBase);
        fb.fSingleLayer = true;
        fb.drawLayer(&surf, full, full);
        flip_present();
        assert(surface_hash(&surf) == before);
        compute_expected(&ref, &surf, full, full, expected);
        compare(label);
    };

    /* 1. one layer, double-buffered, only changed rows drawn: equal to a whole redraw masked once */
    fill_band(&surf, 0, H, 0xff224466u);
    step(16, "whole");
    fill_band(&surf, 2000, 2050, 0xff88aa22u);
    step(16, "rows-below-island");
    step(16, "unchanged");
    fill_band(&surf, 60, 70, 0xffcc5533u);
    step(16, "rows-in-island");
    fill_band(&surf, 30, 45, 0xff1199eeu);
    step(16, "rows-across-top-edge");
    step(16, "unchanged-2");
    for (int i = 0; i < 6; i++) {
        fill_band(&surf, 0, H, 0xff300000u + (uint32_t)i * 0x050505u);
        step(8, "whole-burst");
    }
    fill_band(&surf, 100, 140, 0xffeeddccu);
    step(30, "rows-in-island-after-burst");
    /* the reference itself: every pixel of the box is the frame without the island, dimmed once by its cover */
    uint8_t *plain = (uint8_t *)calloc(PH, fb.fRowBytes);
    struct fb_island_mask kept = ref.fIsland;
    ref.fIsland.h = 0;
    compute_expected(&ref, &surf, full, full, plain);
    ref.fIsland = kept;
    for (int32_t y = kept.y0; y < kept.y0 + kept.h; y++)
        for (int32_t x = kept.x0; x < kept.x0 + kept.w; x++) {
            uint32_t c = kept.cover[(size_t)(y - kept.y0) * kept.w + (x - kept.x0)];
            uint32_t p = ((const uint32_t *)plain)[(size_t)y * PW + x], q = ((const uint32_t *)expected)[(size_t)y * PW + x];
            assert(q == (c == 255 ? p & 0xff000000u : fb_island_dim(p, 255u - c, false)));
        }
    uint32_t e = ((const uint32_t *)expected)[edge];
    assert((e & 0xffffffu) != 0 && e != ((const uint32_t *)plain)[edge]);
    free(plain);
    printf("  [PASS] one layer: %s\n", "double-buffered changed rows equal a whole redraw with the island once");

    /* 2. several layers: drawRows() leaves the island, islandPanel() puts it on once, as one layer would */
    fill_band(&surf, 0, H, 0xff445566u);
    compute_expected(&ref, &surf, full, full, expected);
    gNowNs += 16 * NSEC_PER_MSEC;
    fb.fBase = flip_target(fb.fBase);
    fb.fSingleLayer = false;
    fb.fIslandFresh = false;
    fb.drawLayer(&surf, full, full);
    assert(fb.fIslandFresh);
    fb.islandPanel();
    assert(!fb.fIslandFresh);
    flip_present();
    compare("several-layers");
    int32_t lower[4] = { 0, 600, (int32_t)W, 1000 };
    fb.fBase = flip_target(fb.fBase);
    fb.drawLayer(&surf, full, lower);
    assert(!fb.fIslandFresh);
    flip_present();
    fb.fSingleLayer = true;
    fill_band(&surf, 0, H, 0xff102030u);
    step(16, "one-layer-after-several");
    step(16, "one-layer-after-several-2");
    printf("  [PASS] several layers: the island once, after the layers; a lower layer leaves it alone\n");

    /* 3. fb_dpu_scale: the copy gets the island in display pixels, the surface stays as it was */
    uint8_t *slot = (uint8_t *)calloc(H, W * 4);
    for (int pass = 0; pass < 2; pass++) {
        bool l10r = pass == 1;
        surf.info.pixelFormat = l10r ? FOURCC('l', '1', '0', 'r') : FOURCC('B', 'G', 'R', 'A');
        fill_band(&surf, 0, H, 0xc0446688u);
        uint64_t before = surface_hash(&surf);
        gMockDpuCapable = true;
        fb.fSingleLayer = true;
        fb.fBase = slot;
        fb.drawLayer(&surf, full, full);
        assert(gMockDpuActive && surface_hash(&surf) == before);
        assert(fb.fIslandCopy.x0 == 415 && fb.fIslandCopy.y0 == 42 && fb.fIslandCopy.w == 376 && fb.fIslandCopy.h == 110);
        for (uint32_t y = 0; y < H; y++) {
            for (uint32_t x = 0; x < W; x++) {
                uint32_t s = ((const uint32_t *)surf.buf)[(size_t)y * W + x], d = ((const uint32_t *)slot)[(size_t)y * W + x];
                int32_t gx = (int32_t)x - fb.fIslandCopy.x0, gy = (int32_t)y - fb.fIslandCopy.y0;
                uint32_t c = gx >= 0 && gy >= 0 && gx < fb.fIslandCopy.w && gy < fb.fIslandCopy.h ?
                    fb.fIslandCopy.cover[(size_t)gy * fb.fIslandCopy.w + gx] : 0;
                assert(d == (c == 255 ? s & (l10r ? 0xc0000000u : 0xff000000u) : fb_island_dim(s, 255u - c, l10r)));
            }
        }
        assert(((const uint32_t *)slot)[(size_t)97 * W + 603] == 0xc0000000u);
        flip_dpu_scale_fallback();
        gMockDpuCapable = false;
    }
    printf("  [PASS] fb_dpu_scale copy: island in display pixels, BGRA and l10r; surface unchanged\n");
    printf("MiniFramebufferIsland driver tests: PASS\n");
    return 0;
}
'''


def run(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def sample_at_source() -> str:
    text = ROWS_INC.read_text()
    m = re.search(r"static inline int64_t\nsample_at\(.*?\n}\n", text, re.S)
    assert m, "sample_at() not found in MiniFramebufferRows.inc"
    return m.group(0)


def header_case(td: Path, name: str, defines=()) -> subprocess.CompletedProcess:
    src = td / f"{name}.c"
    exe = td / name
    src.write_text(HEADER_HARNESS.replace("__SAMPLE_AT__", sample_at_source()))
    r = run(["clang", "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
             "-fno-omit-frame-pointer", f"-I{KERNEL}", *[f"-D{d}" for d in defines], str(src), "-o", str(exe)])
    if r.returncode != 0:
        return r
    return run([str(exe)], env={**os.environ, "ASAN_OPTIONS": "detect_leaks=0"})


def freestanding(td: Path) -> None:
    src = td / "freestanding.c"
    src.write_text(FREESTANDING_TU)
    for lang in (["-x", "c", "-std=c11"], ["-x", "c++", "-std=gnu++17", "-fno-exceptions", "-fno-rtti"]):
        r = run(["clang", "--target=arm64-apple-macos", "-ffreestanding", "-mgeneral-regs-only", "-O2", "-Wall",
                 "-Wextra", "-Werror", "-c", *lang, f"-I{KERNEL}", str(src), "-o", str(td / "freestanding.o")])
        if r.returncode != 0:
            sys.stderr.write(r.stderr)
            sys.exit(1)
    print("  [PASS] freestanding arm64, general registers only: C and C++")


def flip_rows_module():
    spec = importlib.util.spec_from_file_location("fb_flip_rows", Path(__file__).with_name("test-fb-flip-rows.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def driver_case(mod, rows_text: str) -> subprocess.CompletedProcess:
    harness = mod.FB_HARNESS.replace("int main(void) {", "__attribute__((unused)) static int flip_rows_main(void) {", 1)
    dpu_copy_text = mod.extract_dpu_copy_rows(mod.DPU_SCALE_INC.read_text())
    code = mod.render_fb_harness(harness, rows_text, dpu_copy_text) + DRIVER_MAIN
    with tempfile.TemporaryDirectory(prefix="fb-island-driver-") as tmp:
        td = Path(tmp)
        (td / "MiniFramebufferScale.h").write_text(mod.SCALE_H.read_text())
        (td / "MiniFramebufferIsland.h").write_text(ISLAND_H.read_text())
        (td / "MiniFramebufferMirror.h").write_text(mod.MIRROR_H.read_text())
        src = td / "test_island_driver.cpp"
        exe = td / "test_island_driver"
        src.write_text(code)
        r = run(["clang++", "-std=c++17", "-O2", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                 f"-I{td}", str(src), "-o", str(exe)])
        if r.returncode != 0:
            return r
        return run([str(exe)], env={**os.environ, "ASAN_OPTIONS": "detect_leaks=0"})


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="fb-island-") as tmp:
        td = Path(tmp)
        r = header_case(td, "island")
        sys.stdout.write(r.stdout)
        if r.returncode != 0:
            sys.stderr.write(r.stderr)
            return 1
        r = header_case(td, "island_hole", ("HOLE_TEST", "FB_ISLAND_HOLE_LEFT=538", "FB_ISLAND_HOLE_TOP=12",
                                            "FB_ISLAND_HOLE_RIGHT=618", "FB_ISLAND_HOLE_BOTTOM=92"))
        sys.stdout.write(r.stdout)
        if r.returncode != 0:
            sys.stderr.write(r.stderr)
            return 1
        freestanding(td)

    mod = flip_rows_module()
    rows_text = ROWS_INC.read_text()
    r = driver_case(mod, rows_text)
    sys.stdout.write(r.stdout)
    if r.returncode != 0:
        sys.stderr.write(r.stderr)
        return 1

    call = ("\t\t/* the frame is this one layer: the row is final, and black in the island (several: islandPanel()) */\n"
            "\t\tif (fSingleLayer) {\n\t\t\tfb_island_row(&fIsland, y, out, false);\n\t\t}\n")
    guard = call
    copy = "fb_island_row(&fIslandCopy, r,"
    mutations = {
        "drawRows() call dropped": rows_text.replace(call, ""),
        "one-layer guard dropped": rows_text.replace(guard, "\t\tfb_island_row(&fIsland, y, out, false);\n"),
        "copy mask dropped": rows_text.replace(copy, "(void)(&fIslandCopy, r,"),
    }
    for label, text in mutations.items():
        assert text != rows_text, f"mutation target missing: {label}"
        if driver_case(mod, text).returncode == 0:
            sys.stderr.write(f"ERROR: mutation '{label}' passed\n")
            return 1
        print(f"  mutation '{label}': caught")
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
