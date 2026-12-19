#!/usr/bin/env python3
"""Host ASan+UBSan test for the ANNIBALE_G31_TRACE env-gated RenderPass probe."""
import os
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
ENCODER_SRC = ROOT / "userland-driver" / "annibalemetal_g31_trace.inc"


def extract_g31_helpers() -> str:
    text = ENCODER_SRC.read_text()
    start = text.index("static unsigned\nrw_g31_trace_limit(void)")
    return text[start:]


HARNESS = r"""
#import <Foundation/Foundation.h>
#import <objc/message.h>
#include <mach/mach_time.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

enum {
    MTLLoadActionDontCare = 0,
    MTLLoadActionLoad = 1,
    MTLLoadActionClear = 2,
};

struct rwa_color_blend {
    unsigned blending_enabled;
    unsigned rgb_blend_operation, alpha_blend_operation;
    unsigned source_rgb_blend_factor, destination_rgb_blend_factor;
    unsigned source_alpha_blend_factor, destination_alpha_blend_factor;
    unsigned write_mask;
};

static char log_buf[16384];
static size_t log_len;
static unsigned log_lines;

static void
rw_print(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(log_buf + log_len, sizeof(log_buf) - log_len, fmt, ap);
    va_end(ap);
    if (n > 0) {
        size_t add = (size_t)n;
        if (log_len + add < sizeof(log_buf)) {
            log_len += add;
        }
        log_lines++;
    }
}

static uint32_t
ann_surface_id(void *sf)
{
    return (uint32_t)(uintptr_t)sf;
}

/* The same clock conversion the device build shares from annibalemetal_commandbuffer.inc:
 * the probe's us= field is microseconds of mach_absolute_time. */
static uint64_t
rw_now_us(void)
{
    static struct mach_timebase_info tb;

    if (tb.denom == 0) {
        mach_timebase_info(&tb);
    }
    return mach_absolute_time() * tb.numer / tb.denom / 1000;
}

@interface FakeTex : NSObject {
    unsigned _w, _h, _fmt;
    void *_sf;
}
- (instancetype)initWithW:(unsigned)w h:(unsigned)h fmt:(unsigned)fmt sf:(uint32_t)sf;
- (NSUInteger)width;
- (NSUInteger)height;
- (NSUInteger)pixelFormat;
- (void *)iosurface;
@end

@implementation FakeTex
- (instancetype)initWithW:(unsigned)w h:(unsigned)h fmt:(unsigned)fmt sf:(uint32_t)sf
{
    self = [super init];
    if (self) {
        _w = w; _h = h; _fmt = fmt;
        _sf = (void *)(uintptr_t)sf;
    }
    return self;
}
- (NSUInteger)width { return _w; }
- (NSUInteger)height { return _h; }
- (NSUInteger)pixelFormat { return _fmt; }
- (void *)iosurface { return _sf; }
@end

@interface AnnibaleMetalRenderPipeline : NSObject {
    struct rwa_color_blend _blend[8];
    NSString *_label;
    NSString *_fragmentName;
}
- (instancetype)initWithLabel:(NSString *)label fragmentName:(NSString *)frag blend:(struct rwa_color_blend)b;
- (const struct rwa_color_blend *)colorBlendAtIndex:(unsigned)index;
- (NSString *)label;
- (NSString *)fragmentFunctionName;
@end

@implementation AnnibaleMetalRenderPipeline
- (instancetype)initWithLabel:(NSString *)label fragmentName:(NSString *)frag blend:(struct rwa_color_blend)b
{
    self = [super init];
    if (self) {
        _label = [label retain];
        _fragmentName = [frag retain];
        for (unsigned i = 0; i < 8; i++) {
            _blend[i] = b;
        }
    }
    return self;
}
- (void)dealloc { [_label release]; [_fragmentName release]; [super dealloc]; }
- (const struct rwa_color_blend *)colorBlendAtIndex:(unsigned)index
{
    return index < 8 ? &_blend[index] : NULL;
}
- (NSString *)label { return _label; }
- (NSString *)fragmentFunctionName { return _fragmentName; }
@end

static const char *arm_file_path;
#define RW_G31_TRACE_ARM_FILE arm_file_path

__G31_HELPERS__

static void
check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\nlog:\n%s\n", msg, log_buf);
        exit(1);
    }
}

static void
clear_log(void)
{
    log_len = 0;
    log_lines = 0;
    log_buf[0] = '\0';
}

static void
force_arm_poll(void)
{
    __atomic_store_n(&rw_g31_arm_last_poll_us, 0, __ATOMIC_RELAXED);
}

static void
arm_now(void)
{
    FILE *f = fopen(arm_file_path, "w");
    check(f != NULL, "cannot create the arm file");
    check(fclose(f) == 0, "cannot close the arm file");
    force_arm_poll();
    check(rw_g31_trace_update_arm(), "arm file did not arm the probe");
}

static void
disarm_now(void)
{
    check(unlink(arm_file_path) == 0, "cannot remove the arm file");
    force_arm_poll();
    check(!rw_g31_trace_update_arm(), "removing the arm file did not disarm the probe");
}

int
main(int argc, char **argv)
{
    @autoreleasepool {
        const char *mode = argc > 1 ? argv[1] : "off";
        arm_file_path = argc > 2 ? argv[2] : "/tmp/metal-g31-trace-arm";
        unlink(arm_file_path);
        struct rwa_color_blend b = {
            .blending_enabled = 1,
            .rgb_blend_operation = 0,
            .alpha_blend_operation = 0,
            .source_rgb_blend_factor = 1,
            .destination_rgb_blend_factor = 5,
            .source_alpha_blend_factor = 1,
            .destination_alpha_blend_factor = 5,
            .write_mask = 0x7,
        };
        AnnibaleMetalRenderPipeline *pipe =
            [[AnnibaleMetalRenderPipeline alloc] initWithLabel:@"safari.grid" fragmentName:@"grid_frag" blend:b];
        AnnibaleMetalRenderPipeline *pipe_nolabel =
            [[AnnibaleMetalRenderPipeline alloc] initWithLabel:nil fragmentName:@"maps_label_frag" blend:b];
        FakeTex *a8_96 = [[FakeTex alloc] initWithW:96 h:96 fmt:1 sf:0];
        FakeTex *r8_96 = [[FakeTex alloc] initWithW:96 h:96 fmt:10 sf:0];
        FakeTex *surf_bgra = [[FakeTex alloc] initWithW:1206 h:2622 fmt:80 sf:42];
        FakeTex *big_fp16 = [[FakeTex alloc] initWithW:1206 h:2622 fmt:115 sf:0];
        FakeTex *big_bgra = [[FakeTex alloc] initWithW:512 h:512 fmt:80 sf:0];
        FakeTex *vtex_64 = [[FakeTex alloc] initWithW:64 h:64 fmt:80 sf:0];
        FakeTex *atlas32 = [[FakeTex alloc] initWithW:32 h:32 fmt:80 sf:0];

        if (strcmp(mode, "off") == 0) {
            check(rw_g31_trace_limit() == 0, "default off must return limit 0");
            id colors[1] = { a8_96 };
            uint8_t loads[1] = { MTLLoadActionClear };
            rw_g31_trace_draw(pipe, colors, 1, loads, NULL, 0, NULL, 0, NULL);
            check(log_lines == 0, "default off must emit 0 lines");
        } else if (strcmp(mode, "on") == 0) {
            check(rw_g31_trace_limit() == 256, "ANNIBALE_G31_TRACE=1 must default to 256");

            /* 1. Enabled but disarmed: the hook is installed, the arm file is absent, and even
             *    a perfect v2 hit records nothing. */
            id c1[1] = { a8_96 };
            uint8_t l1[1] = { MTLLoadActionClear };
            unsigned sc1[4] = { 0, 0, 96, 96 };
            rw_g31_trace_draw(pipe, c1, 1, l1, NULL, 0, NULL, 0, sc1);
            check(log_lines == 0, "enabled but disarmed must emit 0 lines");

            /* 2. Creating the arm file emits one marker with the mach timestamp; the marker is
             *    checked here and then removed from the line count so draw numbering stays clear. */
            arm_now();
            check(log_lines == 1, "arming must emit one marker");
            check(strstr(log_buf, "g31-trace-arm state=armed us=") != NULL,
                  "arm marker format mismatch");
            clear_log();

            /* 3. 96x96 A8Unorm target, Clear, mask=0x7, premul blend */
            rw_g31_trace_draw(pipe, c1, 1, l1, NULL, 0, NULL, 0, sc1);
            check(log_lines == 1, "96x96 A8Unorm target must log once armed");
            check(strstr(log_buf, "c0=96x96 fmt=1 sf=0 load=clear mask=0x7 blend=1 rgb=1/5/0 a=1/5/0 tex=none sc=0,0,96,96 pipe=safari.grid") != NULL,
                  "line 1 format mismatch");

            /* 4. BGRA8Unorm IOSurface target + 96x96 R8Unorm ftex */
            id c2[1] = { surf_bgra };
            uint8_t l2[1] = { MTLLoadActionLoad };
            id f2[1] = { r8_96 };
            rw_g31_trace_draw(pipe, c2, 1, l2, f2, 1, NULL, 0, NULL);
            check(log_lines == 2, "IOSurface BGRA + 96x96 R8 ftex must log");
            check(strstr(log_buf, "c0=1206x2622 fmt=80 sf=42 load=load") != NULL &&
                  strstr(log_buf, "tex=ftex[0]=96x96/fmt=10/sf=0 sc=none") != NULL,
                  "line 2 format mismatch");

            /* 5. Non-matching large non-IOSurface fp16 target + large 512x512 sf=0 ftex */
            id c3[1] = { big_fp16 };
            uint8_t l3[1] = { MTLLoadActionDontCare };
            id f3[1] = { big_bgra };
            rw_g31_trace_draw(pipe, c3, 1, l3, f3, 1, NULL, 0, NULL);
            check(log_lines == 2, "large non-IOSurface fp16 + large sf=0 ftex must not log");

            /* 6. Large non-IOSurface target + small 64x64 vtex */
            id v4[1] = { vtex_64 };
            rw_g31_trace_draw(pipe, c3, 1, l3, NULL, 0, v4, 1, NULL);
            check(log_lines == 3, "small vtex must trigger log");
            check(strstr(log_buf, "c0=1206x2622 fmt=115 sf=0 load=dontcare") != NULL &&
                  strstr(log_buf, "tex=vtex[0]=64x64/fmt=80/sf=0") != NULL,
                  "line 3 format mismatch");

            /* 7. Nil pipeline label falls back to fragmentFunctionName */
            rw_g31_trace_draw(pipe_nolabel, c1, 1, l1, NULL, 0, NULL, 0, sc1);
            check(log_lines == 4, "nil-label pipeline must log with fragmentFunctionName fallback");
            check(strstr(log_buf, "pipe=maps_label_frag") != NULL,
                  "line 4 fragmentFunctionName fallback mismatch");

            /* 8. A large IOSurface BGRA target alone still does not log: surface backing selects
             *    sampled textures, not every compositor attachment. */
            rw_g31_trace_draw(pipe, c2, 1, l2, NULL, 0, NULL, 0, NULL);
            check(log_lines == 4, "large IOSurface BGRA attachment alone must not log in v3");

            /* 9. An fmt=1 hit in a higher slot prints ahead of a small BGRA hit in a lower slot. */
            id f9[3] = { vtex_64, big_bgra, a8_96 };
            rw_g31_trace_draw(pipe, c3, 1, l3, f9, 3, NULL, 0, NULL);
            check(log_lines == 5, "small texture hits must log");
            check(strstr(log_buf, "tex=ftex[2]=96x96/fmt=1/sf=0,ftex[0]=64x64/fmt=80/sf=0 ") != NULL,
                  "line 5 fmt=1 must print ahead of the small BGRA hit");

            /* 10. More hits than the print cap count into the (+N) overflow. */
            id f10[4] = { vtex_64, a8_96, r8_96, vtex_64 };
            rw_g31_trace_draw(pipe, c1, 1, l1, f10, 4, NULL, 0, NULL);
            check(log_lines == 6, "four texture hits must log");
            check(strstr(log_buf, "tex=ftex[1]=96x96/fmt=1/sf=0,ftex[2]=96x96/fmt=10/sf=0(+2) ") != NULL,
                  "line 6 overflow count mismatch");

            /* 11. v3: a large IOSurface-backed sampled texture is a hit in its own right. */
            id f11[1] = { surf_bgra };
            rw_g31_trace_draw(pipe, c3, 1, l3, f11, 1, NULL, 0, NULL);
            check(log_lines == 7, "large IOSurface-backed ftex must log in v3");
            check(strstr(log_buf, "tex=ftex[0]=1206x2622/fmt=80/sf=42 ") != NULL,
                  "line 7 IOSurface texture hit mismatch");

            /* 12. v3: the IOSurface hit prints ahead of fmt=1 even when it sits in a higher slot. */
            id f12[3] = { a8_96, vtex_64, surf_bgra };
            rw_g31_trace_draw(pipe, c3, 1, l3, f12, 3, NULL, 0, NULL);
            check(log_lines == 8, "IOSurface and fmt=1 hits must log together");
            check(strstr(log_buf, "tex=ftex[2]=1206x2622/fmt=80/sf=42,ftex[0]=96x96/fmt=1/sf=0") != NULL,
                  "line 8 IOSurface priority mismatch");

            /* 13. v3: the measured 32x32 fmt=80 sf=0 CA mask atlas does not select a draw alone. */
            id f13[1] = { atlas32 };
            rw_g31_trace_draw(pipe, c3, 1, l3, f13, 1, NULL, 0, NULL);
            check(log_lines == 8, "32x32 sf=0 fmt=80 atlas alone must not select a draw");

            /* 14. The same atlas is still printed when an IOSurface hit selected the pass. */
            id f14[2] = { atlas32, surf_bgra };
            rw_g31_trace_draw(pipe, c3, 1, l3, f14, 2, NULL, 0, NULL);
            check(log_lines == 9, "IOSurface hit with the atlas must log");
            check(strstr(log_buf, "tex=ftex[1]=1206x2622/fmt=80/sf=42,ftex[0]=32x32/fmt=80/sf=0 ") != NULL,
                  "line 9 atlas secondary-hit mismatch");

            /* 15. Every draw line carries the mach microsecond timestamp after the serial. */
            check(strstr(log_buf, "g31-trace #0 us=") != NULL,
                  "line 1 misses the us= timestamp field");
        } else if (strcmp(mode, "cap2") == 0) {
            check(rw_g31_trace_limit() == 2, "ANNIBALE_G31_TRACE=2 must parse cap 2");
            id c[1] = { a8_96 };
            uint8_t l[1] = { MTLLoadActionClear };
            rw_g31_trace_draw(pipe, c, 1, l, NULL, 0, NULL, 0, NULL);
            check(log_lines == 0, "cap mode must start disarmed");
            arm_now();
            clear_log();
            for (int i = 0; i < 5; i++) {
                rw_g31_trace_draw(pipe, c, 1, l, NULL, 0, NULL, 0, NULL);
            }
            check(log_lines == 2, "cap 2 must stop after 2 lines");

            /* Removing the file disarms, reports the spent budget in the marker, and resets the
             * per-window budget. The printed serial stays process-global so extraction can merge
             * overlapping snapshots without collisions across arm windows. */
            disarm_now();
            check(log_lines == 3, "disarming must add one marker after the two draw lines");
            check(strstr(log_buf, "g31-trace-arm state=disarmed us=") != NULL &&
                  strstr(log_buf, "emitted=2") != NULL,
                  "disarm marker format mismatch");
            clear_log();
            arm_now();
            clear_log();
            rw_g31_trace_draw(pipe, c, 1, l, NULL, 0, NULL, 0, NULL);
            check(log_lines == 1, "rearmed window must accept a draw line");
            check(strstr(log_buf, "g31-trace #2 us=") != NULL,
                  "rearmed window must keep the process-global serial");
        } else if (strcmp(mode, "limit8192") == 0) {
            check(rw_g31_trace_limit() == 8192, "ANNIBALE_G31_TRACE=8192 must parse cap 8192");
        }

        [atlas32 release];
        [vtex_64 release];
        [big_bgra release];
        [big_fp16 release];
        [surf_bgra release];
        [r8_96 release];
        [a8_96 release];
        [pipe_nolabel release];
        [pipe release];
    }
    return 0;
}
"""


def main() -> int:
    code = HARNESS.replace("__G31_HELPERS__", extract_g31_helpers())
    with tempfile.TemporaryDirectory(prefix="metal-g31-trace-") as tmp:
        src = pathlib.Path(tmp) / "test.m"
        exe = pathlib.Path(tmp) / "test"
        arm = pathlib.Path(tmp) / "g31-arm"
        src.write_text(code)
        cmd = [
            "clang",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fsanitize=address,undefined",
            "-fno-objc-arc",
            "-framework",
            "Foundation",
            str(src),
            "-o",
            str(exe),
        ]
        subprocess.run(cmd, check=True)
        env_off = {k: v for k, v in os.environ.items() if k != "ANNIBALE_G31_TRACE"}
        subprocess.run([str(exe), "off", str(arm)], env=env_off, check=True)
        env_zero = dict(env_off, ANNIBALE_G31_TRACE="0")
        subprocess.run([str(exe), "off", str(arm)], env=env_zero, check=True)
        env_on = dict(env_off, ANNIBALE_G31_TRACE="1")
        subprocess.run([str(exe), "on", str(arm)], env=env_on, check=True)
        env_cap = dict(env_off, ANNIBALE_G31_TRACE="2")
        subprocess.run([str(exe), "cap2", str(arm)], env=env_cap, check=True)
        env_8192 = dict(env_off, ANNIBALE_G31_TRACE="8192")
        subprocess.run([str(exe), "limit8192", str(arm)], env=env_8192, check=True)
    print("test-metal-g31-trace: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
