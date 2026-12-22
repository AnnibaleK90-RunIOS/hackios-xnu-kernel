#!/usr/bin/env python3
"""Check production Metal recording and AIR resolve/rotation calls with host fixtures."""
import argparse
from pathlib import Path
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[2])
parser.add_argument('--air-source', type=Path, default=Path(__file__).resolve().parents[3] /
                    'hackios-xnu-userland/tools/mesa/air')
args = parser.parse_args()
k = args.source_root / 'tools/userland-driver'
b = (k / 'annibalemetal_blit.inc').read_text()
s = (k / 'annibalemetal_renderencoder_spi.inc').read_text()
r = (k / 'annibalemetal_renderencoder.inc').read_text()
blit = b[b.index('static void\nrw_record_resolve_blits('):].split('\n}', 1)[0] + '\n}\n'
end = s[s.index('- (void)endEncoding\n'):].split('\n}', 1)[0] + '\n}\n'
rot = r[r.index('- (void)recordRotatedColor:(id)texture load:(BOOL)load\n'):].split('\n}', 1)[0] + '\n}\n'
imported = r[r.index('- (void)recordImportedColorPass:'):].split('\n}', 1)[0] + '\n}\n'
clear = r[r.index('- (void)recordPassClear'):].split('\n}', 1)[0] + '\n}\n'
spi_helper = s[s.index('static id\nrw_resolve_view('):].split('\n}', 1)[0] + '\n}\n'
spi_methods = s[s.index('- (void)setColorResolveTexture:(id)texture\n'):
                s.index('/*\n * Served by construction')].rstrip()
air_clear = (args.air_source / 'air_metal_clear.inc').read_text()
resolve_helpers = air_clear[air_clear.index('static void\nresolve_blit('):
                           air_clear.index('/* Render-pass clears')]
main = r'''
static void run(bool viaResolve, bool rotates, bool accept, bool alias, bool absent, bool clearOnly) {
  unsigned n0 = destroyed;
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = accept; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  AnnibaleMetalTexture *from = [AnnibaleMetalTexture new];
  AnnibaleMetalTexture *to = alias ? [from retain] : [AnnibaleMetalTexture new];
  if (!alias) to->rotates = rotates;
  e->_colorCount = 1;
  e->_clears = clearOnly;
  e->_color[0] = absent ? nil : from;
  if (viaResolve) {
    e->_resolve[0] = [to retain];
    e->_resolveYInvertMask = 1;
  } else {
    e->_resolveTo[0] = [to retain];
  }
  [to release];
  rotates = rotates && !alias;
  [e endEncoding]; [e endEncoding];
  assert(e->_resolveTo[0] == nil);
  bool clearWork = clearOnly || (viaResolve && !absent && !alias);
  bool copyBlit = !viaResolve && !absent;
  bool rotateStore = rotates && !absent;
  NSUInteger want = !accept ? 0 : clearWork + copyBlit + rotateStore;
  assert([cb->jobs count] == want);
  if (want && clearWork) {
    AnnibaleMetalWork *first = cb->jobs[0];
    assert(first->copyKind == RW_COPY_CLEAR);
    if (viaResolve && !absent) {
      assert(first->resolve[0] == e->_resolve[0]);
      assert(first->resolveYInvertMask == 1);
    }
  }
  if (want && copyBlit) assert(((AnnibaleMetalWork *)cb->jobs[clearWork])->copyKind == RW_BLIT_TEXTURE);
  if (want && rotateStore) assert(((AnnibaleMetalWork *)[cb->jobs lastObject])->copyKind == RW_COPY_ROTATION_STORE);
  [e->_resolve[0] release]; [e release]; [from release]; [cb release];
  assert(destroyed - n0 == (alias ? 1 : 2));
}
static void imported_order(unsigned action, bool rotates, bool draws) {
  AnnibaleMetalCommandBuffer *cb = [AnnibaleMetalCommandBuffer new];
  cb->accept = true; cb->jobs = [NSMutableArray new];
  Enc *e = [Enc new]; e->_commandBuffer = cb;
  AnnibaleMetalTexture *color = [AnnibaleMetalTexture new]; color->rotates = rotates;
  e->_color[0] = color; e->_colorCount = 1; e->_loadAction[0] = action;
  e->_clears = (action == MTLLoadActionClear);
  assert([cb->jobs count] == 0);
  if (draws) {
    [e recordPassClearBeforeEnding:NO]; [e recordImportedColorPass:YES];
    AnnibaleMetalWork *draw = [AnnibaleMetalWork new]; draw->copyKind = FIXTURE_DRAW;
    [cb recordWork:draw]; [draw release];
  }
  [e endEncoding]; [e endEncoding];
  bool clear = action == MTLLoadActionClear;
  bool load = rotates && draws && action == MTLLoadActionLoad;
  bool store = rotates && (draws || clear);
  assert([cb->jobs count] == clear + load + draws + store);
  unsigned i = 0;
  if (clear || load) assert(((AnnibaleMetalWork *)cb->jobs[i++])->copyKind ==
                            (clear ? RW_COPY_CLEAR : RW_COPY_ROTATION_LOAD));
  if (draws) assert(((AnnibaleMetalWork *)cb->jobs[i++])->copyKind == FIXTURE_DRAW);
  if (store) assert(((AnnibaleMetalWork *)cb->jobs[i])->copyKind == RW_COPY_ROTATION_STORE);
  [e release]; [color release]; [cb release];
}
static void spi_contract(void) {
  AnnibaleMetalTexture *from = [AnnibaleMetalTexture new];
  AnnibaleMetalTexture *to = [AnnibaleMetalTexture new];
  from->samples = 4; to->samples = 1;
  Enc *e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [to retain];
  e->_resolveTo[0] = [to retain];
  e->_directResolveMask = 1;
  rw_one_sample_enabled = true;
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
  assert(e->_color[0] == from && e->_directResolveMask == 0);
  assert(e->_resolve[0] == to && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 1);
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:NO atIndex:0];
  assert(e->_resolve[0] == nil && e->_resolveTo[0] == to);
  assert(e->_resolveYInvertMask == 0);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_resolveTo[0] release]; [e->_attachment[0] release];
  [e release]; [from release]; [to release];

  from = [AnnibaleMetalTexture new]; to = [AnnibaleMetalTexture new];
  from->samples = 4; to->samples = 1;
  e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [from retain];
  rw_one_sample_enabled = false;
  [e setColorResolveTexture:to slice:0 depthPlane:0 level:0 yInvert:NO atIndex:0];
  assert(e->_resolve[0] == to && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 0);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_attachment[0] release]; [e release]; [from release]; [to release];

  from = [AnnibaleMetalTexture new]; to = [AnnibaleMetalTexture new];
  from->samples = 1; to->samples = 1;
  e = [Enc new];
  e->_attachment[0] = [from retain];
  e->_color[0] = [from retain];
  e->_resolve[0] = [to retain];
  e->_resolveYInvertMask = 1;
  [e setColorResolveTexture:nil slice:0 depthPlane:0 level:0 yInvert:YES atIndex:0];
  assert(e->_resolve[0] == nil && e->_resolveTo[0] == nil);
  assert(e->_resolveYInvertMask == 0 && e->_color[0] == from);
  [e->_color[0] release]; [e->_resolve[0] release];
  [e->_attachment[0] release]; [e release]; [from release]; [to release];
}
int main(void) { @autoreleasepool {
  for (int resolve=0; resolve<2; resolve++) for (int rotate=0; rotate<2; rotate++)
    for (int accept=0; accept<2; accept++) for (int alias=0; alias<2; alias++)
      for (int absent=0; absent<2; absent++) run(resolve, rotate, accept, alias, absent, false);
  run(true, true, true, false, false, true);
  run(false, true, true, false, false, true);
  for (unsigned action = MTLLoadActionDontCare; action <= MTLLoadActionClear; action++)
    for (int rotates = 0; rotates < 2; rotates++)
      for (int draws = 0; draws < 2; draws++) imported_order(action, rotates, draws);
  spi_contract();
} }
'''
pre = r'''
#import <Foundation/Foundation.h>
#include <assert.h>
#include <stdbool.h>
#define RW_ONCE(...) do { } while (0)
static bool rw_log_verbose;
static void rw_print(const char *fmt, ...) { (void)fmt; }
static bool rw_same_texture(id first, id second) { return first == second; }
enum { RW_BLIT_TEXTURE, RW_COPY_ROTATION_LOAD, RW_COPY_ROTATION_STORE, RW_COPY_CLEAR, RW_COPY_RGB2P_BEGIN, RW_COPY_RGB2P_END, FIXTURE_DRAW };
enum { MTLLoadActionDontCare, MTLLoadActionLoad, MTLLoadActionClear };
enum { MTLTextureType3D = 7 };
@protocol MTLTexture
- (NSUInteger)width;
- (NSUInteger)height;
- (NSUInteger)sampleCount;
- (NSUInteger)pixelFormat;
- (NSUInteger)textureType;
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices;
- (id)parentTexture;
@end
static unsigned destroyed;
@interface AnnibaleMetalTexture : NSObject<MTLTexture> { @public bool rotates; unsigned samples; } @end
@implementation AnnibaleMetalTexture
- (NSUInteger)width { return 80; }
- (NSUInteger)pixelFormat { return 80; }
- (NSUInteger)height { return 48; }
- (NSUInteger)sampleCount { return samples ? samples : 1; }
- (NSUInteger)textureType { return 2; }
- (id)newTextureViewWithPixelFormat:(NSUInteger)format textureType:(NSUInteger)type
                             levels:(NSRange)levels slices:(NSRange)slices {
  (void)format; (void)type; (void)levels; (void)slices; return nil;
}
- (id)parentTexture { return nil; }
- (void *)annibaleRotationStorage { return rotates ? self : NULL; }
- (void)dealloc { destroyed++; [super dealloc]; }
@end
@interface AnnibaleMetalWork : NSObject { @public
  unsigned copyKind, textureCount, copyLevels[2], copySlices[2], copySize[3];
  id textures[2], color[8], resolve[8], depth, stencil, depthStencilState;
  unsigned colorCount, discards; float clearColor[8][4], clearDepth;
  unsigned clearStencil; BOOL clears, clearsDepth, clearsStencil;
  unsigned resolveYInvertMask;
  bool retained;
}
@end
@implementation AnnibaleMetalWork
- (void)retainResources { retained = true; for (unsigned i=0;i<textureCount;i++) [textures[i] retain]; }
- (void)dealloc { if (retained) for (unsigned i=0;i<textureCount;i++) [textures[i] release]; [super dealloc]; }
@end
@interface AnnibaleMetalCommandBuffer : NSObject { @public NSMutableArray *jobs; bool accept; }
- (void)recordWork:(AnnibaleMetalWork *)w;
@end
@implementation AnnibaleMetalCommandBuffer
- (void)recordWork:(AnnibaleMetalWork *)w { if (accept) { [w retainResources]; [jobs addObject:w]; } }
- (void)dealloc { [jobs release]; [super dealloc]; }
@end
static bool rw_one_sample_enabled = true;
static bool rw_one_sample(void) { return rw_one_sample_enabled; }
@interface Base : NSObject
- (void)endEncoding;
@end
@implementation Base
- (void)endEncoding {}
@end
@interface Enc : Base { @public
  AnnibaleMetalCommandBuffer *_commandBuffer;
  unsigned _colorCount, _colorLevel[8], _colorSlice[8], _resolveLevel[8], _resolveSlice[8];
  id _attachment[8], _color[8], _resolve[8], _resolveTo[8], _depth, _stencil, _depthStencilState;
  unsigned _discards, _clearStencil; float _clearColor[8][4], _clearDepth;
  unsigned _loadAction[8], _directResolveMask, _resolveYInvertMask;
  BOOL _ended, _clears, _clearsDepth, _clearsStencil, _importedColorPassBegun;
}
- (void)setColorResolveTexture:(id)texture slice:(NSUInteger)slice
                     depthPlane:(NSUInteger)depthPlane level:(NSUInteger)level
                       yInvert:(BOOL)yInvert atIndex:(NSUInteger)index;
@end
'''
backend = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define RWA_LOCKED
#define DIV_ROUND_UP(n,d) (((n)+(d)-1)/(d))
#define say snprintf
enum { PIPE_BIND_SHADER_IMAGE=1, PIPE_IMAGE_ACCESS_READ=1, PIPE_IMAGE_ACCESS_WRITE=2,
       PIPE_BARRIER_FRAMEBUFFER=1, PIPE_BARRIER_IMAGE=2, PIPE_BARRIER_TEXTURE=4,
       MESA_SHADER_COMPUTE=1, PIPE_SHADER_IR_NIR=1, PIPE_MASK_RGBA=15, PIPE_TEX_FILTER_NEAREST=0,
       PIPE_FORMAT_B8G8R8A8_UNORM=1, PIPE_TEXTURE_2D=2, PIPE_BIND_RENDER_TARGET=4,
       PIPE_BIND_SAMPLER_VIEW=8, PIPE_USAGE_DEFAULT=1 };
struct pipe_resource {
    unsigned nr_samples, width0, height0, depth0, array_size, format, bind, target,
             last_level, usage;
};
struct box { int x,y,z,width,height,depth; };
struct end { struct pipe_resource *resource; unsigned level, format; struct box box; };
struct pipe_blit_info { struct end src,dst; unsigned mask, filter; };
struct pipe_image_view { struct pipe_resource *resource; unsigned format, access, shader_access; };
struct pipe_grid_info { unsigned work_dim, block[3], grid[3]; };
struct pipe_compute_state { unsigned ir_type; void *prog; };
struct pipe_context {
    void (*blit)(struct pipe_context *, const struct pipe_blit_info *);
    void (*memory_barrier)(struct pipe_context *, unsigned);
    void (*bind_compute_state)(struct pipe_context *, void *);
    void *(*create_compute_state)(struct pipe_context *, const struct pipe_compute_state *);
    void (*set_shader_images)(struct pipe_context *, unsigned, unsigned, unsigned, unsigned, const struct pipe_image_view *);
    void (*launch_grid)(struct pipe_context *, const struct pipe_grid_info *);
};
struct pipe_screen;
struct pipe_screen {
    struct pipe_resource *(*resource_create)(struct pipe_screen *, const struct pipe_resource *);
};
struct rwa_device {
    struct pipe_context *pipe;
    void *rotation_csos[2], *nir_options;
    struct pipe_screen *screen;
    bool software;
};
struct rwa_texture_shape { unsigned width, height, pixel_format; };
struct rwa_texture {
    struct rwa_device *device;
    struct pipe_resource *res;
    struct rwa_texture_shape shape;
    unsigned first_level, first_layer;
    bool imported;
};
struct rwa_draw {
    struct rwa_texture **color, **resolve;
    unsigned color_count, resolve_yinvert_mask;
};
typedef int nir_shader;
static int shaders[2];
static bool reject_compile, reading;
static char seq[64]; static unsigned used;
static void step(char c) { seq[used++] = c; seq[used] = 0; }
static void reset(void) { used=0; seq[0]=0; }
static nir_shader *rotation_shader(void *options, bool load) { (void)options; return &shaders[load]; }
static void finalize_for_gallium(nir_shader *s, void *screen, bool software) {
    (void)s; (void)screen; (void)software;
}
static unsigned texture_format(struct rwa_texture *t) { return t->shape.pixel_format; }
static bool texture_require_backing(struct rwa_texture *t, const char *kind, char *why, size_t n) {
    (void)kind; (void)why; (void)n; return t->res != NULL;
}
static void texture_written(struct rwa_texture *t) { assert(t->res); step('W'); }
static struct pipe_blit_info blits[4]; static unsigned blit_count;
static void blit(struct pipe_context *p, const struct pipe_blit_info *b) {
    (void)p; assert(blit_count < 4 && b->mask == PIPE_MASK_RGBA);
    blits[blit_count++] = *b;
    step('R');
}
struct pipe_resource stages[4]; static unsigned stage_count;
static struct pipe_resource *create_stage(struct pipe_screen *s, const struct pipe_resource *t) {
    (void)s; assert(stage_count < 4); stages[stage_count] = *t; stages[stage_count].nr_samples = 1;
    return &stages[stage_count++];
}
static void pipe_resource_reference(struct pipe_resource **dst, struct pipe_resource *src) {
    (void)src; assert(*dst != NULL); *dst = NULL;
}
static void barrier(struct pipe_context *p, unsigned mask) { (void)p; assert(mask==7); step('B'); }
static void bind(struct pipe_context *p, void *cso) {
    (void)p; if (cso) assert(cso == &shaders[reading]); step(cso ? 'S' : 's');
}
static void *create(struct pipe_context *p, const struct pipe_compute_state *s) {
    (void)p; assert(s->prog == &shaders[reading]); return reject_compile ? NULL : s->prog;
}
static void images(struct pipe_context *p, unsigned shader, unsigned start, unsigned n, unsigned unbind,
                   const struct pipe_image_view *v) {
    (void)p; assert(shader == MESA_SHADER_COMPUTE && start == 0);
    if (!v) { assert(!n && unbind == 2); step('i'); return; }
    assert(n == 2 && !unbind && v[0].resource->width0 == 19 && v[1].resource->width0 == 13);
    assert(v[0].access == (reading ? PIPE_IMAGE_ACCESS_WRITE : PIPE_IMAGE_ACCESS_READ));
    assert(v[1].access == (reading ? PIPE_IMAGE_ACCESS_READ : PIPE_IMAGE_ACCESS_WRITE));
    assert(v[0].access == v[0].shader_access && v[1].access == v[1].shader_access);
    step('I');
}
static void launch(struct pipe_context *p, const struct pipe_grid_info *g) {
    (void)p; assert(g->work_dim == 2 && g->block[0] == 8 && g->block[1] == 8 && g->block[2] == 1);
    assert(g->grid[0] == 2 && g->grid[1] == 3 && g->grid[2] == 1); step('D');
}
"""
backend_main = r"""
int main(void) {
    struct pipe_context p={blit,barrier,bind,create,images,launch};
    struct pipe_screen screen={create_stage};
    struct rwa_device d={.pipe=&p,.screen=&screen};
    struct pipe_resource ms={.nr_samples=4,.width0=19,.height0=13,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct pipe_resource ls={.nr_samples=1,.width0=19,.height0=13,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct pipe_resource ps={.nr_samples=1,.width0=13,.height0=19,.format=1,
                             .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
    struct rwa_texture_shape shape={19,13,1};
    struct rwa_texture multi={.device=&d,.res=&ms,.shape=shape};
    struct rwa_texture logical={.device=&d,.res=&ls,.shape=shape};
    struct rwa_texture physical={.device=&d,.res=&ps,.shape={13,19,1}};
    struct rwa_texture *src[]={&multi}, *alias_src[]={&logical}, *dst[]={&logical};
    struct rwa_draw draw={.color=src,.resolve=dst,.color_count=1}; char why[128];

    reset(); blit_count=0;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"WR"));
    assert(blit_count==1 && blits[0].src.resource==&ms && blits[0].dst.resource==&ls);
    assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);

    reset();
    assert(!rwa_texture_rotate(&logical,&physical,false,why,sizeof(why)) && !strcmp(seq,"BSIDBisW"));
    reset(); reading=true;
    assert(!rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) && !strcmp(seq,"BSIDBisW"));

    reset(); draw.resolve=NULL;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !used);
    reset(); draw.resolve=dst; ms.nr_samples=1;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !used);

    {
        /* A flipped colour store applies only to the attachment redirected through a
         * scratch; resolve yInvert is still decided per attachment. */
        struct pipe_resource ls2={.nr_samples=1,.width0=19,.height0=13,.format=1,
                                  .bind=PIPE_BIND_SHADER_IMAGE,.target=PIPE_TEXTURE_2D};
        struct rwa_texture logical2={.device=&d,.res=&ls2,.shape=shape};
        struct rwa_texture *src2[]={&multi,&logical}, *dst2[]={&logical,&logical2};
        struct rwa_draw draw2={.color=src2,.resolve=dst2,.color_count=2,
                               .resolve_yinvert_mask=3};
        reset(); blit_count=0; ms.nr_samples=4;
        assert(!resolve_color_attachments(&p,&draw2,1,why,sizeof(why)) && !strcmp(seq,"WRWR"));
        assert(blit_count==2);
        assert(blits[0].src.resource==&ms && blits[0].dst.resource==&ls);
        assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);
        assert(blits[1].src.resource==&ls && blits[1].dst.resource==&ls2);
        assert(blits[1].src.box.y==13 && blits[1].src.box.height==-13);
    }

    reset(); blit_count=0; draw.resolve_yinvert_mask=1;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"WR"));
    assert(blit_count==1 && blits[0].src.box.y==13 && blits[0].src.box.height==-13);

    reset(); blit_count=0; stage_count=0;
    draw.color=alias_src; draw.resolve=dst;
    assert(!resolve_color_attachments(&p,&draw,false,why,sizeof(why)) && !strcmp(seq,"RRW"));
    assert(blit_count==2 && blits[0].src.resource==&ls && blits[0].dst.resource==&stages[0]);
    assert(blits[0].src.box.y==0 && blits[0].src.box.height==13);
    assert(blits[1].src.resource==&stages[0] && blits[1].dst.resource==&ls);
    assert(blits[1].src.box.y==13 && blits[1].src.box.height==-13);

    reset(); blit_count=0; draw.color=src; draw.resolve=dst; ms.nr_samples=4;
    draw.resolve_yinvert_mask=0; logical.shape.width=20;
    assert(resolve_color_attachments(&p,&draw,false,why,sizeof(why)) == -1 && !used && !blit_count);
    logical.shape.width=19; ls.width0=20;
    assert(rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) == -1 && !used);
    ls.width0=19; d.rotation_csos[1]=NULL; reject_compile=true;
    assert(rwa_texture_rotate(&logical,&physical,true,why,sizeof(why)) == -1 && !used);
}
"""

def extract(path, marker):
    source = path.read_text()
    return source[source.index(marker):].split('\n}', 1)[0] + '\n}\n'


with tempfile.TemporaryDirectory() as d:
    c = Path(d) / 'test.m'
    c.write_text(pre + blit + '\n' + spi_helper + '\n@implementation Enc\n' + rot + imported +
                 clear + end + spi_methods + '\n@end\n' + main)
    exe = c.with_suffix('')
    subprocess.run(['clang', '-fno-objc-arc', '-fsanitize=address,undefined', '-framework', 'Foundation', str(c), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
    c = Path(d) / 'backend.c'
    c.write_text(backend + resolve_helpers +
                 extract(args.air_source / 'air_metal_copy.inc', 'int\nrwa_texture_rotate(') + backend_main)
    exe = c.with_suffix('')
    subprocess.run(['clang', '-fsanitize=address,undefined', str(c), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('PASS: 32 production resolve recording/lifetime combinations, clear-only resolve and load/clear/dont-care ordering')
print('PASS: SPI yInvert/copy transitions and AIR single-sample/alias resolve, rotation, staging and refusal controls')
