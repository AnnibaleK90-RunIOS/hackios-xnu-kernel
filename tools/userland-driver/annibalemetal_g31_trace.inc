/*
 * G31 env-gated RenderPass trace probe (ANNIBALE_G31_TRACE=1 or =<max_lines>, off by default).
 * Zero overhead when unset: rw_g31_trace_limit() caches the parsed cap on first call.
 *
 * v3, after the g31r4 round (out/rca-2026-12-01/g31-r4-analysis.md section 9):
 *
 * Enabling the environment variable installs the probe but does not start recording. Recording
 * starts when /var/tmp/g31-arm exists and stops when it disappears; the file is polled at most
 * once a second from encoder events. Both transitions write a g31-trace-arm marker with the same
 * mach microsecond clock as the draw lines, and disarming resets the per-window line budget.
 * The printed serial stays monotonic for the process so snapshot readers can deduplicate by
 * (process, serial) across windows. The parsed cap now accepts up to 8192 lines. There is no
 * static trace ring to scale: lines go straight to rw_print(), so the cap bounds output and
 * transport bytes rather than memory.
 *
 * IOSurface-backed sampled textures are hits of their own, and print ahead of fmt=1/10 and
 * dimension hits: a Safari overview thumbnail is a large IOSurface source and v2 could not see
 * it at all. The attachment rule is still deliberately narrower than v1's was -- a display-sized
 * IOSurface attachment alone would match nearly every compositor pass. Attachment or texture
 * below 160 in both dimensions, fmt=1 (A8Unorm), attachment fmt=10 (R8Unorm), and sampled-texture
 * IOSurface backing select a draw. The measured constant 32x32 fmt=80 sf=0 CoreAnimation mask
 * atlas is still printed when another hit selects the draw, but does not select one alone.
 *
 * The tex field reports up to two hits comma-separated in that priority order, then "(+N)" when
 * more slots hit than were printed. Two entries plus the fixed fields keep a line at about 200
 * characters; more entries would not.
 *
 * us= is microseconds of mach_absolute_time through rw_now_us(), the same clock the tl: lines
 * print, so a pass can be placed against the screenshot times and the rest of the log.
 */
#include <sys/stat.h>
static unsigned
rw_g31_trace_limit(void)
{
	static int limit = -1;

	if (__builtin_expect(limit < 0, 0)) {
		const char *val = getenv("ANNIBALE_G31_TRACE");
		if (val == NULL || val[0] == '\0' || strcmp(val, "0") == 0) {
			limit = 0;
		} else {
			long n = strtol(val, NULL, 10);
			limit = (n > 1 && n <= 8192) ? (int)n : 256;
		}
	}
	return (unsigned)limit;
}

#ifndef RW_G31_TRACE_ARM_FILE
#define RW_G31_TRACE_ARM_FILE "/var/tmp/g31-arm"
#endif
#ifndef RW_G31_TRACE_ARM_POLL_US
#define RW_G31_TRACE_ARM_POLL_US 1000000ull
#endif

static unsigned rw_g31_trace_emitted;   /* lines spent in this armed window */
static unsigned rw_g31_trace_serial;    /* printed serial: process-wide, never reset */
static unsigned rw_g31_trace_armed;
static uint64_t rw_g31_arm_last_poll_us;

static BOOL
rw_g31_arm_file_present(void)
{
	struct stat st;
	return stat(RW_G31_TRACE_ARM_FILE, &st) == 0;
}

/* One poller at a time: the timestamp is claimed before stat(), so concurrent encoder threads
 * cannot duplicate a transition marker. The stat itself is at most one a second no matter how
 * many draws pass, and a disarmed draw otherwise costs one clock read and two atomic loads. */
static BOOL
rw_g31_trace_update_arm(void)
{
	uint64_t now = rw_now_us();
	uint64_t last = __atomic_load_n(&rw_g31_arm_last_poll_us, __ATOMIC_RELAXED);
	if (now - last < RW_G31_TRACE_ARM_POLL_US) {
		return __atomic_load_n(&rw_g31_trace_armed, __ATOMIC_RELAXED) != 0;
	}
	if (!__atomic_compare_exchange_n(&rw_g31_arm_last_poll_us, &last, now, 0,
	                                 __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
		return __atomic_load_n(&rw_g31_trace_armed, __ATOMIC_RELAXED) != 0;
	}
	BOOL present = rw_g31_arm_file_present();
	unsigned expected = present ? 0u : 1u;
	if (!__atomic_compare_exchange_n(&rw_g31_trace_armed, &expected, present ? 1u : 0u, 0,
	                                 __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
		return present;
	}
	if (present) {
		__atomic_store_n(&rw_g31_trace_emitted, 0u, __ATOMIC_RELAXED);
		rw_print("g31-trace-arm state=armed us=%llu\n", (unsigned long long)now);
	} else {
		unsigned done = __atomic_load_n(&rw_g31_trace_emitted, __ATOMIC_RELAXED);
		rw_print("g31-trace-arm state=disarmed us=%llu emitted=%u\n",
		         (unsigned long long)now, done);
		__atomic_store_n(&rw_g31_trace_emitted, 0u, __ATOMIC_RELAXED);
	}
	return present;
}

static uint32_t
rw_g31_surface_id(id texture)
{
	if (texture == nil || ![texture respondsToSelector:sel_registerName("iosurface")]) {
		return 0;
	}
	void *sf = ((void *(*)(id, SEL))objc_msgSend)(texture, sel_registerName("iosurface"));
	return sf != NULL ? ann_surface_id(sf) : 0;
}

#define RW_G31_TEX_SMALL   1u
#define RW_G31_TEX_ALPHA   2u
#define RW_G31_TEX_SURFACE 4u

/* The attachment and sampled-texture rules share the small/format half. IOSurface backing is
 * checked only for a sampled texture: attachments of a compositor pass are IOSurfaces as a
 * matter of course, and letting that fact select the draw would reproduce v1's flood. */
static unsigned
rw_g31_tex_match_flags(id texture, BOOL is_attachment, unsigned *surface_id)
{
	*surface_id = 0;
	if (texture == nil) {
		return 0;
	}
	unsigned w = (unsigned)[texture width];
	unsigned h = (unsigned)[texture height];
	unsigned fmt = (unsigned)[texture pixelFormat];
	unsigned flags = 0;
	if (w > 0 && h > 0 && w < 160u && h < 160u) {
		flags |= RW_G31_TEX_SMALL;
	}
	if (fmt == 1u) {   /* MTLPixelFormatA8Unorm */
		flags |= RW_G31_TEX_ALPHA;
	}
	if (is_attachment && fmt == 10u) {   /* MTLPixelFormatR8Unorm */
		flags |= RW_G31_TEX_ALPHA;
	}
	if (!is_attachment) {
		*surface_id = rw_g31_surface_id(texture);
		if (*surface_id != 0) {
			flags |= RW_G31_TEX_SURFACE;
		}
	}
	return flags;
}

static BOOL
rw_g31_tex_matches(id texture, BOOL is_attachment)
{
	unsigned surface_id;
	return rw_g31_tex_match_flags(texture, is_attachment, &surface_id) != 0;
}

static const char *
rw_g31_load_name(uint8_t load_action)
{
	if (load_action == MTLLoadActionClear) {
		return "clear";
	}
	if (load_action == MTLLoadActionLoad) {
		return "load";
	}
	return "dontcare";
}

/* One matching texture slot. Hits are kept in priority classes so an IOSurface thumbnail
 * source prints before an A8/R8 coverage texture, which in turn prints before a dimension-only
 * hit; round g31r1 showed that the constant ftex[9] 32x32 BGRA mask atlas would otherwise hide
 * the interesting texture behind itself. That atlas is noise as a selector, but still deserves
 * printing when another hit selected the pass. */
struct rw_g31_tex_hit {
	const char *stage;
	unsigned idx;
	unsigned fmt;
	unsigned sf;
	unsigned w, h;
};

#define RW_G31_TEX_PRINT_CAP 2u  /* printed per line; more would push the line past 200 characters */
#define RW_G31_TEX_HIT_CAP RW_G31_TEX_PRINT_CAP   /* entries past the print cap only count into the overflow */

struct rw_g31_tex_hits {
	struct rw_g31_tex_hit surface[RW_G31_TEX_HIT_CAP];
	struct rw_g31_tex_hit alpha[RW_G31_TEX_HIT_CAP];
	struct rw_g31_tex_hit rest[RW_G31_TEX_HIT_CAP];
	unsigned nsurface, nalpha, nrest;
	unsigned total;
	unsigned selects;
};

static BOOL
rw_g31_tex_noise_hit(unsigned w, unsigned h, unsigned fmt, unsigned sf)
{
	return w == 32u && h == 32u && fmt == 80u && sf == 0;
}

static void
rw_g31_tex_note(struct rw_g31_tex_hit *list, unsigned *count, const struct rw_g31_tex_hit *hit)
{
	if (*count < RW_G31_TEX_HIT_CAP) {
		list[(*count)++] = *hit;
	}
}

static void
rw_g31_tex_scan(id const *textures, unsigned count, const char *stage,
                struct rw_g31_tex_hits *hits)
{
	for (unsigned i = 0; i < count; i++) {
		id tex = textures[i];
		unsigned sf = 0;
		unsigned flags = rw_g31_tex_match_flags(tex, NO, &sf);
		if (flags == 0) {
			continue;
		}
		hits->total++;
		struct rw_g31_tex_hit hit = {
			stage, i, (unsigned)[tex pixelFormat], sf,
			(unsigned)[tex width], (unsigned)[tex height]
		};
		if ((flags & RW_G31_TEX_SURFACE) != 0) {
			rw_g31_tex_note(hits->surface, &hits->nsurface, &hit);
			hits->selects++;
		} else if (hit.fmt == 1u || hit.fmt == 10u) {
			rw_g31_tex_note(hits->alpha, &hits->nalpha, &hit);
			hits->selects++;
		} else {
			rw_g31_tex_note(hits->rest, &hits->nrest, &hit);
			if (!rw_g31_tex_noise_hit(hit.w, hit.h, hit.fmt, hit.sf)) {
				hits->selects++;
			}
		}
	}
}

/* Appends one hit to the tex field, comma-separated after the first. Entries are at most about
 * 40 characters in the worst realistic case (4-digit dimensions, 3-digit format, 2-digit slot),
 * so two of them plus the overflow marker cannot fill the buffer; the length arithmetic is for
 * the day one does. */
static void
rw_g31_tex_entry(char *buf, size_t size, size_t *len, const struct rw_g31_tex_hit *hit, unsigned printed)
{
	if (*len >= size - 1) {
		return;
	}
	size_t space = size - *len;
	int n = snprintf(buf + *len, space, "%s%s[%u]=%ux%u/fmt=%u/sf=%u",
	                 printed != 0 ? "," : "", hit->stage, hit->idx,
	                 hit->w, hit->h, hit->fmt, hit->sf);
	if (n < 0) {
		return;
	}
	*len += (size_t)n < space ? (size_t)n : space - 1;
}

static void
rw_g31_trace_draw(AnnibaleMetalRenderPipeline *pipeline, id const *color, unsigned color_count,
                  const uint8_t *load_action, id const *ftex, unsigned ftex_count,
                  id const *vtex, unsigned vtex_count, const unsigned *scissor)
{
	unsigned limit = rw_g31_trace_limit();
	if (limit == 0 || !rw_g31_trace_update_arm() ||
	    __atomic_load_n(&rw_g31_trace_emitted, __ATOMIC_RELAXED) >= limit) {
		return;
	}
	int att_idx = -1;
	BOOL matched = NO;
	for (unsigned i = 0; i < color_count && i < 8u; i++) {
		if (color[i] == nil) {
			continue;
		}
		if (att_idx < 0) {
			att_idx = (int)i;
		}
		if (rw_g31_tex_matches(color[i], YES)) {
			att_idx = (int)i;
			matched = YES;
			break;
		}
	}
	struct rw_g31_tex_hits hits;
	memset(&hits, 0, sizeof(hits));
	rw_g31_tex_scan(ftex, ftex_count, "ftex", &hits);
	rw_g31_tex_scan(vtex, vtex_count, "vtex", &hits);
	if (hits.selects > 0) {
		matched = YES;
	}
	if (!matched || att_idx < 0) {
		return;
	}
	unsigned used = __atomic_fetch_add(&rw_g31_trace_emitted, 1u, __ATOMIC_RELAXED);
	if (used >= limit) {
		return;
	}
	unsigned seq = __atomic_fetch_add(&rw_g31_trace_serial, 1u, __ATOMIC_RELAXED);
	id target = color[att_idx];
	const struct rwa_color_blend *b = pipeline != nil ?
	    [pipeline colorBlendAtIndex:(unsigned)att_idx] : NULL;
	NSString *label = pipeline != nil ? [pipeline label] : nil;
	if ((label == nil || [label length] == 0) && pipeline != nil &&
	    [pipeline respondsToSelector:@selector(fragmentFunctionName)]) {
		label = [pipeline fragmentFunctionName];
	}
	const char *pipe_name = (label != nil && [label length] > 0) ? [label UTF8String] : "(none)";
	char tex_buf[96];
	size_t tex_len = 0;
	unsigned printed = 0;
	tex_buf[0] = '\0';
	for (unsigned cls = 0; cls < 3u; cls++) {
		const struct rw_g31_tex_hit *list =
		    cls == 0 ? hits.surface : cls == 1 ? hits.alpha : hits.rest;
		unsigned count = cls == 0 ? hits.nsurface : cls == 1 ? hits.nalpha : hits.nrest;
		for (unsigned k = 0; k < count && printed < RW_G31_TEX_PRINT_CAP; k++) {
			rw_g31_tex_entry(tex_buf, sizeof(tex_buf), &tex_len, &list[k], printed);
			printed++;
		}
	}
	if (hits.total > printed) {
		size_t space = sizeof(tex_buf) - tex_len;
		int n = snprintf(tex_buf + tex_len, space, "(+%u)", hits.total - printed);
		if (n > 0) {
			tex_len += (size_t)n < space ? (size_t)n : space - 1;
		}
	}
	if (printed == 0) {
		snprintf(tex_buf, sizeof(tex_buf), "none");
	}
	char sc_buf[64];
	if (scissor != NULL) {
		snprintf(sc_buf, sizeof(sc_buf), "%u,%u,%u,%u",
		         scissor[0], scissor[1], scissor[2], scissor[3]);
	} else {
		snprintf(sc_buf, sizeof(sc_buf), "none");
	}
	rw_print("g31-trace #%u us=%llu c%d=%ux%u fmt=%u sf=%u load=%s mask=%#x blend=%u "
	         "rgb=%u/%u/%u a=%u/%u/%u tex=%s sc=%s pipe=%s\n",
	         seq, (unsigned long long)rw_now_us(),
	         att_idx, (unsigned)[target width], (unsigned)[target height],
	         (unsigned)[target pixelFormat], rw_g31_surface_id(target),
	         rw_g31_load_name(load_action[att_idx]),
	         b != NULL ? b->write_mask : 0xfu,
	         b != NULL ? b->blending_enabled : 0u,
	         b != NULL ? b->source_rgb_blend_factor : 1u,
	         b != NULL ? b->destination_rgb_blend_factor : 0u,
	         b != NULL ? b->rgb_blend_operation : 0u,
	         b != NULL ? b->source_alpha_blend_factor : 1u,
	         b != NULL ? b->destination_alpha_blend_factor : 0u,
	         b != NULL ? b->alpha_blend_operation : 0u,
	         tex_buf, sc_buf, pipe_name != NULL ? pipe_name : "(none)");
}

