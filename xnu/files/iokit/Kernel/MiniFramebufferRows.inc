/*
 * The rows of a frame on the panel: where a panel pixel samples the surface, the scaling of a band
 * of rows (drawRows) shared out between fb_threads processors (helperMain), and which rows a frame
 * has to draw at all (dirtyBand). Included by MiniIOMobileFramebuffer.cpp.
 */

/*
 * Where the middle of the `i`th of `out` pixels falls among `in` of them, in 256ths of a pixel,
 * kept within the first and the last.
 */
static inline int64_t
sample_at(int64_t i, int64_t in, int64_t out)
{
	int64_t at = ((2 * i + 1) * in - out) * 128 / out;

	return at < 0 ? 0 : at > (in - 1) * 256 ? (in - 1) * 256 : at;
}

/*
 * The rows of one layer, from `y0` to `y1` (panel rows), as drawLayer() has worked them out:
 * scaling a whole frame takes one processor some 9 ms, so with boot-arg fb_threads=N it is shared
 * out between N of them, each with rows of its own and a row of blending of its own.
 */
/* 'l10r' (BGR10A2Unorm): B[9:0] G[19:10] R[29:20] A[31:30] -> BGRA8888 for 8-bit panel scanout. */
static inline uint32_t
l10r_to_bgra(uint32_t p)
{
	uint32_t b = ((p & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t g = (((p >> 10) & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t r = (((p >> 20) & 0x3ffu) * 255u + 511u) / 1023u;
	uint32_t a = ((p >> 30) & 0x3u) * 85u;

	return b | (g << 8) | (r << 16) | (a << 24);
}

struct RowJob {
	uint8_t *       dstBase;
	const uint8_t * pixels;
	uint32_t        stride, copyStride;
	uint32_t        pixelFormat;
	int32_t         sx, sy, sw, sh, px0, py0, px1, py1, cx0, cx1;
	int32_t         by0, by1;       /* the panel rows this frame draws (dirtyBand), within py0..py1 */
	uint32_t        bufferSeq;      /* fRowSeq when the target panel buffer was last updated */
	uint32_t        drawWork;       /* upper bound on rows needing pixel work in drawRows() */
	bool            filter, unscaled, allDirty, hashPhase, hashKnown, dpuScaleCopy, dpuScaleWhole;
	int32_t         hashFirst[8], hashLast[8], hashCount[8];
	uint64_t        shareTime[8], topTime;  /* (fb_src_tl) each share's drawing, the presenter's rows to the island's bottom */
	uint32_t        shareCpu[8], topRows;
};

/*
 * (fb_src_tl) The clock of the processor this runs on, in MHz: a chain of dependent adds, one a
 * cycle, timed. Some ten microseconds; 0 where it cannot tell.
 */
static uint32_t
fb_clock_mhz(void)
{
#if defined(__aarch64__)
	uint64_t x = 0, began = mach_absolute_time(), ns;

	for (unsigned i = 0; i < 2048; i++) {
		__asm__ volatile ("add %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\t"
		    "add %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\t"
		    "add %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\t"
		    "add %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1\n\tadd %0, %0, #1" : "+r" (x));
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	return ns != 0 ? (uint32_t) (2048ULL * 16 * 1000 / ns) : 0;
#else
	return 0;
#endif
}

/*
 * The panel's buffers are write-combined: a read of one waits for the writes before it to drain
 * and then goes to memory, about a microsecond a pixel. The island's mask darkens what is under it,
 * so a row of the island is made in `islandRow` (a panel row of ordinary memory, this drawer's own),
 * masked there and copied out once. Without one it is masked where it lies, as it was: 362x106
 * pixels read back cost 20 to 30 ms a frame whenever those rows changed (g37f).
 */
static inline void
fb_draw_span(const uint32_t * from, uint32_t * __restrict dst, const uint32_t * column,
    const uint16_t * weight, int32_t x0, int32_t x1, uint32_t sw, bool filter, bool is_l10r)
{
	if (x1 <= x0) {
		return;
	}
	if (filter && !is_l10r) {
		scaleRow(from, dst, column + x0, weight + x0, (uint32_t) (x1 - x0), sw);
	} else if (is_l10r) {
		for (int32_t x = x0; x < x1; x++) {
			dst[x - x0] = l10r_to_bgra(from[column[x]]);
		}
	} else {
		for (int32_t x = x0; x < x1; x++) {
			dst[x - x0] = from[column[x]];
		}
	}
}

void
IOMobileFramebuffer::drawRows(const RowJob * job, int32_t y0, int32_t y1, uint32_t * blendRow, uint32_t * islandRow)
{
	const uint8_t * pixels = job->pixels;
	uint32_t stride = job->stride;
	int32_t sx = job->sx, sy = job->sy, sw = job->sw, sh = job->sh;
	int32_t px0 = job->px0, py0 = job->py0, px1 = job->px1, py1 = job->py1, cx0 = job->cx0, cx1 = job->cx1;
	bool filter = job->filter;
	bool is_l10r = job->pixelFormat == FOURCC('l', '1', '0', 'r');
	struct fb_pixel_mirror * mirror = overlayMirror();

	for (int32_t y = y0; y < y1; y++) {
		const uint32_t * from;
		uint32_t * to, * out;

		if (y < 0 || (uint32_t) y >= fPanelHeight) {
			continue;
		}
		to = (uint32_t *) (fBase + (size_t) y * fRowBytes);
		bool island_row = fSingleLayer && (uint32_t) (y - fIsland.y0) < (uint32_t) fIsland.h;
		bool overlay_row = mirror != NULL && (uint32_t) (y - mirror->y0) < mirror->height;
		out = islandRow != NULL && island_row ? islandRow : to;
		if (job->unscaled) {
			int32_t r = y - py0;

			if (!job->allDirty && fRowChanged != NULL && (uint32_t) r < (uint32_t) sh &&
			    fRowChanged[r] <= job->bufferSeq) {
				continue;
			}
			/* not scaled at all */
			const uint32_t * srcRow = (const uint32_t *) (pixels + (size_t) (sy + r) * stride) + sx;
			if (is_l10r) {
				if (out == to && overlay_row) {
					int32_t mx0 = px0 > mirror->x0 ? px0 : mirror->x0;
					int32_t mx1 = px0 + sw < mirror->x0 + (int32_t) mirror->width ?
					    px0 + sw : mirror->x0 + (int32_t) mirror->width;
					uint32_t * mrow = mirror->pixels + (uint32_t) (y - mirror->y0) * mirror->width;

					for (int32_t x = 0; x < sw; x++) {
						uint32_t px = l10r_to_bgra(srcRow[x]);
						int32_t dx = px0 + x;

						to[dx] = px;
						if (dx >= mx0 && dx < mx1) {
							mrow[dx - mirror->x0] = px;
						}
					}
				} else {
					for (int32_t x = 0; x < sw; x++) {
						out[px0 + x] = l10r_to_bgra(srcRow[x]);
					}
				}
			} else {
				memcpy(out + px0, srcRow, (size_t) sw * 4);
				if (out == to && overlay_row) {
					fb_pixel_mirror_row(mirror, y, srcRow, px0, (uint32_t) sw);
				}
			}
			if (fSingleLayer) {
				fb_island_row(&fIsland, y, out, false);
			}
			if (out != to) {
				if (overlay_row) {
					fb_pixel_mirror_row(mirror, y, out + px0, px0, (uint32_t) sw);
				}
				memcpy(to + px0, out + px0, (size_t) sw * 4);
			}
			continue;
		}
		if (filter && !is_l10r) {
			int64_t at = sample_at(y - py0, sh, py1 - py0);
			uint32_t row = (uint32_t) (at >> 8), weight = (uint32_t) (at & 255);
			uint32_t r0 = row > 0 ? row - 1 : 0;
			uint32_t r1 = row + 1 < (uint32_t) sh ? row + 1 : row;
			const uint32_t * upper;

			if (!job->allDirty && fRowChanged != NULL &&
			    fRowChanged[r0] <= job->bufferSeq && fRowChanged[row] <= job->bufferSeq &&
			    fRowChanged[r1] <= job->bufferSeq) {
				continue;
			}
			upper = (const uint32_t *) (pixels + (size_t) (sy + row) * stride) + sx;

			if (weight == 0 || row + 1 >= (uint32_t) sh) {
				from = upper;
			} else {
				const uint32_t * lower = (const uint32_t *) (pixels + (size_t) (sy + row + 1) * stride) + sx;
				uint32_t first = fColumn[cx0], last = fColumn[cx1 - 1] + 1 < (uint32_t) sw ? fColumn[cx1 - 1] + 1 : fColumn[cx1 - 1];

				mixRows(upper, lower, blendRow, first, last, weight);
				from = blendRow;
			}
		} else {
			uint32_t row = (uint32_t) ((int64_t) (y - py0) * sh / (py1 - py0));

			if (!job->allDirty && fRowChanged != NULL && row < (uint32_t) sh &&
			    fRowChanged[row] <= job->bufferSeq) {
				continue;
			}
			from = (const uint32_t *) (pixels + (size_t) (sy + row) * stride) + (filter ? sx : 0);
		}
		if (fDiff) {
			for (int32_t x = cx0; x < cx1; x++) {
				uint32_t value = is_l10r ? l10r_to_bgra(from[fColumn[x]]) :
				    (filter ? blend(from[fColumn[x]], from[fColumn[x] + (fColumnWeight[x] != 0)], fColumnWeight[x]) :
				    from[fColumn[x]]);

				if (to[x] != value) {
					fDiffPixels++;
					fDiffLeft = (uint32_t) x < fDiffLeft ? (uint32_t) x : fDiffLeft;
					fDiffRight = (uint32_t) x > fDiffRight ? (uint32_t) x : fDiffRight;
					fDiffTop = (uint32_t) y < fDiffTop ? (uint32_t) y : fDiffTop;
					fDiffBottom = (uint32_t) y > fDiffBottom ? (uint32_t) y : fDiffBottom;
				}
			}
		}
		if (out == to && overlay_row) {
			int32_t mx0 = cx0 > mirror->x0 ? cx0 : mirror->x0;
			int32_t mx1 = cx1 < mirror->x0 + (int32_t) mirror->width ?
			    cx1 : mirror->x0 + (int32_t) mirror->width;

			if (mx0 < mx1) {
				uint32_t * mrow = mirror->pixels + (uint32_t) (y - mirror->y0) * mirror->width +
				    (uint32_t) (mx0 - mirror->x0);

				fb_draw_span(from, to + cx0, fColumn, fColumnWeight, cx0, mx0, (uint32_t) sw, filter, is_l10r);
				fb_draw_span(from, mrow, fColumn, fColumnWeight, mx0, mx1, (uint32_t) sw, filter, is_l10r);
				memcpy(to + mx0, mrow, (size_t) (mx1 - mx0) * 4);
				fb_draw_span(from, to + mx1, fColumn, fColumnWeight, mx1, cx1, (uint32_t) sw, filter, is_l10r);
			} else {
				fb_draw_span(from, to + cx0, fColumn, fColumnWeight, cx0, cx1, (uint32_t) sw, filter, is_l10r);
			}
		} else {
			fb_draw_span(from, out + cx0, fColumn, fColumnWeight, cx0, cx1, (uint32_t) sw, filter, is_l10r);
		}
		/* the frame is this one layer: the row is final, and black in the island (several: islandPanel()) */
		if (fSingleLayer) {
			fb_island_row(&fIsland, y, out, false);
		}
		if (out != to) {
			if (overlay_row) {
				fb_pixel_mirror_row(mirror, y, out + cx0, cx0, (uint32_t) (cx1 - cx0));
			}
			memcpy(to + cx0, out + cx0, (size_t) (cx1 - cx0) * 4);
		}
	}
}

/*
 * The resting island (MiniFramebufferIsland.h) made for a grid of gw x gh over the display, once a
 * geometry: fIsland at start() for the panel, fIslandCopy for the copy that fb_dpu_scale=1 gives the
 * display controller to scale. No island on this display, or no memory: an empty mask (h = 0).
 */
void
IOMobileFramebuffer::islandMask(struct fb_island_mask * m, uint32_t gw, uint32_t gh)
{
	struct fb_island_shape shape;
	int32_t x0, y0, w, h;

	if (m->gw == gw && m->gh == gh) {
		return;
	}
	if (m->cover != NULL) {
		uint64_t * store = (uint64_t *) (void *) m->cover;

		IODelete(store, uint64_t, (fb_island_bytes(m->w, m->h) + 7) / 8);
	}
	bzero(m, sizeof(*m));
	m->gw = gw;
	m->gh = gh;
	if (!fb_island_shape_for_display(fWidth, fHeight, &shape) || !fb_island_box(&shape, fWidth, fHeight, gw, gh, &x0, &y0, &w, &h)) {
		return;
	}
	uint64_t * store = IONew(uint64_t, (fb_island_bytes(w, h) + 7) / 8);

	if (store != NULL) {
		fb_island_build(m, &shape, fWidth, fHeight, gw, gh, x0, y0, w, h, (uint8_t *) (void *) store);
	}
}

/* A panel rectangle that holds the whole island: drawn there, the island's rows are new this frame. */
bool
IOMobileFramebuffer::islandCovers(int32_t x0, int32_t y0, int32_t x1, int32_t y1)
{
	return fIsland.h != 0 && x0 <= fIsland.x0 && x1 >= fIsland.x0 + fIsland.w && y0 <= fIsland.y0 &&
	       y1 >= fIsland.y0 + fIsland.h;
}

/*
 * The island onto the frame in the panel's buffer, all of it, after a frame of several layers (or a
 * YUV one) whose bottom layer drew all its rows (fIslandFresh): drawRows() leaves such frames alone,
 * the layers above still to come.
 */
void
IOMobileFramebuffer::islandPanel(void)
{
	for (int32_t y = fIsland.y0; y < fIsland.y0 + fIsland.h; y++) {
		fb_island_row(&fIsland, y, (uint32_t *) (void *) (fBase + (size_t) y * fRowBytes), false);
	}
	fIslandFresh = false;
}

/* A scanout slot can lag by more than one frame; include every row changed since its last copy. */
void
IOMobileFramebuffer::copyDpuRows(const RowJob * job, int32_t y, int32_t end)
{
	while (y < end) {
		while (y < end && !job->allDirty && fRowChanged[y] <= job->bufferSeq) {
			y++;
		}
		int32_t first = y;
		if (job->allDirty) {
			y = end;
		} else {
			while (y < end && fRowChanged[y] > job->bufferSeq) {
				y++;
			}
		}
		dpu_scale_copy_rows(job->dstBase, job->pixels, job->stride, job->copyStride,
		    job->sx, job->sy, first, y, job->dpuScaleWhole);
		/* Partial coverage at the island edge must be applied only to freshly copied pixels. */
		int32_t r = first > fIslandCopy.y0 ? first : fIslandCopy.y0;
		for (; r < y && r < fIslandCopy.y0 + fIslandCopy.h; r++) {
			fb_island_row(&fIslandCopy, r, (uint32_t *) (void *) (job->dstBase + (size_t) r * job->copyStride),
			    job->pixelFormat == FOURCC('l', '1', '0', 'r'));
		}
	}
}

/* A helper of the scaling (fb_threads): waits for rows to do, does them, says so. */
void
IOMobileFramebuffer::helperMain(void * self, wait_result_t result __unused)
{
	IOMobileFramebuffer * fb = (IOMobileFramebuffer *) self;
	unsigned index;
	uint64_t done = 0;

	IOLockLock(fb->fHelperLock);
	index = fb->fHelpersStarted++;
	IOLockUnlock(fb->fHelperLock);
	for (;;) {
		const RowJob * job;
		int32_t rows, y0, y1;
		uint32_t * blend;

		IOLockLock(fb->fHelperLock);
		while (fb->fHelperGeneration == done) {
			IOLockSleep(fb->fHelperLock, &fb->fHelperGeneration, THREAD_UNINT);
		}
		done = fb->fHelperGeneration;
		job = fb->fHelperJob;
		IOLockUnlock(fb->fHelperLock);
		/* share index + 1 of fThreads (the presenter takes share 0) */
		if (job->hashPhase) {
			fb->hashRows((RowJob *) job, index + 1, fb->fThreads);
		} else {
			uint64_t began = mach_absolute_time();

			rows = job->by1 - job->by0;
			y0 = job->by0 + (int32_t) ((int64_t) rows * (index + 1) / fb->fThreads);
			y1 = job->by0 + (int32_t) ((int64_t) rows * (index + 2) / fb->fThreads);
			if (job->dpuScaleCopy) {
				fb->copyDpuRows(job, y0, y1);
			} else {
				blend = fb->fHelperBlend[index];
				fb->drawRows(job, y0, y1, blend, fb->fIslandRow[index + 1]);
			}
			((RowJob *) job)->shareTime[index + 1] = mach_absolute_time() - began;
			((RowJob *) job)->shareCpu[index + 1] = (uint32_t) cpu_number();
		}
		IOLockLock(fb->fHelperLock);
		fb->fHelpersBusy--;
		if (fb->fHelpersBusy == 0) {
			IOLockWakeup(fb->fHelperLock, &fb->fHelpersBusy, true);
		}
		IOLockUnlock(fb->fHelperLock);
	}
}


/*
 * Boot-arg fb_rows=0 draws every frame whole. By default a frame that is one surface on the whole
 * panel draws only the panel rows whose source rows changed since the frame before: every source
 * row is hashed (reading the surface costs a fraction of scaling it), and a frame whose rows all
 * match draws nothing. The home screen sends ten frames a second while it sits still and each one
 * cost a whole scaling, 5 to 11 ms of two processors (kernel-12377-cmd37-bo13). False: nothing to
 * draw; otherwise the band is in job->by0..by1.
 *
 * An animation of the whole picture changes every row, and hashing them costs the presenter alone
 * up to 1.6 ms a frame before the scaling can start (kernel-12377-rate6-sk1: a window in which 489
 * of 567 frames changed nothing took 1623 us a frame in the driver). So after two frames in
 * a row that changed nine tenths of the rows or more, each less than ROWS_SOON_NS after the one
 * before, the next ROWS_UNHASHED frames are drawn whole unhashed; then one is hashed to know the
 * rows again (it draws whole, the hashes being old) and one to see whether the frames still change
 * whole. A pause of ROWS_SOON_NS or more goes back to hashing every frame.
 */
#define ROWS_SOON_NS            (25 * NSEC_PER_MSEC)
#define ROWS_UNHASHED           4
#define DRAW_MIN_PARALLEL_ROWS  128

static inline bool
shouldParallelDraw(const RowJob * job)
{
	uint32_t span = (uint32_t) (job->by1 - job->by0);
	uint32_t work = job->allDirty || span < job->drawWork ? span : job->drawWork;

	return work >= DRAW_MIN_PARALLEL_ROWS;
}

void
IOMobileFramebuffer::hashRows(RowJob * job, unsigned share, unsigned shares)
{
	int32_t r0 = (int32_t) ((int64_t) job->sh * share / shares);
	int32_t r1 = (int32_t) ((int64_t) job->sh * (share + 1) / shares);
	int32_t words = job->sw / 2, first = -1, last = -1, count = 0;
	bool known = job->hashKnown;
	uint32_t seq = fRowSeq;

	for (int32_t r = r0; r < r1; r++) {
		const uint64_t * w = (const uint64_t *) (job->pixels + (size_t) (job->sy + r) * job->stride + (size_t) job->sx * 4);
		int32_t i = 0;
		uint64_t h0;
#if defined(__aarch64__)
		/* NEON has no 64-bit integer vector multiply. Keep the four hash streams in integer registers. */
		const uint64_t prime = 0x100000001b3ULL;
		uint64_t lane0 = 0xcbf29ce484222325ULL, lane1 = 1, lane2 = 2, lane3 = 3;

		for (; i + 8 <= words; i += 8) {
			lane0 = (lane0 ^ w[i]) * prime ^ w[i + 2];
			lane1 = (lane1 ^ w[i + 1]) * prime ^ w[i + 3];
			lane2 = (lane2 ^ w[i + 4]) * prime ^ w[i + 6];
			lane3 = (lane3 ^ w[i + 5]) * prime ^ w[i + 7];
		}
		h0 = lane0 ^ (lane1 * 3) ^ (lane2 * 5) ^ (lane3 * 7);
#elif defined(__x86_64__)
		fb_u64x2 v0 = { 0xcbf29ce484222325ULL, 1ULL };
		fb_u64x2 v1 = { 2ULL, 3ULL };
		fb_u64x2 prime = { 0x100000001b3ULL, 0x100000001b3ULL };

		for (; i + 8 <= words; i += 8) {
			fb_u64x2 a0, a1, b0, b1;

			__builtin_memcpy(&a0, w + i, 16);
			__builtin_memcpy(&a1, w + i + 2, 16);
			__builtin_memcpy(&b0, w + i + 4, 16);
			__builtin_memcpy(&b1, w + i + 6, 16);
			v0 = (v0 ^ a0) * prime ^ a1;
			v1 = (v1 ^ b0) * prime ^ b1;
		}
		h0 = v0[0] ^ (v0[1] * 3) ^ (v1[0] * 5) ^ (v1[1] * 7);
#else
		uint64_t h[4] = { 0xcbf29ce484222325ULL, 1, 2, 3 };

		for (; i + 8 <= words; i += 8) {
			h[0] = (h[0] ^ w[i]) * 0x100000001b3ULL ^ w[i + 1];
			h[1] = (h[1] ^ w[i + 2]) * 0x100000001b3ULL ^ w[i + 3];
			h[2] = (h[2] ^ w[i + 4]) * 0x100000001b3ULL ^ w[i + 5];
			h[3] = (h[3] ^ w[i + 6]) * 0x100000001b3ULL ^ w[i + 7];
		}
		h0 = h[0] ^ (h[1] * 3) ^ (h[2] * 5) ^ (h[3] * 7);
#endif
		for (; i < words; i++) {
			h0 = (h0 ^ w[i]) * 0x100000001b3ULL;
		}
		if (job->sw & 1) {
			h0 = (h0 ^ ((const uint32_t *) w)[job->sw - 1]) * 0x100000001b3ULL;
		}
		if (!known || h0 != fRowHash[r]) {
			first = first < 0 ? r : first;
			last = r;
			count++;
			fRowChanged[r] = seq;
		}
		fRowHash[r] = h0;
	}
	job->hashFirst[share] = first;
	job->hashLast[share] = last;
	job->hashCount[share] = count;
}

bool
IOMobileFramebuffer::dirtyBand(RowJob * job)
{
	// Identical source words can produce different scanout pixels after a format change.
	int32_t geometry[10] = { job->sx, job->sy, job->sw, job->sh, job->px0, job->py0, job->px1, job->py1,
	    static_cast<int32_t>(job->pixelFormat), static_cast<int32_t>(job->copyStride) };
	int32_t first = -1, last = -1, changed = 0;
	int64_t span = job->py1 - job->py0;
	uint64_t now = mach_absolute_time(), gap;
	bool known;

	job->by0 = job->py0;
	job->by1 = job->py1;
	job->drawWork = (uint32_t) (job->py1 - job->py0);
	job->allDirty = true;
	job->hashPhase = false;
	fRowSeq++;
	if (!gRows || !fSingleLayer || fDiff || (job->sx & 1) != 0 || (job->stride & 7) != 0) {
		fRowHashRows = 0;
		fAllChangedSeq = fRowSeq;
		fLastChangedRows = (uint32_t) job->sh;
		return true;
	}
	absolutetime_to_nanoseconds(now - fBandAt, &gap);
	fBandAt = now;
	if (gap >= ROWS_SOON_NS) {
		fWholeFrames = 0;
	}
	if (fWholeFrames >= 2 && fUnhashed < ROWS_UNHASHED) {
		fUnhashed++;
		fStatUnhashed++;
		fRowHashRows = 0;
		fAllChangedSeq = fRowSeq;
		fLastChangedRows = (uint32_t) job->sh;
		return true;
	}
	if (fRowHashSize != (uint32_t) job->sh) {
		if (fRowHash != NULL) {
			IODelete(fRowHash, uint64_t, fRowHashSize);
			fRowHash = NULL;
		}
		if (fRowChanged != NULL) {
			IODelete(fRowChanged, uint32_t, fRowHashSize);
			fRowChanged = NULL;
		}
		fRowHashSize = 0;
		fRowHash = IONew(uint64_t, (uint32_t) job->sh);
		fRowChanged = IONew(uint32_t, (uint32_t) job->sh);
		if (fRowHash == NULL || fRowChanged == NULL) {
			if (fRowHash != NULL) {
				IODelete(fRowHash, uint64_t, (uint32_t) job->sh);
				fRowHash = NULL;
			}
			if (fRowChanged != NULL) {
				IODelete(fRowChanged, uint32_t, (uint32_t) job->sh);
				fRowChanged = NULL;
			}
			fRowHashRows = 0;
			fAllChangedSeq = fRowSeq;
			return true;
		}
		memset(fRowChanged, 0, (size_t) job->sh * sizeof(uint32_t));
		fRowHashSize = (uint32_t) job->sh;
		fRowHashRows = 0;
	}
	known = fRowHashRows == (uint32_t) job->sh && memcmp(geometry, fRowHashGeometry, sizeof(geometry)) == 0;
	job->hashKnown = known;
	/* Idle/post-pause frames (>= ROWS_SOON_NS) hash inline (~0.35 ms) instead of waking idle helper cores. */
	if (gap < ROWS_SOON_NS && fThreads > 1 && fHelpersStarted + 1 == fThreads) {
		job->hashPhase = true;
		IOLockLock(fHelperLock);
		fHelperJob = job;
		fHelpersBusy = fThreads - 1;
		fHelperGeneration++;
		IOLockWakeup(fHelperLock, &fHelperGeneration, false);
		IOLockUnlock(fHelperLock);
		hashRows(job, 0, fThreads);
		IOLockLock(fHelperLock);
		while (fHelpersBusy > 0) {
			IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
		}
		IOLockUnlock(fHelperLock);
		job->hashPhase = false;
		for (unsigned s = 0; s < fThreads; s++) {
			changed += job->hashCount[s];
			if (job->hashFirst[s] >= 0) {
				first = first < 0 ? job->hashFirst[s] : first;
				last = job->hashLast[s];
			}
		}
	} else {
		hashRows(job, 0, 1);
		first = job->hashFirst[0];
		last = job->hashLast[0];
		changed = job->hashCount[0];
	}
	fRowHashRows = (uint32_t) job->sh;
	memcpy(fRowHashGeometry, geometry, sizeof(geometry));
	if (!known) {
		fAllChangedSeq = fRowSeq;
	} else {
		/* Count changed rows, not the first..last span: a few rows touched at both the top and the
		 * bottom span the whole panel without being a whole-frame animation, and judging by the span
		 * would drop hashing and copy every row for the next ROWS_UNHASHED frames. */
		fWholeFrames = first >= 0 && (int64_t) changed * 10 >= (int64_t) job->sh * 9 ? fWholeFrames + 1 : 0;
		fUnhashed = 0;
	}
	if (first < 0) {
		return false;
	}
	fStatRowsFrom = fStatRowsFrom < 0 || first < fStatRowsFrom ? first : fStatRowsFrom;
	fStatRowsTo = last > fStatRowsTo ? last : fStatRowsTo;
	fStatChangedRows += (uint64_t) changed;
	/* the panel rows that sample source rows first .. last, with a row to spare for the filter */
	job->by0 = job->py0 + (int32_t) ((int64_t) (first - 1) * span / job->sh) - 1;
	job->by1 = job->py0 + (int32_t) ((int64_t) (last + 2) * span / job->sh) + 2;
	job->by0 = job->by0 < job->py0 ? job->py0 : job->by0;
	job->by1 = job->by1 > job->py1 ? job->py1 : job->by1;
	job->allDirty = !known || fAllChangedSeq > job->bufferSeq;
	if (job->allDirty) {
		job->by0 = job->py0;
		job->by1 = job->py1;
		job->drawWork = (uint32_t) (job->py1 - job->py0);
	} else {
		job->drawWork = (uint32_t) changed + (flip.ready ? fLastChangedRows : 0u);
	}
	fLastChangedRows = (uint32_t) changed;
	return true;
}

void
IOMobileFramebuffer::runHelperRows(RowJob * job, uint32_t * blendRow)
{
	int32_t y0 = job->by0;
	int32_t y1 = y0 + (int32_t) ((int64_t) (job->by1 - y0) / fThreads);

	IOLockLock(fHelperLock);
	fHelperJob = job;
	fHelpersBusy = fThreads - 1;
	fHelperGeneration++;
	IOLockWakeup(fHelperLock, &fHelperGeneration, false);
	IOLockUnlock(fHelperLock);
	uint64_t began = mach_absolute_time();
	if (job->dpuScaleCopy) {
		copyDpuRows(job, y0, y1);
	} else {
		/* (in two, timed apart: the rows down to the island's bottom are the only ones the island reads back) */
		int32_t top = fIsland.h != 0 ? fIsland.y0 + fIsland.h : y0;

		top = top < y0 ? y0 : top > y1 ? y1 : top;
		drawRows(job, y0, top, blendRow, fIslandRow[0]);
		job->topTime = mach_absolute_time() - began;
		job->topRows = (uint32_t) (top - y0);
		drawRows(job, top, y1, blendRow, fIslandRow[0]);
	}
	job->shareTime[0] = mach_absolute_time() - began;
	job->shareCpu[0] = (uint32_t) cpu_number();
	IOLockLock(fHelperLock);
	while (fHelpersBusy != 0) {
		IOLockSleep(fHelperLock, &fHelpersBusy, THREAD_UNINT);
	}
	IOLockUnlock(fHelperLock);
}

bool
IOMobileFramebuffer::drawDpuScaled(MiniIOSurface * s, int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1, RowTiming * timing)
{
	uint32_t copyStride = 0;
	bool wholeSurf = false;

	if (!flip_dpu_scale_prepare(fBase, s->pixels(), s->info.width, s->info.height,
	    s->info.bytesPerRow, s->info.pixelFormat, sx, sy, sw, sh, px0, py0, px1, py1,
	    fPanelWidth, fPanelHeight, &copyStride, &wholeSurf)) {
		if (flip_dpu_scale_fallback()) {
			fRowHashRows = 0;
			fAllChangedSeq = ++fRowSeq;
		}
		return false;
	}
	RowJob job = {};
	job.dstBase = fBase;
	job.pixels = s->pixels();
	job.pixelFormat = s->info.pixelFormat;
	job.stride = s->info.bytesPerRow;
	job.copyStride = copyStride;
	job.sx = sx;
	job.sy = sy;
	job.sw = sw;
	job.sh = sh;
	job.px1 = sw;
	job.py1 = sh;
	job.bufferSeq = fBufferSeq[flip.shown ^ 1];
	job.dpuScaleCopy = true;
	job.dpuScaleWhole = wholeSurf;

	uint64_t began = timing ? mach_absolute_time() : 0;
	bool changed = dirtyBand(&job);
	if (timing) {
		timing->dirty = mach_absolute_time() - began;
		timing->mode = "dpu";
	}
	if (!changed) {
		fStatUnchanged++;
		return true;
	}

	began = timing ? mach_absolute_time() : 0;
	islandMask(&fIslandCopy, (uint32_t) sw, (uint32_t) sh);
	/* dirtyBand's first/last changed rows describe only the last frame, not the target slot. */
	job.by0 = 0;
	job.by1 = sh;
	if (fThreads > 1 && fHelpersStarted + 1 == fThreads && shouldParallelDraw(&job)) {
		runHelperRows(&job, NULL);
	} else {
		copyDpuRows(&job, 0, sh);
	}
	fBufferSeq[flip.shown ^ 1] = fRowSeq;
	flip_dpu_scale_finish();
	if (timing) {
		timing->draw = mach_absolute_time() - began;
		timing->band = (uint32_t) sh;
	}
	return true;
}

/*
 * Put a rectangle of a 32-bit surface on the screen. `dst` is in display coordinates; the
 * panel may be of another size, and the layer itself may be scaled: both are done in one
 * step, bilinear (or nearest neighbour: fb_filter=0).
 */
void
IOMobileFramebuffer::drawLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst, RowTiming * timing)
{
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	int32_t px0, py0, px1, py1, cx0, cx1;
	unsigned targetBuf = flip.ready ? (unsigned) (flip.shown ^ 1) : 0;
	bool filter = gFilter == 1 || (gFilter == 2 && (fSettling || fFilterFrame));
	RowJob job = {};

	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) s->info.width;
		sh = (int32_t) s->info.height;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	if (sx < 0 || sy < 0 || (uint32_t) (sx + sw) > s->info.width || (uint32_t) (sy + sh) > s->info.height) {
		return;
	}
	/* the rectangle on the panel */
	px0 = (int32_t) ((int64_t) dx * fPanelWidth / fWidth);
	py0 = (int32_t) ((int64_t) dy * fPanelHeight / fHeight);
	px1 = (int32_t) ((int64_t) (dx + dw) * fPanelWidth / fWidth);
	py1 = (int32_t) ((int64_t) (dy + dh) * fPanelHeight / fHeight);
	if (px1 <= px0 || py1 <= py0) {
		return;
	}
	if (fSingleLayer && overlayMirror() == NULL && drawDpuScaled(s, sx, sy, sw, sh, px0, py0, px1, py1, timing)) {
		return;
	}
	if ((!fSingleLayer || overlayMirror() != NULL) && flip_dpu_scale_fallback()) {
		fRowHashRows = 0;
		fAllChangedSeq = ++fRowSeq;
	}
	if (filter && fBlendRowSize < (uint32_t) sw) {
		if (fBlendRow != NULL) {
			IODelete(fBlendRow, uint32_t, fBlendRowSize);
		}
		for (unsigned i = 0; i + 1 < fThreads; i++) {
			if (fHelperBlend[i] != NULL) {
				IODelete(fHelperBlend[i], uint32_t, fBlendRowSize);
			}
		}
		fBlendRowSize = (uint32_t) sw;
		fBlendRow = IONew(uint32_t, fBlendRowSize);
		for (unsigned i = 0; i + 1 < fThreads; i++) {
			fHelperBlend[i] = IONew(uint32_t, fBlendRowSize);
			if (fHelperBlend[i] == NULL && fBlendRow != NULL) {
				IODelete(fBlendRow, uint32_t, fBlendRowSize);
				fBlendRow = NULL;
			}
		}
		if (fBlendRow == NULL) {
			fBlendRowSize = 0;
		}
	}
	filter = filter && fBlendRow != NULL;
	/* a row each drawer makes the island's rows in (drawRows()); a drawer without one masks in place */
	if (fSingleLayer && fIsland.h != 0 && fIslandRow[0] == NULL) {
		for (unsigned i = 0; i < fThreads && i < 8; i++) {
			fIslandRow[i] = IONew(uint32_t, fPanelWidth);
		}
	}
	cx0 = px0 < 0 ? 0 : px0;
	cx1 = (uint32_t) px1 > fPanelWidth ? (int32_t) fPanelWidth : px1;
	job.pixels = s->pixels();
	job.stride = s->info.bytesPerRow;
	job.pixelFormat = s->info.pixelFormat;
	job.sx = sx; job.sy = sy; job.sw = sw; job.sh = sh;
	job.px0 = px0; job.py0 = py0; job.px1 = px1; job.py1 = py1;
	job.cx0 = cx0; job.cx1 = cx1;
	job.bufferSeq = fBufferSeq[targetBuf];
	job.filter = filter;
	job.unscaled = px1 - px0 == sw && py1 - py0 == sh && px0 >= 0 && (uint32_t) px1 <= fPanelWidth;
	fLastBufSeqBefore = job.bufferSeq;
	uint64_t dirty_began = timing ? mach_absolute_time() : 0;
	bool has_dirty_band = dirtyBand(&job);
	if (timing) {
		timing->dirty = mach_absolute_time() - dirty_began;
		timing->mode = "unchanged";
	}
	if (!has_dirty_band) {
		fStatUnchanged++;
		return;
	}
	fIslandFresh = fIslandFresh || (!fSingleLayer && islandCovers(cx0, py0, cx1, py1));
	if (fSingleLayer && (cx0 > 0 || py0 > 0 || cx1 < (int32_t) fPanelWidth || py1 < (int32_t) fPanelHeight)) {
		int32_t cy0 = py0 < 0 ? 0 : py0;
		int32_t cy1 = (uint32_t) py1 > fPanelHeight ? (int32_t) fPanelHeight : py1;

		for (int32_t y = 0; y < cy0; y++) {
			bzero(fBase + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4);
		}
		for (int32_t y = cy1; y < (int32_t) fPanelHeight; y++) {
			bzero(fBase + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4);
		}
		for (int32_t y = cy0; y < cy1; y++) {
			if (cx0 > 0) {
				bzero(fBase + (size_t) y * fRowBytes, (size_t) cx0 * 4);
			}
			if (cx1 < (int32_t) fPanelWidth) {
				bzero(fBase + (size_t) y * fRowBytes + (size_t) cx1 * 4, (size_t) (fPanelWidth - cx1) * 4);
			}
		}
		fb_pixel_mirror_clear(overlayMirror(), 0, 0, (int32_t) fPanelWidth, cy0);
		fb_pixel_mirror_clear(overlayMirror(), 0, cy1, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
		fb_pixel_mirror_clear(overlayMirror(), 0, cy0, cx0, cy1);
		fb_pixel_mirror_clear(overlayMirror(), cx1, cy0, (int32_t) fPanelWidth, cy1);
		flip_whole();
	}
	/* which pixel of a source row each pixel of a panel row takes: worked out once per geometry */
	{
		int32_t colGeom[5] = { sx, sw, px0, px1, (int32_t) filter };
		if (!fColumnValid || memcmp(colGeom, fColumnGeometry, sizeof(colGeom)) != 0) {
			for (int32_t x = cx0; x < cx1; x++) {
				if (filter) {
					int64_t at = sample_at(x - px0, sw, px1 - px0);

					fColumn[x] = (uint32_t) (at >> 8);
					fColumnWeight[x] = (uint16_t) (fColumn[x] + 1 < (uint32_t) sw ? at & 255 : 0);
				} else {
					fColumn[x] = (uint32_t) (sx + (int64_t) (x - px0) * sw / (px1 - px0));
				}
			}
			memcpy(fColumnGeometry, colGeom, sizeof(colGeom));
			fColumnValid = true;
		}
	}
	fDrewNearest = fDrewNearest || (gFilter == 2 && !fSettling && !fFilterFrame);
	flip_band(&job.by0, &job.by1, job.py0, job.py1);
	fLastBy0 = job.by0;
	fLastBy1 = job.by1;
	fLastAllDirty = job.allDirty;
	fStatBandRows += (uint64_t) (job.by1 - job.by0);
	bool inline_draw = fThreads <= 1 || fDiff || fHelpersStarted + 1 < fThreads || !shouldParallelDraw(&job);
	uint32_t clock_mhz = timing ? fb_clock_mhz() : 0;
	uint64_t draw_began = timing ? mach_absolute_time() : 0;
	if (inline_draw) {
		drawRows(&job, job.by0, job.by1, fBlendRow, fIslandRow[0]);
	} else {
		runHelperRows(&job, fBlendRow);
	}
	if (timing) {
		timing->draw = mach_absolute_time() - draw_began;
		timing->mode = inline_draw ? "inline" : "helper";
		timing->band = job.by1 > job.by0 ? static_cast<uint32_t>(job.by1 - job.by0) : 0;
		timing->clockMhz = clock_mhz;
		if (!inline_draw) {
			timing->presenter = job.shareTime[0];
			timing->helper = job.shareTime[1];
			timing->top = job.topTime;
			timing->presenterCpu = job.shareCpu[0];
			timing->helperCpu = job.shareCpu[1];
			timing->topRows = job.topRows;
		}
	}
	if (job.allDirty) {
		if (fSingleLayer && (cx0 > 0 || py0 > 0 || cx1 < (int32_t) fPanelWidth || py1 < (int32_t) fPanelHeight)) {
			overlayMarkMirrorValid(0, 0, (int32_t) fPanelWidth, (int32_t) fPanelHeight);
		} else {
			overlayMarkMirrorValid(cx0, job.by0, cx1, job.by1);
		}
	}
	fBufferSeq[targetBuf] = fRowSeq;
	fLastBufSeqAfter = fRowSeq;
}
