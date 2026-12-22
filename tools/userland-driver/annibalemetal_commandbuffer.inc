#include <mach/mach.h>
#include <mach/thread_act.h>
#include <mach/thread_info.h>
#include <mach/vm_map.h>
#include <pthread.h>
#include <ptrauth.h>
#include <time.h>

/* Where a command buffer's encode time goes, by kind of work. The draws and the copies are
 * fixed in different places -- a draw is this library's state and the GPU driver's
 * commands, a copy is a read of one surface and a write of another -- so the window line
 * says which of them a frame is spent in rather than one number that averages them.
 */
enum { RW_WORK_DRAW, RW_WORK_COPY, RW_WORK_DISPATCH, RW_WORK_KINDS };
static struct {
	unsigned long count;
	uint64_t us;
} rw_work_stats[RW_WORK_KINDS];

/* A commit is the frame, and a commit that never returns is what stops the compositor. These
 * two are set for the length of one commit so the work loop can say it is still inside one.
 * Below the threshold the line is silent: 20 ms is longer than a whole frame at 50 Hz, so a
 * commit that crosses it is already a frame that was missed. Microseconds, and every comparison
 * against it converts through rw_ticks_us() first -- mach_absolute_time's ticks are 52.08 ns on
 * this device, so a raw tick count compared to this number is a millisecond, not twenty.
 */
#define RW_COMMIT_SLOW_US 20000ULL
#define RW_TRACE_COMMITS 16

/* One flush longer than this is said on its own line; the window average hides it. */
#define RW_FLUSH_SLOW_US 50000ULL
/* One draw longer than this is said on its own line: the first draw of a process carries the
 * library's setup and is seconds, while the window line reports the microseconds of all. */
#define RW_DRAW_SLOW_US 50000ULL
static uint64_t commit_started;
static unsigned commit_count;

/* The stall that stops the compositor lasts seconds, and a check placed between works fires only
 * after the work that blocked has returned -- which is after the moment a dump is worth taking. So
 * a thread of this process watches instead, at 250 ms, and asks the kernel to print the threads of
 * this process while a commit is still inside one call. The kernel side is kern.annibale.thread_dump
 * (bsd/dev/annibale_threads.c); one pid written there prints one line per thread. One dump per
 * stalled commit, so a run that stalls seven times prints seven dumps.
 */
#define RW_STALL_US 2500000ULL
#define RW_WATCH_NAP_US 250000ULL
static volatile uint64_t commit_progress_us;    /* when the work loop last moved */
static volatile unsigned commit_in_flight;      /* the commit running, 0 when none */
static volatile unsigned commit_phase;          /* 0 in a recorded work, 1 inside mesa.flush */
static unsigned commit_dumped;                  /* the commit already dumped for */

/* A draw that runs for a third of a second leaves the process asleep somewhere, and a timing line
 * only says how long: the dump says which call. rw_draw_began_us is 0 between draws, and
 * rw_draw_dumped names the draw already dumped for, so a run prints one dump per stuck draw. */
#define RW_DRAW_STALL_US 300000ULL
static void rw_print_threads(void);
static volatile uint64_t rw_draw_began_us;
static volatile unsigned rw_draw_serial;
static unsigned rw_draw_dumped;
static pthread_once_t rw_watch_once = PTHREAD_ONCE_INIT;

/* A wait for the GPU is the one stall a check between calls cannot see: the thread is inside
 * the call, so nothing after it runs and no line is printed. The wait records itself here on
 * entry and clears the record when it returns, and the watch thread above says a line when a
 * record has been outstanding for RW_FENCE_SLOW_US. The frame number is the commit ordinal,
 * and the fence is the command buffer whose fence it is -- mesa.finish takes the device, so
 * there is no handle to name.
 */
#define RW_FENCE_SLOW_US 2000000ULL
static volatile unsigned fence_wait;            /* the wait running, 0 when none */
static unsigned fence_waits;                    /* the serial handed to each wait */
static volatile uint64_t fence_began_us;        /* when it entered */
static volatile unsigned fence_frame;           /* the commit it belongs to */
static volatile unsigned fence_tid;             /* the thread waiting */
static const void *volatile fence_owner;        /* the command buffer */
static unsigned fence_reported;                 /* the wait already said */

static uint64_t hb_due_us;                      /* when the next heartbeat line is due */

static uint64_t
rw_now_us(void)
{
	static struct mach_timebase_info tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return mach_absolute_time() * tb.numer / tb.denom / 1000;
}

/* Microseconds of a mach_absolute_time interval. A draw is measured from three of these, so
 * the arithmetic is in one place rather than repeated at each pair. */
static uint64_t
rw_ticks_us(uint64_t ticks)
{
	static struct mach_timebase_info tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return ticks * tb.numer / tb.denom / 1000;
}

#include "annibalemetal_timing.inc"

static void *
rw_stall_watch(void *ignored)
{
	(void)ignored;
	for (;;) {
		/* The two readings taken whatever the commit is doing: the fence wait (a line after 2 s)
		 * and the heartbeat (a line every 1 s). Both sat below the stall checks until this point,
		 * and those `continue` whenever no commit is running or the running one has moved within
		 * 2.5 s -- so neither line could be printed in the state either exists to report.
		 */
		/* The fence wait, which the commit stall check cannot see: the waiting thread is
		 * inside mesa.finish, and the check below only reports a commit that stops moving.
		 * Said once per wait, and only after the wait has outlasted RW_FENCE_SLOW_US. */
		{
			unsigned waiting = __atomic_load_n(&fence_wait, __ATOMIC_ACQUIRE);

			if (waiting != 0 && waiting != fence_reported) {
				uint64_t waited = rw_now_us() - fence_began_us;

				if (waited >= RW_FENCE_SLOW_US) {
					fence_reported = waiting;
					rw_print("tl: fw %u %p %u %llu %llu\n", fence_frame,
					    fence_owner, fence_tid,
					    (unsigned long long)(waited / 1000),
					    (unsigned long long)rw_now_us());
				}
			}
		}

		/* The heartbeat, printed whether or not anything moved: a line of zeros is the
		 * reading that says the frame flow stopped. The counts are exchanged for zero
		 * rather than read and cleared, so a call landing between the two is counted in
		 * the next second and not lost. */
		{
			uint64_t now = rw_now_us();

			if (hb_due_us == 0)
				hb_due_us = now + RW_HEARTBEAT_US;
			if (now >= hb_due_us) {
				rw_print("tl: cnt %u 0 %u %u 0 %llu\n",
				    __atomic_exchange_n(&hb_commit, 0, __ATOMIC_RELAXED),
				    __atomic_exchange_n(&hb_wait, 0, __ATOMIC_RELAXED),
				    __atomic_exchange_n(&hb_texwrite, 0, __ATOMIC_RELAXED),
				    (unsigned long long)now);
				rw_timing_dump(now);
				while (hb_due_us <= now)
					hb_due_us += RW_HEARTBEAT_US;
			}
		}

		/* A draw that has outlasted RW_DRAW_STALL_US: dump the process's threads while it is
		 * still inside the call. rw_print_threads reads them from this process and prints one
		 * line per thread, so the one wanted is the render thread's PC, which names the call
		 * it is asleep in. */
		{
			uint64_t began = __atomic_load_n(&rw_draw_began_us, __ATOMIC_ACQUIRE);
			unsigned serial = __atomic_load_n(&rw_draw_serial, __ATOMIC_ACQUIRE);

			if (began != 0 && serial != rw_draw_dumped && rw_now_us() - began >= RW_DRAW_STALL_US) {
				rw_draw_dumped = serial;
				rw_print("draw %u has run for %llu ms; reading this process's threads\n", serial,
				    (unsigned long long)((rw_now_us() - began) / 1000));
				rw_print_threads();
			}
		}

		struct timespec nap = { 0, (long)(RW_WATCH_NAP_US * 1000) };
		unsigned watched = commit_in_flight;
		uint64_t moved = commit_progress_us;

		nanosleep(&nap, NULL);
		if (watched == 0 || watched == commit_dumped || watched != commit_in_flight) {
			continue;
		}
		if (rw_now_us() - moved < RW_STALL_US) {
			continue;
		}
		commit_dumped = watched;
		/* A commit that stops moving is either inside a recorded work or inside the
		 * library's flush, and the two have different owners: the work is this file's
		 * loop, the flush is freedreno's. Said before the dump, because a flush that
		 * never returns leaves no line after it. */
		rw_print("commit %u has not moved for %llu ms inside %s\n", watched,
		    (unsigned long long)((rw_now_us() - moved) / 1000),
		    commit_phase != 0 ? "mesa.flush" : "a recorded work");
		{
			pid_t self = getpid();
			int refused;

			refused = sysctlbyname("kern.annibale.thread_dump", NULL, NULL, &self,
			    sizeof(self));
			if (refused != 0) {
				rw_print("thread dump for pid %d refused (errno %d); reading this process's threads\n",
				    (int)self, errno);
				rw_print_threads();
			}
		}

	}
	return NULL;
}

static void
rw_start_watch(void)
{
	pthread_attr_t attr;
	pthread_t thread;

	pthread_attr_init(&attr);
	pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
	if (pthread_create(&thread, &attr, rw_stall_watch, NULL) != 0) {
		rw_print("no watch thread: a stalled commit will not dump the thread states\n");
	}
	pthread_attr_destroy(&attr);
}

static void
rw_work_time(int kind, uint64_t began)
{
	static struct mach_timebase_info tb;

	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	rw_work_stats[kind].count++;
	rw_work_stats[kind].us += (mach_absolute_time() - began) * tb.numer / tb.denom / 1000;
}

@implementation AnnibaleMetalCommandBuffer {
	AnnibaleMetalCommandQueue *_queue;
	NSMutableArray *_work;
	NSError *_error;
	NSUInteger _status;
	unsigned _phase;
	BOOL _failed;
	BOOL _owesSlot;                 /* this buffer holds one of the queue's slots */
	NSMutableArray *_scheduled, *_completed;   /* handler blocks, copied to the heap */
	NSUInteger _protectionOptions;  /* what the window server asked for; see -setProtectionOptions: */
}

/* MPSCommandBufferImageCache checks this protocol before creating its cache. */
+ (void)load
{
    Protocol *protocol = objc_getProtocol("MTLCommandBuffer");
    if (protocol == NULL || (!class_conformsToProtocol(self, protocol) &&
        !class_addProtocol(self, protocol))) {
        rw_print("class_addProtocol(MTLCommandBuffer) unavailable or refused\n");
    }
}

/* 23G90 supplies task identity token send rights. Mesa/AnnibaleGPU has no cross-task attribution
 * path, so no identity here can be used for anything: this counts them and releases the temporary
 * name right it is handed. A token that is not this process is the ordinary case in the render
 * server, which submits for the applications it composites -- refusing one killed backboardd
 * fifteen times in a 300 s run on 2026-10-27, and with it SpringBoard's remote render context.
 * This does not implement the IOGPU opcode 14 contract. */
- (void)setResponsibleTaskIDs:(const unsigned int *)taskIDs count:(unsigned int)count
{
    unsigned int selfVerified = 0, other = 0, unassigned = 0, failed = 0;
    if (taskIDs == NULL) {
        count = 0;
    }
    for (unsigned int i = 0; i < count; i++) {
        mach_port_t token = taskIDs[i];
        if (token == MACH_PORT_NULL || token == MACH_PORT_DEAD) {
            unassigned++;
            continue;
        }
        mach_port_t name = MACH_PORT_NULL;
        if (task_identity_token_get_task_port(token, TASK_FLAVOR_NAME, &name) != KERN_SUCCESS) {
            failed++;
            continue;
        }
        boolean_t isSelf = mach_task_is_self(name);
        kern_return_t kr = mach_port_deallocate(mach_task_self(), name);
        if (kr != KERN_SUCCESS) {
            RW_ONCE("setResponsibleTaskIDs: a temporary task name right was not released, kr=%d\n", kr);
        }
        if (isSelf) {
            selfVerified++;
        } else {
            other++;
        }
    }
    RW_ONCE("setResponsibleTaskIDs: count=%u self=%u other_task=%u unassigned=%u unreadable=%u; "
        "cross-task attribution unavailable\n", count, selfVerified, other, unassigned, failed);
}

/*
 * The window server sends this to every command buffer it makes, and until it was answered the
 * boot of 22 October 01:51 ended it 78 times with
 *
 *   NSInvalidArgumentException: -[AnnibaleMetalCommandBuffer setProtectionOptions:]:
 *   unrecognized selector sent to instance
 *
 * -- an uncaught Objective-C exception out of CA::WindowServer::IOMFBServer::thread_body, which
 * is terminate() and not a refusal we could read.
 *
 * It was missed by owes.py for a reason worth keeping: that tool counts what the PROTOCOLS
 * require, and this pair is declared on a CLASS -- IOGPUMetalCommandBuffer, whose own
 * _protectionOptions ivar it is. Our command buffer descends from _MTLCommandBuffer and not
 * from IOGPU's, so nothing in the chain answers it and nothing in the protocol lists says it is
 * missing. Every selector Apple's own counterpart class declares is a selector a caller may
 * send, and the protocols are only part of that list.
 *
 * The value is kept and not honoured. Protected content means memory the GPU can read and the
 * processor cannot, which this port has nothing to provide: a buffer of ours is ordinary memory
 * on both sides. So a non-zero request says so once rather than being refused -- the window
 * server asks for it on buffers that carry no protected content at all, and refusing would stop
 * a composite that is in no danger.
 */
- (void)setProtectionOptions:(NSUInteger)options
{
	if (options != 0 && _protectionOptions != options) {
		RW_ONCE("a command buffer was asked for protection options %lu, and this "
			"driver has no protected memory to give: the request is kept and not honoured, "
			"because nothing it would protect is protected here either\n",
			(unsigned long)options);
	}
	_protectionOptions = options;
}

- (NSUInteger)protectionOptions
{
	return _protectionOptions;
}

- (instancetype)initWithAnnibaleQueue:(AnnibaleMetalCommandQueue *)queue
{
	/* what IOGPUMetalCommandBuffer sends to super, retained references and no debug mode.
	 * THIS CALL BLOCKS when the queue's semaphore is empty -- see the long note above
	 * AnnibaleMetalCommandQueue -- so by the time it returns, a slot is held and owed. */
	self = [super initWithQueue:queue retainedReferences:YES synchronousDebugMode:NO];
	if (self == nil) {
		return nil;
	}
	_queue = [queue retain];
    RW_ONCE("MTLCommandBuffer conformance=%d device_matches_queue=%d\n",
        [self conformsToProtocol:objc_getProtocol("MTLCommandBuffer")],
        [self device] == [queue device]);
	_work = [[NSMutableArray alloc] init];
	/* The numbering this log is written in, said once per process and printed out of the
	 * constants that answer -status: a log that does NOT carry this line was written before
	 * the numbers became Metal's, and says committed 3, scheduled 4, completed 6 (see the
	 * note above this class). */
	RW_ONCE("MTLCommandBufferStatus: committed %u, scheduled %u, completed %u, "
		"error %u -- Metal's own numbers; a log without this line was written by the old "
		"ones (committed 3, scheduled 4, completed 6)\n",
		(unsigned)RW_CB_COMMITTED, (unsigned)RW_CB_SCHEDULED,
		(unsigned)RW_CB_COMPLETED, (unsigned)RW_CB_ERROR);
	__atomic_store_n(&_status, RW_CB_ENQUEUED, __ATOMIC_RELEASE);   /* nothing is pending yet */
	_owesSlot = YES;
	[queue annibaleTookSlot];
	return self;
}

/*
 * Give the queue's slot back, exactly once. Called at the end of -commit, where this
 * driver's work is already done, and at -dealloc for a buffer that was never committed --
 * which is the case Apple's _needsCommandBufferSemaphoreSignal exists for and the one that
 * would otherwise lose a slot for the life of the process.
 */
- (void)annibaleReturnSlot
{
	dispatch_semaphore_t semaphore;

	if (!_owesSlot) {
		return;
	}
	_owesSlot = NO;
	annibale_clear_semaphore_debt(self);
	[_queue annibaleReturnedSlot];
	semaphore = annibale_queue_semaphore(_queue);
	if (semaphore != nil) {
		dispatch_semaphore_signal(semaphore);
	}
}

- (void)dealloc
{
	[self annibaleReturnSlot];
	[_work release];
	[_error release];
	[_scheduled release];
	[_completed release];
	[_queue release];
	[super dealloc];
}

- (id)device       { return [_queue device]; }
- (id)commandQueue { return _queue; }
- (NSUInteger)status { return __atomic_load_n(&_status, __ATOMIC_ACQUIRE); }
- (NSError *)error { return _error; }
- (BOOL)retainedReferences { return YES; }

- (id)computeCommandEncoder
{
	return [[[AnnibaleMetalComputeEncoder alloc] initWithAnnibaleCommandBuffer:self]
		   autorelease];
}

- (id)renderCommandEncoderWithDescriptor:(id)descriptor
{
	if (descriptor == nil) {
		rw_print("a render pass needs a descriptor\n");
		return nil;
	}
	return [[[AnnibaleMetalRenderEncoder alloc] initWithAnnibaleCommandBuffer:self
								    descriptor:descriptor]
		   autorelease];
}

- (id)parallelRenderCommandEncoderWithDescriptor:(id)descriptor
{
	(void)descriptor;
	return nil;   /* one encoder at a time here; a parallel pass needs the split */
}

/* Encoder creation and event entry points used by MTLCommandBuffer clients. */
- (id)blitCommandEncoder
{
	return [[[AnnibaleMetalBlitEncoder alloc] initWithAnnibaleCommandBuffer:self] autorelease];
}
- (id)resourceStateCommandEncoder { return nil; }
- (id)accelerationStructureCommandEncoder { return nil; }
- (void)encodeSignalEvent:(id)event value:(uint64_t)value
{
	if (event == nil) {
		return;
	}
	AnnibaleMetalWork *work = [[AnnibaleMetalWork alloc] init];
	work->copyKind = RW_COPY_SIGNAL_EVENT;
	work->sharedEvent = event;
	work->sharedEventValue = value;
	[self recordWork:work];
	[work release];
}

- (void)encodeWaitForEvent:(id)event value:(uint64_t)value
{
	if (event == nil) {
		return;
	}
	AnnibaleMetalWork *work = [[AnnibaleMetalWork alloc] init];
	work->copyKind = RW_COPY_WAIT_EVENT;
	work->sharedEvent = event;
	work->sharedEventValue = value;
	[self recordWork:work];
	[work release];
}

- (id)computeCommandEncoderWithDispatchType:(NSUInteger)type
{
	(void)type;   /* serial and concurrent dispatch are the same here: one queue, in order */
	return [self computeCommandEncoder];
}

- (void)recordWork:(AnnibaleMetalWork *)work
{
	if (__atomic_load_n(&_phase, __ATOMIC_ACQUIRE) != RW_CB_PHASE_RECORDING) {
		return;
	}
	[work retainResources];
	[_work addObject:work];
}

- (void)enqueue { }

/* One Mesa context serves every command buffer of the process, and it is not thread safe. Each of
 * the four backboardd crashes on 2026-10-30 (SIGSEGV in fd6_vsc_update_sizes and nearby fd6 code)
 * came right after "commit N started while commit N-1 was still running"; the first was on a swipe
 * up out of Settings. Recursive because a completion handler may commit the next buffer from inside
 * this one. */
static pthread_mutex_t rw_commit_lock = PTHREAD_RECURSIVE_MUTEX_INITIALIZER;

/* Metal's own rule, kept: the recorded dispatches run here and not when they were encoded. */
#include "annibalemetal_commandbuffer_submit.inc"

/* A draw, built out of what the encoder recorded. Separate from the dispatch loop because the
 * two have different bindings -- a draw has them per stage -- and folding them together would
 * mean a struct whose fields mean different things depending on a flag. */
#define RW_COMMIT_SLOW_FOR_IN 500000ULL  /* a commit this old says its draws on entry */

/* ANNIBALE_PIXEL_PROBE=x,y[/x,y...] (at most 4 points of colour attachment 0, with ANNIBALE_SYNC_DRAWS):
 * after each synchronised draw, the draw that changed one of those pixels, with its pipeline. */
static void
rw_pixel_probe(AnnibaleMetalWork *work, unsigned commit, unsigned index)
{
	static int points = -1;
	static unsigned at[4][2];
	static uint32_t last[4];
	static unsigned said;
	char why[128];

	if (points < 0) {
		const char *env = getenv("ANNIBALE_PIXEL_PROBE");
		points = 0;
		while (env != NULL && points < 4 && sscanf(env, "%u,%u", &at[points][0], &at[points][1]) == 2) {
			points++;
			env = strchr(env, '/');
			env = env ? env + 1 : NULL;
		}
	}
	if (points == 0 || mesa.texture_read == NULL || work->colorCount == 0 || work->color[0] == nil ||
	    said > 400)
		return;
	for (int i = 0; i < points; i++) {
		unsigned origin[3] = { at[i][0], at[i][1], 0 }, size[3] = { 1, 1, 1 };
		uint32_t pixel = 0;
		if ([work->color[0] width] <= at[i][0] || [work->color[0] height] <= at[i][1])
			continue;
		if (mesa.texture_read([work->color[0] mesaTexture], 0, 0, origin, size, &pixel, 4, why,
		    sizeof(why)) != 0)
			continue;
		if (pixel != last[i]) {
			rw_print("pixel probe: commit %u work %u pipeline %p (%u,%u) %08x -> %08x\n", commit, index,
			    (void *)[work->render render], at[i][0], at[i][1], last[i], pixel);
			last[i] = pixel;
			said++;
		}
	}
}

/* rw_sync_draws: hand this draw to the GPU and wait for it, naming it when it does not finish. */
- (BOOL)syncDraw:(AnnibaleMetalWork *)work index:(unsigned)index sample:(BOOL)sample
	    why:(char *)why size:(size_t)size
{
	struct rwa_device *device = [[_queue device] mesaDevice];

	if (mesa.flush == NULL || mesa.finish == NULL)
		return YES;
	bool said = rw_sync_log_wanted(commit_count);

	rw_describe_draw(work, [work->render render], commit_count, index, said);
	mesa.flush(device, why, size);
	if (mesa.finish(device, why, size) != 0) {
		if (!said)
			rw_print("%s\n", rw_last_draw);
		rw_print("sync: commit %u work %u did not finish: pipeline %p, %u colour attachments, "
			 "%u textures, %u buffers: %s\n", commit_count, index,
			 (void *)[work->render render], work->colorCount, work->textureCount, work->count,
			 why);
		rw_dump_kept_air([work->render render], "hung");
		[self failWith:why];
		return NO;
	}
	if (sample)
		[self thumbWork:work index:index after:YES];
	rw_pixel_probe(work, commit_count, index);
	return YES;
}

/* ANNIBALE_THUMB_DRAWS (annibalemetal_diag.inc): the attachments before a draw, or the attachments
 * and the textures after it. */
- (void)thumbWork:(AnnibaleMetalWork *)work index:(unsigned)index after:(BOOL)after
{
	if (!rw_thumbs_wanted(commit_count) || !rw_thumb_draws ||
	    !rw_thumb_work_wanted(work, commit_count))
		return;
	for (unsigned i = 0; i < work->colorCount; i++)
		rw_thumb([work->color[i] mesaTexture], work->color[i], commit_count, index,
			 after ? "out" : "pre", i);
	if (work->depth != nil)   /* slot 8: depth values, rwa_texture_thumbnail */
		rw_thumb([work->depth mesaTexture], work->depth, commit_count, index, after ? "out" : "pre", 8);
	for (unsigned i = 0; after && i < work->textureCount; i++)
		rw_thumb([work->textures[i] mesaTexture], work->textures[i], commit_count, index, "in", i);
	for (unsigned i = 0; !after && i < work->vertexBufferCount; i++)
		rw_thumb_words("vertex", i, work->vertexBuffers[i], work->vertexBufferOffsets[i],
			       commit_count, index);
	for (unsigned i = 0; !after && i < work->count; i++)
		rw_thumb_words("fragment", i, work->buffers[i], work->bufferOffsets[i], commit_count,
			       index);
}

- (BOOL)runDraw:(AnnibaleMetalWork *)work why:(char *)why size:(size_t)size
{
	uint64_t rd_t0 = mach_absolute_time();
	struct rwa_texture *color[8] = { NULL };
	struct rwa_texture *resolve[8] = { NULL };
	struct rwa_buffer *vertex_buffers[RW_MAX_BUFFERS] = { NULL };
	struct rwa_vertex_stream vertex_streams[RW_MAX_BUFFERS] = { { NULL, 0 } };
	struct rwa_buffer *fragment_buffers[RW_MAX_BUFFERS] = { NULL };
	struct rwa_texture *fragment_textures[RW_MAX_BUFFERS] = { NULL };
	struct rwa_sampler *fragment_samplers[RW_MAX_BUFFERS] = { NULL };
	struct rwa_texture *vertex_textures[RW_MAX_BUFFERS] = { NULL };
	struct rwa_sampler *vertex_samplers[RW_MAX_BUFFERS] = { NULL };
	/* and Metal's own table for each stage: the same entries as the arrays above with
	 * the OFFSET beside each, which rwa_bindings has nowhere to put. One array for
	 * both of the things an offset means -- which encoding of an argument buffer, and
	 * which block of a buffer argument -- because Metal has one call behind both. */
	struct rwa_buffer_bind vertex_table[RW_MAX_BUFFERS] = { { NULL, 0 } };
	struct rwa_buffer_bind fragment_table[RW_MAX_BUFFERS] = { { NULL, 0 } };

	/* Pairs with the `rd out` line below: a draw that entered and did not come back is the
	 * one worth reading, so entering is recorded here and its own exit always says so. The
	 * condition is on the commit, not on this draw, so the line appears only where the frame
	 * is already slow. */
	bool rd_said_in = false;

	if (rw_ticks_us(mach_absolute_time() - commit_started) > RW_COMMIT_SLOW_FOR_IN) {
		rd_said_in = true;
		rw_print("rd in %u %u %u %p\n", commit_count, work->count, work->textureCount,
		    (void *)[work->render render]);
	}

	if (mesa.render_draw == NULL) {
		snprintf(why, size, "this compiler library can compute but not yet draw");
		[self failWith:why];
		return NO;
	}
	for (unsigned i = 0; i < work->colorCount; i++) {
		color[i] = [work->color[i] mesaTexture];
		resolve[i] = work->resolve[i] != nil ? [work->resolve[i] mesaTexture] : NULL;
		if (work->resolve[i] != nil && resolve[i] == NULL) {
			snprintf(why, size, "the resolve texture of colour attachment %u did "
					    "not come from the compiler library, so there is "
					    "nothing to resolve into", i);
			[self failWith:why];
			return NO;
		}
	}
	/*
	 * Metal's one vertex buffer table, split in two by the pipeline's own mask: an index
	 * the vertex descriptor fetches attributes from is a STREAM, with its offset, and
	 * every other index is a [[buffer(n)]] ARGUMENT of the vertex stage. The library
	 * refuses a descriptor that claims an index the module also reads as a buffer
	 * (air_metal.h), so the two sets cannot overlap and this split cannot drop a
	 * binding.
	 *
	 * The offset is honoured on the stream side and still unimplemented on the argument
	 * side, and that asymmetry is said out loud rather than left in a comment: the
	 * library takes a stream's offset as Metal's own `offset:` and rwa_bindings has
	 * nowhere to put one.
	 */
	unsigned stream_mask = [work->render vertexStreamMask];

	for (unsigned i = 0; i < work->vertexBufferCount; i++) {
		/* Metal's own offset, for whichever of the other two things index i is: an
		 * argument buffer (which encoding to read) or a buffer argument (which
		 * block). The library takes it from here and judges it there, where the
		 * shader's own address space is in hand; a stream's offset is the stream
		 * array's below and an index is never both. */
		if (!(stream_mask & (1u << i))) {
			vertex_table[i].buffer = [work->vertexBuffers[i] mesaBuffer];
			vertex_table[i].offset = work->vertexBufferOffsets[i];
		}
		if (i < RWA_MAX_VERTEX_BUFFERS && (stream_mask & (1u << i))) {
			vertex_streams[i].buffer = [work->vertexBuffers[i] mesaBuffer];
			vertex_streams[i].offset = work->vertexBufferOffsets[i];
			if (work->vertexBuffers[i] != nil &&
			    vertex_streams[i].buffer == NULL) {
				snprintf(why, size, "the buffer bound as vertex stream %u did "
						    "not come from the compiler library, so "
						    "there is nothing to fetch vertices out "
						    "of", i);
				[self failWith:why];
				return NO;
			}
			continue;
		}
		vertex_buffers[i] = [work->vertexBuffers[i] mesaBuffer];
	}
	if ([work->render vertexStreamCount] > RW_MAX_BUFFERS) {
		snprintf(why, size, "this pipeline fetches from %u vertex stream slots and "
				    "this driver's table holds %u", [work->render
				    vertexStreamCount], RW_MAX_BUFFERS);
		[self failWith:why];
		return NO;
	}
	for (unsigned i = 0; i < work->count; i++) {
		fragment_buffers[i] = [work->buffers[i] mesaBuffer];
		fragment_table[i].buffer = fragment_buffers[i];
		fragment_table[i].offset = work->bufferOffsets[i];
		if (work->buffers[i] != nil && fragment_buffers[i] == NULL) {
			snprintf(why, size, "the buffer bound at fragment buffer index %u did "
					    "not come from the compiler library, so there is "
					    "nothing to bind", i);
			[self failWith:why];
			return NO;
		}
	}
	for (unsigned i = 0; i < work->textureCount; i++) {
		fragment_textures[i] = [work->textures[i] mesaTexture];
		if (fragment_textures[i] == NULL && work->textures[i] != nil) {
			rw_print("texture %u of this draw is a %s with no texture in the compiler "
			         "library, so it cannot be bound\n", i,
			         object_getClassName(work->textures[i]));
		}
	}
	for (unsigned i = 0; i < work->samplerCount; i++) {
		fragment_samplers[i] = [work->samplers[i] mesaSampler];
	}
	for (unsigned i = 0; i < work->vertexTextureCount; i++)
		vertex_textures[i] = [work->vertexTextures[i] mesaTexture];
	for (unsigned i = 0; i < work->vertexSamplerCount; i++)
		vertex_samplers[i] = [work->vertexSamplers[i] mesaSampler];
	struct rwa_draw draw = {
		.color = color,
		.color_count = work->colorCount,
		.clear_color = work->clears ? &work->clearColor[0][0] : NULL,
		/* The depth attachment, its two load actions, the state that was bound and
		 * the depth range of the viewport -- which is where the quad's own depth
		 * comes from, the generated vertex stage putting every corner at clip z = 0
		 * (-setViewport: has the whole of it). Without a viewport the contract's
		 * default [0, 1] applies and the quad sits at 0, the near plane. */
		.depth = [work->depth mesaTexture],
		.stencil = [work->stencil mesaTexture],
		.clear_depth = work->clearsDepth ? &work->clearDepth : NULL,
		.clear_stencil = work->clearsStencil ? &work->clearStencil : NULL,
		.depth_stencil = [work->depthStencilState mesaDepthStencil],
		.stencil_reference = { work->stencilReference[0], work->stencilReference[1] },
		.depth_range = work->hasDepthRange ? work->depthRange : NULL,
		.viewport = work->hasViewportRect ? work->viewportRect : NULL,
		.scissor = work->hasScissorRect ? work->scissorRect : NULL,
		.vertex = { .buffers = vertex_buffers, .buffer_count = work->vertexBufferCount,
			    .textures = vertex_textures, .texture_count = work->vertexTextureCount,
			    .samplers = vertex_samplers, .sampler_count = work->vertexSamplerCount },
		/* and the streams the layout fetches from, at Metal's own indices with
		 * Metal's own offsets; the count is what the library needs covered, which
		 * is the highest index the pipeline fetches from plus one. */
		.vertex_streams = vertex_streams,
		.vertex_stream_count = [work->render vertexStreamCount],
		.fragment = {
			.buffers = fragment_buffers, .buffer_count = work->count,
			.textures = fragment_textures, .texture_count = work->textureCount,
			.samplers = fragment_samplers, .sampler_count = work->samplerCount,
		},
		.primitive = work->primitive,
		.vertex_start = work->vertexStart,
		.vertex_count = work->vertexCount,
		/* The index buffer, by the same rule as every other resource here: it has to
		 * be one of ours, because what the library needs is the Gallium resource
		 * behind it and a buffer from the kernel path (or from another driver) has
		 * none. -mesaBuffer is nil for such a buffer, and nil here would be a draw
		 * the library reads as non-indexed -- the vertices in the wrong order, which
		 * is the one outcome worse than an error. So it is caught where the mapping
		 * fails and not left to the library, which has no way to tell the two apart. */
		.index_buffer = [work->indexBuffer mesaBuffer],
		.index_type = work->indexType,
		.index_buffer_offset = work->indexBufferOffset,
		.base_vertex = work->baseVertex,
		.instance_count = work->instanceCount,
		.base_instance = work->baseInstance,
		/* Metal's own table for each stage, at Metal's own indices: the offsets the
		 * arrays above have nowhere to put. The library takes an argument buffer's
		 * whole binding from here and a buffer argument's offset only, so the two
		 * readings cannot disagree -- and where both name a buffer it checks that
		 * they name the same one. */
		.vertex_buffer_table = vertex_table,
		.vertex_buffer_table_count = work->vertexBufferCount,
		.fragment_buffer_table = fragment_table,
		.fragment_buffer_table_count = work->count,
		/* One entry per colour attachment, NULL where the pass named no resolve target:
		 * the library reads the array and skips the holes, so an ordinary pass costs it
		 * one loop over its attachments and nothing else. */
		.resolve = resolve,
		.discard = work->discards,
		.blend_color = work->hasBlendColor ? work->blendColor : NULL,
		.provoking_vertex_mode = work->provokingVertexMode,
		.viewport_transform_disabled = work->viewportTransformEnabled ? 0u : 1u,
		.primitive_restart_mode = work->primitiveRestartMode,
		.resolve_yinvert_mask = work->resolveYInvertMask,
		.output_yinvert_mask = work->outputYInvertMask,
		.pass_opengl_mode_enabled = work->passOpenGLModeEnabled ? 1u : 0u,
		.point_coord_yflip_enabled = work->pointCoordYFlipEnabled ? 1u : 0u,
		.alpha_test_reference = work->alphaTestReference,
		.cull_mode = work->cullMode,
		.front_facing_winding = work->frontFacingWinding,
		.triangle_fill_mode = work->triangleFillMode,
		.depth_bias = work->depthBias,
		.depth_bias_slope_scale = work->depthBiasSlopeScale,
		.depth_bias_clamp = work->depthBiasClamp,
	};

	if (work->indexBuffer != nil && draw.index_buffer == NULL) {
		snprintf(why, size, "the index buffer of this draw did not come from the "
		         "compiler library, so there is nothing to read the indices out of");
		[self failWith:why];
		return NO;
	}

	/* The call the watch thread watches: a draw that stops moving is inside this one, and the
	 * dump it asks for names the kernel call that thread is asleep in. One dump per draw comes
	 * from the serial, which is bumped here and compared there. */
	__atomic_store_n(&rw_draw_serial, __atomic_add_fetch(&rw_draw_serial, 1, __ATOMIC_RELAXED),
	    __ATOMIC_RELEASE);
	__atomic_store_n(&rw_draw_began_us, rw_now_us(), __ATOMIC_RELEASE);
	uint64_t rd_t1 = mach_absolute_time();
	int rd_rc = mesa.render_draw([work->render render], &draw, why, size);
	uint64_t rd_t2 = mach_absolute_time();
	__atomic_store_n(&rw_draw_began_us, 0, __ATOMIC_RELEASE);

	/* Said when this draw announced itself above, and also when it was slow without doing so:
	 * the pair is what makes a missing `rd out` mean a draw that did not return. `binds` is the
	 * time spent filling the bindings before the call, `draw` is the call itself, `total` is both
	 * plus this method's own entry, and `slow` repeats the 50 ms test so the line says why it is
	 * here without the reader comparing two thresholds. */
	uint64_t rd_draw_us = rw_ticks_us(rd_t2 - rd_t1);

	if (rd_said_in || rd_draw_us > RW_DRAW_SLOW_US) {
		rw_print("rd out %u %u %u %u %u %p binds=%llu draw=%llu total=%llu slow=%u\n",
		    commit_count, work->count, work->textureCount, work->vertexBufferCount,
		    work->colorCount, (void *)[work->render render],
		    (unsigned long long)rw_ticks_us(rd_t1 - rd_t0),
		    (unsigned long long)rd_draw_us, (unsigned long long)rw_ticks_us(rd_t2 - rd_t0),
		    rd_draw_us > RW_DRAW_SLOW_US ? 1u : 0u);
	}

	if (rd_rc != 0) {
		rw_print("the draw failed: %s\n", why);
		rw_dump_refused_air([work->render render]);
		[self failWith:why];
		return NO;
	}
	return YES;
}

- (void)failWith:(const char *)reason
{
	rw_print("command buffer failed: %s\n", reason);
	[_error release];
	_error = [[NSError errorWithDomain:@"AnnibaleMetal" code:4
				  userInfo:@{ NSLocalizedDescriptionKey:
					      [NSString stringWithUTF8String:reason] }] retain];
	_failed = YES;
}

/* The fence is the whole point: a dispatch that the GPU does not finish must not read as a
 * result. air_run learned that the expensive way (docs/air.md section 5). */
- (void)waitUntilCompleted
{
	char why[512] = { 0 };

	if ([self annibaleAwaitCompletion] || __atomic_load_n(&_phase, __ATOMIC_ACQUIRE) == RW_CB_PHASE_FINISHED) {
		return;
	}
	/* The uncommitted fallback also changes Mesa pending; serialize it with submission. */
	pthread_mutex_lock(&rw_commit_lock);
	if (__atomic_load_n(&_phase, __ATOMIC_ACQUIRE) >= RW_CB_PHASE_COMMITTED) {
		pthread_mutex_unlock(&rw_commit_lock);
		[self annibaleAwaitCompletion];
		return;
	}

	/* Recorded before the call and cleared after it, so a wait that never returns leaves
	 * its record standing and the watch thread says so. The fields go in before the slot,
	 * because the slot is what the watch thread reads to decide the record is complete. */
	__atomic_add_fetch(&hb_wait, 1, __ATOMIC_RELAXED);

	unsigned slot = __atomic_add_fetch(&fence_waits, 1, __ATOMIC_ACQ_REL);

	fence_frame = commit_count;
	fence_owner = (const void *)self;
	fence_tid = (unsigned)pthread_mach_thread_np(pthread_self());
	fence_began_us = rw_now_us();
	__atomic_store_n(&fence_wait, slot, __ATOMIC_RELEASE);

	if (mesa.finish([[_queue device] mesaDevice], why, sizeof(why)) != 0) {
		__atomic_store_n(&fence_wait, 0, __ATOMIC_RELEASE);
		rw_print("THE GPU DID NOT FINISH: %s\n", why);
		[_error release];
		_error = [[NSError errorWithDomain:@"AnnibaleMetal" code:3
					  userInfo:@{ NSLocalizedDescriptionKey:
						      [NSString stringWithUTF8String:why] }] retain];
		_failed = YES;
		__atomic_store_n(&_status, RW_CB_ERROR, __ATOMIC_RELEASE);
		__atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE);
		pthread_mutex_unlock(&rw_commit_lock);
		return;
	}
	__atomic_store_n(&fence_wait, 0, __ATOMIC_RELEASE);
	/* A texture over a buffer is a copy (rwa_texture_from_buffer); what the work wrote into
	 * one goes back into its buffer before a caller reads the buffer as the result. */
	if (mesa.buffer_textures_writeback != NULL) {
		mesa.buffer_textures_writeback([[_queue device] mesaDevice]);
	}
	__atomic_store_n(&_status, _failed ? RW_CB_ERROR : RW_CB_COMPLETED, __ATOMIC_RELEASE);
	__atomic_store_n(&_phase, RW_CB_PHASE_FINISHED, __ATOMIC_RELEASE);
	pthread_mutex_unlock(&rw_commit_lock);
}

- (void)waitUntilScheduled { }

/*
 * HANDLERS, AND WHERE THEY RUN.
 *
 * Both of these used to call the block the moment it was added -- which is before the work
 * the block is about, on whichever thread encoded it. That was defensible while the only
 * caller was this port's own test; it is not once backboardd is the caller, and it is the
 * other half of why the system sends -[MTLCommandQueueSPI setCompletionQueue:]: a daemon
 * says WHERE its completion handlers may run precisely because it must not have them on its
 * own thread.
 *
 * So handlers are kept until the work they are about: scheduled ones go out at -commit, completed
 * ones from the completion thread once the GPU has done the buffer (annibalemetal_completion.inc).
 */
- (void)addScheduledHandler:(void (^)(id))handler
{
	if (handler != NULL) {
		[self annibaleAddScheduled:handler];
	}
}

- (void)addCompletedHandler:(void (^)(id))handler
{
	if (handler != NULL) {
		[self annibaleAddCompleted:handler];
	}
}

/* -commitWithDeadline: is an abstract entry of _MTLCommandBuffer, so inheriting it aborts
 * rather than defaulting. The deadline is for work that is worthless if it is late (a frame
 * that misses its vsync); Apple's drivers hand it to the GPU's scheduler. There is one
 * scheduler here and one priority, so the deadline cannot be honoured -- but the COMMIT
 * must happen, and a deadline that is merely unmet is a late frame while a commit that
 * never happens is a daemon waiting for ever. */
- (void)commitWithDeadline:(NSUInteger)deadline
{
	(void)deadline;
	RW_ONCE("a command buffer was committed with a deadline; this driver "
		"has one ring and no scheduler to tell, so the work is committed and the "
		"deadline is not promised\n");
	[self commit];
}

- (void)addPurgedResource:(id)resource { (void)resource; [self annibalePurgedNote]; }
- (void)addPurgedHeap:(id)heap         { (void)heap; [self annibalePurgedNote]; }

/* Metal records on a command buffer every resource of its that was purged while the buffer
 * referenced it, so that -commit can fail the buffer instead of reading pages that are
 * gone. Nothing of this driver's is ever volatile -- -setPurgeableState: answers
 * MTLPurgeableStateNonVolatile for every resource, which is what they are -- so a report
 * here means Metal and this driver disagree about a resource, and that is worth a line
 * rather than a silent buffer that fails later for no stated reason. */
- (void)annibalePurgedNote
{
	RW_ONCE("Metal reported a purged resource on a command buffer, but "
		"nothing this driver allocates is volatile; the report is noted and the "
		"buffer is not failed\n");
}

@end
