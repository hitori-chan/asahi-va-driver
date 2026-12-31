/*
 * libva-v4l2request - a VA-API backend for V4L2 stateless (Request API)
 * video decoders.
 *
 * The overall decode flow follows the FFmpeg v4l2-request hwaccel design:
 * a small circular queue of mmap()ed OUTPUT buffers, each with its own
 * media request, carries the bitstream and codec controls.
 *
 * A VA surface is bound to one CAPTURE buffer on its first decode and keeps
 * it for the surface's whole lifetime, so vaExportSurfaceHandle() always
 * returns the same dma-buf for a given VASurfaceID - dma-buf consumers that
 * cache imports per surface id (e.g. mpv --vo=dmabuf-wayland) rely on that
 * stability. Frames reference each other through the buffer timestamp, which
 * encodes the CAPTURE buffer index. Because the kernel gives no protection
 * against overwriting a reference (see dev-stateless-decoder.rst: a decoded
 * buffer must not be reused as a decode target until every frame referencing
 * it has been dequeued), reuse of a surface's buffer for a new decode is
 * gated: the driver waits until all frames that referenced its previous
 * contents have completed before overwriting it.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef V4L2_REQUEST_H
#define V4L2_REQUEST_H

#include <linux/videodev2.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>

#include <va/va.h>
#include <va/va_backend.h>

#include "config.h"

/* Monotonic timestamp in nanoseconds, for measuring how long waits block. */
static inline uint64_t v4l2r_now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000000ull + ts.tv_nsec;
}

/*
 * Apple Interchange: the compressed layout the AVD keeps its references in
 * and the display controller scans out (kernel uapi; newer than some
 * distributions' headers).
 */
#ifndef DRM_FORMAT_MOD_APPLE_INTERCHANGE
#define DRM_FORMAT_MOD_APPLE_INTERCHANGE fourcc_mod_code(APPLE, 3)
#endif
#ifndef V4L2_PIX_FMT_APPLE_AX12
#define V4L2_PIX_FMT_APPLE_AX12	v4l2_fourcc('A', 'X', '1', '2')
#endif

#define V4L2R_MAX_PROFILES		32
#define V4L2R_MAX_ENTRYPOINTS		4
#define V4L2R_MAX_CONFIG_ATTRIBUTES	16
#define V4L2R_MAX_IMAGE_FORMATS		8
#define V4L2R_MAX_SUBPIC_FORMATS	1
#define V4L2R_MAX_DISPLAY_ATTRIBUTES	1

#define V4L2R_MAX_DECODERS		8
#define V4L2R_MAX_PIXELFORMATS		16

/* Number of OUTPUT (bitstream) buffers in the per-context circular queue. */
#define V4L2R_OUTPUT_BUFFERS		4
/* Largest CAPTURE buffer count we can track in the queued bitmask. With a
 * per-frame buffer pool the count reaches roughly the client's live surface
 * count plus the pipeline depth, so keep headroom up to the 64-bit bitmask. */
#define V4L2R_MAX_CAPTURE_BUFFERS	64

/* Upper bound on any single wait for the hardware (buffer/request/fence). */
#define V4L2R_POLL_TIMEOUT_MS		2000

/* In-flight job slots on the format converter, per decode context. */
#define V4L2R_CONVERT_SLOTS		4

#define V4L2R_ID_OFFSET_CONFIG		0x01000000
#define V4L2R_ID_OFFSET_CONTEXT		0x02000000
#define V4L2R_ID_OFFSET_SURFACE		0x04000000
#define V4L2R_ID_OFFSET_BUFFER		0x08000000
#define V4L2R_ID_OFFSET_IMAGE		0x10000000

struct v4l2r_driver;
struct v4l2r_context;
struct v4l2r_codec;
struct vpp_ctx;

void v4l2r_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void v4l2r_trace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/*
 * One V4L2 stateless decoder found during device enumeration: the media
 * device it hangs off and the coded (OUTPUT queue) pixelformats it accepts.
 */
struct v4l2r_decoder {
	bool requestless;	/* no media device: plain QBUF on the video node */
	char media_path[256];
	char video_path[256];
	char card[32];
	uint32_t pixelformats[V4L2R_MAX_PIXELFORMATS];
	unsigned int nb_pixelformats;
};

/*
 * A plain (non-request) V4L2 mem2mem format converter, e.g. the Rockchip
 * RGA. Used to turn decoder-only CAPTURE formats (the packed 10-bit NV15)
 * into NV12 that displays and clients can consume. pixelformats lists the
 * source (OUTPUT queue) formats the device can read.
 */
struct v4l2r_converter {
	char video_path[256];
	char card[32];
	uint32_t pixelformats[V4L2R_MAX_PIXELFORMATS];
	unsigned int nb_pixelformats;
};

/*
 * Trivial handle table: VA object ids are offset + slot index. Slots hold
 * malloc()ed objects, lookups are O(1). Protected by the driver mutex.
 */
struct v4l2r_handles {
	void **slots;
	unsigned int size;
	uint32_t id_offset;
};

int v4l2r_handles_init(struct v4l2r_handles *h, uint32_t id_offset);
void v4l2r_handles_destroy(struct v4l2r_handles *h);
/* Allocates a zeroed object of object_size, returns its id or VA_INVALID_ID. */
uint32_t v4l2r_handles_alloc(struct v4l2r_handles *h, size_t object_size);
/* Gives an object made elsewhere (malloc()ed) an id, or VA_INVALID_ID. */
uint32_t v4l2r_handles_insert(struct v4l2r_handles *h, void *object);
void *v4l2r_handles_lookup(struct v4l2r_handles *h, uint32_t id);
/* Frees the id and hands its object back, still allocated. */
void *v4l2r_handles_take(struct v4l2r_handles *h, uint32_t id);
void v4l2r_handles_free(struct v4l2r_handles *h, uint32_t id);
/* Iterate live objects; *iter starts at 0. Returns NULL at the end. */
void *v4l2r_handles_next(struct v4l2r_handles *h, unsigned int *iter,
			 uint32_t *id);

/* Grow a realloc()ed array to hold at least needed elements. Element count
 * capacity is kept in *alloc_elements; returns -1 on allocation failure. */
int v4l2r_array_reserve(void **array, unsigned int *alloc_elements,
			unsigned int needed, size_t element_size);

struct v4l2r_config {
	VAProfile profile;
	VAEntrypoint entrypoint;
	/* NULL for video processing configs (VAProfileNone/VideoProc). */
	const struct v4l2r_codec *codec;
	unsigned int rt_format;
	VAConfigAttrib attributes[V4L2R_MAX_CONFIG_ATTRIBUTES];
	int nb_attributes;
};

struct v4l2r_surface {
	struct v4l2r_context *ctx;	/* context the surface is bound to */
	VASurfaceID id;			/* own VA id, for logging/tracing */
	pthread_mutex_t mutex;
	struct v4l2r_surface_vainfo {
		unsigned int width;
		unsigned int height;
		unsigned int rt_format;
		uint32_t fourcc;		/* requested pixel format, 0 = default */
		/* The client takes Interchange only (its DRM format modifiers). */
		bool interchange;
	} va;
	int capture_index;		/* CAPTURE buffer index, -1 if unbound */
	bool let_go;			/* decoded, its buffer another's since */
	/* Its picture was lost, none decoded since: a buffer that could not go
	 * holds the one before, which is no reference (surface_lost()). */
	bool lost;
	VASurfaceStatus status;
	/* Its picture was not decoded, or in error: vaQuerySurfaceError() names
	 * it, up to the next one written here. Set under the context's mutex
	 * before the CAPTURE buffer is let go: without one nobody waits. */
	bool failed;
	VADecodeErrorType error;
	VASurfaceDecodeMBErrors errors[2];	/* what that call gives */

	uint32_t pixelformat;
	uint32_t width;
	uint32_t height;
	uint32_t pitch;
	unsigned int nb_planes;
	uint32_t plane_size[VIDEO_MAX_PLANES];
	int dmabuf_fd[VIDEO_MAX_PLANES];
	void *map[VIDEO_MAX_PLANES];

	const struct v4l2r_format_info *info;

	/* The client holds the backing: its dma-bufs were exported, or images
	 * derived from it are alive (driver mutex). It cannot be replaced. */
	bool exported;
	unsigned int derived;

	/* The backing's CPU caching (surface.c, driver mutex): cached when the
	 * kernel honoured V4L2_MEMORY_FLAG_NON_COHERENT; then whether the CPU
	 * may hold lines of it, and whether a device (the decoder) wrote it
	 * since the CPU last dropped them. */
	bool cached;
	bool cpu_lines;
	bool device_wrote;

	/* Codec scratch, e.g. the AV1 order hint of the decoded frame. */
	uint32_t codec_tag;
	/* The context's told_failures when it was last decoded into (AV1). */
	uint32_t told_failures;
};

VAStatus v4l2r_surface_prepare(struct v4l2r_driver *drv,
			       struct v4l2r_surface *surface, bool need_maps);
/* Drop a backing that cannot be a CAPTURE buffer of this format, so that the
 * next prepare allocates one that can; -1 when the client holds it. */
int v4l2r_surface_fit(struct v4l2r_driver *drv, struct v4l2r_surface *surface,
		      const struct v4l2_format *format);

/*
 * The CPU's access to a mapped backing, access DMA_BUF_SYNC_READ, _WRITE or
 * _RW: a cached backing's caches kept around it (DMA_BUF_IOCTL_SYNC). No-ops
 * on an uncached one.
 */
void v4l2r_surface_cpu_begin(struct v4l2r_driver *drv,
			     struct v4l2r_surface *surface, uint64_t access);
void v4l2r_surface_cpu_end(struct v4l2r_driver *drv,
			   struct v4l2r_surface *surface, uint64_t access);
/* A device wrote the backing (the decoder, a converter). */
void v4l2r_surface_device_wrote(struct v4l2r_driver *drv,
				struct v4l2r_surface *surface);
/* Before another device reads a backing the client was given (exporting:
 * being given now): drop the CPU's lines a device wrote over. */
void v4l2r_surface_settle(struct v4l2r_driver *drv,
			  struct v4l2r_surface *surface, bool exporting);

/* LIBVA_V4L2_CACHE (driver.c), for A/B runs. */
enum v4l2r_cache_mode {
	V4L2R_CACHE_DEFAULT,	/* cached where the kernel offers it */
	V4L2R_CACHE_COHERENT,	/* "coherent": never ask for cached memory */
	V4L2R_CACHE_NOSETTLE,	/* "nosettle": cached, v4l2r_surface_settle() off */
};
enum v4l2r_cache_mode v4l2r_cache_mode(void);

/*
 * ASAHI_VA_INTERCHANGE=1 (driver.c): decode 8-bit 4:2:0 into Apple
 * Interchange for every client, as for one whose surfaces take that modifier
 * only. The display controller scans it out; the GPU and the CPU cannot read
 * it, so only for a client that hands its pictures to the display alone
 * (mpv's dmabuf-wayland on a compositor that puts them on a plane).
 */
bool v4l2r_interchange_forced(void);

/* Per CAPTURE buffer state, lives in the context that allocated it. The
 * buffer holds the current decoded content of ->surface, or is free when
 * ->surface is NULL (its index then sits in the context free list). */
struct v4l2r_capture_buffer {
	struct v4l2r_surface *surface;
	/* Submission count of the most recent frame that used this buffer as a
	 * reference. A new decode may not overwrite the buffer until
	 * ctx->completed reaches this value, i.e. until every frame that
	 * references its current contents has finished decoding. */
	uint64_t last_ref_seq;
	/* Submission count of the last frame decoded into this buffer. */
	uint64_t decode_seq;
	/* Bytes it was created with, 0 for a buffer that is not there. The
	 * kernel takes no smaller memory for it, whatever the format is now. */
	size_t size;
};

struct v4l2r_output_buffer {
	uint32_t index;
	int request_fd;
	uint8_t *addr;
	uint32_t size;
	uint32_t bytesused;
	struct timeval timestamp;
};

/* State of the picture being assembled between Begin/EndPicture. */
struct v4l2r_picture {
	struct v4l2r_output_buffer *output;
	struct v4l2r_surface *target;
	/* Bitmask of CAPTURE buffer indices this frame references, accumulated
	 * as the codec resolves reference timestamps. Used to mark those
	 * buffers as needed until this frame completes. */
	uint64_t ref_mask;
	/* Those it does not read but a later frame may (VP9's other slots):
	 * they keep their buffers, capture_let_go(). */
	uint64_t kept_mask;
};

struct v4l2r_buffer {
	VABufferType type;
	unsigned int element_size;
	unsigned int nb_elements;
	void *data;
	/* Set for images derived from a surface: data points into the
	 * CAPTURE buffer mapping and must not be freed. */
	bool derived;
	/* The surface a derived image maps, NULL once that is destroyed. */
	struct v4l2r_surface *surface;
	/* A derived image's maps open, and the DMA_BUF_SYNC_* access they
	 * asked for (driver mutex). */
	unsigned int map_count;
	uint64_t map_access;
};

struct v4l2r_image {
	VAImage image;
};

/* Payload byte size of a VA buffer (element_size * nb_elements). Client
 * supplied, so validate offsets/sizes against it before dereferencing. */
static inline size_t v4l2r_buffer_bytes(const struct v4l2r_buffer *buf)
{
	return (size_t)buf->element_size * buf->nb_elements;
}

struct v4l2r_context {
	struct v4l2r_driver *drv;
	VAConfigID config_id;
	VAProfile profile;
	const struct v4l2r_codec *codec;
	const struct v4l2r_decoder *decoder;
	void *codec_priv;

	int video_fd;
	int media_fd;
	bool requestless;	/* decoder->requestless, see queue_decode() */

	/* The size its formats were set for, and the context's own: smaller
	 * where the session goes on at a larger one. */
	unsigned int picture_width;
	unsigned int picture_height;
	unsigned int context_width;
	unsigned int context_height;
	unsigned int bit_depth;		/* hint from the VA profile */
	/* The client's surfaces take Interchange (v4l2r_interchange_forced(),
	 * the surfaces' modifiers), unless a codec needs a linear picture
	 * (AV1's film grain, written by the CPU). */
	bool interchange;
	bool linear_only;

	struct v4l2_format output_format;
	struct v4l2_format capture_format;
	uint32_t output_capabilities;
	uint32_t capture_capabilities;
	bool streaming;			/* CAPTURE side fully configured */
	/* Its format set and OUTPUT streaming: not set again (a first
	 * decode's buffer may be on the CAPTURE queue before streaming). */
	bool capture_chosen;

	struct v4l2r_output_buffer output[V4L2R_OUTPUT_BUFFERS];
	uint8_t next_output;
	uint32_t queued_output;
	uint32_t queued_request;
	uint64_t queued_capture;
	/* Monotonic CAPTURE queue/dequeue counters (one per decoded frame).
	 * A CAPTURE dequeue signals the decode - and thus all of that frame's
	 * reference reads - has finished. Completion is in submission order on
	 * a stateless m2m decoder, so waiting for completed >= S waits for the
	 * first S submitted frames (and their reference reads) to finish. */
	uint64_t submitted;
	uint64_t completed;
	pthread_mutex_t mutex;

	struct v4l2r_capture_buffer captures[V4L2R_MAX_CAPTURE_BUFFERS];
	unsigned int nb_captures;
	/* The queue takes no more CAPTURE buffers than it had when one was
	 * refused; 0 until then. */
	unsigned int captures_max;

	struct v4l2r_picture pic;
	bool in_picture;
	/* The buffers that the last frame submitted named and its own: all that
	 * the next one may name, whatever has come of that one yet. */
	uint64_t last_refs;
	/* pic.ref_mask of a frame the codec holds back: not submitted yet, it
	 * still names these buffers, whatever became of their surfaces. */
	uint64_t held_refs;
	/* Serialises the picture entrypoints with codec->flush(). A sync or
	 * read of a held surface flushes it from the caller's thread (FFmpeg
	 * downloads frames on its filter thread while its decoder thread
	 * renders the next one), and the flush borrows pic and the codec
	 * state to submit the held frame. Taken before mutex. */
	pthread_mutex_t picture_mutex;

	/* Video processing state for VAEntrypointVideoProc contexts; such
	 * contexts have no codec, decoder device or queues. See convert.c. */
	struct vpp_ctx *vpp;

	/* A frame's reference was no picture of this session (logged once). */
	bool ref_missing;

	/* Threads that hold it (v4l2r_surface_context_get()), and their end;
	 * driver mutex. */
	unsigned int users;
	pthread_cond_t unused;

	/* A picture failed before the kernel had it, and none was decoded since
	 * (v4l2r_picture_lost()). */
	bool picture_lost;
	/* The pictures in a row that v4l2r_decode() failed. */
	unsigned int failures;
	/* The pictures the client was told had failed. */
	uint32_t told_failures;
	/* The kernel does not set the size of the running session. */
	bool size_kept;
	/* Taken over from a destroyed context, no picture decoded since. */
	bool taken_over;
	/* While parked: the thread that destroyed the context, and the next
	 * of the driver's list (driver mutex). */
	pthread_t parked_by;
	struct v4l2r_context *parked_next;
};

/* Submit any decode a codec is holding back for this surface (no-op unless
 * the surface belongs to a context whose codec defers submission). */
void v4l2r_flush_surface(struct v4l2r_driver *drv,
			 struct v4l2r_surface *surface);

/*
 * The surface's context, held, and the CAPTURE buffer it has there (-1: none);
 * NULL without one. Another thread may end the context, or its session, at any
 * time: what is not that context's own thread follows surface->ctx through this
 * alone. The end waits for v4l2r_context_put(). Driver mutex not held.
 */
struct v4l2r_context *v4l2r_surface_context_get(struct v4l2r_driver *drv,
						const struct v4l2r_surface *surface,
						int *index);
void v4l2r_context_put(struct v4l2r_context *ctx);

struct v4l2r_driver {
	struct v4l2r_handles configs;
	struct v4l2r_handles contexts;
	struct v4l2r_handles surfaces;
	struct v4l2r_handles buffers;
	struct v4l2r_handles images;
	pthread_mutex_t mutex;

	/* Destroyed contexts' decode sessions, kept for the next context of
	 * the same thread (context.c, "A session kept across contexts");
	 * driver mutex. */
	struct v4l2r_context *parked;

	struct v4l2r_decoder decoders[V4L2R_MAX_DECODERS];
	unsigned int nb_decoders;
	struct v4l2r_converter converter;
	bool has_converter;
};

static inline struct v4l2r_driver *v4l2r_driver(VADriverContextP va_ctx)
{
	return va_ctx->pDriverData;
}

#define V4L2R_CONFIG(drv, id) \
	((struct v4l2r_config *)v4l2r_handles_lookup(&(drv)->configs, id))
#define V4L2R_CONTEXT(drv, id) \
	((struct v4l2r_context *)v4l2r_handles_lookup(&(drv)->contexts, id))
#define V4L2R_SURFACE(drv, id) \
	((struct v4l2r_surface *)v4l2r_handles_lookup(&(drv)->surfaces, id))
#define V4L2R_BUFFER(drv, id) \
	((struct v4l2r_buffer *)v4l2r_handles_lookup(&(drv)->buffers, id))
#define V4L2R_IMAGE(drv, id) \
	((struct v4l2r_image *)v4l2r_handles_lookup(&(drv)->images, id))

/* Locked lookup for entrypoint prologues (drv->mutex must not be held);
 * the bare V4L2R_* macros above are for use under the driver mutex. */
static inline void *v4l2r_handles_get(struct v4l2r_driver *drv,
				      struct v4l2r_handles *h, uint32_t id)
{
	void *object;

	pthread_mutex_lock(&drv->mutex);
	object = v4l2r_handles_lookup(h, id);
	pthread_mutex_unlock(&drv->mutex);

	return object;
}

#define V4L2R_CONFIG_GET(drv, id) \
	((struct v4l2r_config *)v4l2r_handles_get(drv, &(drv)->configs, id))
#define V4L2R_CONTEXT_GET(drv, id) \
	((struct v4l2r_context *)v4l2r_handles_get(drv, &(drv)->contexts, id))
#define V4L2R_SURFACE_GET(drv, id) \
	((struct v4l2r_surface *)v4l2r_handles_get(drv, &(drv)->surfaces, id))
#define V4L2R_BUFFER_GET(drv, id) \
	((struct v4l2r_buffer *)v4l2r_handles_get(drv, &(drv)->buffers, id))
#define V4L2R_IMAGE_GET(drv, id) \
	((struct v4l2r_image *)v4l2r_handles_get(drv, &(drv)->images, id))

/*
 * CAPTURE pixelformats the driver knows how to hand out, together with the
 * DRM description used for dma-buf export. Mirrors the FFmpeg hwcontext
 * table.
 */
struct v4l2r_format_info {
	uint32_t pixelformat;
	uint32_t drm_format;
	uint64_t drm_modifier;
	uint32_t va_fourcc;		/* 0 when not representable as VAImage */
	unsigned int rt_format;
	unsigned int bit_depth;
	bool linear;			/* mappable for DeriveImage/GetImage */
};

const struct v4l2r_format_info *v4l2r_format_by_pixelformat(uint32_t pixelformat);
const struct v4l2r_format_info *v4l2r_capture_format_info(struct v4l2r_context *ctx);

/* --- decode engine (decode.c) --- */

/*
 * Frame referencing: the CAPTURE buffer index is turned into a buffer
 * timestamp, matching v4l2_timeval_to_ns() on the kernel side.
 */
static inline uint64_t v4l2r_capture_index_timestamp(int index)
{
	return ((uint64_t)index + 1) * 1000;
}

/* Timestamp of the CAPTURE buffer a reference surface was decoded into.
 * Returns 0 when the surface is invalid, was never decoded, or was decoded
 * in another session (whose buffers the decoder cannot reach). */
uint64_t v4l2r_surface_timestamp(struct v4l2r_context *ctx, VASurfaceID id);
/* The surface keeps its CAPTURE buffer over the frame being assembled, which does
 * not read it. */
void v4l2r_surface_keep(struct v4l2r_context *ctx, VASurfaceID id);

int v4l2r_set_controls(struct v4l2r_context *ctx, int request_fd,
		       struct v4l2_ext_control *controls, unsigned int count);
int v4l2r_query_control(struct v4l2r_context *ctx,
			struct v4l2_query_ext_ctrl *control);
int v4l2r_query_control_default(struct v4l2r_context *ctx, uint32_t id,
				int64_t *value);

/* Reserve the next OUTPUT buffer of the circular queue for the current
 * picture, waiting for it to be dequeued if it is still in flight. */
VAStatus v4l2r_picture_begin(struct v4l2r_context *ctx,
			     struct v4l2r_surface *target);
/* Move to a fresh OUTPUT buffer, used between per-slice requests. */
VAStatus v4l2r_picture_next_output(struct v4l2r_context *ctx);

/* Append bitstream data to the current OUTPUT buffer, growing it when the
 * staged bitstream outgrows the allocation. */
VAStatus v4l2r_append_output(struct v4l2r_context *ctx, const void *data,
			     size_t size);

/* Replace an OUTPUT buffer with a larger one, preserving its content
 * (context.c). Used when a frame's bitstream overflows the buffer. */
int v4l2r_output_buffer_grow(struct v4l2r_context *ctx,
			     struct v4l2r_output_buffer *output,
			     size_t min_size);

/* Submit the current request. When the codec runs slice based decoding,
 * first/last describe the slice position within the frame and the CAPTURE
 * buffer is held between slices. */
VAStatus v4l2r_decode(struct v4l2r_context *ctx,
		      struct v4l2_ext_control *controls, unsigned int count,
		      bool first_slice, bool last_slice);

/* No slice comes any more of a picture that failed: its CAPTURE buffer back. */
void v4l2r_picture_flush_held(struct v4l2r_context *ctx);

/* A picture into the surface (or NULL) failed before the kernel had it. */
void v4l2r_picture_lost(struct v4l2r_context *ctx,
			struct v4l2r_surface *surface);

/* Ends the picture without a decode: it needs one that was lost. The controls
 * are those the kernel chooses its CAPTURE formats by. */
VAStatus v4l2r_decode_lost(struct v4l2r_context *ctx,
			   struct v4l2_ext_control *controls,
			   unsigned int count);

/*
 * More than one picture lost: the pictures fail one after another, or none was
 * ever decoded. The client is told of each then, so that a player goes over to
 * software decoding (mpv after three errors in a row), where it is not of what
 * one lost picture leaves undecoded.
 */
static inline bool v4l2r_decode_failing(const struct v4l2r_context *ctx)
{
	return ctx->failures > 1 || (ctx->picture_lost && !ctx->submitted);
}

/* Block until the CAPTURE buffer of the surface has been dequeued. */
VAStatus v4l2r_sync_capture(struct v4l2r_context *ctx, int capture_index);

/* Block until at least the first target frames have completed decoding, i.e.
 * until ctx->completed >= target. Used to drain the frames that reference a
 * buffer before it is overwritten by a new decode. */
VAStatus v4l2r_wait_completed(struct v4l2r_context *ctx, uint64_t target);

/*
 * open() and ioctl() on a video device. Every call there takes the device's
 * lock, which all its clients share, and a signal ends the wait for it: the
 * call is made again. None is left out, for a picture given up for a signal is
 * lost, and a queue half set up, or a frame with one buffer queued, is worse.
 */
int v4l2r_open(const char *path, int flags);
int v4l2r_ioctl(int fd, unsigned long request, void *arg);

/* poll() on one descriptor. A signal ends poll() whatever the handler's flags
 * say: it waits again, for what is left of the time. */
int v4l2r_poll(struct pollfd *pollfd, int timeout_ms);

/* Non-blocking dequeue sweep, used by vaQuerySurfaceStatus. */
void v4l2r_reap_capture(struct v4l2r_context *ctx);

/* --- context management (context.c) --- */

/* Bind the surface's CAPTURE buffer for the frame about to be decoded
 * (allocating it on the surface's first decode), performing the one-time
 * CAPTURE queue setup on the first call, and waiting until the buffer is no
 * longer needed as a reference before it is reused. */
VAStatus v4l2r_context_bind_surface(struct v4l2r_context *ctx,
				    struct v4l2r_surface *surface);

/* Take a CAPTURE buffer that is not queued from its surface, never to be used
 * again. */
void v4l2r_context_drop_capture(struct v4l2r_context *ctx, int index);

/* Return a destroyed surface's CAPTURE buffer to the orphan free list. */
void v4l2r_surface_release_capture(struct v4l2r_driver *drv,
				   struct v4l2r_surface *surface);
/* Close the parked decode sessions (driver mutex not held). */
void v4l2r_context_close_parked(struct v4l2r_driver *drv);

/* The first picture of a session taken over, its controls known: start the
 * CAPTURE side again if they do not go with its format. An error when the kernel
 * took neither. */
int v4l2r_context_check_taken_over(struct v4l2r_context *ctx,
				   struct v4l2_ext_control *controls,
				   unsigned int count);

/* Let a surface of a parked session go, for a context that decodes into it. */
void v4l2r_surface_unpark(struct v4l2r_driver *drv,
			  struct v4l2r_surface *surface);

/* --- surface helpers (surface.c) --- */

/* Make a surface's pixels available for reading: submit a held-back decode,
 * wait for the decode itself and for any pending format conversion. */
VAStatus v4l2r_surface_ready(struct v4l2r_driver *drv,
			     struct v4l2r_surface *surface);

const struct v4l2r_codec *v4l2r_codec_for_profile(VAProfile profile);
const struct v4l2r_codec **v4l2r_codec_list(unsigned int *count);
unsigned int v4l2r_profile_bit_depth(VAProfile profile);
unsigned int v4l2r_profile_rt_format(VAProfile profile);

/* --- VA entrypoints --- */

VAStatus v4l2r_Terminate(VADriverContextP va_ctx);
VAStatus v4l2r_QueryConfigProfiles(VADriverContextP va_ctx, VAProfile *profiles,
				   int *num_profiles);
VAStatus v4l2r_QueryConfigEntrypoints(VADriverContextP va_ctx, VAProfile profile,
				      VAEntrypoint *entrypoints,
				      int *num_entrypoints);
VAStatus v4l2r_QueryConfigAttributes(VADriverContextP va_ctx,
				     VAConfigID config_id, VAProfile *profile,
				     VAEntrypoint *entrypoint,
				     VAConfigAttrib *attrib_list,
				     int *num_attribs);
VAStatus v4l2r_CreateConfig(VADriverContextP va_ctx, VAProfile profile,
			    VAEntrypoint entrypoint, VAConfigAttrib *attrib_list,
			    int num_attribs, VAConfigID *config_id);
VAStatus v4l2r_DestroyConfig(VADriverContextP va_ctx, VAConfigID config_id);
VAStatus v4l2r_GetConfigAttributes(VADriverContextP va_ctx, VAProfile profile,
				   VAEntrypoint entrypoint,
				   VAConfigAttrib *attrib_list, int num_attribs);

VAStatus v4l2r_CreateSurfaces(VADriverContextP va_ctx, int width, int height,
			      int format, int num_surfaces,
			      VASurfaceID *surfaces);
VAStatus v4l2r_CreateSurfaces2(VADriverContextP va_ctx, unsigned int format,
			       unsigned int width, unsigned int height,
			       VASurfaceID *surfaces, unsigned int num_surfaces,
			       VASurfaceAttrib *attrib_list,
			       unsigned int num_attribs);
VAStatus v4l2r_DestroySurfaces(VADriverContextP va_ctx, VASurfaceID *surface_list,
			       int num_surfaces);
VAStatus v4l2r_SyncSurface(VADriverContextP va_ctx, VASurfaceID render_target);
VAStatus v4l2r_QuerySurfaceStatus(VADriverContextP va_ctx,
				  VASurfaceID render_target,
				  VASurfaceStatus *status);
VAStatus v4l2r_QuerySurfaceError(VADriverContextP va_ctx,
				 VASurfaceID render_target,
				 VAStatus error_status, void **error_info);
VAStatus v4l2r_QuerySurfaceAttributes(VADriverContextP va_ctx, VAConfigID config,
				      VASurfaceAttrib *attrib_list,
				      unsigned int *num_attribs);
VAStatus v4l2r_ExportSurfaceHandle(VADriverContextP va_ctx, VASurfaceID surface_id,
				   uint32_t mem_type, uint32_t flags,
				   void *descriptor);
VAStatus v4l2r_PutSurface(VADriverContextP va_ctx, VASurfaceID surface,
			  void *draw, short srcx, short srcy,
			  unsigned short srcw, unsigned short srch,
			  short destx, short desty,
			  unsigned short destw, unsigned short desth,
			  VARectangle *cliprects, unsigned int number_cliprects,
			  unsigned int flags);
VAStatus v4l2r_LockSurface(VADriverContextP va_ctx, VASurfaceID surface,
			   unsigned int *fourcc, unsigned int *luma_stride,
			   unsigned int *chroma_u_stride,
			   unsigned int *chroma_v_stride,
			   unsigned int *luma_offset,
			   unsigned int *chroma_u_offset,
			   unsigned int *chroma_v_offset,
			   unsigned int *buffer_name, void **buffer);
VAStatus v4l2r_UnlockSurface(VADriverContextP va_ctx, VASurfaceID surface);

VAStatus v4l2r_CreateContext(VADriverContextP va_ctx, VAConfigID config_id,
			     int picture_width, int picture_height, int flag,
			     VASurfaceID *render_targets, int num_render_targets,
			     VAContextID *context_id);
VAStatus v4l2r_DestroyContext(VADriverContextP va_ctx, VAContextID context_id);

VAStatus v4l2r_CreateBuffer(VADriverContextP va_ctx, VAContextID context_id,
			    VABufferType type, unsigned int size,
			    unsigned int num_elements, void *data,
			    VABufferID *buf_id);
VAStatus v4l2r_BufferSetNumElements(VADriverContextP va_ctx, VABufferID buf_id,
				    unsigned int num_elements);
VAStatus v4l2r_MapBuffer(VADriverContextP va_ctx, VABufferID buf_id,
			 void **pbuf);
#if VA_CHECK_VERSION(1, 21, 0)
VAStatus v4l2r_MapBuffer2(VADriverContextP va_ctx, VABufferID buf_id,
			  void **pbuf, uint32_t flags);
#endif
VAStatus v4l2r_UnmapBuffer(VADriverContextP va_ctx, VABufferID buf_id);
VAStatus v4l2r_DestroyBuffer(VADriverContextP va_ctx, VABufferID buf_id);
VAStatus v4l2r_BufferInfo(VADriverContextP va_ctx, VABufferID buf_id,
			  VABufferType *type, unsigned int *size,
			  unsigned int *num_elements);
VAStatus v4l2r_AcquireBufferHandle(VADriverContextP va_ctx, VABufferID buf_id,
				   VABufferInfo *buf_info);
VAStatus v4l2r_ReleaseBufferHandle(VADriverContextP va_ctx, VABufferID buf_id);

VAStatus v4l2r_BeginPicture(VADriverContextP va_ctx, VAContextID context_id,
			    VASurfaceID render_target);
VAStatus v4l2r_RenderPicture(VADriverContextP va_ctx, VAContextID context_id,
			     VABufferID *buffers, int num_buffers);
VAStatus v4l2r_EndPicture(VADriverContextP va_ctx, VAContextID context_id);

VAStatus v4l2r_QueryImageFormats(VADriverContextP va_ctx, VAImageFormat *formats,
				 int *num_formats);
VAStatus v4l2r_CreateImage(VADriverContextP va_ctx, VAImageFormat *format,
			   int width, int height, VAImage *image);
VAStatus v4l2r_DeriveImage(VADriverContextP va_ctx, VASurfaceID surface_id,
			   VAImage *image);
VAStatus v4l2r_DestroyImage(VADriverContextP va_ctx, VAImageID image_id);
VAStatus v4l2r_SetImagePalette(VADriverContextP va_ctx, VAImageID image,
			       unsigned char *palette);
VAStatus v4l2r_GetImage(VADriverContextP va_ctx, VASurfaceID surface_id,
			int x, int y, unsigned int width, unsigned int height,
			VAImageID image_id);
VAStatus v4l2r_PutImage(VADriverContextP va_ctx, VASurfaceID surface,
			VAImageID image, int src_x, int src_y,
			unsigned int src_width, unsigned int src_height,
			int dest_x, int dest_y, unsigned int dest_width,
			unsigned int dest_height);

VAStatus v4l2r_QuerySubpictureFormats(VADriverContextP va_ctx,
				      VAImageFormat *format_list,
				      unsigned int *flags,
				      unsigned int *num_formats);
VAStatus v4l2r_CreateSubpicture(VADriverContextP va_ctx, VAImageID image,
				VASubpictureID *subpicture);
VAStatus v4l2r_DestroySubpicture(VADriverContextP va_ctx,
				 VASubpictureID subpicture);
VAStatus v4l2r_SetSubpictureImage(VADriverContextP va_ctx,
				  VASubpictureID subpicture, VAImageID image);
VAStatus v4l2r_SetSubpictureChromakey(VADriverContextP va_ctx,
				      VASubpictureID subpicture,
				      unsigned int chromakey_min,
				      unsigned int chromakey_max,
				      unsigned int chromakey_mask);
VAStatus v4l2r_SetSubpictureGlobalAlpha(VADriverContextP va_ctx,
					VASubpictureID subpicture,
					float global_alpha);
VAStatus v4l2r_AssociateSubpicture(VADriverContextP va_ctx,
				   VASubpictureID subpicture,
				   VASurfaceID *target_surfaces,
				   int num_surfaces, short src_x, short src_y,
				   unsigned short src_width,
				   unsigned short src_height, short dest_x,
				   short dest_y, unsigned short dest_width,
				   unsigned short dest_height,
				   unsigned int flags);
VAStatus v4l2r_DeassociateSubpicture(VADriverContextP va_ctx,
				     VASubpictureID subpicture,
				     VASurfaceID *target_surfaces,
				     int num_surfaces);

VAStatus v4l2r_QueryDisplayAttributes(VADriverContextP va_ctx,
				      VADisplayAttribute *attr_list,
				      int *num_attributes);
VAStatus v4l2r_GetDisplayAttributes(VADriverContextP va_ctx,
				    VADisplayAttribute *attr_list,
				    int num_attributes);
VAStatus v4l2r_SetDisplayAttributes(VADriverContextP va_ctx,
				    VADisplayAttribute *attr_list,
				    int num_attributes);

#endif /* V4L2_REQUEST_H */
