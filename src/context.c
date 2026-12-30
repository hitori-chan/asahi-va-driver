/*
 * VA context lifecycle: decoder device selection, queue setup and
 * surface-to-CAPTURE-buffer binding.
 *
 * The CAPTURE side is configured lazily on the first decode, once the
 * codec controls (e.g. the SPS) are known, so the kernel driver can pick
 * a suitable frame format - mirroring the FFmpeg hwaccel probe order.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/videodev2.h>

#include "v4l2_request.h"
#include "codec/codec.h"
#include "vpp.h"

static int set_format(struct v4l2r_context *ctx, enum v4l2_buf_type type,
		      uint32_t pixelformat, uint32_t buffersize)
{
	struct v4l2_format format = {
		.type = type,
	};

	format.fmt.pix_mp.width = ctx->picture_width;
	format.fmt.pix_mp.height = ctx->picture_height;
	format.fmt.pix_mp.pixelformat = pixelformat;
	format.fmt.pix_mp.plane_fmt[0].sizeimage = buffersize;
	format.fmt.pix_mp.num_planes = 1;

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_S_FMT, &format) < 0)
		return -errno;

	return 0;
}

static int query_buffer_capabilities(struct v4l2r_context *ctx,
				     enum v4l2_buf_type type,
				     uint32_t *capabilities)
{
	struct v4l2_create_buffers buffers = {
		.count = 0,
		.memory = V4L2_MEMORY_MMAP,
		.format.type = type,
	};

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_CREATE_BUFS, &buffers) < 0)
		return -errno;

	*capabilities = buffers.capabilities;
	return 0;
}

static bool try_output_format(struct v4l2r_context *ctx, uint32_t pixelformat)
{
	struct v4l2_fmtdesc fmtdesc = {
		.type = ctx->output_format.type,
	};

	while (v4l2r_ioctl(ctx->video_fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0) {
		if (fmtdesc.pixelformat == pixelformat)
			return true;
		fmtdesc.index++;
	}

	return false;
}

static bool try_framesize(struct v4l2r_context *ctx, uint32_t pixelformat)
{
	struct v4l2_frmsizeenum frmsize = {
		.pixel_format = pixelformat,
	};

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) < 0)
		return errno == ENOTTY;

	do {
		if (frmsize.type == V4L2_FRMSIZE_TYPE_DISCRETE &&
		    ctx->picture_width == frmsize.discrete.width &&
		    ctx->picture_height == frmsize.discrete.height)
			return true;

		if ((frmsize.type == V4L2_FRMSIZE_TYPE_STEPWISE ||
		     frmsize.type == V4L2_FRMSIZE_TYPE_CONTINUOUS) &&
		    ctx->picture_width >= frmsize.stepwise.min_width &&
		    ctx->picture_height >= frmsize.stepwise.min_height &&
		    ctx->picture_width <= frmsize.stepwise.max_width &&
		    ctx->picture_height <= frmsize.stepwise.max_height)
			return true;

		frmsize.index++;
	} while (v4l2r_ioctl(ctx->video_fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) >= 0);

	return false;
}

/*
 * Pick a CAPTURE format. Preference order:
 *  1. linear formats representable as VA images with matching bit depth,
 *     so display interop (dma-buf import) and readback work best,
 *  2. the driver preferred (default) format with matching bit depth,
 *  3. any known format with matching bit depth,
 *  4. any known format.
 */
static int select_capture_format(struct v4l2r_context *ctx)
{
	enum v4l2_buf_type type = ctx->capture_format.type;
	const struct v4l2r_format_info *info;
	struct v4l2_format format = {
		.type = type,
	};
	struct v4l2_fmtdesc fmtdesc = {
		.type = type,
	};
	uint32_t best = 0;
	int best_score = -1;

	while (v4l2r_ioctl(ctx->video_fd, VIDIOC_ENUM_FMT, &fmtdesc) >= 0) {
		info = v4l2r_format_by_pixelformat(fmtdesc.pixelformat);
		fmtdesc.index++;

		if (!info)
			continue;

		bool depth_ok = !ctx->bit_depth ||
				info->bit_depth == ctx->bit_depth;
		int score = 0;

		if (depth_ok)
			score += 2;
		if (info->linear && info->va_fourcc && depth_ok)
			score += 4;
		/* what the client takes, over a linear picture */
		if (info->pixelformat == V4L2_PIX_FMT_APPLE_AX12 && depth_ok &&
		    ctx->interchange && !ctx->linear_only)
			score += 8;

		if (score > best_score) {
			best_score = score;
			best = info->pixelformat;
		}
	}

	/* Prefer the driver default over other non-linear candidates. */
	if (best_score < 6 &&
	    v4l2r_ioctl(ctx->video_fd, VIDIOC_G_FMT, &format) >= 0) {
		info = v4l2r_format_by_pixelformat(format.fmt.pix_mp.pixelformat);
		if (info && (!ctx->bit_depth || info->bit_depth == ctx->bit_depth))
			best = info->pixelformat;
	}

	if (!best)
		return -EINVAL;

	return set_format(ctx, type, best, 0);
}

/* --- OUTPUT bitstream buffers with their media requests --- */

static void output_buffer_cleanup(struct v4l2r_context *ctx,
				  struct v4l2r_output_buffer *output)
{
	(void)ctx;

	if (output->request_fd >= 0) {
		close(output->request_fd);
		output->request_fd = -1;
	}

	if (output->addr) {
		munmap(output->addr, output->size);
		output->addr = NULL;
	}
}

/* Create and map one OUTPUT buffer; sizeimage overrides the size from the
 * queue format when nonzero (used to grow buffers mid-stream). */
static int output_buffer_setup(struct v4l2r_context *ctx,
			       struct v4l2r_output_buffer *output,
			       uint32_t sizeimage)
{
	struct v4l2_create_buffers buffers = {
		.count = 1,
		.memory = V4L2_MEMORY_MMAP,
		.format = ctx->output_format,
	};
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer = {0};
	off_t offset;
	void *addr;

	if (sizeimage)
		buffers.format.fmt.pix_mp.plane_fmt[0].sizeimage = sizeimage;

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_CREATE_BUFS, &buffers) < 0) {
		v4l2r_log("failed to create OUTPUT buffer: %s\n",
			  strerror(errno));
		return -errno;
	}

	/* The queued_output/queued_request bitmasks track buffers by index. */
	if (buffers.index >= 32)
		return -ENOSPC;

	buffer.type = ctx->output_format.type;
	buffer.index = buffers.index;
	buffer.length = VIDEO_MAX_PLANES;
	buffer.m.planes = planes;

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_QUERYBUF, &buffer) < 0) {
		v4l2r_log("failed to query OUTPUT buffer %u: %s\n",
			  buffers.index, strerror(errno));
		return -errno;
	}

	output->index = buffer.index;
	output->size = buffer.m.planes[0].length;
	offset = buffer.m.planes[0].m.mem_offset;

	addr = mmap(NULL, output->size, PROT_READ | PROT_WRITE, MAP_SHARED,
		    ctx->video_fd, offset);
	if (addr == MAP_FAILED) {
		v4l2r_log("failed to map OUTPUT buffer %u: %s\n",
			  output->index, strerror(errno));
		return -errno;
	}
	output->addr = addr;
	output->bytesused = 0;

	if (!ctx->requestless &&
	    ioctl(ctx->media_fd, MEDIA_IOC_REQUEST_ALLOC, &output->request_fd) < 0) {
		v4l2r_log("failed to allocate request: %s\n", strerror(errno));
		output->request_fd = -1;
		return -errno;
	}

	v4l2r_trace("allocated OUTPUT buffer #%u (%u bytes)\n",
		  output->index, output->size);

	return 0;
}

/*
 * Replace an OUTPUT buffer whose bitstream ran out of room with a larger
 * one, preserving the data staged so far. V4L2 cannot free individual
 * buffers, so the replaced one stays allocated (but idle) until the
 * context is destroyed; sizes double, so this happens at most a few times
 * per context and lets the initial allocation stay far below the raw
 * frame size.
 */
int v4l2r_output_buffer_grow(struct v4l2r_context *ctx,
			     struct v4l2r_output_buffer *output,
			     size_t min_size)
{
	struct v4l2r_output_buffer grown = { .request_fd = -1 };
	uint32_t size = output->size;
	int ret;

	while ((size_t)size < min_size) {
		if (size > UINT32_MAX / 2)
			return -ENOSPC;
		size *= 2;
	}

	ret = output_buffer_setup(ctx, &grown, size);
	if (ret < 0 || grown.size < min_size) {
		output_buffer_cleanup(ctx, &grown);
		return ret < 0 ? ret : -ENOSPC;
	}

	memcpy(grown.addr, output->addr, output->bytesused);
	grown.bytesused = output->bytesused;

	/* The replaced buffer is idle - next_output() waited for its dequeue
	 * before the picture started - but its request may still be marked in
	 * flight; forget it along with the buffer. */
	pthread_mutex_lock(&ctx->mutex);
	ctx->queued_request &= ~(1u << output->index);
	output_buffer_cleanup(ctx, output);
	*output = grown;
	pthread_mutex_unlock(&ctx->mutex);

	v4l2r_log("grew OUTPUT buffer to %u bytes\n", grown.size);

	return 0;
}

/* --- CAPTURE buffer pool --- */

static void capture_buffer_cleanup(struct v4l2r_capture_buffer *capture)
{
	if (capture->surface) {
		capture->surface->ctx = NULL;
		capture->surface->capture_index = -1;
		capture->surface = NULL;
	}
}

/* Per-CAPTURE-buffer size implied by the negotiated format, in bytes. */
static size_t capture_format_bytes(const struct v4l2_format *fmt)
{
	size_t bytes = 0;

	for (unsigned int i = 0; i < fmt->fmt.pix_mp.num_planes; i++)
		bytes += fmt->fmt.pix_mp.plane_fmt[i].sizeimage;

	return bytes;
}

/* Allocate one new CAPTURE buffer, returning its index (unbound). */
static int capture_buffer_new(struct v4l2r_context *ctx)
{
	struct v4l2_create_buffers buffers = {
		.count = 1,
		.memory = V4L2_MEMORY_DMABUF,
		.format = ctx->capture_format,
	};
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer = {0};
	struct v4l2r_capture_buffer *capture;
	size_t bufsize = capture_format_bytes(&ctx->capture_format);
	unsigned int room = 0, live = 0;

	/* an index whose buffer was removed is handed out again */
	while (room < ctx->nb_captures && ctx->captures[room].size)
		room++;
	for (unsigned int i = 0; i < ctx->nb_captures; i++)
		live += ctx->captures[i].size != 0;
	if (ctx->captures_max && live >= ctx->captures_max)
		return -ENOBUFS;
	if (room >= V4L2R_MAX_CAPTURE_BUFFERS) {
		v4l2r_log("CAPTURE buffer limit reached (%u buffers, ~%llu MiB); "
			  "refusing to allocate more\n", ctx->nb_captures,
			  (unsigned long long)((uint64_t)ctx->nb_captures *
					       bufsize >> 20));
		return -ENOSPC;
	}

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_CREATE_BUFS, &buffers) < 0) {
		if (errno == ENOBUFS && live) {
			ctx->captures_max = live;
			v4l2r_trace("the queue takes no more than %u CAPTURE "
				    "buffers\n", live);
			return -ENOBUFS;
		}
		v4l2r_log("failed to allocate CAPTURE buffer #%u (%zu bytes; "
			  "already %u buffers ~%llu MiB allocated): %s\n",
			  ctx->nb_captures, bufsize, ctx->nb_captures,
			  (unsigned long long)((uint64_t)ctx->nb_captures *
					       bufsize >> 20),
			  strerror(errno));
		return -errno;
	}

	if (buffers.index >= V4L2R_MAX_CAPTURE_BUFFERS)
		return -ENOSPC;

	buffer.type = ctx->capture_format.type;
	buffer.index = buffers.index;
	buffer.length = VIDEO_MAX_PLANES;
	buffer.m.planes = planes;
	buffer.memory = V4L2_MEMORY_DMABUF;

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_QUERYBUF, &buffer) < 0) {
		v4l2r_log("failed to query CAPTURE buffer %u: %s\n",
			  buffers.index, strerror(errno));
		return -errno;
	}

	capture = &ctx->captures[buffer.index];
	memset(capture, 0, sizeof(*capture));
	capture->size = bufsize;

	if (buffer.index >= ctx->nb_captures)
		ctx->nb_captures = buffer.index + 1;

	{
		size_t got = capture_format_bytes(&ctx->capture_format);
		v4l2r_trace("allocated CAPTURE buffer #%u (%zu bytes); "
			  "%u buffers, ~%llu MiB total\n", buffer.index, got,
			  ctx->nb_captures,
			  (unsigned long long)((uint64_t)ctx->nb_captures *
					       got >> 20));
	}

	return buffer.index;
}

/*
 * Wait for external consumers of the buffer's exported dma-buf(s) to finish
 * reading. POLLOUT on a dma-buf completes only once all fences on its
 * reservation object have signalled, which for an imported buffer includes the
 * read fence a GPU attaches while sampling it. Buffers that were never exported
 * carry fd == -1 and are skipped.
 */
static void capture_wait_readers(struct v4l2r_capture_buffer *capture)
{
	for (unsigned int i = 0; i < capture->surface->nb_planes; i++) {
		struct pollfd pfd = {
			.fd = capture->surface->dmabuf_fd[i],
			.events = POLLOUT,
		};

		if (capture->surface->dmabuf_fd[i] < 0)
			continue;

		v4l2r_poll(&pfd, V4L2R_POLL_TIMEOUT_MS);
	}
}

/* Wait until nothing decodes into a CAPTURE buffer, predicts from it or
 * reads it. */
static void capture_wait_idle(struct v4l2r_context *ctx, int index)
{
	v4l2r_sync_capture(ctx, index);
	v4l2r_wait_completed(ctx, ctx->captures[index].last_ref_seq);
	/* an orphan's memory went with its surface */
	if (ctx->captures[index].surface)
		capture_wait_readers(&ctx->captures[index]);
}

/*
 * A buffer orphaned by a destroyed surface, or -1. One made for a larger size
 * than the format is now (context_resize()) could not be queued with a new
 * surface's memory: it is removed. One that a frame not submitted yet names
 * as a reference is not free: that frame would find the new picture there.
 */
static int find_cap(struct v4l2r_context *ctx)
{
	size_t size = capture_format_bytes(&ctx->capture_format);
	uint64_t named = ctx->pic.ref_mask | ctx->held_refs;

	for (unsigned int i = 0; i < ctx->nb_captures; i++) {
		struct v4l2_remove_buffers remove = {
			.index = i,
			.count = 1,
			.type = ctx->capture_format.type,
		};

		if (ctx->captures[i].surface || !ctx->captures[i].size ||
		    (named & (UINT64_C(1) << i)))
			continue;
		if (ctx->captures[i].size <= size)
			return i;

		capture_wait_idle(ctx, i);
		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_REMOVE_BUFS, &remove) == 0)
			ctx->captures[i].size = 0;
	}

	return -1;
}

static int context_resize(struct v4l2r_context *ctx, unsigned int width,
			  unsigned int height);

/* Take a surface's buffer from it; the surface stays the context's. */
static void capture_unbind(struct v4l2r_context *ctx, int index)
{
	struct v4l2r_capture_buffer *capture = &ctx->captures[index];

	pthread_mutex_lock(&ctx->drv->mutex);
	if (capture->surface)
		capture->surface->capture_index = -1;
	capture->surface = NULL;
	pthread_mutex_unlock(&ctx->drv->mutex);
}

void v4l2r_context_drop_capture(struct v4l2r_context *ctx, int index)
{
	struct v4l2_remove_buffers remove = {
		.index = index,
		.count = 1,
		.type = ctx->capture_format.type,
	};

	capture_unbind(ctx, index);
	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_REMOVE_BUFS, &remove) < 0)
		v4l2r_log("CAPTURE buffer #%d stays, unused: %s\n", index,
			  strerror(errno));
	ctx->captures[index].size = 0;
}

/*
 * With no CAPTURE buffer left to have: the one whose picture has been out of
 * use longest is let go. A client may hold any number of surfaces (Firefox's
 * pool grows past the 32 buffers that the kernel gives a queue), the decoder
 * needs a buffer for its target and its references alone. The picture stays
 * in its surface's own memory; the decoder only no longer finds it as a
 * reference. So not one that the last frame, the one at hand or one held back
 * names, nor the last one's target: a frame names all that a later one may
 * need, the whole DPB, VP9's and AV1's eight slots, VP8's three. (MPEG-2's next
 * frames need its two latest pictures only.)
 */
static bool capture_let_go(struct v4l2r_context *ctx)
{
	uint64_t named = ctx->pic.ref_mask | ctx->pic.kept_mask |
			 ctx->held_refs | ctx->last_refs;
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_surface *surface;
	uint64_t oldest = UINT64_MAX;
	int index = -1;

	/* another thread may destroy a surface: not under this mutex */
	pthread_mutex_lock(&drv->mutex);
	for (unsigned int i = 0; i < ctx->nb_captures; i++) {
		const struct v4l2r_capture_buffer *capture = &ctx->captures[i];
		uint64_t used = capture->decode_seq > capture->last_ref_seq ?
				capture->decode_seq : capture->last_ref_seq;

		if (!capture->surface || (named & (UINT64_C(1) << i)) ||
		    used >= oldest)
			continue;
		oldest = used;
		index = i;
	}
	pthread_mutex_unlock(&drv->mutex);
	if (index < 0)
		return false;

	/* its decode, and the frames that read it */
	if (v4l2r_wait_completed(ctx, oldest) != VA_STATUS_SUCCESS)
		return false;

	pthread_mutex_lock(&drv->mutex);
	surface = ctx->captures[index].surface;
	if (surface) {
		v4l2r_trace("surface 0x%08x lets CAPTURE buffer #%d go\n",
			    surface->id, index);
		surface->capture_index = -1;
		surface->let_go = true;
		ctx->captures[index].surface = NULL;
	}
	pthread_mutex_unlock(&drv->mutex);
	return true;
}

/*
 * The session's size follows a surface that its layout does not serve: the
 * decoder takes a frame smaller than its formats. A client with one pool at
 * its largest size has these after a stream shrank (FFmpeg makes a new pool at
 * each size, and Chromium destroys its own):
 *  - a surface whose memory it holds (exported, or an image derived from it),
 *    which keeps the layout it was made with;
 *  - any other, whose memory must have room for the size it was created with,
 *    as vaGetImage() reads all of it.
 * Not in Interchange, whose layout is the picture's (ix_grid_fits()).
 */
static bool capture_follow_surface(struct v4l2r_context *ctx,
				   const struct v4l2r_surface *surface)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->capture_format.fmt.pix_mp;
	unsigned int width = surface->va.width, height = surface->va.height;
	bool held;

	/*
	 * The kernel sets the size of a VP9 or AV1 session alone, once its
	 * CAPTURE format is chosen: for the first picture too, whose layout the
	 * next ones share.
	 */
	if (!ctx->capture_chosen || !ctx->codec->session_outlives_context ||
	    ctx->size_kept || pix->pixelformat == V4L2_PIX_FMT_APPLE_AX12)
		return true;

	pthread_mutex_lock(&ctx->drv->mutex);
	held = surface->nb_planes && (surface->exported || surface->derived) &&
	       surface->pixelformat == pix->pixelformat;
	pthread_mutex_unlock(&ctx->drv->mutex);

	if (held) {
		width = surface->width;
		height = surface->height;
		if (width == pix->width && height == pix->height)
			return true;
	} else if (width <= pix->width && height <= pix->height) {
		return true;
	}

	/* no smaller than the frame */
	if (width < ctx->context_width || height < ctx->context_height)
		return true;

	/* a size the decoder does not take leaves the session as it is */
	return context_resize(ctx, width, height) != -EIO;
}

/*
 * Ensure the surface has a CAPTURE buffer and that the buffer is safe to
 * decode into now. The memory is the surface's own for its whole lifetime -
 * so vaExportSurfaceHandle() is stable per VASurfaceID. It keeps its buffer
 * too, allocated (or an orphan from a destroyed surface recycled) on its first
 * decode, until the queue has none for another (capture_let_go()).
 *
 * Before a later decode overwrites the buffer, wait until its own previous
 * decode has finished and, crucially, until every frame that referenced its
 * previous contents has completed. The kernel matches reference frames purely
 * by CAPTURE buffer timestamp and offers no protection against overwriting
 * one still in use (dev-stateless-decoder.rst), so this wait is what prevents
 * reference corruption.
 */
static int capture_buffer_bind(struct v4l2r_context *ctx,
			       struct v4l2r_surface *surface)
{
	int index = surface->capture_index;
	bool bound;

	/* Refresh the completion counter with anything already finished. */
	v4l2r_reap_capture(ctx);

	if (!capture_follow_surface(ctx, surface))
		return -1;

	/* Bound at a larger size, its buffer takes no smaller memory. */
	if (index >= 0 && ctx->captures[index].size >
				  capture_format_bytes(&ctx->capture_format)) {
		capture_wait_idle(ctx, index);
		capture_unbind(ctx, index);
		index = -1;
	}
	bound = index >= 0;

	if (index < 0) {
		/* First decode into this surface: recycle a buffer orphaned by
		 * a destroyed surface, or grow the pool. */
		bool recycled = true;

		index = find_cap(ctx);
		if (index < 0) {
			recycled = false;
			index = capture_buffer_new(ctx);
		}
		/* a buffer let go is an orphan, or room for a new one when it
		 * was made for a larger size */
		if (index < 0 && capture_let_go(ctx)) {
			index = find_cap(ctx);
			recycled = index >= 0;
			if (index < 0)
				index = capture_buffer_new(ctx);
		}
		if (index < 0)
			return index;

		pthread_mutex_lock(&ctx->drv->mutex);
		ctx->captures[index].surface = surface;
		surface->ctx = ctx;
		surface->capture_index = index;
		surface->let_go = false;
		pthread_mutex_unlock(&ctx->drv->mutex);

		/*
		 * prepare the surface after setting ctx and index so it uses
		 * the selected pixelformat, once a backing made for another
		 * format is dropped
		 */
		if (v4l2r_surface_fit(ctx->drv, surface, &ctx->capture_format) ||
		    v4l2r_surface_prepare(ctx->drv, surface, false)) {
			/* Bound without memory, the buffer could never be
			 * queued; leave it free for the next surface. */
			capture_unbind(ctx, index);
			return -1;
		}

		v4l2r_trace("bind surface 0x%08x -> CAPTURE buffer #%d (%s)\n",
			  surface->id, index, recycled ? "recycled" : "new");
	}

	/* Do not overwrite the buffer while its own last decode is in flight,
	 * while any frame still references its current contents, or while
	 * the format converter is still reading it. */
	uint64_t t0 = v4l2r_now_ns();
	v4l2r_sync_capture(ctx, index);
	uint64_t t1 = v4l2r_now_ns();
	v4l2r_wait_completed(ctx, ctx->captures[index].last_ref_seq);
	uint64_t t2 = v4l2r_now_ns();

	/*
	 * The decoder writes into this buffer and the kernel offers no implicit
	 * synchronisation against an external consumer of the exported dma-buf.
	 * When a GPU is sampling it (e.g. mpv --vo=gpu importing the dma-buf as
	 * an EGL image), reuse would race the decode against the still in-flight
	 * read and tear the picture. POLLOUT on a dma-buf blocks until every
	 * fence on its reservation - including the GPU's read fence - signals, so
	 * wait for readers to finish before handing the buffer back to decode.
	 * No-op for a buffer never exported (fd < 0) or already idle.
	 */
	capture_wait_readers(&ctx->captures[index]);
	uint64_t t3 = v4l2r_now_ns();

	/* The session may have changed its size since the last decode here
	 * (context_resize()). */
	if (bound &&
	    (v4l2r_surface_fit(ctx->drv, surface, &ctx->capture_format) ||
	     v4l2r_surface_prepare(ctx->drv, surface, false)))
		return -1;

	v4l2r_trace("bind wait (surface 0x%08x buf #%d): sync %.2f refwait %.2f "
		    "readers %.2f ms\n", surface->id, index,
		    (t1 - t0) / 1e6, (t2 - t1) / 1e6, (t3 - t2) / 1e6);

	return 0;
}

/* --- a session kept across contexts --- */

/*
 * A VP9 or AV1 stream may change its size at an inter frame, which then
 * predicts from references of the old size, scaled. FFmpeg makes a new context at
 * each change of size (ff_get_format(): vaDestroyContext(), then
 * vaCreateContext() at the new size) and names the old context's surfaces
 * as the references, as VA-API allows: a surface outlives its context. The
 * V4L2 stateless decoder finds a reference only among the CAPTURE buffers of
 * its own instance, by the timestamp of the frame decoded into it, and the
 * instance keeps the stream's state with them (VP9's saved probability
 * contexts, the segment map, the last frame's size). So the session of a
 * destroyed context whose codec allows it is parked, its pictures still bound
 * to its CAPTURE buffers, and the next decode context of the same profile
 * takes it over: its references are found. The formats are set to the new
 * size under the old buffers, which keep the layout they were written with
 * (context_resize()). A kernel that refuses that on a streaming instance
 * still takes a smaller frame, in the session's layout; a context for a
 * larger size starts a session of its own there, the parked one is closed,
 * and an inter frame has lost its references.
 *
 * Two streams may share a display (a browser's tabs), so a session goes to the
 * thread that destroyed its context alone: a client destroys the old context
 * and creates the new one in one go. It may be another stream's all the same,
 * a playlist's next: v4l2r_context_check_taken_over() looks at its first
 * picture.
 *
 * A parked session is closed when its thread destroys another context or
 * creates one that cannot take it over, when its last picture's surface is
 * destroyed, and at vaTerminate().
 */

static void context_teardown(struct v4l2r_context *ctx);

static bool context_has_pictures(const struct v4l2r_context *ctx)
{
	for (unsigned int i = 0; i < ctx->nb_captures; i++)
		if (ctx->captures[i].surface)
			return true;

	return false;
}

/* Whether the session goes on once its context is destroyed. */
static bool context_can_park(const struct v4l2r_context *ctx)
{
	return ctx->codec && ctx->codec->session_outlives_context &&
	       !ctx->vpp && ctx->video_fd >= 0 && ctx->streaming &&
	       context_has_pictures(ctx);
}

static void context_close(struct v4l2r_context *ctx)
{
	v4l2r_trace("closing the parked %s session (%ux%u)\n",
		    ctx->codec->name, ctx->picture_width, ctx->picture_height);

	context_teardown(ctx);
	free(ctx);
}

/* Take ctx out of the parked sessions; false if it is none of them, when
 * nothing of it is read. Driver mutex held. */
static bool parked_remove(struct v4l2r_driver *drv,
			  const struct v4l2r_context *ctx)
{
	for (struct v4l2r_context **p = &drv->parked; *p; p = &(*p)->parked_next) {
		if (*p == ctx) {
			*p = ctx->parked_next;
			return true;
		}
	}

	return false;
}

/* The session parked by the calling thread, taken out, or NULL. */
static struct v4l2r_context *parked_take_own(struct v4l2r_driver *drv)
{
	struct v4l2r_context *ctx;

	pthread_mutex_lock(&drv->mutex);
	for (ctx = drv->parked; ctx; ctx = ctx->parked_next)
		if (pthread_equal(ctx->parked_by, pthread_self()))
			break;
	if (ctx)
		parked_remove(drv, ctx);
	pthread_mutex_unlock(&drv->mutex);

	return ctx;
}

void v4l2r_context_close_parked(struct v4l2r_driver *drv)
{
	struct v4l2r_context *ctx;

	do {
		pthread_mutex_lock(&drv->mutex);
		ctx = drv->parked;
		if (ctx)
			drv->parked = ctx->parked_next;
		pthread_mutex_unlock(&drv->mutex);

		if (ctx)
			context_close(ctx);
	} while (ctx);
}

void v4l2r_surface_unpark(struct v4l2r_driver *drv,
			  struct v4l2r_surface *surface)
{
	struct v4l2r_context *parked;

	pthread_mutex_lock(&drv->mutex);
	for (parked = drv->parked; parked; parked = parked->parked_next)
		if (parked == surface->ctx && surface->capture_index >= 0)
			break;
	pthread_mutex_unlock(&drv->mutex);
	if (!parked)
		return;

	v4l2r_surface_ready(drv, surface);
	v4l2r_surface_release_capture(drv, surface);
}

/*
 * Park a destroyed context's session: its id goes, the object and its
 * pictures' CAPTURE buffers stay. Surfaces given to it but never decoded into
 * are let go, as at a destroy.
 */
static void context_park(struct v4l2r_context *ctx, VAContextID context_id)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_context *before = parked_take_own(drv);
	struct v4l2r_surface *surface;
	unsigned int iter = 0;

	if (before)
		context_close(before);

	pthread_mutex_lock(&drv->mutex);
	while ((surface = v4l2r_handles_next(&drv->surfaces, &iter, NULL))) {
		if (surface->ctx == ctx && surface->capture_index < 0)
			surface->ctx = NULL;
	}
	v4l2r_handles_take(&drv->contexts, context_id);
	ctx->parked_by = pthread_self();
	ctx->parked_next = drv->parked;
	drv->parked = ctx;
	pthread_mutex_unlock(&drv->mutex);

	v4l2r_log("keeping the %ux%u %s session for the next context: its "
		  "pictures may be references\n", ctx->picture_width,
		  ctx->picture_height, ctx->codec->name);
}

/*
 * An Interchange session's buffers are laid out on their 32-pixel tile grid,
 * and the AVD writes a picture on its own: one on another grid is refused
 * (the kernel's avd_ix_picture_fits()).
 */
static bool ix_grid_fits(const struct v4l2r_context *ctx, int width,
			 int height)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->capture_format.fmt.pix_mp;

	if (!ctx->streaming || pix->pixelformat != V4L2_PIX_FMT_APPLE_AX12)
		return true;

	return (width + 31) / 32 == (int)(pix->width + 31) / 32 &&
	       (height + 31) / 32 == (int)(pix->height + 31) / 32;
}

/*
 * Set the session's formats to a new size with its buffers kept, no frame
 * being queued. 0 too from a kernel that keeps a streaming instance's formats
 * (size_kept), the session as it was; -EINVAL, the same, for a size that the
 * decoder does not take; -EIO when the session has its formats no longer.
 */
static int context_resize(struct v4l2r_context *ctx, unsigned int width,
			  unsigned int height)
{
	unsigned int old_width = ctx->picture_width;
	unsigned int old_height = ctx->picture_height;
	int ret;

	if (width == old_width && height == old_height)
		return 0;

	ctx->picture_width = width;
	ctx->picture_height = height;
	/* S_FMT would clamp it, and each frame be refused */
	if (!try_framesize(ctx, ctx->codec->pixelformat)) {
		ctx->picture_width = old_width;
		ctx->picture_height = old_height;
		return -EINVAL;
	}

	v4l2r_wait_completed(ctx, ctx->submitted);

	/* the size of the buffers there are */
	ret = set_format(ctx, ctx->output_format.type, ctx->codec->pixelformat,
			 ctx->output_format.fmt.pix_mp.plane_fmt[0].sizeimage);
	if (ret == -EBUSY) {
		ctx->picture_width = old_width;
		ctx->picture_height = old_height;
		/* or it waited too long for a frame of ours: asked again */
		ctx->size_kept = ctx->completed >= ctx->submitted;
		return 0;
	}

	if (ret < 0 ||
	    set_format(ctx, ctx->capture_format.type,
		       ctx->capture_format.fmt.pix_mp.pixelformat, 0) < 0 ||
	    v4l2r_ioctl(ctx->video_fd, VIDIOC_G_FMT, &ctx->output_format) < 0 ||
	    v4l2r_ioctl(ctx->video_fd, VIDIOC_G_FMT, &ctx->capture_format) < 0 ||
	    ctx->output_format.fmt.pix_mp.width < width ||
	    ctx->output_format.fmt.pix_mp.height < height)
		return -EIO;

	v4l2r_log("the %ux%u %s session goes on at %ux%u\n", old_width,
		  old_height, ctx->codec->name, width, height);
	return 0;
}

/*
 * The CAPTURE side back to where v4l2r_context_bind_surface() sets it up, for
 * a stream that needs another format. The pictures there are let go: their
 * memory is their surfaces' own.
 */
static void context_restart_capture(struct v4l2r_context *ctx)
{
	struct v4l2_requestbuffers none = {
		.type = ctx->capture_format.type,
		.memory = V4L2_MEMORY_DMABUF,
	};
	enum v4l2_buf_type type;

	v4l2r_log("the session's %.4s pictures are not this stream's: starting "
		  "again\n",
		  (const char *)&(uint32_t){ctx->capture_format.fmt.pix_mp.pixelformat});

	pthread_mutex_lock(&ctx->mutex);
	type = ctx->output_format.type;
	v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMOFF, &type);
	type = ctx->capture_format.type;
	v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMOFF, &type);
	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_REQBUFS, &none) < 0)
		v4l2r_log("failed to free the CAPTURE buffers: %s\n",
			  strerror(errno));
	ctx->queued_output = 0;
	ctx->queued_capture = 0;
	ctx->completed = ctx->submitted;
	pthread_mutex_unlock(&ctx->mutex);

	pthread_mutex_lock(&ctx->drv->mutex);
	for (unsigned int i = 0; i < ctx->nb_captures; i++)
		capture_buffer_cleanup(&ctx->captures[i]);
	pthread_mutex_unlock(&ctx->drv->mutex);
	memset(ctx->captures, 0, sizeof(ctx->captures));
	ctx->nb_captures = 0;
	ctx->captures_max = 0;
	ctx->last_refs = 0;
	ctx->pic.ref_mask = 0;
	ctx->pic.kept_mask = 0;
	ctx->streaming = false;
	ctx->capture_chosen = false;
}

/*
 * A stream's first picture says what its profile does not: AV1's has 8 and 10
 * bits, monochrome and film grain. Where its CAPTURE format would not be the
 * session's, this is another stream, whose first frame needs none of the
 * pictures there. The kernel says so of the depth: it refuses the sequence's
 * control over buffers of another. After another error it is not known, and
 * the next picture is looked at.
 */
int v4l2r_context_check_taken_over(struct v4l2r_context *ctx,
				   struct v4l2_ext_control *controls,
				   unsigned int count)
{
	bool interchange = ctx->capture_format.fmt.pix_mp.pixelformat ==
			   V4L2_PIX_FMT_APPLE_AX12;
	int ret;

	if (!ctx->taken_over)
		return 0;

	/* a control set without a request would reach a running frame */
	v4l2r_wait_completed(ctx, ctx->submitted);

	if (ctx->pic.target->va.interchange)
		ctx->interchange = true;
	if (interchange && (ctx->linear_only || !ctx->interchange))
		ret = -EBUSY;
	else
		ret = v4l2r_set_controls(ctx, -1, controls, count);
	if (ret == -EBUSY) {
		context_restart_capture(ctx);
		ret = 0;
	}

	ctx->taken_over = ret < 0;
	return ret;
}

/*
 * The calling thread's parked session, taken out of the parking, when a
 * context of this config and size can go on in it; otherwise NULL, the
 * session closed.
 */
static struct v4l2r_context *context_unpark(struct v4l2r_driver *drv,
					    const struct v4l2r_config *config,
					    int width, int height)
{
	struct v4l2r_context *ctx = parked_take_own(drv);

	if (!ctx)
		return NULL;

	if (ctx->profile != config->profile || ctx->codec != config->codec ||
	    width <= 0 || height <= 0 ||
	    context_resize(ctx, width, height) < 0 ||
	    (unsigned int)width > ctx->picture_width ||
	    (unsigned int)height > ctx->picture_height ||
	    !ix_grid_fits(ctx, width, height)) {
		context_close(ctx);
		return NULL;
	}

	ctx->context_width = width;
	ctx->context_height = height;
	ctx->interchange = false;
	ctx->linear_only = false;
	ctx->taken_over = true;
	return ctx;
}

struct v4l2r_context *v4l2r_surface_context_get(struct v4l2r_driver *drv,
						const struct v4l2r_surface *surface,
						int *index)
{
	struct v4l2r_context *ctx;

	pthread_mutex_lock(&drv->mutex);
	ctx = surface->ctx;
	*index = ctx ? surface->capture_index : -1;
	if (ctx)
		ctx->users++;
	pthread_mutex_unlock(&drv->mutex);

	return ctx;
}

void v4l2r_context_put(struct v4l2r_context *ctx)
{
	struct v4l2r_driver *drv = ctx->drv;

	pthread_mutex_lock(&drv->mutex);
	if (!--ctx->users)
		pthread_cond_broadcast(&ctx->unused);
	pthread_mutex_unlock(&drv->mutex);
}

/* Orphan the surface's CAPTURE buffer for later recycling. It keeps its
 * last_ref_seq so a future decode that recycles it still waits out any frame
 * that referenced its contents. */
void v4l2r_surface_release_capture(struct v4l2r_driver *drv,
				   struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx;
	bool unused = false;
	int index;

	/*
	 * A parked session closes with its last picture. Under one lock: of two
	 * threads that let the last two go, the one that finds none left closes
	 * it, and the other reads nothing of it any more.
	 */
	pthread_mutex_lock(&drv->mutex);
	ctx = surface->ctx;
	index = surface->capture_index;
	if (ctx && index >= 0) {
		v4l2r_trace("release surface 0x%08x, orphan CAPTURE buffer #%d\n",
			    surface->id, index);
		capture_buffer_cleanup(&ctx->captures[index]);
		unused = !context_has_pictures(ctx) && parked_remove(drv, ctx);
	}
	pthread_mutex_unlock(&drv->mutex);

	if (unused)
		context_close(ctx);
}

void v4l2r_flush_surface(struct v4l2r_driver *drv,
			 struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx;
	int index;

	ctx = v4l2r_surface_context_get(drv, surface, &index);
	if (!ctx)
		return;

	if (ctx->codec && ctx->codec->flush) {
		pthread_mutex_lock(&ctx->picture_mutex);
		ctx->codec->flush(ctx, surface);
		pthread_mutex_unlock(&ctx->picture_mutex);
	}
	v4l2r_context_put(ctx);
}

VAStatus v4l2r_context_bind_surface(struct v4l2r_context *ctx,
				    struct v4l2r_surface *surface)
{
	enum v4l2_buf_type type;
	bool starting = !ctx->streaming;
	int ret;

	if (surface->ctx && surface->ctx != ctx)
		return VA_STATUS_ERROR_SURFACE_BUSY;

	/*
	 * The CAPTURE format is chosen once, before the queue has a buffer: a
	 * first decode whose buffer then failed (a backing not made) leaves
	 * one there, and S_FMT on it is EBUSY at every later frame.
	 */
	if (starting && !ctx->capture_chosen) {
		/* A dynamic pool's surfaces come to a context at their first
		 * decode, not as its render targets. */
		if (surface->va.interchange)
			ctx->interchange = true;
		ret = select_capture_format(ctx);
		if (ret < 0) {
			v4l2r_log("failed to select a CAPTURE format: %s\n",
				  strerror(-ret));
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}

		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_G_FMT,
				&ctx->capture_format) < 0)
			return VA_STATUS_ERROR_OPERATION_FAILED;

		ret = query_buffer_capabilities(ctx, ctx->capture_format.type,
						&ctx->capture_capabilities);
		if (ret < 0)
			return VA_STATUS_ERROR_OPERATION_FAILED;

		type = ctx->output_format.type;
		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMON, &type) < 0) {
			v4l2r_log("failed to start OUTPUT streaming: %s\n",
				  strerror(errno));
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		ctx->capture_chosen = true;
	}

	/* Bind (and, if reused, drain the references of) the surface's CAPTURE
	 * buffer for this frame's decode. */
	ret = capture_buffer_bind(ctx, surface);
	if (ret < 0)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	if (starting) {
		type = ctx->capture_format.type;
		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMON, &type) < 0) {
			v4l2r_log("failed to start CAPTURE streaming: %s\n",
				  strerror(errno));
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}

		ctx->streaming = true;

		v4l2r_log("using CAPTURE format %.4s (%ux%u)\n",
			  (const char *)&(uint32_t){ctx->capture_format.fmt.pix_mp.pixelformat},
			  ctx->capture_format.fmt.pix_mp.width,
			  ctx->capture_format.fmt.pix_mp.height);
	}

	return VA_STATUS_SUCCESS;
}

/* --- VA entrypoints --- */

VAStatus v4l2r_CreateContext(VADriverContextP va_ctx, VAConfigID config_id,
			     int picture_width, int picture_height, int flag,
			     VASurfaceID *render_targets, int num_render_targets,
			     VAContextID *context_id)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	const struct v4l2r_decoder *decoder = NULL;
	struct v4l2r_config *config;
	struct v4l2r_context *ctx;
	struct v4l2_capability capability = {0};
	unsigned int capabilities;
	uint32_t buffersize;
	VAContextID id;
	VAStatus status;
	int ret;

	(void)flag;

	config = V4L2R_CONFIG_GET(drv, config_id);
	if (!config)
		return VA_STATUS_ERROR_INVALID_CONFIG;

	/* A decode context goes on in the session its thread parked if it
	 * fits, and closes it if not. */
	ctx = config->codec ? context_unpark(drv, config, picture_width,
					     picture_height) : NULL;
	if (ctx) {
		pthread_mutex_lock(&drv->mutex);
		id = v4l2r_handles_insert(&drv->contexts, ctx);
		pthread_mutex_unlock(&drv->mutex);
		if (id == VA_INVALID_ID) {
			context_close(ctx);
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		}

		ctx->config_id = config_id;
		ctx->ref_missing = false;
		/* the context's before: else each picture ahead of this one's
		 * key frame would be an error (v4l2r_decode_failing()) */
		ctx->failures = 0;
		v4l2r_log("decoding %s at %dx%d in the %ux%u session of the "
			  "context before\n", ctx->codec->name, picture_width,
			  picture_height, ctx->picture_width,
			  ctx->picture_height);
		goto targets;
	}

	pthread_mutex_lock(&drv->mutex);
	id = v4l2r_handles_alloc(&drv->contexts, sizeof(*ctx));
	ctx = V4L2R_CONTEXT(drv, id);
	pthread_mutex_unlock(&drv->mutex);
	if (!ctx)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	ctx->drv = drv;
	ctx->config_id = config_id;
	ctx->profile = config->profile;
	ctx->codec = config->codec;
	ctx->picture_width = picture_width;
	ctx->picture_height = picture_height;
	ctx->context_width = picture_width;
	ctx->context_height = picture_height;
	ctx->bit_depth = v4l2r_profile_bit_depth(config->profile);
	ctx->video_fd = -1;
	ctx->media_fd = -1;
	pthread_mutex_init(&ctx->mutex, NULL);
	pthread_mutex_init(&ctx->picture_mutex, NULL);
	pthread_cond_init(&ctx->unused, NULL);
	for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++)
		ctx->output[i].request_fd = -1;

	/* Video processing contexts drive the format converter instead of a
	 * decoder: no codec, no decoder device, no queues. */
	if (!ctx->codec) {
		status = vpp_ctx_create(ctx);
		if (status != VA_STATUS_SUCCESS)
			goto fail;

		*context_id = id;
		return VA_STATUS_SUCCESS;
	}

	if (ctx->codec->priv_size) {
		ctx->codec_priv = calloc(1, ctx->codec->priv_size);
		if (!ctx->codec_priv) {
			status = VA_STATUS_ERROR_ALLOCATION_FAILED;
			goto fail;
		}
	}

	/* Find a decoder that takes this codec and open it. Probing stops at
	 * the first device where the whole OUTPUT setup succeeds. */
	status = VA_STATUS_ERROR_OPERATION_FAILED;
	for (unsigned int i = 0; i < drv->nb_decoders; i++) {
		decoder = &drv->decoders[i];

		ctx->video_fd = v4l2r_open(decoder->video_path, O_RDWR | O_NONBLOCK);
		if (ctx->video_fd < 0)
			continue;

		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_QUERYCAP, &capability) < 0)
			goto next;

		capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
			       capability.device_caps : capability.capabilities;

		if (!(capabilities & V4L2_CAP_VIDEO_M2M_MPLANE))
			goto next;

		ctx->output_format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		ctx->capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

		if (!try_output_format(ctx, ctx->codec->pixelformat))
			goto next;

		if (!try_framesize(ctx, ctx->codec->pixelformat))
			goto next;

		/*
		 * bitstream buffer sizes are normally small, set something
		 * explicit to not waste to much memory
		 */
		buffersize = ctx->picture_width * ctx->picture_height / 4;
		if (buffersize < 1024 * 1024)
			buffersize = 1024 * 1024;

		ret = set_format(ctx, ctx->output_format.type,
				 ctx->codec->pixelformat, buffersize);
		if (ret < 0)
			goto next;

		if (v4l2r_ioctl(ctx->video_fd, VIDIOC_G_FMT,
				&ctx->output_format) < 0)
			goto next;

		/* Query OUTPUT capabilities only now that the coded format is
		 * set: whether the queue supports requests, and crucially whether
		 * it supports holding the CAPTURE buffer across the slices of a
		 * frame (V4L2_BUF_CAP_SUPPORTS_M2M_HOLD_CAPTURE_BUF), which cedrus
		 * only reports once the OUTPUT format is a slice format. Querying
		 * before S_FMT misses it and breaks multi-slice frames (each slice
		 * would re-queue the same CAPTURE buffer). */
		ret = query_buffer_capabilities(ctx, ctx->output_format.type,
						&ctx->output_capabilities);
		ctx->requestless = decoder->requestless;
		if (ret < 0)
			goto next;

		if (!ctx->requestless) {
			if (!(ctx->output_capabilities &
			      V4L2_BUF_CAP_SUPPORTS_REQUESTS))
				goto next;

			ctx->media_fd = open(decoder->media_path, O_RDWR);
			if (ctx->media_fd < 0)
				goto next;
		}

		/*
		 * Only accept this decoder if the codec can actually be driven on
		 * it. Some devices match the pixelformat but need controls we
		 * cannot supply (e.g. rkvdec2 HEVC, which requires the SPS RPS
		 * tables); their init rejects the device, so fall through and try
		 * the next candidate. On SoCs exposing several nodes for one codec
		 * (e.g. RK3399: rkvdec + hantro-G2 for HEVC) this lands on the one
		 * we can drive.
		 */
		if (ctx->codec->init) {
			status = ctx->codec->init(ctx);
			if (status != VA_STATUS_SUCCESS) {
				if (ctx->codec->uninit)
					ctx->codec->uninit(ctx);
				if (ctx->codec_priv)
					memset(ctx->codec_priv, 0,
					       ctx->codec->priv_size);
				goto next;
			}
		}

		break;

next:
		if (ctx->media_fd >= 0) {
			close(ctx->media_fd);
			ctx->media_fd = -1;
		}
		close(ctx->video_fd);
		ctx->video_fd = -1;
		decoder = NULL;
	}

	if (ctx->video_fd < 0 || !decoder) {
		v4l2r_log("no drivable decoder for %.4s at %dx%d\n",
			  (const char *)&ctx->codec->pixelformat,
			  picture_width, picture_height);
		goto fail;
	}

	ctx->decoder = decoder;

	v4l2r_log("decoding %s via %s [%s] (%s%s)\n",
		  ctx->codec->name, decoder->video_path, decoder->card,
		  ctx->requestless ? "request-less" : "media ",
		  ctx->requestless ? "" : decoder->media_path);

	for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
		ret = output_buffer_setup(ctx, &ctx->output[i], 0);
		if (ret < 0) {
			status = VA_STATUS_ERROR_ALLOCATION_FAILED;
			goto fail;
		}
	}

targets:
	/* An Interchange picture for a client that takes nothing else. */
	if (v4l2r_interchange_forced())
		ctx->interchange = true;

	/* Bind the passed render targets up front when given; any other
	 * surface gets bound on first use. */
	for (int i = 0; i < num_render_targets; i++) {
		struct v4l2r_surface *surface;

		surface = V4L2R_SURFACE_GET(drv, render_targets[i]);
		if (!surface) {
			status = VA_STATUS_ERROR_INVALID_SURFACE;
			goto fail;
		}
		if (surface->va.interchange)
			ctx->interchange = true;
		/* A picture of the session taken over stays its own. */
		if (surface->ctx == ctx && surface->capture_index >= 0)
			continue;
		/*
		 * Another live context's: that one ends what it still does to
		 * the surface and lets its CAPTURE buffer go, as when the
		 * surface is destroyed. It would keep a pointer otherwise.
		 */
		if (surface->ctx && surface->ctx != ctx) {
			v4l2r_log("taking surface 0x%x (CAPTURE buffer #%d) "
				  "from another context\n", surface->id,
				  surface->capture_index);
			v4l2r_surface_ready(drv, surface);
			v4l2r_surface_release_capture(drv, surface);
		}
		surface->ctx = ctx;
		surface->capture_index = -1;
		surface->let_go = false;
	}

	*context_id = id;
	return VA_STATUS_SUCCESS;

fail:
	v4l2r_DestroyContext(va_ctx, id);
	return status;
}

/* Stop and free a context's session, all but the object itself. */
static void context_teardown(struct v4l2r_context *ctx)
{
	struct v4l2r_driver *drv = ctx->drv;
	enum v4l2_buf_type type;
	unsigned int iter = 0;
	struct v4l2r_surface *surface;

	/* its frames first: a surface let go is taken for finished */
	if (ctx->video_fd >= 0 && ctx->streaming)
		v4l2r_wait_completed(ctx, ctx->submitted);

	/* The surfaces, those attached but never bound too. No other thread
	 * finds the context any more; wait for those that hold it. */
	pthread_mutex_lock(&drv->mutex);
	for (unsigned int i = 0; i < ctx->nb_captures; i++)
		capture_buffer_cleanup(&ctx->captures[i]);
	while ((surface = v4l2r_handles_next(&drv->surfaces, &iter, NULL))) {
		if (surface->ctx == ctx) {
			surface->ctx = NULL;
			surface->capture_index = -1;
		}
	}
	while (ctx->users)
		pthread_cond_wait(&ctx->unused, &drv->mutex);
	pthread_mutex_unlock(&drv->mutex);

	if (ctx->video_fd >= 0 && ctx->streaming) {
		type = ctx->output_format.type;
		v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMOFF, &type);
		type = ctx->capture_format.type;
		v4l2r_ioctl(ctx->video_fd, VIDIOC_STREAMOFF, &type);
	}

	vpp_ctx_destroy(ctx);

	for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++)
		output_buffer_cleanup(ctx, &ctx->output[i]);

	if (ctx->video_fd >= 0)
		close(ctx->video_fd);
	if (ctx->media_fd >= 0)
		close(ctx->media_fd);

	if (ctx->codec && ctx->codec->uninit && ctx->codec_priv)
		ctx->codec->uninit(ctx);
	free(ctx->codec_priv);
	pthread_mutex_destroy(&ctx->mutex);
	pthread_mutex_destroy(&ctx->picture_mutex);
	pthread_cond_destroy(&ctx->unused);
}

VAStatus v4l2r_DestroyContext(VADriverContextP va_ctx, VAContextID context_id)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_context *ctx;

	ctx = V4L2R_CONTEXT_GET(drv, context_id);
	if (!ctx)
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	/*
	 * A frame the codec still holds back was rendered all the same, and
	 * its surface outlives the context: a client may read it after this.
	 * Submit it, so that the wait in the teardown decodes it.
	 */
	if (ctx->video_fd >= 0 && ctx->codec && ctx->codec->flush &&
	    ctx->codec_priv) {
		pthread_mutex_lock(&ctx->picture_mutex);
		ctx->codec->flush(ctx, NULL);
		pthread_mutex_unlock(&ctx->picture_mutex);
	}

	if (context_can_park(ctx)) {
		context_park(ctx, context_id);
		return VA_STATUS_SUCCESS;
	}

	context_teardown(ctx);

	pthread_mutex_lock(&drv->mutex);
	v4l2r_handles_free(&drv->contexts, context_id);
	pthread_mutex_unlock(&drv->mutex);

	return VA_STATUS_SUCCESS;
}

/* --- picture level entrypoints --- */

/* A VP9 or AV1 picture ends at the call that failed: a client goes on to
 * vaEndPicture() (FFmpeg), and the half of it is not submitted. */
static void picture_fail(struct v4l2r_context *ctx,
			 struct v4l2r_surface *surface)
{
	if (!ctx->codec || !ctx->codec->session_outlives_context)
		return;

	v4l2r_picture_lost(ctx, surface);
	ctx->told_failures++;
	ctx->in_picture = false;
	ctx->pic.output = NULL;
	ctx->pic.target = NULL;
}

VAStatus v4l2r_BeginPicture(VADriverContextP va_ctx, VAContextID context_id,
			    VASurfaceID render_target)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_context *ctx;
	struct v4l2r_surface *surface;
	VAStatus status;

	ctx = V4L2R_CONTEXT_GET(drv, context_id);
	surface = V4L2R_SURFACE_GET(drv, render_target);

	if (!ctx)
		return VA_STATUS_ERROR_INVALID_CONTEXT;
	if (surface && surface->ctx != ctx)
		v4l2r_surface_unpark(drv, surface);

	pthread_mutex_lock(&ctx->picture_mutex);

	if (!surface) {
		status = VA_STATUS_ERROR_INVALID_SURFACE;
		goto done;
	}
	if (surface->ctx && surface->ctx != ctx) {
		status = VA_STATUS_ERROR_SURFACE_BUSY;
		goto done;
	}

	if (ctx->vpp) {
		surface->failed = false;
		status = vpp_ctx_begin_picture(ctx, surface);
		goto done;
	}

	status = v4l2r_picture_begin(ctx, surface);
	if (status != VA_STATUS_SUCCESS)
		goto done;

	ctx->in_picture = true;

	if (ctx->codec->begin_picture)
		status = ctx->codec->begin_picture(ctx);

done:
	if (status != VA_STATUS_SUCCESS)
		picture_fail(ctx, surface);
	pthread_mutex_unlock(&ctx->picture_mutex);
	return status;
}

VAStatus v4l2r_RenderPicture(VADriverContextP va_ctx, VAContextID context_id,
			     VABufferID *buffers, int num_buffers)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_context *ctx;
	VAStatus status = VA_STATUS_SUCCESS;

	ctx = V4L2R_CONTEXT_GET(drv, context_id);
	if (!ctx)
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	pthread_mutex_lock(&ctx->picture_mutex);

	if (!ctx->in_picture) {
		status = VA_STATUS_ERROR_OPERATION_FAILED;
		goto done;
	}

	for (int i = 0; i < num_buffers; i++) {
		struct v4l2r_buffer *buffer;

		buffer = V4L2R_BUFFER_GET(drv, buffers[i]);
		if (!buffer) {
			status = VA_STATUS_ERROR_INVALID_BUFFER;
			break;
		}

		status = ctx->vpp ? vpp_ctx_render_buffer(ctx, buffer) :
			 ctx->codec->render_buffer(ctx, buffer);
		if (status != VA_STATUS_SUCCESS)
			break;
	}
	if (status != VA_STATUS_SUCCESS)
		picture_fail(ctx, ctx->pic.target);

done:
	pthread_mutex_unlock(&ctx->picture_mutex);
	return status;
}

VAStatus v4l2r_EndPicture(VADriverContextP va_ctx, VAContextID context_id)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_context *ctx;
	VAStatus status;

	ctx = V4L2R_CONTEXT_GET(drv, context_id);
	if (!ctx)
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	pthread_mutex_lock(&ctx->picture_mutex);

	if (!ctx->in_picture) {
		pthread_mutex_unlock(&ctx->picture_mutex);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	status = ctx->vpp ? vpp_ctx_end_picture(ctx) :
		 ctx->codec->end_picture(ctx);
	if (status != VA_STATUS_SUCCESS) {
		picture_fail(ctx, ctx->pic.target);
		if (ctx->codec)
			v4l2r_picture_flush_held(ctx);
	}

	ctx->in_picture = false;
	ctx->pic.output = NULL;
	ctx->pic.target = NULL;

	pthread_mutex_unlock(&ctx->picture_mutex);
	return status;
}
