/*
 * Decode engine: request submission, buffer queueing and synchronization.
 *
 * Ported from the FFmpeg v4l2-request hwaccel: a circular queue of
 * mmap()ed OUTPUT buffers each paired with a media request, per-frame
 * CAPTURE buffers referenced through timestamps, and slice batching via
 * V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/videodev2.h>

#include "v4l2_request.h"
#include "codec/codec.h"

/* Room kept at the tail of the OUTPUT buffer, zeroed before submission. */
#define V4L2R_BITSTREAM_PADDING	64

void v4l2r_surface_keep(struct v4l2r_context *ctx, VASurfaceID id)
{
	const struct v4l2r_surface *surface = V4L2R_SURFACE_GET(ctx->drv, id);

	if (surface && surface->ctx == ctx && surface->capture_index >= 0)
		ctx->pic.kept_mask |= UINT64_C(1) << surface->capture_index;
}

uint64_t v4l2r_surface_timestamp(struct v4l2r_context *ctx, VASurfaceID id)
{
	struct v4l2r_surface *surface = V4L2R_SURFACE_GET(ctx->drv, id);

	if (!surface || surface->capture_index < 0)
		return 0;

	/*
	 * The decoder finds a reference among its own CAPTURE buffers, by the
	 * timestamp of the frame decoded into it. A picture of another
	 * session is in none of them, and its index would name one of ours.
	 */
	if (surface->ctx != ctx) {
		v4l2r_trace("surface 0x%08x was decoded in another session: "
			    "no reference here\n", id);
		return 0;
	}

	/* nor is the picture before a lost one, in a buffer that had to stay */
	if (surface->lost)
		return 0;

	/* Remember that the frame currently being assembled references this
	 * CAPTURE buffer, so its reuse can be gated on that frame completing. */
	if (ctx->in_picture && surface->capture_index < V4L2R_MAX_CAPTURE_BUFFERS)
		ctx->pic.ref_mask |= UINT64_C(1) << surface->capture_index;

	return v4l2r_capture_index_timestamp(surface->capture_index);
}

int v4l2r_set_controls(struct v4l2r_context *ctx, int request_fd,
		       struct v4l2_ext_control *controls, unsigned int count)
{
	struct v4l2_ext_controls ext_controls = {
		.controls = controls,
		.count = count,
		.request_fd = request_fd,
		.which = (request_fd >= 0) ? V4L2_CTRL_WHICH_REQUEST_VAL : 0,
	};

	if (!controls || !count)
		return 0;

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_S_EXT_CTRLS, &ext_controls) < 0)
		return -errno;

	return 0;
}

int v4l2r_query_control(struct v4l2r_context *ctx,
			struct v4l2_query_ext_ctrl *control)
{
	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_QUERY_EXT_CTRL, control) < 0)
		return -errno;

	return 0;
}

int v4l2r_query_control_default(struct v4l2r_context *ctx, uint32_t id,
				int64_t *value)
{
	struct v4l2_query_ext_ctrl control = {
		.id = id,
	};
	int ret;

	ret = v4l2r_query_control(ctx, &control);
	if (ret < 0)
		return ret;

	*value = control.default_value;
	return 0;
}

/* --- queue/dequeue primitives, ctx->mutex must be held --- */

/* VA id of the surface bound to a CAPTURE buffer, or VA_INVALID_ID. */
static uint32_t capture_surface_id(struct v4l2r_context *ctx, uint32_t index)
{
	if (index < ctx->nb_captures && ctx->captures[index].surface)
		return ctx->captures[index].surface->id;

	return VA_INVALID_ID;
}

static int queue_buffer(struct v4l2r_context *ctx, struct v4l2_buffer *buffer)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};

	if (V4L2_TYPE_IS_OUTPUT(buffer->type)) {
		planes[0].bytesused = buffer->bytesused;
		buffer->bytesused = 0;
		buffer->length = 1;
		buffer->m.planes = planes;
	}

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_QBUF, buffer) < 0)
		return -errno;

	if (V4L2_TYPE_IS_OUTPUT(buffer->type)) {
		ctx->queued_output |= 1u << buffer->index;
		v4l2r_trace("QBUF OUTPUT  #%u -> CAPTURE #%d (request %d)\n",
			  buffer->index, (int)buffer->timestamp.tv_usec - 1,
			  buffer->request_fd);
	} else {
		ctx->queued_capture |= UINT64_C(1) << buffer->index;
		/* Count decode submissions on the CAPTURE queue: one per frame,
		 * and completed only when the decode (and thus its reference
		 * reads) actually finishes, unlike the OUTPUT bitstream buffer
		 * which is released as soon as it is consumed. */
		ctx->submitted++;
		v4l2r_trace("QBUF CAPTURE #%u (surface 0x%08x), submit #%llu, "
			  "%u in flight\n", buffer->index,
			  capture_surface_id(ctx, buffer->index),
			  (unsigned long long)ctx->submitted,
			  __builtin_popcountll(ctx->queued_capture));
	}

	return 0;
}

/* A CAPTURE buffer with its surface's memory; false without any. */
static bool capture_buffer(struct v4l2r_context *ctx, uint32_t index,
			   struct v4l2_buffer *buffer, struct v4l2_plane *planes)
{
	const struct v4l2r_surface *surface = ctx->captures[index].surface;

	*buffer = (struct v4l2_buffer) {
		.index = index,
		.type = ctx->capture_format.type,
		.memory = V4L2_MEMORY_DMABUF,
		.length = surface->nb_planes,
		.m.planes = planes,
	};
	for (unsigned int i = 0; i < surface->nb_planes; i++) {
		planes[i].m.fd = surface->dmabuf_fd[i];
		planes[i].length = surface->plane_size[i];
	}

	return surface->nb_planes;
}

/*
 * What can fail of a CAPTURE buffer (its memory's size, its mapping), before
 * anything is queued for the frame. A driver without the call has it at
 * VIDIOC_QBUF.
 */
static int prepare_capture_buffer(struct v4l2r_context *ctx, uint32_t index)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer;

	if (!capture_buffer(ctx, index, &buffer, planes))
		return -EINVAL;
	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_PREPARE_BUF, &buffer) < 0 &&
	    errno != ENOTTY)
		return -errno;

	return 0;
}

static int queue_capture_buffer(struct v4l2r_context *ctx, uint32_t index)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer;

	if (!capture_buffer(ctx, index, &buffer, planes))
		return -EINVAL;

	/* The decode writes over whatever the CPU last read of it. */
	v4l2r_surface_device_wrote(ctx->drv, ctx->captures[index].surface);

	return queue_buffer(ctx, &buffer);
}

static int queue_output_buffer(struct v4l2r_context *ctx,
			       struct v4l2r_output_buffer *output,
			       uint32_t flags)
{
	struct v4l2_buffer buffer = {
		.index = output->index,
		.type = ctx->output_format.type,
		.memory = V4L2_MEMORY_MMAP,
		.timestamp = output->timestamp,
		.bytesused = output->bytesused,
		.request_fd = output->request_fd,
		.flags = flags,
	};

	if (!ctx->requestless)
		buffer.flags |= V4L2_BUF_FLAG_REQUEST_FD;

	return queue_buffer(ctx, &buffer);
}

static int dequeue_buffer(struct v4l2r_context *ctx, enum v4l2_buf_type type)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer = {
		.type = type,
		.memory = V4L2_TYPE_IS_OUTPUT(type) ? V4L2_MEMORY_MMAP : V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes
	};

	if (v4l2r_ioctl(ctx->video_fd, VIDIOC_DQBUF, &buffer) < 0)
		return -errno;

	if (V4L2_TYPE_IS_OUTPUT(type)) {
		ctx->queued_output &= ~(1u << buffer.index);
		v4l2r_trace("DQBUF OUTPUT  #%u (bitstream consumed)\n",
			  buffer.index);
	} else {
		ctx->queued_capture &= ~(UINT64_C(1) << buffer.index);
		ctx->completed++;
		v4l2r_trace("DQBUF CAPTURE #%u (surface 0x%08x) decode done, "
			  "completed #%llu, %u still in flight\n", buffer.index,
			  capture_surface_id(ctx, buffer.index),
			  (unsigned long long)ctx->completed,
			  __builtin_popcountll(ctx->queued_capture));
		/*
		 * A frame in error is ready like any other. Told of it by
		 * vaSyncSurface(), no client drops the frame: mpv and Firefox
		 * log it and show the surface all the same, Chromium asks after
		 * no decode, and FFmpeg's copy (hwdownload, mpv's vaapi-copy)
		 * fails, on which mpv leaves hardware decoding for the rest of
		 * the file and ffmpeg ends, where the stream mends by itself at
		 * its next key frame. vaQuerySurfaceError() names it.
		 */
		if (buffer.flags & V4L2_BUF_FLAG_ERROR)
			v4l2r_trace("CAPTURE #%u: the frame is in error\n",
				    buffer.index);
		if (buffer.index < ctx->nb_captures &&
		    ctx->captures[buffer.index].surface) {
			struct v4l2r_surface *surface =
				ctx->captures[buffer.index].surface;

			/* or the next picture into it has failed already */
			if (buffer.flags & V4L2_BUF_FLAG_ERROR &&
			    !surface->failed) {
				surface->failed = true;
				surface->error = VADecodeMBError;
			}
			surface->status = VASurfaceReady;
		}
	}

	return 0;
}

static void dequeue_completed_buffers(struct v4l2r_context *ctx,
				      enum v4l2_buf_type type)
{
	while (!dequeue_buffer(ctx, type))
		continue;
}

int v4l2r_open(const char *path, int flags)
{
	int fd;

	do
		fd = open(path, flags);
	while (fd < 0 && errno == EINTR);

	return fd;
}

int v4l2r_ioctl(int fd, unsigned long request, void *arg)
{
	int ret;

	do
		ret = ioctl(fd, request, arg);
	while (ret < 0 && errno == EINTR);

	return ret;
}

int v4l2r_poll(struct pollfd *pollfd, int timeout_ms)
{
	uint64_t end = v4l2r_now_ns() + timeout_ms * UINT64_C(1000000);
	int ret;

	while ((ret = poll(pollfd, 1, timeout_ms)) < 0 && errno == EINTR) {
		uint64_t now = v4l2r_now_ns();

		timeout_ms = now < end ? (end - now + 999999) / 1000000 : 0;
	}

	return ret;
}

static int wait_on_capture_locked(struct v4l2r_context *ctx, uint32_t index)
{
	struct pollfd pollfd = {
		.fd = ctx->video_fd,
		.events = POLLIN,
	};

	if (ctx->queued_capture)
		dequeue_completed_buffers(ctx, ctx->capture_format.type);

	while (ctx->queued_capture & (UINT64_C(1) << index)) {
		int ret = v4l2r_poll(&pollfd, V4L2R_POLL_TIMEOUT_MS);
		if (ret <= 0)
			return -EIO;

		ret = dequeue_buffer(ctx, ctx->capture_format.type);
		if (ret < 0 && ret != -EAGAIN)
			return ret;
	}

	return 0;
}

VAStatus v4l2r_sync_capture(struct v4l2r_context *ctx, int capture_index)
{
	int ret;

	if (capture_index < 0 || !ctx->streaming)
		return VA_STATUS_SUCCESS;

	pthread_mutex_lock(&ctx->mutex);
	ret = wait_on_capture_locked(ctx, capture_index);
	pthread_mutex_unlock(&ctx->mutex);

	if (ret < 0) {
		v4l2r_log("failed waiting on CAPTURE buffer %d\n", capture_index);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	return VA_STATUS_SUCCESS;
}

void v4l2r_reap_capture(struct v4l2r_context *ctx)
{
	pthread_mutex_lock(&ctx->mutex);
	if (ctx->queued_capture)
		dequeue_completed_buffers(ctx, ctx->capture_format.type);
	pthread_mutex_unlock(&ctx->mutex);
}

static int wait_completed_locked(struct v4l2r_context *ctx, uint64_t target)
{
	struct pollfd pollfd = {
		.fd = ctx->video_fd,
		.events = POLLIN,
	};

	if (ctx->queued_capture)
		dequeue_completed_buffers(ctx, ctx->capture_format.type);

	/* Dequeue CAPTURE buffers in order until enough frames have completed.
	 * Completion is in submission order, so this drains exactly the frames
	 * submitted up to the target sequence. */
	while (ctx->completed < target && ctx->queued_capture) {
		int ret = v4l2r_poll(&pollfd, V4L2R_POLL_TIMEOUT_MS);
		if (ret <= 0)
			return -EIO;

		ret = dequeue_buffer(ctx, ctx->capture_format.type);
		if (ret < 0 && ret != -EAGAIN)
			return ret;
	}

	return 0;
}

VAStatus v4l2r_wait_completed(struct v4l2r_context *ctx, uint64_t target)
{
	int ret;

	if (!ctx->streaming || ctx->completed >= target)
		return VA_STATUS_SUCCESS;

	pthread_mutex_lock(&ctx->mutex);
	ret = wait_completed_locked(ctx, target);
	pthread_mutex_unlock(&ctx->mutex);

	if (ret < 0) {
		v4l2r_log("failed waiting for %llu CAPTURE completions (at %llu)\n",
			  (unsigned long long)target,
			  (unsigned long long)ctx->completed);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	return VA_STATUS_SUCCESS;
}

/*
 * Reserve the next OUTPUT buffer from the circular queue, waiting for its
 * previous use to be dequeued first.
 */
static struct v4l2r_output_buffer *next_output(struct v4l2r_context *ctx)
{
	struct v4l2r_output_buffer *output;
	struct pollfd pollfd = {
		.fd = ctx->video_fd,
		.events = POLLOUT,
	};
	uint8_t index;

	pthread_mutex_lock(&ctx->mutex);

	index = ctx->next_output;
	output = &ctx->output[index];
	ctx->next_output = (index + 1) % V4L2R_OUTPUT_BUFFERS;

	if (ctx->queued_output)
		dequeue_completed_buffers(ctx, ctx->output_format.type);

	while (ctx->queued_output & (1u << output->index)) {
		int ret = v4l2r_poll(&pollfd, V4L2R_POLL_TIMEOUT_MS);
		if (ret <= 0)
			goto fail;

		ret = dequeue_buffer(ctx, ctx->output_format.type);
		if (ret < 0 && ret != -EAGAIN)
			goto fail;
	}

	pthread_mutex_unlock(&ctx->mutex);

	output->bytesused = 0;
	return output;

fail:
	pthread_mutex_unlock(&ctx->mutex);
	v4l2r_log("failed waiting on OUTPUT buffer %u\n", output->index);
	return NULL;
}

/*
 * Request-less queueing reads the controls' current values when a job runs,
 * so the next S_EXT_CTRLS must wait until every OUTPUT buffer queued so far
 * is dequeued (its job has run, or for a held H.264 slice been consumed).
 * An OUTPUT buffer comes back when its job finishes, the same event the
 * request path waits on, so no thread or request is needed.
 */
static int wait_output_idle(struct v4l2r_context *ctx)
{
	struct pollfd pollfd = {
		.fd = ctx->video_fd,
		.events = POLLOUT,
	};

	if (ctx->queued_output)
		dequeue_completed_buffers(ctx, ctx->output_format.type);

	while (ctx->queued_output) {
		int ret = v4l2r_poll(&pollfd, V4L2R_POLL_TIMEOUT_MS);
		if (ret <= 0)
			return -EIO;

		ret = dequeue_buffer(ctx, ctx->output_format.type);
		if (ret < 0 && ret != -EAGAIN)
			return ret;
	}

	return 0;
}

/*
 * The OUTPUT buffer of the prior use of a request may be dequeued before
 * the request itself has completed (multi stage decoders); wait for the
 * request too before reusing its file descriptor.
 */
static int wait_on_request(struct v4l2r_context *ctx,
			   struct v4l2r_output_buffer *output)
{
	struct pollfd pollfd = {
		.fd = output->request_fd,
		.events = POLLPRI,
	};

	while (ctx->queued_request & (1u << output->index)) {
		int ret = v4l2r_poll(&pollfd, V4L2R_POLL_TIMEOUT_MS);
		if (ret <= 0)
			break;

		if (pollfd.revents & (POLLPRI | POLLERR)) {
			ctx->queued_request &= ~(1u << output->index);
			break;
		}
	}

	if (ioctl(output->request_fd, MEDIA_REQUEST_IOC_REINIT) < 0) {
		v4l2r_log("failed to reinit request %d: %s\n",
			  output->request_fd, strerror(errno));
		return -errno;
	}

	ctx->queued_request &= ~(1u << output->index);

	return 0;
}

VAStatus v4l2r_picture_begin(struct v4l2r_context *ctx,
			     struct v4l2r_surface *target)
{
	struct v4l2r_output_buffer *output;

	output = next_output(ctx);
	if (!output)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* The target's CAPTURE buffer is bound (and, if reused, drained of its
	 * references) at decode time, so there is nothing to sync here; only
	 * reserve the OUTPUT buffer and reset the per-frame reference set. */
	ctx->pic.output = output;
	ctx->pic.target = target;
	ctx->pic.ref_mask = 0;
	ctx->pic.kept_mask = 0;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_picture_next_output(struct v4l2r_context *ctx)
{
	struct v4l2r_output_buffer *output = next_output(ctx);

	if (!output)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	ctx->pic.output = output;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_append_output(struct v4l2r_context *ctx, const void *data,
			     size_t size)
{
	struct v4l2r_output_buffer *output = ctx->pic.output;
	size_t needed;

	if (!output)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	needed = (size_t)output->bytesused + size + V4L2R_BITSTREAM_PADDING;
	if (needed > output->size &&
	    v4l2r_output_buffer_grow(ctx, output, needed) < 0) {
		v4l2r_log("bitstream data (%zu bytes) overflows OUTPUT buffer %u (%u of %u used)\n",
			  size, output->index, output->bytesused, output->size);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}

	memcpy(output->addr + output->bytesused, data, size);
	output->bytesused += size;

	return VA_STATUS_SUCCESS;
}

static VAStatus queue_decode(struct v4l2r_context *ctx,
			     struct v4l2_ext_control *controls,
			     unsigned int count,
			     bool first_slice, bool last_slice)
{
	struct v4l2r_output_buffer *output = ctx->pic.output;
	struct v4l2r_surface *target = ctx->pic.target;
	bool attached = false, prepared = false;
	uint32_t flags;
	int ret;

	if (!output || !target || target->capture_index < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	pthread_mutex_lock(&ctx->mutex);

	if (ctx->requestless)
		ret = wait_output_idle(ctx);
	else
		ret = wait_on_request(ctx, output);
	if (ret < 0)
		goto fail;

	if (ctx->queued_output)
		dequeue_completed_buffers(ctx, ctx->output_format.type);

	ret = v4l2r_set_controls(ctx, output->request_fd, controls, count);
	if (ret < 0) {
		v4l2r_log("failed to set %u control(s) for request %d: %s\n",
			  count, output->request_fd, strerror(-ret));
		goto fail;
	}

	/* Zero padding after the bitstream data, some decoders require it. */
	memset(output->addr + output->bytesused, 0, V4L2R_BITSTREAM_PADDING);

	/* The CAPTURE buffer index is the base for V4L2 frame references. */
	output->timestamp = (struct timeval) {
		.tv_sec = 0,
		.tv_usec = target->capture_index + 1,
	};

	/*
	 * The mem2mem queues pair their buffers in order, and neither gives one
	 * back alone: one left there by a frame that failed would meet the next
	 * frame's other half, and each later picture come out in the surface
	 * before its own. So the CAPTURE buffer is queued last, once nothing
	 * else can fail.
	 */
	if (first_slice) {
		ret = prepare_capture_buffer(ctx, target->capture_index);
		if (ret < 0) {
			v4l2r_log("failed to prepare CAPTURE buffer %d: %s\n",
				  target->capture_index, strerror(-ret));
			goto fail;
		}
		prepared = true;
	}

	flags = last_slice ? 0 : V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
	ret = queue_output_buffer(ctx, output, flags);
	if (ret < 0) {
		v4l2r_log("failed to queue OUTPUT buffer %u: %s\n",
			  output->index, strerror(-ret));
		goto fail;
	}
	attached = true;

	if (!ctx->requestless) {
		if (ioctl(output->request_fd, MEDIA_REQUEST_IOC_QUEUE) < 0) {
			ret = -errno;
			v4l2r_log("failed to queue request %d: %s\n",
				  output->request_fd, strerror(errno));
			goto fail;
		}

		ctx->queued_request |= 1u << output->index;
		attached = false;
	}

	if (first_slice) {
		/* Queue the specific CAPTURE buffer tied to the target
		 * surface so frames land where VA expects them. */
		ret = queue_capture_buffer(ctx, target->capture_index);
		if (ret < 0) {
			v4l2r_log("failed to queue CAPTURE buffer %d: %s\n",
				  target->capture_index, strerror(-ret));
			goto fail;
		}

		target->failed = false;
		target->lost = false;
		ctx->captures[target->capture_index].decode_seq = ctx->submitted;
		ctx->last_refs = ctx->pic.ref_mask | ctx->pic.kept_mask |
				 UINT64_C(1) << target->capture_index;

		/* ctx->submitted is now this frame's sequence number. Mark every
		 * buffer it references as needed until this frame completes, so a
		 * later decode cannot overwrite a reference still in use. */
		for (unsigned int i = 0; i < ctx->nb_captures; i++) {
			if (ctx->pic.ref_mask & (UINT64_C(1) << i))
				ctx->captures[i].last_ref_seq = ctx->submitted;
		}
	}
	target->status = VASurfaceRendering;

	pthread_mutex_unlock(&ctx->mutex);
	return VA_STATUS_SUCCESS;

fail:
	/* A queued OUTPUT buffer stays bound to the still-idle request and
	 * will never be dequeued; the REINIT in wait_on_request() releases
	 * it when the ring comes back around, so waiting for a dequeue would
	 * only stall next_output(). */
	if (attached && !ctx->requestless)
		ctx->queued_output &= ~(1u << output->index);
	pthread_mutex_unlock(&ctx->mutex);
	/* A prepared buffer keeps the memory it was prepared with. */
	if (prepared)
		v4l2r_context_drop_capture(ctx, target->capture_index);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

/*
 * Ahead of the bind, which makes a context's first CAPTURE buffer: it
 * configures the CAPTURE side using the codec controls that are now known (e.g.
 * SPS bit depth). Set them without a request first so the driver can base its
 * CAPTURE format decision on them. Without them the format would be a default,
 * for as long as the context lives: the picture fails instead, and the next one
 * sets them.
 */
static VAStatus set_format_controls(struct v4l2r_context *ctx,
				    struct v4l2_ext_control *controls,
				    unsigned int count)
{
	int ret;

	ret = v4l2r_context_check_taken_over(ctx, controls, count);
	if (!ret && !ctx->streaming)
		ret = v4l2r_set_controls(ctx, -1, controls, count);
	if (ret < 0) {
		v4l2r_log("failed to set initial controls: %s\n",
			  strerror(-ret));
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	return VA_STATUS_SUCCESS;
}

static VAStatus decode_frame(struct v4l2r_context *ctx,
			     struct v4l2_ext_control *controls,
			     unsigned int count, bool first_slice,
			     bool last_slice)
{
	VAStatus status;

	status = set_format_controls(ctx, controls, count);
	if (status != VA_STATUS_SUCCESS)
		return status;

	/* Bind a fresh CAPTURE buffer to the target once per frame (on its
	 * first slice); this also performs the one-time CAPTURE queue setup
	 * on the very first decode and syncs the picked buffer. */
	if (first_slice) {
		status = v4l2r_context_bind_surface(ctx, ctx->pic.target);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	/* Without HOLD_CAPTURE_BUF support every slice must be submitted as
	 * a full frame. */
	if (!(ctx->output_capabilities & V4L2_BUF_CAP_SUPPORTS_M2M_HOLD_CAPTURE_BUF))
		return queue_decode(ctx, controls, count, true, true);

	return queue_decode(ctx, controls, count, first_slice, last_slice);
}

/*
 * A picture may fail with slices of it queued: the kernel holds its CAPTURE
 * buffer, the first in the queue, for those still to come, and gives it back
 * at the next picture. Until then a wait for the surface takes its two seconds
 * and fails, and so does the next picture if it is decoded into that surface.
 * The slices are waited for: a flush would make one still queued the last, and
 * have a part of a picture decoded.
 */
void v4l2r_picture_flush_held(struct v4l2r_context *ctx)
{
	struct v4l2_decoder_cmd flush = { .cmd = V4L2_DEC_CMD_FLUSH };
	const struct v4l2r_surface *target = ctx->pic.target;
	int ret;

	if (!target || target->ctx != ctx || target->capture_index < 0 ||
	    !(ctx->output_capabilities & V4L2_BUF_CAP_SUPPORTS_M2M_HOLD_CAPTURE_BUF))
		return;

	pthread_mutex_lock(&ctx->mutex);
	if (ctx->queued_capture & UINT64_C(1) << target->capture_index) {
		ret = wait_output_idle(ctx);
		if (!ret &&
		    v4l2r_ioctl(ctx->video_fd, VIDIOC_DECODER_CMD, &flush) < 0)
			ret = -errno;
		if (ret < 0)
			v4l2r_log("a held CAPTURE buffer stays in the queue: %s\n",
				  strerror(-ret));
	}
	pthread_mutex_unlock(&ctx->mutex);
}

/* For vaQuerySurfaceError(), until the kernel has the surface's picture. */
static void not_decoded(struct v4l2r_context *ctx, struct v4l2r_surface *surface)
{
	pthread_mutex_lock(&ctx->mutex);
	surface->failed = true;
	surface->error = VADecodeSliceMissing;
	pthread_mutex_unlock(&ctx->mutex);
}

/*
 * No decode of the surface's picture is coming, so it is ready. It loses its
 * CAPTURE buffer, whose timestamp names an older picture: the kernel then
 * refuses the AV1 frames that need this one, as after a loss of its own. An
 * older decode into its memory, and the frames that read that, are waited for,
 * as before a new one: what held them up fails the picture as well. Where the
 * wait runs out the buffer stays for them, and the surface names it no more
 * (v4l2r_surface_timestamp()), up to the next picture decoded into it.
 */
static void surface_lost(struct v4l2r_context *ctx, struct v4l2r_surface *surface)
{
	if (!surface || (surface->ctx && surface->ctx != ctx))
		return;
	not_decoded(ctx, surface);

	if (surface->ctx && surface->capture_index >= 0) {
		int index = surface->capture_index;

		surface->lost = true;
		/* its older decode, which makes it ready itself */
		if (v4l2r_sync_capture(ctx, index) != VA_STATUS_SUCCESS)
			return;
		if (v4l2r_wait_completed(ctx, ctx->captures[index].last_ref_seq) ==
		    VA_STATUS_SUCCESS)
			v4l2r_surface_release_capture(ctx->drv, surface);
	}
	surface->status = VASurfaceReady;
}

/*
 * A picture that fails in this driver is a loss that the kernel does not see.
 * The VP9 and AV1 frames after it are coded with what it would have left behind:
 * they are parsed wrong, and the decoder may stop for two seconds, every
 * client's. The kernel sees to AV1's (surface_lost()). VP9's state is in no
 * surface: vp9_end_picture() waits for a frame that resets it.
 */
void v4l2r_picture_lost(struct v4l2r_context *ctx, struct v4l2r_surface *surface)
{
	if (!ctx->codec || !ctx->codec->session_outlives_context)
		return;

	if (!ctx->picture_lost)
		v4l2r_log("%s: a picture is lost, those that need it are not decoded\n",
			  ctx->codec->name);
	ctx->picture_lost = true;
	surface_lost(ctx, surface);
}

/*
 * The client had the lost picture's error, or named no surface as a reference;
 * the picture that needs it is ready undecoded, as those the kernel refuses are
 * (dequeue_buffer()), in memory of the session's layout. It is no loss of the
 * driver's own: a stream joined past its key frame begins with many, and to be
 * told of each a player would leave hardware decoding (v4l2r_decode_failing()).
 */
VAStatus v4l2r_decode_lost(struct v4l2r_context *ctx,
			   struct v4l2_ext_control *controls,
			   unsigned int count)
{
	VAStatus status = VA_STATUS_ERROR_DECODING_ERROR;

	not_decoded(ctx, ctx->pic.target);
	if (!v4l2r_decode_failing(ctx)) {
		/* it may be the context's first: its format is the stream's */
		status = set_format_controls(ctx, controls, count);
		if (status == VA_STATUS_SUCCESS)
			status = v4l2r_context_bind_surface(ctx, ctx->pic.target);
	}
	if (status == VA_STATUS_SUCCESS)
		surface_lost(ctx, ctx->pic.target);
	else
		v4l2r_picture_lost(ctx, ctx->pic.target);

	return status;
}

VAStatus v4l2r_decode(struct v4l2r_context *ctx,
		      struct v4l2_ext_control *controls, unsigned int count,
		      bool first_slice, bool last_slice)
{
	VAStatus status;

	if (first_slice)
		not_decoded(ctx, ctx->pic.target);
	status = decode_frame(ctx, controls, count, first_slice, last_slice);
	if (status == VA_STATUS_SUCCESS) {
		ctx->picture_lost = false;
		ctx->failures = 0;
	} else {
		ctx->failures++;
		/* a later slice's too, whose first has cleared the mark */
		not_decoded(ctx, ctx->pic.target);
		v4l2r_picture_lost(ctx, ctx->pic.target);
	}

	return status;
}
