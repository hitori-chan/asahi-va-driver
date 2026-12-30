/*
 * Surfaces: creation, synchronization and zero-copy dma-buf export.
 *
 * A surface is a thin handle; the backing CAPTURE buffer is allocated by
 * the context the surface is first decoded with. Export hands out the
 * V4L2 buffer planes as DRM PRIME file descriptors without any copy.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#include <drm_fourcc.h>
#include <va/va_drmcommon.h>

#include "v4l2_request.h"

static void surface_unmap(struct v4l2r_surface *surface)
{
	surface->info = NULL;
	surface->height = 0;
	surface->width = 0;
	surface->pitch = 0;

	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++) {
		if (surface->map[i])
			munmap(surface->map[i], surface->plane_size[i]);
		if (surface->dmabuf_fd[i] >= 0)
			close(surface->dmabuf_fd[i]);
	}

	surface->nb_planes = 0;
	surface->cached = false;
	surface->cpu_lines = false;
	surface->device_wrote = false;
	memset(surface->dmabuf_fd, -1,
	       VIDEO_MAX_PLANES * sizeof(*surface->dmabuf_fd));
	memset(surface->map, 0,
	       VIDEO_MAX_PLANES * sizeof(*surface->map));
	memset(surface->plane_size, 0,
	       VIDEO_MAX_PLANES * sizeof(*surface->plane_size));
}

/*
 * Whether a client's surfaces take Interchange alone, by their modifiers
 * (VASurfaceAttribDRMFormatModifiers): a decode gives linear pictures, or the
 * AVD's Interchange image (8-bit 4:2:0), which the display controller alone
 * reads. A list with neither gets linear pictures, as before the list was read.
 */
static bool modifiers_interchange(const VADRMFormatModifierList *list)
{
	bool linear = false, ix = false;

	for (uint32_t i = 0; list && list->modifiers && i < list->num_modifiers; i++) {
		if (list->modifiers[i] == DRM_FORMAT_MOD_LINEAR)
			linear = true;
		else if (list->modifiers[i] == DRM_FORMAT_MOD_APPLE_INTERCHANGE)
			ix = true;
	}

	return ix && !linear;
}

VAStatus v4l2r_CreateSurfaces2(VADriverContextP va_ctx, unsigned int format,
			       unsigned int width, unsigned int height,
			       VASurfaceID *surfaces, unsigned int num_surfaces,
			       VASurfaceAttrib *attrib_list,
			       unsigned int num_attribs)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	bool interchange = false;
	uint32_t fourcc = 0;
	unsigned int i;

	for (i = 0; i < num_attribs; i++) {
		if (attrib_list[i].type == VASurfaceAttribPixelFormat &&
		    (attrib_list[i].flags & VA_SURFACE_ATTRIB_SETTABLE)) {
			fourcc = attrib_list[i].value.value.i;
			if (fourcc != VA_FOURCC_NV12 && fourcc != VA_FOURCC_P010)
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
		}
		if (attrib_list[i].type == VASurfaceAttribDRMFormatModifiers &&
		    (attrib_list[i].flags & VA_SURFACE_ATTRIB_SETTABLE))
			interchange = modifiers_interchange(attrib_list[i].value.value.p);
	}

	for (i = 0; i < num_surfaces; i++) {
		struct v4l2r_surface *surface;
		VASurfaceID id;

		pthread_mutex_lock(&drv->mutex);
		id = v4l2r_handles_alloc(&drv->surfaces, sizeof(*surface));
		surface = V4L2R_SURFACE(drv, id);
		pthread_mutex_unlock(&drv->mutex);
		if (!surface)
			goto fail;

		pthread_mutex_init(&surface->mutex, NULL);
		surface->id = id;
		surface->va.width = width;
		surface->va.height = height;
		surface->va.rt_format = format;
		surface->va.fourcc = fourcc;
		surface->va.interchange = interchange;
		surface->capture_index = -1;
		surface->status = VASurfaceReady;

		memset(surface->dmabuf_fd, -1,
		       VIDEO_MAX_PLANES * sizeof(*surface->dmabuf_fd));
		surface_unmap(surface);

		surfaces[i] = id;
	}

	return VA_STATUS_SUCCESS;

fail:
	pthread_mutex_lock(&drv->mutex);
	while (i--) {
		struct v4l2r_surface *surface = V4L2R_SURFACE(drv, surfaces[i]);

		if (surface)
			pthread_mutex_destroy(&surface->mutex);
		v4l2r_handles_free(&drv->surfaces, surfaces[i]);
	}
	pthread_mutex_unlock(&drv->mutex);
	return VA_STATUS_ERROR_ALLOCATION_FAILED;
}

VAStatus v4l2r_CreateSurfaces(VADriverContextP va_ctx, int width, int height,
			      int format, int num_surfaces,
			      VASurfaceID *surfaces)
{
	return v4l2r_CreateSurfaces2(va_ctx, format, width, height, surfaces,
				     num_surfaces, NULL, 0);
}

VAStatus v4l2r_DestroySurfaces(VADriverContextP va_ctx, VASurfaceID *surface_list,
			       int num_surfaces)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	for (int i = 0; i < num_surfaces; i++) {
		struct v4l2r_surface *surface;

		surface = V4L2R_SURFACE_GET(drv, surface_list[i]);
		if (!surface)
			return VA_STATUS_ERROR_INVALID_SURFACE;

		v4l2r_surface_ready(drv, surface);
		v4l2r_surface_release_capture(drv, surface);

		surface_unmap(surface);
		pthread_mutex_destroy(&surface->mutex);

		pthread_mutex_lock(&drv->mutex);
		if (surface->derived) {
			struct v4l2r_buffer *buffer;
			unsigned int iter = 0;

			/* An image outliving its surface no longer counts,
			 * and has no pixels: its data was the mapping. */
			while ((buffer = v4l2r_handles_next(&drv->buffers,
							   &iter, NULL)))
				if (buffer->surface == surface) {
					buffer->surface = NULL;
					buffer->data = NULL;
				}
		}
		v4l2r_handles_free(&drv->surfaces, surface_list[i]);
		pthread_mutex_unlock(&drv->mutex);
	}

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_SyncSurface(VADriverContextP va_ctx, VASurfaceID render_target)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;

	surface = V4L2R_SURFACE_GET(drv, render_target);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	return v4l2r_surface_ready(drv, surface);
}

/*
 * The error of a picture that is not there whole. Its calls may all have been a
 * success: one that failed while held back, one left out for want of a lost
 * one, one that the kernel gave back in error, or what is made of these (film
 * grain, video processing). vaSyncSurface() does not return it: FFmpeg's copy
 * fails on it (dequeue_buffer()). va.h has a client ask after a success too.
 * Which blocks are hit is not known: all are named.
 */
VAStatus v4l2r_QuerySurfaceError(VADriverContextP va_ctx,
				 VASurfaceID render_target,
				 VAStatus error_status, void **error_info)
{
	struct v4l2r_surface *surface;
	uint32_t mbs;

	(void)error_status;

	surface = V4L2R_SURFACE_GET(v4l2r_driver(va_ctx), render_target);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	mbs = ((surface->va.width + 15) / 16) *
	      ((surface->va.height + 15) / 16);
	memset(surface->errors, 0, sizeof(surface->errors));
	surface->errors[0].status = -1;		/* the end of the list */
	if (surface->failed) {
		surface->errors[0] = (VASurfaceDecodeMBErrors) {
			.status = 1,
			.end_mb = mbs ? mbs - 1 : 0,
			.decode_error_type = surface->error,
			.num_mb = mbs,
		};
		surface->errors[1].status = -1;
	}

	*error_info = surface->errors;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QuerySurfaceStatus(VADriverContextP va_ctx,
				  VASurfaceID render_target,
				  VASurfaceStatus *status)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;
	struct v4l2r_context *ctx;
	int index;

	surface = V4L2R_SURFACE_GET(drv, render_target);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* A frame held back for reordering reports rendering until submitted. */
	v4l2r_flush_surface(drv, surface);

	ctx = v4l2r_surface_context_get(drv, surface, &index);
	if (ctx) {
		if (index >= 0 && surface->status == VASurfaceRendering)
			v4l2r_reap_capture(ctx);
		v4l2r_context_put(ctx);
	}

	/* Ready: the client may hand it to another device now. */
	if (surface->status == VASurfaceReady)
		v4l2r_surface_settle(drv, surface, false);

	*status = surface->status;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_QuerySurfaceAttributes(VADriverContextP va_ctx, VAConfigID config,
				      VASurfaceAttrib *attrib_list,
				      unsigned int *num_attribs)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_config *cfg;
	unsigned int i = 0;

	cfg = V4L2R_CONFIG_GET(drv, config);
	if (!cfg)
		return VA_STATUS_ERROR_INVALID_CONFIG;

	if (!attrib_list) {
		*num_attribs = 8;
		return VA_STATUS_SUCCESS;
	}

	if (*num_attribs < 8)
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;

	attrib_list[i].type = VASurfaceAttribPixelFormat;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = VA_FOURCC_NV12;
	i++;

	attrib_list[i].type = VASurfaceAttribPixelFormat;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = VA_FOURCC_P010;
	i++;

	attrib_list[i].type = VASurfaceAttribMemoryType;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
				       VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
	i++;

	attrib_list[i].type = VASurfaceAttribMinWidth;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = 1;
	i++;

	attrib_list[i].type = VASurfaceAttribMinHeight;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = 1;
	i++;

	attrib_list[i].type = VASurfaceAttribMaxWidth;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = 65536;
	i++;

	attrib_list[i].type = VASurfaceAttribMaxHeight;
	attrib_list[i].flags = VA_SURFACE_ATTRIB_GETTABLE;
	attrib_list[i].value.type = VAGenericValueTypeInteger;
	attrib_list[i].value.value.i = 65536;
	i++;

	*num_attribs = i;
	return VA_STATUS_SUCCESS;
}

/*
 * Make a surface's pixels available for reading: submit a decode still held
 * back for reordering, wait for the decode itself, then for any pending
 * format conversion into the backing.
 */
VAStatus v4l2r_surface_ready(struct v4l2r_driver *drv,
			     struct v4l2r_surface *surface)
{
	struct v4l2r_context *ctx;
	VAStatus status = VA_STATUS_SUCCESS;
	int index;

	v4l2r_flush_surface(drv, surface);

	ctx = v4l2r_surface_context_get(drv, surface, &index);
	if (!ctx) {
		v4l2r_surface_settle(drv, surface, false);
		return VA_STATUS_SUCCESS;
	}

	if (index >= 0) {
		uint64_t t0 = v4l2r_now_ns();

		status = v4l2r_sync_capture(ctx, index);
		v4l2r_trace("export sync (surface 0x%08x buf #%d): %.2f ms\n",
			    surface->id, index, (v4l2r_now_ns() - t0) / 1e6);
	}
	v4l2r_context_put(ctx);

	/* with a CAPTURE buffer or without: it may have been let go since */
	if (status == VA_STATUS_SUCCESS)
		v4l2r_surface_settle(drv, surface, false);

	return status;
}

static int try_format(int fd, struct v4l2_format *out,
		      struct v4l2_format *cap)
{
	struct v4l2_format o = *out, c = *cap;
	uint32_t width = c.fmt.pix_mp.width;
	uint32_t height = c.fmt.pix_mp.height;
	uint32_t pixelformat = c.fmt.pix_mp.pixelformat;

	if (v4l2r_ioctl(fd, VIDIOC_S_FMT, &o) < 0)
		return 1;

	if (v4l2r_ioctl(fd, VIDIOC_S_FMT, &c) < 0)
		return 1;

	if (c.fmt.pix_mp.pixelformat != pixelformat ||
	    c.fmt.pix_mp.width < width ||
	    c.fmt.pix_mp.height < height)
		return 1;

	*out = o;
	*cap = c;

	return 0;
}

static int surface_alloc(struct v4l2r_decoder *dec,
			 struct v4l2r_surface *surface,
			 const struct v4l2_format *ctx_out,
			 const struct v4l2_format *ctx_cap,
			 uint32_t pixfmt)
{
	struct v4l2_capability capability = {0};
	struct v4l2_create_buffers buffers;
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buffer = {0};
	struct v4l2_format out = {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.fmt.pix_mp = {
			.num_planes = 1,
			.width = surface->va.width,
			.height = surface->va.height,
			.pixelformat = dec->pixelformats[0],
		}
	};
	struct v4l2_format cap = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.fmt.pix_mp = {
			.num_planes = 1,
			.width = surface->va.width,
			.height = surface->va.height,
			.pixelformat = pixfmt,
		}
	};
	unsigned int capabilities;
	bool mplane;
	int fd, ret = 1;

	fd = v4l2r_open(dec->video_path, O_RDWR | O_CLOEXEC);
	if (fd < 0)
		return fd;

	if (v4l2r_ioctl(fd, VIDIOC_QUERYCAP, &capability) < 0)
		goto done;

	capabilities = (capability.capabilities & V4L2_CAP_DEVICE_CAPS) ?
		       capability.device_caps : capability.capabilities;
	mplane = capabilities & V4L2_CAP_VIDEO_M2M_MPLANE;

	if (!mplane)
		goto done;

	if (!ctx_cap) {
		if (try_format(fd, &out, &cap))
			goto done;

		/* make sure we have enough space */
		cap.fmt.pix_mp.plane_fmt[0].sizeimage +=
			cap.fmt.pix_mp.plane_fmt[0].sizeimage / 2;
	} else {
		/*
		 * CREATE_BUFS checks the size asked for against the queue's own
		 * CAPTURE format, and a fresh instance has the decoder's default:
		 * its first codec at the smallest size. A context whose buffers
		 * are smaller than that (AVD: VP9 at 64x64, which keeps no
		 * reference data after the picture, against HEVC's default) got
		 * EINVAL and no backing. Give the instance the context's coded
		 * format first: its own CAPTURE format is then the context's
		 * picture at the 8-bit default, never larger than the context's.
		 * Then the context's CAPTURE format itself: an Interchange one
		 * (AX12, no linear picture) is smaller than that default, and
		 * its buffer got EINVAL the same way. A decoder that takes
		 * another format without the stream's controls keeps its own.
		 */
		out = *ctx_out;
		if (v4l2r_ioctl(fd, VIDIOC_S_FMT, &out) < 0)
			goto done;
		cap = *ctx_cap;
		(void)v4l2r_ioctl(fd, VIDIOC_S_FMT, &cap);
		cap = *ctx_cap;
	}

	surface->width = cap.fmt.pix_mp.width;
	surface->height = cap.fmt.pix_mp.height;
	surface->pitch = cap.fmt.pix_mp.plane_fmt[0].bytesperline;
	surface->nb_planes = cap.fmt.pix_mp.num_planes;

	buffers = (struct v4l2_create_buffers) {
		.count = 1,
		.memory = V4L2_MEMORY_MMAP,
		.format = cap,
	};
#ifdef V4L2_MEMORY_FLAG_NON_COHERENT
	/*
	 * Cached memory where the decoder offers it (AVD is not DMA-coherent,
	 * so its CAPTURE memory is otherwise mapped uncached and every CPU
	 * read of a picture is a bus read). The kernel keeps the flag only
	 * when it honours it (vb2_set_flags_and_caps()); a kernel without the
	 * hints, or with the field reserved, returns it cleared.
	 */
	if (v4l2r_cache_mode() != V4L2R_CACHE_COHERENT)
		buffers.flags = V4L2_MEMORY_FLAG_NON_COHERENT;
#endif

	if (v4l2r_ioctl(fd, VIDIOC_CREATE_BUFS, &buffers) < 0)
		goto done;

#ifdef V4L2_MEMORY_FLAG_NON_COHERENT
	surface->cached = (buffers.capabilities &
			   V4L2_BUF_CAP_SUPPORTS_MMAP_CACHE_HINTS) &&
			  (buffers.flags & V4L2_MEMORY_FLAG_NON_COHERENT);
#endif

	buffer.type = cap.type;
	buffer.index = buffers.index;
	buffer.length = VIDEO_MAX_PLANES;
	buffer.m.planes = planes;

	if (v4l2r_ioctl(fd, VIDIOC_QUERYBUF, &buffer) < 0)
		goto done;

	surface->nb_planes = buffer.length;
	for (unsigned int i = 0; i < buffer.length; i++)
		surface->plane_size[i] = buffer.m.planes[i].length;

	for (unsigned int i = 0; i < surface->nb_planes; i++) {
		struct v4l2_exportbuffer exportbuffer = {
			.type = cap.type,
			.index = buffer.index,
			.plane = i,
			.flags = O_RDWR | O_CLOEXEC,
		};

		if (v4l2r_ioctl(fd, VIDIOC_EXPBUF, &exportbuffer) < 0)
			goto done;

		surface->dmabuf_fd[i] = exportbuffer.fd;
	}

	ret = 0;
	surface->pixelformat = pixfmt;

	{
		unsigned long got = 0;
		for (unsigned int i = 0; i < surface->nb_planes; i++)
			got += surface->plane_size[i];

		v4l2r_trace("allocated SURFACE 0x%x%s %.4s %.4s (%zu bytes, ~%llu MiB, %s)\n",
			    surface->id, ctx_cap ? "" : " (no ctx)",
			    (const char *)&(uint32_t){pixfmt},
			    (const char *)&(uint32_t){out.fmt.pix_mp.pixelformat},
			    got, (unsigned long long)((uint64_t)got >> 20),
			    surface->cached ? "cached" : "uncached");
	}

done:
	if (ret)
		surface_unmap(surface);

	close(fd);
	return ret;
}

static int surface_allocate(struct v4l2r_driver *drv,
			    struct v4l2r_surface *surface)
{
	struct v4l2r_decoder *dec;
	struct v4l2r_context *ctx;
	uint32_t pixfmt;
	int index;

	ctx = v4l2r_surface_context_get(drv, surface, &index);
	if (ctx && index >= 0) {
		struct v4l2_format *cap = &ctx->capture_format;
		int ret;

		dec = (struct v4l2r_decoder *)ctx->decoder;
		ret = surface_alloc(dec, surface, &ctx->output_format, cap,
				    cap->fmt.pix_mp.pixelformat);
		v4l2r_context_put(ctx);
		if (ret)
			return 1;
	} else {
		if (ctx)
			v4l2r_context_put(ctx);
		if (surface->va.fourcc == VA_FOURCC_P010)
			pixfmt = V4L2_PIX_FMT_P010;
		else
			pixfmt = V4L2_PIX_FMT_NV12;

		for (unsigned int i = 0; i < drv->nb_decoders; i++) {
			dec = &drv->decoders[i];
			if (surface_alloc(dec, surface, NULL, NULL, pixfmt))
				continue;
			else
				goto done;
		}

		return 1;
	}

done:
	surface->info = v4l2r_format_by_pixelformat(surface->pixelformat);
	if (!surface->info)
		return 1;

	return 0;
}

VAStatus v4l2r_surface_prepare(struct v4l2r_driver *drv,
			       struct v4l2r_surface *surface, bool need_maps)
{
	VAStatus ret;

	pthread_mutex_lock(&surface->mutex);
	if (!surface->nb_planes) {
		if (surface_allocate(drv, surface)) {
			ret = VA_STATUS_ERROR_OPERATION_FAILED;
			goto done;
		}
	}

	if (!need_maps) {
		ret = VA_STATUS_SUCCESS;
		goto done;
	}

	for (unsigned int i = 0; i < surface->nb_planes; i++) {
		if (surface->map[i])
			continue;
		void *addr = mmap(NULL, surface->plane_size[i],
				  PROT_READ | PROT_WRITE, MAP_SHARED,
				  surface->dmabuf_fd[i], 0);
		if (addr == MAP_FAILED) {
			ret = VA_STATUS_ERROR_OPERATION_FAILED;
			goto done;
		}
		surface->map[i] = addr;
	}

	ret = VA_STATUS_SUCCESS;

done:
	pthread_mutex_unlock(&surface->mutex);
	return ret;
}

/*
 * The backing's CPU caching. A backing the kernel made cached is kept
 * coherent with the decoder, which is not, through its dma-buf: invalidated
 * before the CPU's access, cleaned after a write (DMA_BUF_IOCTL_SYNC, the
 * exporter's begin/end_cpu_access). The decoder's own queue imports the
 * dma-buf and syncs nothing, so these are the only points. One more: a
 * decode overwrites lines the CPU may still hold from a read of the previous
 * contents, which a coherent reader (the GPU) could be served; those are
 * dropped before the picture goes to another device (v4l2r_surface_settle()).
 * An uncached backing needs none of it.
 */
static void surface_dmabuf_sync(const struct v4l2r_surface *surface,
				uint64_t flags)
{
	for (unsigned int i = 0; i < surface->nb_planes; i++) {
		struct dma_buf_sync sync = { .flags = flags };

		if (surface->dmabuf_fd[i] < 0)
			continue;
		while (ioctl(surface->dmabuf_fd[i], DMA_BUF_IOCTL_SYNC, &sync) < 0 &&
		       (errno == EINTR || errno == EAGAIN))
			continue;
	}
}

static const char *access_name(uint64_t access)
{
	switch (access & DMA_BUF_SYNC_RW) {
	case DMA_BUF_SYNC_READ:
		return "read";
	case DMA_BUF_SYNC_WRITE:
		return "write";
	default:
		return "rw";
	}
}

void v4l2r_surface_cpu_begin(struct v4l2r_driver *drv,
			     struct v4l2r_surface *surface, uint64_t access)
{
	bool cached;
	uint64_t t0;

	pthread_mutex_lock(&drv->mutex);
	cached = surface->cached;
	if (cached) {
		surface->cpu_lines = true;
		surface->device_wrote = false;
	}
	pthread_mutex_unlock(&drv->mutex);

	if (!cached)
		return;

	t0 = v4l2r_now_ns();
	surface_dmabuf_sync(surface, DMA_BUF_SYNC_START | (access & DMA_BUF_SYNC_RW));
	v4l2r_trace("cpu begin (surface 0x%08x, %s): %.3f ms\n", surface->id,
		    access_name(access), (v4l2r_now_ns() - t0) / 1e6);
}

void v4l2r_surface_cpu_end(struct v4l2r_driver *drv,
			   struct v4l2r_surface *surface, uint64_t access)
{
	bool cached;
	uint64_t t0;

	pthread_mutex_lock(&drv->mutex);
	cached = surface->cached;
	pthread_mutex_unlock(&drv->mutex);

	if (!cached)
		return;

	t0 = v4l2r_now_ns();
	surface_dmabuf_sync(surface, DMA_BUF_SYNC_END | (access & DMA_BUF_SYNC_RW));
	v4l2r_trace("cpu end (surface 0x%08x, %s): %.3f ms\n", surface->id,
		    access_name(access), (v4l2r_now_ns() - t0) / 1e6);
}

void v4l2r_surface_device_wrote(struct v4l2r_driver *drv,
				struct v4l2r_surface *surface)
{
	pthread_mutex_lock(&drv->mutex);
	surface->device_wrote = true;
	pthread_mutex_unlock(&drv->mutex);
}

void v4l2r_surface_settle(struct v4l2r_driver *drv,
			  struct v4l2r_surface *surface, bool exporting)
{
	bool stale;
	uint64_t t0;

	pthread_mutex_lock(&drv->mutex);
	stale = surface->cached && surface->cpu_lines && surface->device_wrote &&
		(exporting || surface->exported) &&
		v4l2r_cache_mode() != V4L2R_CACHE_NOSETTLE;
	if (stale) {
		surface->cpu_lines = false;
		surface->device_wrote = false;
	}
	pthread_mutex_unlock(&drv->mutex);

	if (!stale)
		return;

	t0 = v4l2r_now_ns();
	surface_dmabuf_sync(surface, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
	surface_dmabuf_sync(surface, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
	v4l2r_trace("settle (surface 0x%08x): %.3f ms\n", surface->id,
		    (v4l2r_now_ns() - t0) / 1e6);
}

/*
 * A backing allocated before the surface met its context was sized for
 * another format: FFmpeg derives an image from one pool surface before it
 * creates the context, which allocates that surface against the first coded
 * format with half again of room, and a surface outlives its context. The
 * kernel refuses a CAPTURE buffer smaller than its format (AVD keeps AV1's
 * CDFs and motion vectors after the picture: 22784 bytes at 64x64 against
 * the 19200 of that backing), and decodes into the context's layout whatever
 * the backing's own. Drop a backing that does not match, unless the client
 * holds it.
 */
int v4l2r_surface_fit(struct v4l2r_driver *drv, struct v4l2r_surface *surface,
		      const struct v4l2_format *format)
{
	const struct v4l2_pix_format_mplane *pix = &format->fmt.pix_mp;
	bool fits, held;

	if (!surface->nb_planes)
		return 0;

	fits = surface->pixelformat == pix->pixelformat &&
	       surface->nb_planes == pix->num_planes &&
	       surface->width == pix->width &&
	       surface->height == pix->height &&
	       surface->pitch == pix->plane_fmt[0].bytesperline;
	for (unsigned int i = 0; fits && i < surface->nb_planes; i++)
		fits = surface->plane_size[i] >= pix->plane_fmt[i].sizeimage;
	if (fits)
		return 0;

	pthread_mutex_lock(&drv->mutex);
	held = surface->exported || surface->derived;
	pthread_mutex_unlock(&drv->mutex);

	if (held) {
		v4l2r_log("surface 0x%x: its backing (%ux%u, %u bytes) is not a "
			  "%ux%u CAPTURE buffer and the client holds it\n",
			  surface->id, surface->width, surface->height,
			  surface->plane_size[0], pix->width, pix->height);
		return -1;
	}

	v4l2r_trace("surface 0x%x: reallocating its %u byte backing for "
		    "%ux%u (%u bytes)\n", surface->id, surface->plane_size[0],
		    pix->width, pix->height, pix->plane_fmt[0].sizeimage);
	surface_unmap(surface);
	return 0;
}

static uint32_t pow2_ceil(uint32_t v)
{
	return v <= 1 ? 1 : 1u << (32 - __builtin_clz(v - 1));
}

/*
 * An AX12 picture, the AVD's reference image (the kernel's fill_comp() for
 * 8-bit 4:2:0): luma in 32x32 tiles of 1 KiB, then their metadata (32 bytes a
 * tile, on a power-of-two grid), then chroma in 16x16 tiles of 512 bytes and
 * theirs (8 bytes), each 16-byte aligned. The display driver derives the same
 * from the framebuffer's size (drm/apple apple_get_ix_layout()), the metadata
 * right after each plane's data, so the second plane's offset is all it
 * takes. The pitches are the rows the tiles span, which the importer only
 * checks against the buffer's size.
 */
static void ix_layout(uint32_t width, uint32_t height, uint32_t *pitch,
		      uint32_t *offset1, uint32_t *pitch1)
{
	uint32_t tiles_w = (width + 31) / 32, tiles_h = (height + 31) / 32;
	uint32_t data = tiles_w * tiles_h * 1024;
	uint32_t meta = pow2_ceil(tiles_w) * pow2_ceil(tiles_h) * 32;

	*pitch = tiles_w * 32;
	*pitch1 = tiles_w * 32;
	*offset1 = ((data + 15) & ~15u) + ((meta + 15) & ~15u);
}

/*
 * Describe the surface memory layout for DRM consumers, following the
 * layout rules of the FFmpeg v4l2-request hwcontext.
 */
static VAStatus fill_prime_descriptor(const struct v4l2r_surface *view,
				      uint32_t flags,
				      VADRMPRIMESurfaceDescriptor *desc)
{
	const struct v4l2r_format_info *info = view->info;
	uint32_t width = view->width;
	uint32_t height = view->height;
	uint32_t pitch = view->pitch;
	uint32_t pixelformat __attribute__((unused)) = view->pixelformat;
	uint64_t modifier;
	uint32_t offset1, pitch1;
	bool two_planes;

	modifier = info->drm_modifier;

	memset(desc, 0, sizeof(*desc));
	desc->fourcc = info->drm_format;
	desc->width = width;
	desc->height = height;
	desc->num_objects = view->nb_planes;

	for (unsigned int i = 0; i < view->nb_planes; i++) {
		int fd = dup(view->dmabuf_fd[i]);
		if (fd < 0) {
			for (unsigned int j = 0; j < i; j++)
				close(desc->objects[j].fd);
			return VA_STATUS_ERROR_OPERATION_FAILED;
		}
		desc->objects[i].fd = fd;
		desc->objects[i].size = view->plane_size[i];
		desc->objects[i].drm_format_modifier = modifier;
	}

	/* AFBC formats expose a single plane, everything else has separate
	 * luma and chroma planes. */
	two_planes = (modifier >> 56) != DRM_FORMAT_MOD_VENDOR_ARM;

	offset1 = pitch * height;
	pitch1 = pitch;

	if (pixelformat == V4L2_PIX_FMT_APPLE_AX12)
		ix_layout(width, height, &pitch, &offset1, &pitch1);

#if defined(V4L2_PIX_FMT_NV12MT_COL128) && defined(V4L2_PIX_FMT_NV12MT_10_COL128)
	if (pixelformat == V4L2_PIX_FMT_NV12MT_COL128 ||
	    pixelformat == V4L2_PIX_FMT_NV12MT_10_COL128) {
		/* Raspberry Pi SAND tiling: pitch carries the column height. */
		pitch = height;
		pitch1 = pitch / 2;
		offset1 = 0;
	}
#endif
#if defined(V4L2_PIX_FMT_NV12_COL128) && defined(V4L2_PIX_FMT_NV12_10_COL128)
	if (pixelformat == V4L2_PIX_FMT_NV12_COL128 ||
	    pixelformat == V4L2_PIX_FMT_NV12_10_COL128) {
		uint64_t sand_modifier =
			DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(pitch);
		for (unsigned int i = 0; i < desc->num_objects; i++)
			desc->objects[i].drm_format_modifier = sand_modifier;
		offset1 = 128 * height;
		pitch = width;
		if (pixelformat == V4L2_PIX_FMT_NV12_10_COL128)
			pitch *= 2;
		pitch1 = pitch;
	}
#endif

	if ((flags & VA_EXPORT_SURFACE_SEPARATE_LAYERS) && two_planes &&
	    view->nb_planes == 1 &&
	    (info->drm_format == DRM_FORMAT_NV12 ||
	     info->drm_format == DRM_FORMAT_P010) &&
	    modifier == DRM_FORMAT_MOD_LINEAR) {
		bool p010 = info->drm_format == DRM_FORMAT_P010;

		desc->num_layers = 2;
		desc->layers[0].drm_format = p010 ? DRM_FORMAT_R16 : DRM_FORMAT_R8;
		desc->layers[0].num_planes = 1;
		desc->layers[0].object_index[0] = 0;
		desc->layers[0].offset[0] = 0;
		desc->layers[0].pitch[0] = pitch;
		desc->layers[1].drm_format = p010 ? DRM_FORMAT_GR1616 : DRM_FORMAT_GR88;
		desc->layers[1].num_planes = 1;
		desc->layers[1].object_index[0] = 0;
		desc->layers[1].offset[0] = offset1;
		desc->layers[1].pitch[0] = pitch1;

		return VA_STATUS_SUCCESS;
	}

	desc->num_layers = 1;
	desc->layers[0].drm_format = info->drm_format;
	desc->layers[0].num_planes = two_planes ? 2 : 1;
	desc->layers[0].object_index[0] = 0;
	desc->layers[0].offset[0] = 0;
	desc->layers[0].pitch[0] = pitch;
	if (two_planes) {
		desc->layers[0].object_index[1] = view->nb_planes > 1 ? 1 : 0;
		desc->layers[0].offset[1] = view->nb_planes > 1 ? 0 : offset1;
		desc->layers[0].pitch[1] = pitch1;
	}

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_ExportSurfaceHandle(VADriverContextP va_ctx, VASurfaceID surface_id,
				   uint32_t mem_type, uint32_t flags,
				   void *descriptor)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_surface *surface;
	VAStatus status;

	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE;

	surface = V4L2R_SURFACE_GET(drv, surface_id);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* vaExportSurfaceHandle() does no synchronization, and the exported
	 * dma-buf carries no fence. Wait for the decode (and any format
	 * conversion) to finish so a consumer that does not vaSyncSurface()
	 * itself (e.g. --vo=dmabuf-wayland) cannot read a partially decoded
	 * frame. No-op for unbound or already-idle surfaces. */
	v4l2r_surface_ready(drv, surface);

	status = v4l2r_surface_prepare(drv, surface, false);
	if (status != VA_STATUS_SUCCESS)
		return status;

	v4l2r_surface_settle(drv, surface, true);

	status = fill_prime_descriptor(surface, flags, descriptor);
	if (status == VA_STATUS_SUCCESS) {
		pthread_mutex_lock(&drv->mutex);
		surface->exported = true;
		pthread_mutex_unlock(&drv->mutex);
	}

	return status;
}

/* --- unsupported display path --- */

VAStatus v4l2r_PutSurface(VADriverContextP va_ctx, VASurfaceID surface,
			  void *draw, short srcx, short srcy,
			  unsigned short srcw, unsigned short srch,
			  short destx, short desty,
			  unsigned short destw, unsigned short desth,
			  VARectangle *cliprects, unsigned int number_cliprects,
			  unsigned int flags)
{
	(void)va_ctx; (void)surface; (void)draw; (void)srcx; (void)srcy;
	(void)srcw; (void)srch; (void)destx; (void)desty; (void)destw;
	(void)desth; (void)cliprects; (void)number_cliprects; (void)flags;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_LockSurface(VADriverContextP va_ctx, VASurfaceID surface,
			   unsigned int *fourcc, unsigned int *luma_stride,
			   unsigned int *chroma_u_stride,
			   unsigned int *chroma_v_stride,
			   unsigned int *luma_offset,
			   unsigned int *chroma_u_offset,
			   unsigned int *chroma_v_offset,
			   unsigned int *buffer_name, void **buffer)
{
	(void)va_ctx; (void)surface; (void)fourcc; (void)luma_stride;
	(void)chroma_u_stride; (void)chroma_v_stride; (void)luma_offset;
	(void)chroma_u_offset; (void)chroma_v_offset; (void)buffer_name;
	(void)buffer;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_UnlockSurface(VADriverContextP va_ctx, VASurfaceID surface)
{
	(void)va_ctx; (void)surface;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}
