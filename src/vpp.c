/*
 * Format converter chain: decoder-only CAPTURE formats (the packed 10-bit
 * NV15 produced by Rockchip decoders) are converted to NV12 with a plain
 * V4L2 mem2mem device (the Rockchip RGA), fully in hardware.
 *
 * The decoder's CAPTURE buffer is imported into the converter's OUTPUT
 * queue and the surface's standalone NV12 backing into its CAPTURE queue,
 * both as dma-bufs, so no pixel ever passes through the CPU. Conversions
 * are kicked as soon as a decode finishes (from the CAPTURE dequeue path)
 * and overlap subsequent decodes; readers wait for the result through
 * v4l2r_surface_ready().
 *
 * The same converter also backs the VAEntrypointVideoProc implementation
 * at the end of this file: surface-to-surface blits with rotation,
 * mirroring and scaling (VAProcPipelineParameterBuffer). When the source
 * surface sits behind a conversion chain, the blit reads the raw decoder
 * output directly, folding the 10-to-8-bit downconversion and the rotation
 * into a single pass.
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
#include <unistd.h>

#include <linux/dma-buf.h>
#include <linux/videodev2.h>

#include "v4l2_request.h"
#include "vpp.h"

#define V4L2R_CONVERT_TIMEOUT_MS 2000

#define VPP_MIN_DIM 2
#define VPP_MAX_DIM 65536

/*
 * --- video processing (VAEntrypointVideoProc) ---
 *
 * Surface-to-surface blits on the format converter, driven through the
 * standard VA video processing pipeline: the source surface, its region,
 * the output region on the target surface, the rotation angle and the
 * mirroring directions all come from a VAProcPipelineParameterBuffer.
 * Rotation and mirroring map onto the converter's V4L2_CID_ROTATE/HFLIP/
 * VFLIP controls, the regions onto its crop/compose rectangles, and the
 * blit itself is one synchronous mem2mem job per vaEndPicture(), imported
 * dma-buf to imported dma-buf.
 */

static enum v4l2_colorspace h273_to_v4l2_colorspace(uint8_t colour_primaries)
{
	switch (colour_primaries) {
	case 1: return V4L2_COLORSPACE_REC709;
	case 4: return V4L2_COLORSPACE_470_SYSTEM_M;
	case 5: return V4L2_COLORSPACE_470_SYSTEM_BG;
	case 6: return V4L2_COLORSPACE_SMPTE170M;
	case 7: return V4L2_COLORSPACE_SMPTE240M;
	case 9: return V4L2_COLORSPACE_BT2020;
	case 11:
	case 12: return V4L2_COLORSPACE_DCI_P3;
	default: return V4L2_COLORSPACE_DEFAULT;
	}
}

static enum v4l2_xfer_func
h273_to_v4l2_xfer_func(uint8_t transfer_characteristics)
{
	switch (transfer_characteristics) {
	case 1:
	case 6:
	case 14:
	case 15: return V4L2_XFER_FUNC_709;
	case 7: return V4L2_XFER_FUNC_SMPTE240M;
	case 8: return V4L2_XFER_FUNC_NONE;
	case 13: return V4L2_XFER_FUNC_SRGB;
	case 16: return V4L2_XFER_FUNC_SMPTE2084;
	case 17: return V4L2_XFER_FUNC_DCI_P3; /* not exactly?? */
	default: return V4L2_XFER_FUNC_DEFAULT;
	}
}

static enum v4l2_ycbcr_encoding
h273_to_v4l2_ycbcr_encoding(uint8_t matrix_coefficients)
{
	switch (matrix_coefficients) {
	case 1: return V4L2_YCBCR_ENC_709;
	case 5:
	case 6: return V4L2_YCBCR_ENC_601;
	case 7: return V4L2_YCBCR_ENC_SMPTE240M;
	case 9: return V4L2_YCBCR_ENC_BT2020;
	case 10: return V4L2_YCBCR_ENC_BT2020_CONST_LUM;
	default: return V4L2_YCBCR_ENC_DEFAULT;
	}
}

static enum v4l2_quantization va_range_to_v4l2_quantization(uint8_t color_range)
{
	switch (color_range) {
	case VA_SOURCE_RANGE_REDUCED: return V4L2_QUANTIZATION_LIM_RANGE;
	case VA_SOURCE_RANGE_FULL: return V4L2_QUANTIZATION_FULL_RANGE;
	default: return V4L2_QUANTIZATION_DEFAULT;
	}
}

static void vpp_fill_colorimetry(struct vpp_colorimetry *cm,
				 VAProcColorStandardType standard,
				 const VAProcColorProperties *props)
{
	enum v4l2_quantization q = V4L2_QUANTIZATION_DEFAULT;
	enum v4l2_ycbcr_encoding enc = V4L2_YCBCR_ENC_DEFAULT;
	enum v4l2_colorspace cs = V4L2_COLORSPACE_DEFAULT;
	enum v4l2_xfer_func xf = V4L2_XFER_FUNC_DEFAULT;
	uint8_t colour_primaries = 0, transfer_characteristics = 0;
	uint8_t matrix_coefficients = 0;

	switch (standard) {
	case VAProcColorStandardExplicit:
		colour_primaries = props->colour_primaries;
		transfer_characteristics = props->transfer_characteristics;
		matrix_coefficients = props->matrix_coefficients;
		break;
	case VAProcColorStandardBT601:
		colour_primaries = 5;
		transfer_characteristics = 6;
		matrix_coefficients = 5;
		break;
	case VAProcColorStandardBT709:
		colour_primaries = 1;
		transfer_characteristics = 1;
		matrix_coefficients = 1;
		break;
	case VAProcColorStandardBT470M:
		colour_primaries = 4;
		transfer_characteristics = 4;
		matrix_coefficients = 4;
		break;
	case VAProcColorStandardBT470BG:
		colour_primaries = 5;
		transfer_characteristics = 5;
		matrix_coefficients = 5;
		break;
	case VAProcColorStandardSMPTE170M:
		colour_primaries = 6;
		transfer_characteristics = 6;
		matrix_coefficients = 6;
		break;
	case VAProcColorStandardSMPTE240M:
		colour_primaries = 7;
		transfer_characteristics = 7;
		matrix_coefficients = 7;
		break;
	case VAProcColorStandardGenericFilm:
		colour_primaries = 8;
		transfer_characteristics = 1;
		matrix_coefficients = 1;
		break;
	case VAProcColorStandardSRGB:
		colour_primaries = 1;
		transfer_characteristics = 13;
		matrix_coefficients = 0;
		break;
	case VAProcColorStandardXVYCC601:
		colour_primaries = 1;
		transfer_characteristics = 11;
		matrix_coefficients = 5;
		break;
	case VAProcColorStandardXVYCC709:
		colour_primaries = 1;
		transfer_characteristics = 11;
		matrix_coefficients = 1;
		break;
	case VAProcColorStandardBT2020:
		colour_primaries = 9;
		transfer_characteristics = 14;
		matrix_coefficients = 9;
		break;
	default: break;
	}

	cs = h273_to_v4l2_colorspace(colour_primaries);
	enc = h273_to_v4l2_ycbcr_encoding(matrix_coefficients);
	xf = h273_to_v4l2_xfer_func(transfer_characteristics);
	q = va_range_to_v4l2_quantization(props->color_range);

	if (q == cm->quantization && enc == cm->ycbcr_enc &&
	    cs == cm->colorspace && xf == cm->xfer_func)
		return;

	cm->changed = true;
	cm->quantization = q;
	cm->colorspace = cs;
	cm->xfer_func = xf;
	cm->ycbcr_enc = enc;
}

static VAStatus queryVideoProcFilters(VADriverContextP va_ctx,
				      VAContextID context_id,
				      VAProcFilterType *filters,
				      unsigned int *num_filters)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)filters;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	/* Rotation and mirroring are pipeline parameters, not filters; no
	 * parametrized filters are offered. */
	*num_filters = 0;
	return VA_STATUS_SUCCESS;
}

static VAStatus queryVideoProcFilterCaps(VADriverContextP va_ctx,
					 VAContextID context_id,
					 VAProcFilterType type,
					 void *filter_caps,
					 unsigned int *num_filter_caps)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)type;
	(void)filter_caps;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	*num_filter_caps = 0;
	return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
}

static VAStatus queryVideoProcPipelineCaps(VADriverContextP va_ctx,
					   VAContextID context_id,
					   VABufferID *filters,
					   unsigned int num_filters,
					   VAProcPipelineCaps *pipeline_caps)
{
	/* Arrays the caps point into must outlive the call. */
	static VAProcColorStandardType color_standards[] = {
		VAProcColorStandardBT601,
		VAProcColorStandardBT709,
		VAProcColorStandardBT2020,
		VAProcColorStandardSRGB,
		VAProcColorStandardExplicit,
	};
	static uint32_t pixel_formats[] = {
		VA_FOURCC_NV12,
		VA_FOURCC_P010,
	};
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);

	(void)filters;

	if (!V4L2R_CONTEXT_GET(drv, context_id))
		return VA_STATUS_ERROR_INVALID_CONTEXT;

	if (num_filters)
		return VA_STATUS_ERROR_UNSUPPORTED_FILTER;

	memset(pipeline_caps, 0, sizeof(*pipeline_caps));

	pipeline_caps->rotation_flags = (1 << VA_ROTATION_NONE) |
					(1 << VA_ROTATION_90) |
					(1 << VA_ROTATION_180) |
					(1 << VA_ROTATION_270);
	pipeline_caps->mirror_flags = VA_MIRROR_HORIZONTAL |
				      VA_MIRROR_VERTICAL;

	pipeline_caps->input_color_standards = color_standards;
	pipeline_caps->num_input_color_standards =
		sizeof(color_standards) / sizeof(color_standards[0]);
	pipeline_caps->output_color_standards = color_standards;
	pipeline_caps->num_output_color_standards =
		pipeline_caps->num_input_color_standards;

	pipeline_caps->input_pixel_format = pixel_formats;
	pipeline_caps->num_input_pixel_formats =
		sizeof(pixel_formats) / sizeof(pixel_formats[0]);
	pipeline_caps->output_pixel_format = pixel_formats;
	pipeline_caps->num_output_pixel_formats =
		sizeof(pixel_formats) / sizeof(pixel_formats[0]);

	pipeline_caps->min_input_width = VPP_MIN_DIM;
	pipeline_caps->min_input_height = VPP_MIN_DIM;
	pipeline_caps->max_input_width = VPP_MAX_DIM;
	pipeline_caps->max_input_height = VPP_MAX_DIM;
	pipeline_caps->min_output_width = VPP_MIN_DIM;
	pipeline_caps->min_output_height = VPP_MIN_DIM;
	pipeline_caps->max_output_width = VPP_MAX_DIM;
	pipeline_caps->max_output_height = VPP_MAX_DIM;

	return VA_STATUS_SUCCESS;
}

VAStatus vpp_ctx_create(struct v4l2r_context *ctx)
{
	if (!ctx->drv->has_converter)
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;

	ctx->vpp = calloc(1, sizeof(*ctx->vpp));
	if (!ctx->vpp)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	ctx->vpp->fd = -1;

	return VA_STATUS_SUCCESS;
}

static void vpp_teardown(struct vpp_ctx *vpp)
{
	if (vpp->fd >= 0) {
		close(vpp->fd);
		vpp->fd = -1;
	}
}

void vpp_ctx_destroy(struct v4l2r_context *ctx)
{
	if (!ctx->vpp)
		return;

	vpp_teardown(ctx->vpp);
	free(ctx->vpp);
	ctx->vpp = NULL;
}

VAStatus vpp_ctx_begin_picture(struct v4l2r_context *ctx,
			       struct v4l2r_surface *target)
{
	ctx->pic.target = target;
	ctx->in_picture = true;
	ctx->vpp->have_params = false;

	return VA_STATUS_SUCCESS;
}

VAStatus vpp_ctx_render_buffer(struct v4l2r_context *ctx,
			       struct v4l2r_buffer *buf)
{
	struct vpp_ctx *vpp = ctx->vpp;
	const VAProcPipelineParameterBuffer *params;
	struct v4l2r_surface *surface;

	if (buf->type != VAProcPipelineParameterBufferType)
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	if (v4l2r_buffer_bytes(buf) < sizeof(*params))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	params = buf->data;

	if (params->num_filters)
		return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
	if (params->rotation_state > VA_ROTATION_270 ||
	    (params->mirror_state &
	     ~(uint32_t)(VA_MIRROR_HORIZONTAL | VA_MIRROR_VERTICAL)))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	surface = V4L2R_SURFACE_GET(ctx->drv, params->surface);
	if (!surface)
		return VA_STATUS_ERROR_INVALID_SURFACE;

	/* The region pointers are only valid during this call; keep copies for
	 * vaEndPicture(). Without one it is the full surface, which may have no
	 * memory yet: vaEndPicture() sees to it. */
	vpp->src_surface = surface;
	vpp->src.whole = !params->surface_region;
	if (params->surface_region)
		vpp->src.region = *params->surface_region;
	vpp->dst.whole = !params->output_region;
	if (params->output_region)
		vpp->dst.region = *params->output_region;
	vpp->rotation = params->rotation_state;
	vpp->mirror = params->mirror_state;

	vpp_fill_colorimetry(&vpp->src.colorimetry,
			     params->surface_color_standard,
			     &params->input_color_properties);
	vpp_fill_colorimetry(&vpp->dst.colorimetry,
			     params->output_color_standard,
			     &params->output_color_properties);

	vpp->have_params = true;

	return VA_STATUS_SUCCESS;
}

/*
 * The full surface, once it has its memory: the size the client gave it, not
 * its memory's, which has the decoder's padding. A picture smaller than the
 * surface can have the smaller memory.
 */
static VARectangle vpp_full_region(const struct v4l2r_surface *surface)
{
	return (VARectangle) {
		.width = surface->va.width < surface->width ?
			 surface->va.width : surface->width,
		.height = surface->va.height < surface->height ?
			  surface->va.height : surface->height,
	};
}

static bool vpp_region_valid(const VARectangle *region,
			     uint32_t width, uint32_t height)
{
	return region->x >= 0 && region->y >= 0 &&
	       region->width >= VPP_MIN_DIM &&
	       region->height >= VPP_MIN_DIM &&
	       (uint32_t)region->x + region->width <= width &&
	       (uint32_t)region->y + region->height <= height;
}

/* An edge that is odd, the surface's own, and has a line of padding after it. */
static bool vpp_edge_padded(uint32_t edge, uint32_t client, uint32_t backing)
{
	return (edge & 1) && edge >= client && edge < backing;
}

/* How a side of the target's region came on the chroma's grid. */
struct vpp_fitted {
	uint32_t given, size;	/* its length as the client gave it, and now */
	int before, after;	/* the lines it took, or the one it lost (-1) */
};

/*
 * The converter's windows are on the chroma's grid and round down: an odd size
 * would lose its last column or row, and between an odd and an even one a copy
 * would be a scale. So the target's odd edge takes a line of the padding where
 * it is the surface's own. Inside the surface the next line is the client's
 * picture: there the last one is not written. Its odd start is a line back, as
 * the converter has it.
 */
static struct vpp_fitted vpp_fit_target(int16_t *start, uint16_t *size,
					uint32_t client, uint32_t backing)
{
	uint32_t edge = (uint32_t)*start + *size;
	struct vpp_fitted fit = {
		.given = *size,
		.before = *start & 1,
		.after = !(edge & 1) ? 0 :
			 vpp_edge_padded(edge, client, backing) ? 1 : -1,
	};

	*start -= fit.before;
	*size += fit.before + fit.after;
	fit.size = *size;

	return fit;
}

/*
 * The source is only read, and its window goes with the target's. A copy stays
 * one: it has the target's length, and starts a line back where the target
 * does. Where that start is odd the window is a line off, which the grid cannot
 * help; fitted by its own edges it was a scale, two lines longer or shorter
 * than the target's. Scaled, its start is a line back and its odd edge takes
 * the next line, unless the target's lost its last.
 *
 * The lines it may take past its region are the surface's own, the client's
 * picture, and one after them: the last one again (vpp_pad_source()). Not of a
 * decoder's buffer, which is not written, and where the client's region alone
 * says what is picture: a surface as large as the coded frame has more of what
 * the decoder left. One such line is taken where it goes into the target's own
 * padding, the last line of a window to the last of one as long, and no client
 * sees it; scaled, it would be the picture's last ones, so the picture's last
 * one is left out. What the client names past its surface's own size is the
 * client's.
 *
 * Mirrored or turned, a side of the source may come out back to front: its end
 * is then at the target's start and its start at the target's end. A copy
 * starts a line back where the target took one after its end, a line on where
 * the target lost its last. The line past a decoder's region then comes out
 * on the target's first line. Where the target took that line before an odd
 * start it is outside the client's region, though inside its surface, and the
 * line is taken: the copy stays in its place, each line of the region the one
 * asked for, and the line before it shows the decoder's padding. Where the
 * first line is in the client's region it is not taken.
 */
static bool vpp_source_past(uint32_t have, uint32_t backing, bool decoders,
			    bool back, const struct vpp_fitted *to,
			    uint32_t length)
{
	/* the line of the target that the window's last one comes out on */
	int spare = back ? to->before : to->after;

	return have < backing &&
	       (!decoders || (spare > 0 && length == to->size));
}

static void vpp_fit_source(int16_t *start, uint16_t *size, uint32_t own,
			   uint32_t backing, bool decoders, bool back,
			   const struct vpp_fitted *to)
{
	uint32_t edge = (uint32_t)*start + *size;
	uint32_t have = decoders || edge > own ? edge : own;
	bool on;

	if (*size == to->given) {
		int first = *start - (back ? to->after : to->before);
		uint32_t at = first < 0 ? 0 : (uint32_t)first & ~1u;

		if (at + to->size <= have + vpp_source_past(have, backing,
							    decoders, back, to,
							    to->size)) {
			*start = at;
			*size = to->size;
			return;
		}
	}

	*start &= ~1;
	on = (edge & 1) && (back || to->after >= 0) &&
	     edge < have + vpp_source_past(have, backing, decoders, back, to,
					   edge + 1 - *start);
	*size = ((edge + on) & ~1u) - *start;
}

static void vpp_fit_regions(struct vpp_ctx *vpp,
			    const struct v4l2r_surface *src,
			    const struct v4l2r_surface *dst, bool decoders)
{
	VARectangle *in = &vpp->src.region, *out = &vpp->dst.region;
	VARectangle own = vpp_full_region(src);
	/* a quarter turn: the source's columns are the target's rows */
	bool turned = vpp->rotation == VA_ROTATION_90 ||
		      vpp->rotation == VA_ROTATION_270;
	bool mirror_x = vpp->mirror & VA_MIRROR_HORIZONTAL;
	bool mirror_y = vpp->mirror & VA_MIRROR_VERTICAL;
	/*
	 * VA-API turns clockwise, then mirrors: a turn of 180 or 270 degrees
	 * has the source's columns back to front, one of 90 or 180 its rows,
	 * and the mirror along the side of the target they come out on turns
	 * them over once more.
	 */
	bool columns_back = (turned ? mirror_y : mirror_x) ^
			    (vpp->rotation == VA_ROTATION_180 ||
			     vpp->rotation == VA_ROTATION_270);
	bool rows_back = (turned ? mirror_x : mirror_y) ^
			 (vpp->rotation == VA_ROTATION_90 ||
			  vpp->rotation == VA_ROTATION_180);
	struct vpp_fitted across, down;

	across = vpp_fit_target(&out->x, &out->width, dst->va.width,
				dst->width);
	down = vpp_fit_target(&out->y, &out->height, dst->va.height,
			      dst->height);

	vpp_fit_source(&in->x, &in->width, own.width, src->width, decoders,
		       columns_back, turned ? &down : &across);
	vpp_fit_source(&in->y, &in->height, own.height, src->height, decoders,
		       rows_back, turned ? &across : &down);
}

/*
 * The padding the source's window takes of an odd size: the last column and row
 * again where the client wrote the picture (vaPutImage(), a derived image), who
 * knows of none. The chroma's samples span it already. A decoder's buffer is
 * left alone: it has its own there, and pictures may still refer to it.
 */
static void vpp_pad_source(struct v4l2r_driver *drv,
			   struct v4l2r_surface *src,
			   const VARectangle *window, bool decoders)
{
	unsigned int sample = src->info->va_fourcc == VA_FOURCC_P010 ? 2 : 1;
	VARectangle full = vpp_full_region(src);
	uint32_t width = full.width, height = full.height;
	bool column = (uint32_t)window->x + window->width > width;
	bool row = (uint32_t)window->y + window->height > height;
	uint8_t *line;

	if (decoders || !(column || row) || !src->info->linear ||
	    v4l2r_surface_prepare(drv, src, true) != VA_STATUS_SUCCESS)
		return;

	v4l2r_surface_cpu_begin(drv, src, DMA_BUF_SYNC_RW);
	line = src->map[0];
	if (column)
		for (uint32_t y = 0; y < height; y++)
			memcpy(line + (size_t)y * src->pitch + width * sample,
			       line + (size_t)y * src->pitch +
			       (width - 1) * sample, sample);
	if (row) {
		line += (size_t)height * src->pitch;
		memcpy(line, line - src->pitch, (width + column) * sample);
	}
	v4l2r_surface_cpu_end(drv, src, DMA_BUF_SYNC_RW);
}

/*
 * Set one side of the converter to the buffer's layout. The converter
 * derives its line stride from the format width alone, so when the
 * buffer's stride differs (its allocator aligned the line up), the format
 * is re-set with the width that yields the buffer's stride - the active
 * area is confined by the crop/compose rectangle, not the format.
 */
static int vpp_set_format(int fd, enum v4l2_buf_type type,
			  struct vpp_fmt *fmt,
			  struct vpp_colorimetry *cm,
			  struct v4l2_format *format)
{
	uint32_t width = fmt->width;

	for (unsigned int attempt = 0; attempt < 2; attempt++) {
		*format = (struct v4l2_format) {
			.type = type,
			.fmt.pix_mp = {
				.pixelformat = fmt->pixfmt,
				.width = width,
				.height = fmt->height,
				.num_planes = 1,
				.colorspace = cm->colorspace,
				.quantization = cm->quantization,
				.xfer_func = cm->xfer_func,
				.ycbcr_enc = cm->ycbcr_enc,
			}
		};

		if (cm->xfer_func || cm->ycbcr_enc || cm->colorspace ||
		    cm->quantization)
			format->fmt.pix_mp.flags |= V4L2_PIX_FMT_FLAG_SET_CSC;

		if (v4l2r_ioctl(fd, VIDIOC_S_FMT, format) < 0)
			return -errno;

		if (format->fmt.pix_mp.pixelformat != fmt->pixfmt ||
		    format->fmt.pix_mp.height != fmt->height ||
		    format->fmt.pix_mp.num_planes != 1)
			return -EINVAL;

		if (format->fmt.pix_mp.plane_fmt[0].bytesperline == fmt->pitch)
			return 0;

		if (attempt || !format->fmt.pix_mp.plane_fmt[0].bytesperline)
			break;

		/* Stride scales linearly with the width for the packed
		 * single-plane YUV formats used here. */
		width = (uint32_t)((uint64_t)width * fmt->pitch /
				   format->fmt.pix_mp.plane_fmt[0].bytesperline);
	}

	return -EINVAL;
}

static int vpp_set_control(int fd, uint32_t id, int32_t value)
{
	struct v4l2_control control = {
		.id = id,
		.value = value,
	};

	return v4l2r_ioctl(fd, VIDIOC_S_CTRL, &control) < 0 ? -errno : 0;
}

static int vpp_set_rect(int fd, enum v4l2_buf_type type, uint32_t target,
			const VARectangle *region)
{
	struct v4l2_selection selection = {
		.type = type,
		.target = target,
		.r = {
			.left = region->x,
			.top = region->y,
			.width = region->width,
			.height = region->height,
		},
	};

	return v4l2r_ioctl(fd, VIDIOC_S_SELECTION, &selection) < 0 ? -errno : 0;
}

/*
 * (Re)configure the converter for the source and destination buffer
 * layouts. Formats cannot change while buffers are allocated, so a layout
 * change tears the instance down and starts over; in practice a video
 * processing context sees one layout for its whole life.
 */
static VAStatus vpp_configure(struct v4l2r_context *ctx,
			      const struct v4l2r_surface *src,
			      const struct v4l2r_surface *dst)
{
	struct vpp_ctx *vpp = ctx->vpp;
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2_requestbuffers reqbufs;
	enum v4l2_buf_type type;
	struct vpp_fmt src_fmt;
	struct vpp_fmt dst_fmt;

	if (vpp->fd >= 0 &&
	    !vpp->src.colorimetry.changed && !vpp->dst.colorimetry.changed &&
	    vpp->src.fmt.pixfmt == src->pixelformat &&
	    vpp->dst.fmt.pixfmt == dst->pixelformat &&
	    vpp->src.fmt.width == src->width &&
	    vpp->src.fmt.height == src->height &&
	    vpp->src.fmt.pitch == src->pitch &&
	    vpp->dst.fmt.width == dst->width &&
	    vpp->dst.fmt.height == dst->height &&
	    vpp->dst.fmt.pitch == dst->pitch)
		return VA_STATUS_SUCCESS;

	vpp_teardown(vpp);

	vpp->fd = v4l2r_open(drv->converter.video_path, O_RDWR | O_NONBLOCK);
	if (vpp->fd < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	src_fmt.pixfmt = src->pixelformat;
	src_fmt.width = src->width;
	src_fmt.height = src->height;
	src_fmt.pitch = src->pitch;

	if (vpp_set_format(vpp->fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			   &src_fmt, &vpp->src.colorimetry,
			   &vpp->output_format) < 0) {
		v4l2r_log("vpp: failed to set src to %.4s %ux%u\n",
			  (const char *)&src->pixelformat, src->width,
			  src->height);
		goto fail;
	}

	dst_fmt.pixfmt = dst->pixelformat;
	dst_fmt.width = dst->width;
	dst_fmt.height = dst->height;
	dst_fmt.pitch = dst->pitch;

	if (vpp_set_format(vpp->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			   &dst_fmt, &vpp->dst.colorimetry,
			   &vpp->capture_format) < 0) {
		v4l2r_log("vpp: failed to set src to %.4s %ux%u\n",
			  (const char *)&dst->pixelformat, dst->width,
			  dst->height);
		goto fail;
	}

	/* The whole destination image must fit the imported dma-buf. */
	if (vpp->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage >
	    dst->plane_size[0])
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1,
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (v4l2r_ioctl(vpp->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || !reqbufs.count)
		goto fail;

	reqbufs = (struct v4l2_requestbuffers) {
		.count = 1,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
	};
	if (v4l2r_ioctl(vpp->fd, VIDIOC_REQBUFS, &reqbufs) < 0 || !reqbufs.count)
		goto fail;

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (v4l2r_ioctl(vpp->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (v4l2r_ioctl(vpp->fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	vpp->src.fmt = src_fmt;
	vpp->dst.fmt = dst_fmt;

	vpp->src.colorimetry.changed = false;
	vpp->dst.colorimetry.changed = false;

	v4l2r_log("processing %.4s %ux%u to %.4s %ux%u via %s [%s]\n",
		  (const char *)&src->pixelformat, src->width, src->height,
		  (const char *)&dst->pixelformat, dst->width, dst->height,
		  drv->converter.video_path, drv->converter.card);

	return VA_STATUS_SUCCESS;

fail:
	vpp_teardown(vpp);
	return VA_STATUS_ERROR_OPERATION_FAILED;
}

/* Queue the source and destination dma-bufs and wait the job out. */
static VAStatus vpp_run(struct vpp_ctx *vpp,
			const struct v4l2r_surface *src,
			const struct v4l2r_surface *dst)
{
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_buffer buffer;
	struct pollfd pollfd = {
		.fd = vpp->fd,
		.events = POLLIN,
	};

	/* For DMABUF the plane length must carry the dma-buf size: the
	 * kernel validates bytesused against it before resolving the fd
	 * (and decoder buffers are larger than the image anyway). */
	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = src->dmabuf_fd[0];
	planes[0].length = src->plane_size[0];
	planes[0].bytesused =
		vpp->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (v4l2r_ioctl(vpp->fd, VIDIOC_QBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	planes[0].m.fd = dst->dmabuf_fd[0];
	planes[0].length = dst->plane_size[0];
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (v4l2r_ioctl(vpp->fd, VIDIOC_QBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	while (v4l2r_ioctl(vpp->fd, VIDIOC_DQBUF, &buffer) < 0) {
		if (errno != EAGAIN ||
		    v4l2r_poll(&pollfd, V4L2R_CONVERT_TIMEOUT_MS) <= 0)
			return VA_STATUS_ERROR_OPERATION_FAILED;
	}
	if (buffer.flags & V4L2_BUF_FLAG_ERROR)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	memset(planes, 0, sizeof(planes));
	buffer = (struct v4l2_buffer) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		.memory = V4L2_MEMORY_DMABUF,
		.length = 1,
		.m.planes = planes,
	};
	if (v4l2r_ioctl(vpp->fd, VIDIOC_DQBUF, &buffer) < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	return VA_STATUS_SUCCESS;
}

VAStatus vpp_ctx_end_picture(struct v4l2r_context *ctx)
{
	struct vpp_ctx *vpp = ctx->vpp;
	struct v4l2r_surface *src = vpp->src_surface;
	struct v4l2r_surface *dst = ctx->pic.target;
	VAStatus status;
	bool decoders;

	if (!vpp->have_params || !dst || !src)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	/* The exported dma-buf carries no fence: wait for the source pixels
	 * (a held-back decode, the decode itself, a pending conversion). */
	status = v4l2r_surface_ready(ctx->drv, src);
	if (status != VA_STATUS_SUCCESS)
		return status;

	status = v4l2r_surface_prepare(ctx->drv, src, false);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (src->nb_planes != 1)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	status = v4l2r_surface_prepare(ctx->drv, dst, false);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (dst->nb_planes != 1)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	if (vpp->src.whole)
		vpp->src.region = vpp_full_region(src);
	if (vpp->dst.whole)
		vpp->dst.region = vpp_full_region(dst);

	/* The source region is in pre-rotation coordinates (the converter
	 * crops the source), the output region in destination coordinates
	 * (it composes into the destination) - both as VA-API defines them. */
	if (!vpp_region_valid(&vpp->src.region, src->width,
			      src->height) ||
	    !vpp_region_valid(&vpp->dst.region, dst->width,
			      dst->height))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	/* the source's padding is a decoder's while it has its buffer */
	pthread_mutex_lock(&ctx->drv->mutex);
	decoders = src->capture_index >= 0;
	pthread_mutex_unlock(&ctx->drv->mutex);

	vpp_fit_regions(vpp, src, dst, decoders);
	vpp_pad_source(ctx->drv, src, &vpp->src.region, decoders);

	pthread_mutex_lock(&ctx->mutex);

	status = vpp_configure(ctx, src, dst);
	if (status != VA_STATUS_SUCCESS)
		goto done;

	/* VA rotation is clockwise, as is the converter's; VA mirroring is
	 * applied after the rotation, in output coordinates, matching the
	 * hardware's combined rotate+mirror addressing. */
	if (vpp_set_control(vpp->fd, V4L2_CID_ROTATE,
			    (int32_t)vpp->rotation * 90) < 0 ||
	    vpp_set_control(vpp->fd, V4L2_CID_HFLIP,
			    !!(vpp->mirror & VA_MIRROR_HORIZONTAL)) < 0 ||
	    vpp_set_control(vpp->fd, V4L2_CID_VFLIP,
			    !!(vpp->mirror & VA_MIRROR_VERTICAL)) < 0 ||
	    vpp_set_rect(vpp->fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
			 V4L2_SEL_TGT_CROP, &vpp->src.region) < 0 ||
	    vpp_set_rect(vpp->fd, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			 V4L2_SEL_TGT_COMPOSE, &vpp->dst.region) < 0) {
		status = VA_STATUS_ERROR_OPERATION_FAILED;
		goto done;
	}

	v4l2r_surface_device_wrote(ctx->drv, dst);
	status = vpp_run(vpp, src, dst);
	/* the source's error is its own */
	dst->failed = src->failed;
	dst->error = src->error;

done:
	if (status != VA_STATUS_SUCCESS) {
		v4l2r_log("video processing blit failed\n");
		/* Start from a clean converter instance next time. */
		vpp_teardown(vpp);
	}
	pthread_mutex_unlock(&ctx->mutex);

	return status;
}

void vpp_fill_vtable(struct VADriverVTableVPP *vtable)
{
	vtable->vaQueryVideoProcFilters = queryVideoProcFilters;
	vtable->vaQueryVideoProcFilterCaps = queryVideoProcFilterCaps;
	vtable->vaQueryVideoProcPipelineCaps = queryVideoProcPipelineCaps;
}
