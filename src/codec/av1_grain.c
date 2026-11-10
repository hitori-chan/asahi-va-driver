/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * AV1 film grain synthesis, written from the AV1 specification, section
 * 7.18.3 ("Film grain synthesis process"): the random number process, the
 * grain templates with their auto-regressive filter, the scaling lookup and
 * the noise added in 32-row stripes of 32x32 blocks. Section 7.18.3's
 * noiseStripe and noiseImage are built two stripes at a time, one noise row
 * at a time, which gives the same samples.
 *
 * The decoded picture (the reference, without grain) is read from one
 * buffer and the picture with grain written into another, each row once
 * with memcpy() through a row buffer: a CAPTURE buffer of a decoder that is
 * not DMA-coherent (Apple's AVD) is mapped uncached, where a load per sample
 * would cost a bus read each.
 */

#include <stdlib.h>
#include <string.h>

#include "av1_grain.h"

/* The grain templates: LumaGrain is 82 x 73, CbGrain and CrGrain at most. */
#define GRAIN_W		82
#define GRAIN_H		73

/* Gaussian_Sequence (the spec's additional tables, section 10). */
static const int16_t gaussian_sequence[2048] = {
	56, 568, -180, 172, 124, -84, 172, -64, -900, 24, 820, 224,
	1248, 996, 272, -8, -916, -388, -732, -104, -188, 800, 112, -652,
	-320, -376, 140, -252, 492, -168, 44, -788, 588, -584, 500, -228,
	12, 680, 272, -476, 972, -100, 652, 368, 432, -196, -720, -192,
	1000, -332, 652, -136, -552, -604, -4, 192, -220, -136, 1000, -52,
	372, -96, -624, 124, -24, 396, 540, -12, -104, 640, 464, 244,
	-208, -84, 368, -528, -740, 248, -968, -848, 608, 376, -60, -292,
	-40, -156, 252, -292, 248, 224, -280, 400, -244, 244, -60, 76,
	-80, 212, 532, 340, 128, -36, 824, -352, -60, -264, -96, -612,
	416, -704, 220, -204, 640, -160, 1220, -408, 900, 336, 20, -336,
	-96, -792, 304, 48, -28, -1232, -1172, -448, 104, -292, -520, 244,
	60, -948, 0, -708, 268, 108, 356, -548, 488, -344, -136, 488,
	-196, -224, 656, -236, -1128, 60, 4, 140, 276, -676, -376, 168,
	-108, 464, 8, 564, 64, 240, 308, -300, -400, -456, -136, 56,
	120, -408, -116, 436, 504, -232, 328, 844, -164, -84, 784, -168,
	232, -224, 348, -376, 128, 568, 96, -1244, -288, 276, 848, 832,
	-360, 656, 464, -384, -332, -356, 728, -388, 160, -192, 468, 296,
	224, 140, -776, -100, 280, 4, 196, 44, -36, -648, 932, 16,
	1428, 28, 528, 808, 772, 20, 268, 88, -332, -284, 124, -384,
	-448, 208, -228, -1044, -328, 660, 380, -148, -300, 588, 240, 540,
	28, 136, -88, -436, 256, 296, -1000, 1400, 0, -48, 1056, -136,
	264, -528, -1108, 632, -484, -592, -344, 796, 124, -668, -768, 388,
	1296, -232, -188, -200, -288, -4, 308, 100, -168, 256, -500, 204,
	-508, 648, -136, 372, -272, -120, -1004, -552, -548, -384, 548, -296,
	428, -108, -8, -912, -324, -224, -88, -112, -220, -100, 996, -796,
	548, 360, -216, 180, 428, -200, -212, 148, 96, 148, 284, 216,
	-412, -320, 120, -300, -384, -604, -572, -332, -8, -180, -176, 696,
	116, -88, 628, 76, 44, -516, 240, -208, -40, 100, -592, 344,
	-308, -452, -228, 20, 916, -1752, -136, -340, -804, 140, 40, 512,
	340, 248, 184, -492, 896, -156, 932, -628, 328, -688, -448, -616,
	-752, -100, 560, -1020, 180, -800, -64, 76, 576, 1068, 396, 660,
	552, -108, -28, 320, -628, 312, -92, -92, -472, 268, 16, 560,
	516, -672, -52, 492, -100, 260, 384, 284, 292, 304, -148, 88,
	-152, 1012, 1064, -228, 164, -376, -684, 592, -392, 156, 196, -524,
	-64, -884, 160, -176, 636, 648, 404, -396, -436, 864, 424, -728,
	988, -604, 904, -592, 296, -224, 536, -176, -920, 436, -48, 1176,
	-884, 416, -776, -824, -884, 524, -548, -564, -68, -164, -96, 692,
	364, -692, -1012, -68, 260, -480, 876, -1116, 452, -332, -352, 892,
	-1088, 1220, -676, 12, -292, 244, 496, 372, -32, 280, 200, 112,
	-440, -96, 24, -644, -184, 56, -432, 224, -980, 272, -260, 144,
	-436, 420, 356, 364, -528, 76, 172, -744, -368, 404, -752, -416,
	684, -688, 72, 540, 416, 92, 444, 480, -72, -1416, 164, -1172,
	-68, 24, 424, 264, 1040, 128, -912, -524, -356, 64, 876, -12,
	4, -88, 532, 272, -524, 320, 276, -508, 940, 24, -400, -120,
	756, 60, 236, -412, 100, 376, -484, 400, -100, -740, -108, -260,
	328, -268, 224, -200, -416, 184, -604, -564, -20, 296, 60, 892,
	-888, 60, 164, 68, -760, 216, -296, 904, -336, -28, 404, -356,
	-568, -208, -1480, -512, 296, 328, -360, -164, -1560, -776, 1156, -428,
	164, -504, -112, 120, -216, -148, -264, 308, 32, 64, -72, 72,
	116, 176, -64, -272, 460, -536, -784, -280, 348, 108, -752, -132,
	524, -540, -776, 116, -296, -1196, -288, -560, 1040, -472, 116, -848,
	-1116, 116, 636, 696, 284, -176, 1016, 204, -864, -648, -248, 356,
	972, -584, -204, 264, 880, 528, -24, -184, 116, 448, -144, 828,
	524, 212, -212, 52, 12, 200, 268, -488, -404, -880, 824, -672,
	-40, 908, -248, 500, 716, -576, 492, -576, 16, 720, -108, 384,
	124, 344, 280, 576, -500, 252, 104, -308, 196, -188, -8, 1268,
	296, 1032, -1196, 436, 316, 372, -432, -200, -660, 704, -224, 596,
	-132, 268, 32, -452, 884, 104, -1008, 424, -1348, -280, 4, -1168,
	368, 476, 696, 300, -8, 24, 180, -592, -196, 388, 304, 500,
	724, -160, 244, -84, 272, -256, -420, 320, 208, -144, -156, 156,
	364, 452, 28, 540, 316, 220, -644, -248, 464, 72, 360, 32,
	-388, 496, -680, -48, 208, -116, -408, 60, -604, -392, 548, -840,
	784, -460, 656, -544, -388, -264, 908, -800, -628, -612, -568, 572,
	-220, 164, 288, -16, -308, 308, -112, -636, -760, 280, -668, 432,
	364, 240, -196, 604, 340, 384, 196, 592, -44, -500, 432, -580,
	-132, 636, -76, 392, 4, -412, 540, 508, 328, -356, -36, 16,
	-220, -64, -248, -60, 24, -192, 368, 1040, 92, -24, -1044, -32,
	40, 104, 148, 192, -136, -520, 56, -816, -224, 732, 392, 356,
	212, -80, -424, -1008, -324, 588, -1496, 576, 460, -816, -848, 56,
	-580, -92, -1372, -112, -496, 200, 364, 52, -140, 48, -48, -60,
	84, 72, 40, 132, -356, -268, -104, -284, -404, 732, -520, 164,
	-304, -540, 120, 328, -76, -460, 756, 388, 588, 236, -436, -72,
	-176, -404, -316, -148, 716, -604, 404, -72, -88, -888, -68, 944,
	88, -220, -344, 960, 472, 460, -232, 704, 120, 832, -228, 692,
	-508, 132, -476, 844, -748, -364, -44, 1116, -1104, -1056, 76, 428,
	552, -692, 60, 356, 96, -384, -188, -612, -576, 736, 508, 892,
	352, -1132, 504, -24, -352, 324, 332, -600, -312, 292, 508, -144,
	-8, 484, 48, 284, -260, -240, 256, -100, -292, -204, -44, 472,
	-204, 908, -188, -1000, -256, 92, 1164, -392, 564, 356, 652, -28,
	-884, 256, 484, -192, 760, -176, 376, -524, -452, -436, 860, -736,
	212, 124, 504, -476, 468, 76, -472, 552, -692, -944, -620, 740,
	-240, 400, 132, 20, 192, -196, 264, -668, -1012, -60, 296, -316,
	-828, 76, -156, 284, -768, -448, -832, 148, 248, 652, 616, 1236,
	288, -328, -400, -124, 588, 220, 520, -696, 1032, 768, -740, -92,
	-272, 296, 448, -464, 412, -200, 392, 440, -200, 264, -152, -260,
	320, 1032, 216, 320, -8, -64, 156, -1016, 1084, 1172, 536, 484,
	-432, 132, 372, -52, -256, 84, 116, -352, 48, 116, 304, -384,
	412, 924, -300, 528, 628, 180, 648, 44, -980, -220, 1320, 48,
	332, 748, 524, -268, -720, 540, -276, 564, -344, -208, -196, 436,
	896, 88, -392, 132, 80, -964, -288, 568, 56, -48, -456, 888,
	8, 552, -156, -292, 948, 288, 128, -716, -292, 1192, -152, 876,
	352, -600, -260, -812, -468, -28, -120, -32, -44, 1284, 496, 192,
	464, 312, -76, -516, -380, -456, -1012, -48, 308, -156, 36, 492,
	-156, -808, 188, 1652, 68, -120, -116, 316, 160, -140, 352, 808,
	-416, 592, 316, -480, 56, 528, -204, -568, 372, -232, 752, -344,
	744, -4, 324, -416, -600, 768, 268, -248, -88, -132, -420, -432,
	80, -288, 404, -316, -1216, -588, 520, -108, 92, -320, 368, -480,
	-216, -92, 1688, -300, 180, 1020, -176, 820, -68, -228, -260, 436,
	-904, 20, 40, -508, 440, -736, 312, 332, 204, 760, -372, 728,
	96, -20, -632, -520, -560, 336, 1076, -64, -532, 776, 584, 192,
	396, -728, -520, 276, -188, 80, -52, -612, -252, -48, 648, 212,
	-688, 228, -52, -260, 428, -412, -272, -404, 180, 816, -796, 48,
	152, 484, -88, -216, 988, 696, 188, -528, 648, -116, -180, 316,
	476, 12, -564, 96, 476, -252, -364, -376, -392, 556, -256, -576,
	260, -352, 120, -16, -136, -260, -492, 72, 556, 660, 580, 616,
	772, 436, 424, -32, -324, -1268, 416, -324, -80, 920, 160, 228,
	724, 32, -516, 64, 384, 68, -128, 136, 240, 248, -204, -68,
	252, -932, -120, -480, -628, -84, 192, 852, -404, -288, -132, 204,
	100, 168, -68, -196, -868, 460, 1080, 380, -80, 244, 0, 484,
	-888, 64, 184, 352, 600, 460, 164, 604, -196, 320, -64, 588,
	-184, 228, 12, 372, 48, -848, -344, 224, 208, -200, 484, 128,
	-20, 272, -468, -840, 384, 256, -720, -520, -464, -580, 112, -120,
	644, -356, -208, -608, -528, 704, 560, -424, 392, 828, 40, 84,
	200, -152, 0, -144, 584, 280, -120, 80, -556, -972, -196, -472,
	724, 80, 168, -32, 88, 160, -688, 0, 160, 356, 372, -776,
	740, -128, 676, -248, -480, 4, -364, 96, 544, 232, -1032, 956,
	236, 356, 20, -40, 300, 24, -676, -596, 132, 1120, -104, 532,
	-1096, 568, 648, 444, 508, 380, 188, -376, -604, 1488, 424, 24,
	756, -220, -192, 716, 120, 920, 688, 168, 44, -460, 568, 284,
	1144, 1160, 600, 424, 888, 656, -356, -320, 220, 316, -176, -724,
	-188, -816, -628, -348, -228, -380, 1012, -452, -660, 736, 928, 404,
	-696, -72, -268, -892, 128, 184, -344, -780, 360, 336, 400, 344,
	428, 548, -112, 136, -228, -216, -820, -516, 340, 92, -136, 116,
	-300, 376, -244, 100, -316, -520, -284, -12, 824, 164, -548, -180,
	-128, 116, -924, -828, 268, -368, -580, 620, 192, 160, 0, -1676,
	1068, 424, -56, -360, 468, -156, 720, 288, -528, 556, -364, 548,
	-148, 504, 316, 152, -648, -620, -684, -24, -376, -384, -108, -920,
	-1032, 768, 180, -264, -508, -1268, -260, -60, 300, -240, 988, 724,
	-376, -576, -212, -736, 556, 192, 1092, -620, -880, 376, -56, -4,
	-216, -32, 836, 268, 396, 1332, 864, -600, 100, 56, -412, -92,
	356, 180, 884, -468, -436, 292, -388, -804, -704, -840, 368, -348,
	140, -724, 1536, 940, 372, 112, -372, 436, -480, 1136, 296, -32,
	-228, 132, -48, -220, 868, -1016, -60, -1044, -464, 328, 916, 244,
	12, -736, -296, 360, 468, -376, -108, -92, 788, 368, -56, 544,
	400, -672, -420, 728, 16, 320, 44, -284, -380, -796, 488, 132,
	204, -596, -372, 88, -152, -908, -636, -572, -624, -116, -692, -200,
	-56, 276, -88, 484, -324, 948, 864, 1000, -456, -184, -276, 292,
	-296, 156, 676, 320, 160, 908, -84, -1236, -288, -116, 260, -372,
	-644, 732, -756, -96, 84, 344, -520, 348, -688, 240, -84, 216,
	-1044, -136, -676, -396, -1500, 960, -40, 176, 168, 1516, 420, -504,
	-344, -364, -360, 1216, -940, -380, -212, 252, -660, -708, 484, -444,
	-152, 928, -120, 1112, 476, -260, 560, -148, -344, 108, -196, 228,
	-288, 504, 560, -328, -88, 288, -1008, 460, -228, 468, -836, -196,
	76, 388, 232, 412, -1168, -716, -644, 756, -172, -356, -504, 116,
	432, 528, 48, 476, -168, -608, 448, 160, -532, -272, 28, -676,
	-12, 828, 980, 456, 520, 104, -104, 256, -344, -4, -28, -368,
	-52, -524, -572, -556, -200, 768, 1124, -208, -512, 176, 232, 248,
	-148, -888, 604, -600, -304, 804, -156, -212, 488, -192, -804, -256,
	368, -360, -916, -328, 228, -240, -448, -472, 856, -556, -364, 572,
	-12, -156, -368, -340, 432, 252, -752, -152, 288, 268, -580, -848,
	-592, 108, -76, 244, 312, -716, 592, -80, 436, 360, 4, -248,
	160, 516, 584, 732, 44, -468, -280, -292, -156, -588, 28, 308,
	912, 24, 124, 156, 180, -252, 944, -924, -772, -520, -428, -624,
	300, -212, -1144, 32, -724, 800, -1128, -212, -1288, -848, 180, -416,
	440, 192, -576, -792, -76, -1080, 80, -532, -352, -132, 380, -820,
	148, 1112, 128, 164, 456, 700, -924, 144, -668, -384, 648, -832,
	508, 552, -52, -100, -656, 208, -568, 748, -88, 680, 232, 300,
	192, -408, -1012, -152, -252, -268, 272, -876, -664, -648, -332, -136,
	16, 12, 1152, -28, 332, -536, 320, -672, -460, -316, 532, -260,
	228, -40, 1052, -816, 180, 88, -496, -556, -672, -368, 428, 92,
	356, 404, -408, 252, 196, -176, -556, 792, 268, 32, 372, 40,
	96, -332, 328, 120, 372, -900, -40, 472, -264, -592, 952, 128,
	656, 112, 664, -232, 420, 4, -344, -464, 556, 244, -416, -32,
	252, 0, -412, 188, -696, 508, -476, 324, -1096, 656, -312, 560,
	264, -136, 304, 160, -64, -580, 248, 336, -720, 560, -348, -288,
	-276, -196, -500, 852, -544, -236, -1128, -992, -776, 116, 56, 52,
	860, 884, 212, -12, 168, 1020, 512, -552, 924, -148, 716, 188,
	164, -340, -520, -184, 880, -152, -680, -208, -1156, -300, -528, -472,
	364, 100, -744, -1056, -32, 540, 280, 144, -676, -32, -232, -280,
	-224, 96, 568, -76, 172, 148, 148, 104, 32, -296, -32, 788,
	-80, 32, -16, 280, 288, 944, 428, -484,
};

struct av1_grain_state {
	/* RandomRegister */
	uint16_t random;

	int16_t luma_grain[GRAIN_H][GRAIN_W];
	int16_t cb_grain[GRAIN_H][GRAIN_W];
	int16_t cr_grain[GRAIN_H][GRAIN_W];

	/* scale_lut( plane, index ) at every sample value of the bit depth */
	int16_t scale[3][1024];

	/*
	 * noiseStripe for the current and the previous stripe, per plane:
	 * stripe_rows rows of stripe_stride samples. The previous stripe's
	 * last rows blend into the current one's first (overlap_flag).
	 */
	int16_t *stripe[2][3];
	size_t stripe_stride[3];
	unsigned int stripe_rows[3];

	/* One row of noiseImage per plane. */
	int16_t *noise[3];

	/* One luma and one chroma row of the source and of the result. */
	uint8_t *luma_in, *luma_out, *chroma_in, *chroma_out;

	int16_t *buffer;
	size_t buffer_size;
	uint8_t *lines;
	size_t lines_size;
};

/* Round2() and Clip3() of the spec's conventions (section 4.7); >> of a
 * negative value is arithmetic, as GCC and Clang define it. */
static inline int round2(int x, unsigned int n)
{
	if (!n)
		return x;
	return (x + (1 << (n - 1))) >> n;
}

static inline int clip3(int low, int high, int x)
{
	return x < low ? low : x > high ? high : x;
}

/* The random number process, section 7.18.3.2. */
static unsigned int get_random_number(struct av1_grain_state *state,
				      unsigned int bits)
{
	unsigned int r = state->random;
	unsigned int bit = ((r >> 0) ^ (r >> 1) ^ (r >> 3) ^ (r >> 12)) & 1;

	r = (r >> 1) | (bit << 15);
	state->random = r;

	return (r >> (16 - bits)) & ((1u << bits) - 1);
}

struct av1_grain_state *av1_grain_state_new(void)
{
	return calloc(1, sizeof(struct av1_grain_state));
}

void av1_grain_state_free(struct av1_grain_state *state)
{
	if (!state)
		return;

	free(state->buffer);
	free(state->lines);
	free(state);
}

static bool points_increase(const uint8_t *value, unsigned int count)
{
	for (unsigned int i = 1; i < count; i++)
		if (value[i] <= value[i - 1])
			return false;

	return true;
}

bool av1_grain_supported(const struct av1_grain_params *p)
{
	if (p->bit_depth != 8 && p->bit_depth != 10)
		return false;
	if (p->subsampling_x != 1 || p->subsampling_y != 1)
		return false;
	if (p->num_y_points > 14 || p->num_cb_points > 10 ||
	    p->num_cr_points > 10)
		return false;
	if (p->ar_coeff_lag > 3 || p->grain_scaling_minus_8 > 3 ||
	    p->ar_coeff_shift_minus_6 > 3 || p->grain_scale_shift > 3)
		return false;

	/* The scaling lookup divides by the distance between two points:
	 * the spec requires each point's value above the previous one. */
	if (!points_increase(p->point_y_value, p->num_y_points))
		return false;
	if (!p->mono_chrome && !p->chroma_scaling_from_luma &&
	    (!points_increase(p->point_cb_value, p->num_cb_points) ||
	     !points_increase(p->point_cr_value, p->num_cr_points)))
		return false;

	return true;
}

/* The generate grain process, section 7.18.3.3. */
static void generate_grain(struct av1_grain_state *state,
			   const struct av1_grain_params *p,
			   int grain_min, int grain_max)
{
	unsigned int shift = 12 - p->bit_depth + p->grain_scale_shift;
	unsigned int ar_shift = p->ar_coeff_shift_minus_6 + 6;
	int lag = p->ar_coeff_lag;
	unsigned int subx = p->subsampling_x, suby = p->subsampling_y;
	int chroma_w, chroma_h;

	/* White noise for luma. */
	state->random = p->grain_seed;
	for (int y = 0; y < GRAIN_H; y++) {
		for (int x = 0; x < GRAIN_W; x++) {
			int g = 0;

			if (p->num_y_points > 0)
				g = gaussian_sequence[get_random_number(state, 11)];
			state->luma_grain[y][x] = round2(g, shift);
		}
	}

	/* The auto-regressive filter over it. */
	for (int y = 3; y < GRAIN_H; y++) {
		for (int x = 3; x < GRAIN_W - 3; x++) {
			int s = 0, pos = 0;

			for (int dr = -lag; dr <= 0; dr++) {
				for (int dc = -lag; dc <= lag; dc++) {
					if (dr == 0 && dc == 0)
						break;
					s += state->luma_grain[y + dr][x + dc] *
					     p->ar_coeffs_y[pos];
					pos++;
				}
			}
			state->luma_grain[y][x] =
				clip3(grain_min, grain_max,
				      state->luma_grain[y][x] + round2(s, ar_shift));
		}
	}

	if (p->mono_chrome)
		return;

	chroma_w = subx ? 44 : 82;
	chroma_h = suby ? 38 : 73;

	state->random = p->grain_seed ^ 0xb524;
	for (int y = 0; y < chroma_h; y++) {
		for (int x = 0; x < chroma_w; x++) {
			int g = 0;

			if (p->num_cb_points > 0 || p->chroma_scaling_from_luma)
				g = gaussian_sequence[get_random_number(state, 11)];
			state->cb_grain[y][x] = round2(g, shift);
		}
	}

	state->random = p->grain_seed ^ 0x49d8;
	for (int y = 0; y < chroma_h; y++) {
		for (int x = 0; x < chroma_w; x++) {
			int g = 0;

			if (p->num_cr_points > 0 || p->chroma_scaling_from_luma)
				g = gaussian_sequence[get_random_number(state, 11)];
			state->cr_grain[y][x] = round2(g, shift);
		}
	}

	/* The chroma filter, with a term correlating it with the luma grain
	 * at the centre position. */
	for (int y = 3; y < chroma_h; y++) {
		for (int x = 3; x < chroma_w - 3; x++) {
			int s0 = 0, s1 = 0, pos = 0;

			for (int dr = -lag; dr <= 0; dr++) {
				for (int dc = -lag; dc <= lag; dc++) {
					int c0 = p->ar_coeffs_cb[pos];
					int c1 = p->ar_coeffs_cr[pos];

					if (dr == 0 && dc == 0) {
						if (p->num_y_points > 0) {
							int luma = 0;
							int luma_x = ((x - 3) << subx) + 3;
							int luma_y = ((y - 3) << suby) + 3;

							for (unsigned int i = 0; i <= suby; i++)
								for (unsigned int j = 0; j <= subx; j++)
									luma += state->luma_grain[luma_y + i][luma_x + j];
							luma = round2(luma, subx + suby);
							s0 += luma * c0;
							s1 += luma * c1;
						}
						break;
					}
					s0 += state->cb_grain[y + dr][x + dc] * c0;
					s1 += state->cr_grain[y + dr][x + dc] * c1;
					pos++;
				}
			}
			state->cb_grain[y][x] =
				clip3(grain_min, grain_max,
				      state->cb_grain[y][x] + round2(s0, ar_shift));
			state->cr_grain[y][x] =
				clip3(grain_min, grain_max,
				      state->cr_grain[y][x] + round2(s1, ar_shift));
		}
	}
}

/* The scaling lookup initialization process, section 7.18.3.4, then
 * scale_lut() (section 7.18.3.5) tabulated for every sample value. */
static void init_scaling(struct av1_grain_state *state,
			 const struct av1_grain_params *p, unsigned int planes)
{
	unsigned int shift = p->bit_depth - 8;
	unsigned int values = 1u << p->bit_depth;

	for (unsigned int plane = 0; plane < planes; plane++) {
		const uint8_t *px, *py;
		unsigned int n;
		uint8_t lut[256];

		if (plane == 0 || p->chroma_scaling_from_luma) {
			px = p->point_y_value;
			py = p->point_y_scaling;
			n = p->num_y_points;
		} else if (plane == 1) {
			px = p->point_cb_value;
			py = p->point_cb_scaling;
			n = p->num_cb_points;
		} else {
			px = p->point_cr_value;
			py = p->point_cr_scaling;
			n = p->num_cr_points;
		}

		if (n == 0) {
			memset(lut, 0, sizeof(lut));
		} else {
			for (unsigned int x = 0; x < px[0]; x++)
				lut[x] = py[0];
			for (unsigned int i = 0; i + 1 < n; i++) {
				int delta_y = py[i + 1] - py[i];
				int delta_x = px[i + 1] - px[i];
				int delta = delta_y * ((65536 + (delta_x >> 1)) / delta_x);

				for (int x = 0; x < delta_x; x++)
					lut[px[i] + x] = py[i] + ((x * delta + 32768) >> 16);
			}
			for (unsigned int x = px[n - 1]; x < 256; x++)
				lut[x] = py[n - 1];
		}

		for (unsigned int index = 0; index < values; index++) {
			unsigned int x = index >> shift;
			unsigned int rem = index - (x << shift);

			if (p->bit_depth == 8 || x == 255) {
				state->scale[plane][index] = lut[x];
			} else {
				int start = lut[x], end = lut[x + 1];

				state->scale[plane][index] =
					start + round2((end - start) * (int)rem, shift);
			}
		}
	}
}

static int alloc_stripes(struct av1_grain_state *state,
			 const struct av1_grain_params *p, unsigned int w,
			 unsigned int blocks, unsigned int planes)
{
	unsigned int subx = p->subsampling_x, suby = p->subsampling_y;
	size_t chroma_w = (w + subx) >> subx;
	size_t total = 0, size;
	int16_t *next;

	/* Each 32x32 block writes 34 samples across from 2 * x (luma, or
	 * chroma without subsampling) or 17 from x: the last block reaches
	 * past w, never read. */
	state->stripe_stride[0] = 32 * (size_t)blocks + 2;
	state->stripe_rows[0] = 34;
	for (unsigned int plane = 1; plane < 3; plane++) {
		state->stripe_stride[plane] = subx ? 16 * (size_t)blocks + 1 :
						     32 * (size_t)blocks + 2;
		state->stripe_rows[plane] = 34 >> suby;
	}

	for (unsigned int plane = 0; plane < planes; plane++)
		total += 2 * state->stripe_stride[plane] * state->stripe_rows[plane] +
			 (plane ? chroma_w : w);

	size = total * sizeof(int16_t);
	if (size > state->buffer_size) {
		int16_t *buffer = realloc(state->buffer, size);

		if (!buffer)
			return -1;
		state->buffer = buffer;
		state->buffer_size = size;
	}

	next = state->buffer;
	for (unsigned int plane = 0; plane < planes; plane++) {
		size_t stripe = state->stripe_stride[plane] * state->stripe_rows[plane];

		state->stripe[0][plane] = next;
		state->stripe[1][plane] = next + stripe;
		state->noise[plane] = next + 2 * stripe;
		next += 2 * stripe + (plane ? chroma_w : w);
	}

	/* Samples of 2 bytes at most; the chroma row interleaves Cb and Cr. */
	size = 4 * (size_t)w + 8 * chroma_w;
	if (size > state->lines_size) {
		uint8_t *lines = realloc(state->lines, size);

		if (!lines)
			return -1;
		state->lines = lines;
		state->lines_size = size;
	}
	state->luma_in = state->lines;
	state->luma_out = state->luma_in + 2 * (size_t)w;
	state->chroma_in = state->luma_out + 2 * (size_t)w;
	state->chroma_out = state->chroma_in + 4 * chroma_w;

	return 0;
}

/* noiseStripe[ lumaNum ] of the add noise synthesis process, section
 * 7.18.3.5: the grain blocks of one stripe, blended across their vertical
 * edges. */
static void build_stripe(struct av1_grain_state *state,
			 const struct av1_grain_params *p,
			 int16_t *const stripe[3], unsigned int luma_num,
			 unsigned int blocks, unsigned int planes,
			 int grain_min, int grain_max)
{
	state->random = p->grain_seed;
	state->random ^= ((luma_num * 37 + 178) & 255) << 8;
	state->random ^= ((luma_num * 173 + 105) & 255);

	for (unsigned int block = 0; block < blocks; block++) {
		unsigned int x = block * 16;
		unsigned int rand = get_random_number(state, 8);
		unsigned int offset_x = rand >> 4;
		unsigned int offset_y = rand & 15;

		for (unsigned int plane = 0; plane < planes; plane++) {
			unsigned int psx = plane ? p->subsampling_x : 0;
			unsigned int psy = plane ? p->subsampling_y : 0;
			unsigned int pox = psx ? 6 + offset_x : 9 + offset_x * 2;
			unsigned int poy = psy ? 6 + offset_y : 9 + offset_y * 2;
			int16_t (*grain)[GRAIN_W] = plane == 0 ? state->luma_grain :
						    plane == 1 ? state->cb_grain :
								 state->cr_grain;
			size_t stride = state->stripe_stride[plane];
			int16_t *s = stripe[plane];

			for (unsigned int i = 0; i < (34u >> psy); i++) {
				for (unsigned int j = 0; j < (34u >> psx); j++) {
					int g = grain[poy + i][pox + j];

					if (psx == 0) {
						size_t at = i * stride + x * 2 + j;

						if (j < 2 && p->overlap_flag && x > 0) {
							int old = s[at];

							if (j == 0)
								g = old * 27 + g * 17;
							else
								g = old * 17 + g * 27;
							g = clip3(grain_min, grain_max, round2(g, 5));
						}
						s[at] = g;
					} else {
						size_t at = i * stride + x + j;

						if (j == 0 && p->overlap_flag && x > 0) {
							int old = s[at];

							g = old * 23 + g * 22;
							g = clip3(grain_min, grain_max, round2(g, 5));
						}
						s[at] = g;
					}
				}
			}
		}
	}
}

/* One row of noiseImage[ plane ]: row i of the current stripe, blended
 * with the previous stripe's overlap rows across their horizontal edge. */
static void noise_row(const struct av1_grain_state *state,
		      const struct av1_grain_params *p, unsigned int plane,
		      const int16_t *cur, const int16_t *prev, unsigned int i,
		      unsigned int width, int grain_min, int grain_max)
{
	unsigned int psy = plane ? p->subsampling_y : 0;
	size_t stride = state->stripe_stride[plane];
	const int16_t *row = cur + i * stride;
	int16_t *out = state->noise[plane];

	if (!prev || !p->overlap_flag || i >= (psy ? 1u : 2u)) {
		memcpy(out, row, width * sizeof(*out));
		return;
	}

	const int16_t *old = prev + (i + (psy ? 16 : 32)) * stride;

	for (unsigned int x = 0; x < width; x++) {
		int g;

		if (psy)
			g = old[x] * 23 + row[x] * 22;
		else if (i == 0)
			g = old[x] * 27 + row[x] * 17;
		else
			g = old[x] * 17 + row[x] * 27;
		out[x] = clip3(grain_min, grain_max, round2(g, 5));
	}
}

static inline int load(const uint8_t *row, size_t x, bool p010)
{
	if (p010)
		return ((const uint16_t *)row)[x] >> 6;
	return row[x];
}

static inline void store(uint8_t *row, size_t x, int v, bool p010)
{
	if (p010)
		((uint16_t *)row)[x] = (uint16_t)(v << 6);
	else
		row[x] = (uint8_t)v;
}

struct blend {
	unsigned int bit_depth;
	unsigned int scaling_shift;
	int min_value, max_luma, max_chroma;
};

/* The last step of section 7.18.3.5 for one luma row. */
static inline __attribute__((always_inline)) void
blend_luma_row(const struct av1_grain_state *state,
	       const struct av1_grain_params *p, const struct blend *b,
	       const uint8_t *src, uint8_t *dst, unsigned int w, bool p010)
{
	const int16_t *noise = state->noise[0];
	const int16_t *scale = state->scale[0];

	if (p->num_y_points == 0) {
		memcpy(dst, src, (size_t)w << p010);
		return;
	}

	for (unsigned int x = 0; x < w; x++) {
		int orig = load(src, x, p010);
		int n = round2(scale[orig] * noise[x], b->scaling_shift);

		store(dst, x, clip3(b->min_value, b->max_luma, orig + n), p010);
	}
}

/* The same for one row of the interleaved chroma, from the luma row it
 * sits on as decoded (without grain). */
static inline __attribute__((always_inline)) void
blend_chroma_row(const struct av1_grain_state *state,
		 const struct av1_grain_params *p, const struct blend *b,
		 const uint8_t *luma, const uint8_t *src, uint8_t *dst,
		 unsigned int w, bool p010)
{
	unsigned int subx = p->subsampling_x;
	unsigned int chroma_w = (w + subx) >> subx;
	bool do_cb = p->num_cb_points > 0 || p->chroma_scaling_from_luma;
	bool do_cr = p->num_cr_points > 0 || p->chroma_scaling_from_luma;
	int max_sample = (1 << b->bit_depth) - 1;
	int offset_scale = 1 << (b->bit_depth - 8);

	for (unsigned int x = 0; x < chroma_w; x++) {
		unsigned int luma_x = x << subx;
		unsigned int luma_next_x = luma_x + 1 < w ? luma_x + 1 : w - 1;
		int average_luma;
		int u = load(src, 2 * x, p010);
		int v = load(src, 2 * x + 1, p010);

		if (subx)
			average_luma = round2(load(luma, luma_x, p010) +
					      load(luma, luma_next_x, p010), 1);
		else
			average_luma = load(luma, luma_x, p010);

		if (do_cb) {
			int merged, n;

			if (p->chroma_scaling_from_luma) {
				merged = average_luma;
			} else {
				int combined = average_luma * (p->cb_luma_mult - 128) +
					       u * (p->cb_mult - 128);

				merged = clip3(0, max_sample, (combined >> 6) +
					       (p->cb_offset - 256) * offset_scale);
			}
			n = round2(state->scale[1][merged] * state->noise[1][x],
				   b->scaling_shift);
			u = clip3(b->min_value, b->max_chroma, u + n);
		}

		if (do_cr) {
			int merged, n;

			if (p->chroma_scaling_from_luma) {
				merged = average_luma;
			} else {
				int combined = average_luma * (p->cr_luma_mult - 128) +
					       v * (p->cr_mult - 128);

				merged = clip3(0, max_sample, (combined >> 6) +
					       (p->cr_offset - 256) * offset_scale);
			}
			n = round2(state->scale[2][merged] * state->noise[2][x],
				   b->scaling_shift);
			v = clip3(b->min_value, b->max_chroma, v + n);
		}

		store(dst, 2 * x, u, p010);
		store(dst, 2 * x + 1, v, p010);
	}
}

/*
 * The add noise synthesis process, section 7.18.3.5, stripe by stripe, for
 * 4:2:0 (av1_grain_supported()): each chroma row with the luma row it sits
 * on, whose source samples it reads.
 */
static void add_noise(struct av1_grain_state *state,
		      const struct av1_grain_params *p,
		      const struct av1_grain_image *src,
		      const struct av1_grain_image *dst,
		      unsigned int w, unsigned int h, unsigned int blocks,
		      unsigned int planes, int grain_min, int grain_max)
{
	unsigned int chroma_w = (w + 1) >> 1;
	unsigned int stripes = ((h + 1) / 2 + 15) / 16;
	bool p010 = p->bit_depth > 8;
	size_t luma_bytes = (size_t)w << p010;
	size_t chroma_bytes = ((size_t)chroma_w * 2) << p010;
	struct blend b = {
		.bit_depth = p->bit_depth,
		.scaling_shift = p->grain_scaling_minus_8 + 8,
	};

	if (p->clip_to_restricted_range) {
		b.min_value = 16 << (p->bit_depth - 8);
		b.max_luma = 235 << (p->bit_depth - 8);
		b.max_chroma = p->mc_identity ? b.max_luma :
						240 << (p->bit_depth - 8);
	} else {
		b.min_value = 0;
		b.max_luma = (256 << (p->bit_depth - 8)) - 1;
		b.max_chroma = b.max_luma;
	}

	for (unsigned int s = 0; s < stripes; s++) {
		int16_t *const *cur = state->stripe[s & 1];
		int16_t *const *prev = s ? state->stripe[(s - 1) & 1] : NULL;

		build_stripe(state, p, state->stripe[s & 1], s, blocks, planes,
			     grain_min, grain_max);

		for (unsigned int i = 0; i < 32 && 32 * s + i < h; i++) {
			unsigned int y = 32 * s + i;

			memcpy(state->luma_in, src->luma + y * src->luma_pitch,
			       luma_bytes);

			/* Chroma row y / 2 sits on luma row y. */
			if (!(i & 1)) {
				const uint8_t *in = src->chroma + (y / 2) * src->chroma_pitch;
				uint8_t *out = dst->chroma + (y / 2) * dst->chroma_pitch;

				/* With one plane (mono_chrome) the chroma
				 * stays as decoded. */
				if (planes == 1) {
					memcpy(out, in, chroma_bytes);
				} else {
					memcpy(state->chroma_in, in, chroma_bytes);
					for (unsigned int plane = 1; plane < 3; plane++)
						noise_row(state, p, plane, cur[plane],
							  prev ? prev[plane] : NULL,
							  i / 2, chroma_w, grain_min,
							  grain_max);
					if (p010)
						blend_chroma_row(state, p, &b, state->luma_in,
								 state->chroma_in,
								 state->chroma_out, w, true);
					else
						blend_chroma_row(state, p, &b, state->luma_in,
								 state->chroma_in,
								 state->chroma_out, w, false);
					memcpy(out, state->chroma_out, chroma_bytes);
				}
			}

			noise_row(state, p, 0, cur[0], prev ? prev[0] : NULL, i, w,
				  grain_min, grain_max);
			if (p010)
				blend_luma_row(state, p, &b, state->luma_in,
					       state->luma_out, w, true);
			else
				blend_luma_row(state, p, &b, state->luma_in,
					       state->luma_out, w, false);
			memcpy(dst->luma + y * dst->luma_pitch, state->luma_out,
			       luma_bytes);
		}
	}
}

int av1_grain_apply(struct av1_grain_state *state,
		    const struct av1_grain_params *p,
		    const struct av1_grain_image *src,
		    const struct av1_grain_image *dst,
		    unsigned int w, unsigned int h)
{
	unsigned int planes = p->mono_chrome ? 1 : 3;
	unsigned int blocks = ((w + 1) / 2 + 15) / 16;
	int grain_center, grain_min, grain_max;

	if (!w || !h || !av1_grain_supported(p))
		return -1;

	if (alloc_stripes(state, p, w, blocks, planes) < 0)
		return -1;

	/* Section 7.18.3.1, steps 1 to 6. */
	grain_center = 128 << (p->bit_depth - 8);
	grain_min = -grain_center;
	grain_max = (256 << (p->bit_depth - 8)) - 1 - grain_center;

	generate_grain(state, p, grain_min, grain_max);
	init_scaling(state, p, planes);

	/* Step 7. */
	add_noise(state, p, src, dst, w, h, blocks, planes, grain_min,
		  grain_max);

	return 0;
}
