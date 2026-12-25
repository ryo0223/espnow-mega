// SPDX-License-Identifier: Apache-2.0
#include "codec_vec.h"

#include <string.h>

#if defined(CODEC_VEC_USE_ESP32S3_PIE)
void codec_vec_s3_scale_shift_s16(int16_t *dst, const int16_t *src, size_t n8,
                                  const void *params, int shift);
void codec_vec_s3_matmul8_s16(int16_t *dst, const int16_t *src,
                              const int16_t *mat, const void *consts, int shift);
#endif

#if defined(CODEC_VEC_USE_ESP32S3_PIE)
typedef struct __attribute__((aligned(16))) {
    int16_t mul[8];
    int16_t bias[8];
    int16_t max[8];
    int16_t min[8];
} codec_vec_ss_s16_params_t;

typedef struct __attribute__((aligned(16))) {
    int16_t bias[8];
    int16_t min[8];
    int16_t max[8];
} codec_vec_mm8_s16_consts_t;
#endif

static int16_t codec_vec_clamp_shift(int64_t acc, int shift,
                                     int16_t clamp_min, int16_t clamp_max) {
    int64_t v = acc >> shift;
    if (v < (int64_t)clamp_min) {
        v = (int64_t)clamp_min;
    } else if (v > (int64_t)clamp_max) {
        v = (int64_t)clamp_max;
    }
    return (int16_t)v;
}

static void codec_vec_scale_shift_c(int16_t *dst, const int16_t *src, size_t count,
                                    int16_t mul, int16_t bias, int shift,
                                    int16_t clamp_min, int16_t clamp_max) {
    for (size_t i = 0; i < count; i++) {
        int64_t acc = (int64_t)src[i] * (int64_t)mul + (int64_t)bias;
        dst[i] = codec_vec_clamp_shift(acc, shift, clamp_min, clamp_max);
    }
}

#if defined(CODEC_VEC_USE_ESP32S3_PIE)
static void codec_vec_scale_shift_fill_params(codec_vec_ss_s16_params_t *p,
                                              int16_t mul, int16_t bias,
                                              int16_t clamp_min, int16_t clamp_max) {
    for (size_t i = 0; i < 8; i++) {
        p->mul[i] = mul;
        p->bias[i] = bias;
        p->max[i] = clamp_max;
        p->min[i] = clamp_min;
    }
}
#endif

void codec_vec_scale_shift_s16(int16_t *dst, const int16_t *src, size_t count,
                               int16_t mul, int16_t bias, int shift,
                               int16_t clamp_min, int16_t clamp_max) {
    if (!dst || !src || count == 0U) {
        return;
    }
#if defined(CODEC_VEC_USE_ESP32S3_PIE)
    size_t n8 = count >> 3;
    if (n8 > 0U && ((((uintptr_t)dst | (uintptr_t)src) & 15U) == 0U)) {
        codec_vec_ss_s16_params_t params;
        codec_vec_scale_shift_fill_params(&params, mul, bias, clamp_min, clamp_max);
        codec_vec_s3_scale_shift_s16(dst, src, n8, &params, shift);
        size_t done = n8 << 3;
        dst += done;
        src += done;
        count -= done;
    }
#endif
    codec_vec_scale_shift_c(dst, src, count, mul, bias, shift, clamp_min, clamp_max);
}

#if defined(CODEC_VEC_USE_ESP32S3_PIE)
static void codec_vec_matmul8_fill_consts(codec_vec_mm8_s16_consts_t *c,
                                         int16_t bias, int16_t clamp_min,
                                         int16_t clamp_max) {
    for (size_t i = 0; i < 8; i++) {
        c->bias[i] = bias;
        c->min[i] = clamp_min;
        c->max[i] = clamp_max;
    }
}
#endif

static void codec_vec_matmul8_c(int16_t *dst, const int16_t *src, const int16_t *mat,
                                size_t nblocks, int shift, int16_t bias,
                                int16_t clamp_min, int16_t clamp_max) {
    for (size_t b = 0; b < nblocks; b++) {
        const int16_t *sb = src + b * 64U;
        int16_t *db = dst + b * 64U;
        for (size_t r = 0; r < 8U; r++) {
            for (size_t c = 0; c < 8U; c++) {
                int64_t acc = (int64_t)bias;
                for (size_t k = 0; k < 8U; k++) {
                    acc += (int64_t)mat[r * 8U + k] * (int64_t)sb[k * 8U + c];
                }
                db[r * 8U + c] = codec_vec_clamp_shift(acc, shift, clamp_min, clamp_max);
            }
        }
    }
}

void codec_vec_matmul8_s16(int16_t *dst, const int16_t *src, const int16_t *mat,
                           size_t nblocks, int shift, int16_t bias,
                           int16_t clamp_min, int16_t clamp_max) {
    if (!dst || !src || !mat || nblocks == 0U) {
        return;
    }
#if defined(CODEC_VEC_USE_ESP32S3_PIE)
    codec_vec_mm8_s16_consts_t consts;
    codec_vec_matmul8_fill_consts(&consts, bias, clamp_min, clamp_max);
    uintptr_t align = (uintptr_t)dst | (uintptr_t)src | (uintptr_t)mat |
                      (uintptr_t)&consts;
    if ((align & 15U) == 0U) {
        for (size_t b = 0; b < nblocks; b++) {
            codec_vec_s3_matmul8_s16(dst + b * 64U, src + b * 64U, mat,
                                     &consts, shift);
        }
        return;
    }
#endif
    codec_vec_matmul8_c(dst, src, mat, nblocks, shift, bias, clamp_min, clamp_max);
}
