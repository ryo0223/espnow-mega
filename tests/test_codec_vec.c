// SPDX-License-Identifier: Apache-2.0
#include "codec_vec.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t g_rng = 0x12345678U;

static uint32_t rng_next(void) {
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return x;
}

static int16_t rng_s16(void) {
    return (int16_t)(int32_t)(rng_next() & 0xFFFFU) - 32768;
}

static int16_t ref_clamp_shift(int64_t acc, int shift,
                               int16_t clamp_min, int16_t clamp_max) {
    int64_t v = acc >> shift;
    if (v < (int64_t)clamp_min) {
        v = (int64_t)clamp_min;
    } else if (v > (int64_t)clamp_max) {
        v = (int64_t)clamp_max;
    }
    return (int16_t)v;
}

static void ref_scale_shift(int16_t *dst, const int16_t *src, size_t count,
                            int16_t mul, int16_t bias, int shift,
                            int16_t clamp_min, int16_t clamp_max) {
    for (size_t i = 0; i < count; i++) {
        int64_t acc = (int64_t)src[i] * (int64_t)mul + (int64_t)bias;
        dst[i] = ref_clamp_shift(acc, shift, clamp_min, clamp_max);
    }
}

static void ref_matmul8(int16_t *dst, const int16_t *src, const int16_t *mat,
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
                db[r * 8U + c] = ref_clamp_shift(acc, shift, clamp_min, clamp_max);
            }
        }
    }
}

static int test_scale_shift(void) {
    static int16_t src_buf[2048 + 8];
    static int16_t dst_buf[2048 + 8];
    __attribute__((aligned(16))) static int16_t ref_buf[2048 + 8];

    const int16_t muls[] = {1, -1, 16, -123, 32767, -32768, 2048, 0};
    const int16_t biases[] = {0, 1, 32767, -32768, 16384, -16384};
    const int16_t clamps[][2] = {
        {-32768, 32767}, {-2048, 2047}, {0, 255}, {-16, 16}, {123, 123}
    };

    for (int a = 0; a < 4; a++) {
        int src_off = a;
        int dst_off = (a * 3) & 3;
        int16_t *src = src_buf + src_off;
        int16_t *dst = dst_buf + dst_off;

        for (size_t i = 0; i < 2048 + 8; i++) {
            src_buf[i] = rng_s16();
            dst_buf[i] = (int16_t)0x5A5A;
            ref_buf[i] = (int16_t)0x5A5A;
        }

        for (size_t mi = 0; mi < sizeof(muls) / sizeof(muls[0]); mi++) {
            for (size_t bi = 0; bi < sizeof(biases) / sizeof(biases[0]); bi++) {
                for (int sh = 0; sh <= 20; sh += 4) {
                    for (size_t ci = 0; ci < sizeof(clamps) / sizeof(clamps[0]); ci++) {
                        size_t counts[] = {1, 7, 8, 9, 63, 64, 65, 1000, 2048};
                        for (size_t ni = 0; ni < sizeof(counts) / sizeof(counts[0]); ni++) {
                            size_t count = counts[ni];
                            memset(dst, 0x5A, count * sizeof(int16_t));
                            memset(ref_buf, 0x5A, count * sizeof(int16_t));
                            ref_scale_shift(ref_buf, src, count, muls[mi], biases[bi],
                                            sh, clamps[ci][0], clamps[ci][1]);
                            codec_vec_scale_shift_s16(dst, src, count, muls[mi],
                                                      biases[bi], sh,
                                                      clamps[ci][0], clamps[ci][1]);
                            if (memcmp(dst, ref_buf, count * sizeof(int16_t)) != 0) {
                                printf("scale_shift mismatch mul=%d bias=%d sh=%d clamp=[%d,%d] count=%zu\n",
                                       muls[mi], biases[bi], sh,
                                       clamps[ci][0], clamps[ci][1], count);
                                return 1;
                            }
                        }
                    }
                }
            }
        }
    }
    return 0;
}

static int test_matmul8(void) {
    __attribute__((aligned(16))) static int16_t src_buf[3 * 64 + 16];
    __attribute__((aligned(16))) static int16_t dst_buf[3 * 64 + 16];
    __attribute__((aligned(16))) static int16_t ref_buf[3 * 64 + 16];
    __attribute__((aligned(16))) static int16_t mat_buf[64 + 4];

    const int16_t clamps[][2] = {
        {-32768, 32767}, {-4096, 4095}, {0, 255}, {-1, 1}
    };

    for (size_t blk_case = 0; blk_case < 4; blk_case++) {
        size_t nblocks = blk_case == 0 ? 0 : blk_case;
        int src_off = (int)(blk_case & 3);
        int dst_off = (int)((blk_case * 2) & 3);
        int mat_off = (int)((blk_case * 3) & 3);
        int16_t *src = src_buf + src_off;
        int16_t *dst = dst_buf + dst_off;
        int16_t *mat = mat_buf + mat_off;

        for (size_t i = 0; i < 3 * 64 + 16; i++) {
            src_buf[i] = rng_s16();
            dst_buf[i] = (int16_t)0x3C3C;
            ref_buf[i] = (int16_t)0x3C3C;
        }
        for (size_t i = 0; i < 64 + 4; i++) {
            mat_buf[i] = (int16_t)((int32_t)(rng_next() % 17U) - 8);
        }
        mat_buf[0] = 32767;
        mat_buf[1] = -32768;
        mat_buf[2] = 12345;

        for (int sh = 0; sh <= 16; sh += 4) {
            int16_t bias = (int16_t)(int32_t)(rng_next() % 8192U) - 4096;
            for (size_t ci = 0; ci < sizeof(clamps) / sizeof(clamps[0]); ci++) {
                size_t bytes = nblocks * 64U * sizeof(int16_t);
                memset(dst, 0x3C, bytes);
                memset(ref_buf, 0x3C, bytes);
                ref_matmul8(ref_buf, src, mat, nblocks, sh, bias,
                            clamps[ci][0], clamps[ci][1]);
                codec_vec_matmul8_s16(dst, src, mat, nblocks, sh, bias,
                                      clamps[ci][0], clamps[ci][1]);
                if (memcmp(dst, ref_buf, bytes) != 0) {
                    printf("matmul8 mismatch nblocks=%zu sh=%d bias=%d clamp=[%d,%d] offs=%d/%d/%d\n",
                           nblocks, sh, bias, clamps[ci][0], clamps[ci][1],
                           src_off, dst_off, mat_off);
                    return 1;
                }
            }
        }
    }
    return 0;
}

int main(void) {
    if (test_scale_shift()) {
        return 1;
    }
    if (test_matmul8()) {
        return 1;
    }
    puts("codec_vec host tests passed");
    return 0;
}
