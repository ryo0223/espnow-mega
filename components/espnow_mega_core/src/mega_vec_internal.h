// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stddef.h>
#include <stdint.h>

/*
 * Internal C-opt helpers shared with architecture-specific PIE wrappers
 * (ESP32-S3, future ESP32-P4) for short lengths (< 32 B), head alignment peel,
 * and tail bytes without duplicating precomputed GF(2^8) tables or adding
 * stack frames.
 */
void mega_vec_xor_acc_c(uint8_t *dst, const uint8_t *src, size_t len);
void mega_vec_gf256_mul_acc_c(uint8_t *dst, const uint8_t *src, uint8_t coeff, size_t len);
