#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build Step 0 SIMD/HW-crypto microbenchmark for both ESP32-S3 (240 MHz) and ESP32-C6 (160 MHz).
set -euo pipefail

IDF_EXPORT="${IDF_EXPORT:-/home/ryo/esp/esp-idf-v5.4/export.sh}"
if [[ ! -f "$IDF_EXPORT" ]]; then
  echo "ERROR: ESP-IDF export.sh not found at $IDF_EXPORT" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$IDF_EXPORT" >/dev/null 2>&1

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

build_target() {
  local target="$1"
  local bdir="build-${target}"
  local overlay="sdkconfig.defaults.${target}"
  echo "=== Building simd-step0-bench for ${target} (${bdir}) ==="
  rm -rf "$bdir" sdkconfig sdkconfig.old
  idf.py -B "$bdir" -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;${overlay}" set-target "$target"
  idf.py -B "$bdir" -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;${overlay}" build

  echo "--- Binary size (${target}) ---"
  ls -lh "${bdir}/simd-step0-bench.bin" "${bdir}/bootloader/bootloader.bin" "${bdir}/partition_table/partition-table.bin"
  echo "--- Key sdkconfig.h values (${target}) ---"
  grep -E "^#define CONFIG_(IDF_TARGET|ESP_DEFAULT_CPU_FREQ_MHZ|COMPILER_OPTIMIZATION_PERF|SPIRAM|MBEDTLS_HARDWARE_AES|MBEDTLS_HARDWARE_SHA|MBEDTLS_HARDWARE_GCM|MBEDTLS_GCM_C|MBEDTLS_CIPHER_MODE_CTR)" \
    "${bdir}/config/sdkconfig.h" || true
  echo ""
}

build_target esp32s3
build_target esp32c6
echo "=== Both ESP32-S3 and ESP32-C6 builds succeeded ==="
