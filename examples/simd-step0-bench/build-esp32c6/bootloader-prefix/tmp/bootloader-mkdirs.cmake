# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION ${CMAKE_VERSION}) # this file comes with cmake

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "/home/ryo/esp/esp-idf-v5.4/components/bootloader/subproject")
  file(MAKE_DIRECTORY "/home/ryo/esp/esp-idf-v5.4/components/bootloader/subproject")
endif()
file(MAKE_DIRECTORY
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader"
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix"
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/tmp"
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/src/bootloader-stamp"
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/src"
  "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/ryo/personal-ai/workspace/espnow-mega-simd/examples/simd-step0-bench/build-esp32c6/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
