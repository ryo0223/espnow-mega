
# Consider dependencies only in project.
set(CMAKE_DEPENDS_IN_PROJECT_ONLY OFF)

# The set of languages for which implicit dependencies are needed:
set(CMAKE_DEPENDS_LANGUAGES
  "ASM"
  )
# The set of files for implicit dependencies of each language:
set(CMAKE_DEPENDS_CHECK_ASM
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/port/xtensa/core_dump_stack_switch.S" "/home/ryo/.t3/projects/project-like-rpinow/espnow-live-video/build/esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/port/xtensa/core_dump_stack_switch.S.obj"
  )
set(CMAKE_ASM_COMPILER_ID "GNU")

# Preprocessor definitions for this target.
set(CMAKE_TARGET_DEFINITIONS_ASM
  "ESP_PLATFORM"
  "IDF_VER=\"v5.4.5\""
  "MBEDTLS_CONFIG_FILE=\"mbedtls/esp_config.h\""
  "SOC_MMU_PAGE_SIZE=CONFIG_MMU_PAGE_SIZE"
  "SOC_XTAL_FREQ_MHZ=CONFIG_XTAL_FREQ"
  "_GLIBCXX_HAVE_POSIX_SEMAPHORE"
  "_GLIBCXX_USE_POSIX_SEMAPHORE"
  "_GNU_SOURCE"
  "_POSIX_READER_WRITER_LOCKS"
  )

# The include file search paths:
set(CMAKE_ASM_TARGET_INCLUDE_PATH
  "config"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/include"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/include/port/xtensa"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/include_core_dump"
  "/home/ryo/esp/esp-idf-v5.4/components/newlib/platform_include"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/config/include"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/config/include/freertos"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/config/xtensa/include"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/FreeRTOS-Kernel/include"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/FreeRTOS-Kernel/portable/xtensa/include"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/FreeRTOS-Kernel/portable/xtensa/include/freertos"
  "/home/ryo/esp/esp-idf-v5.4/components/freertos/esp_additions/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/include/soc"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/include/soc/esp32s3"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/dma/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/ldo/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/debug_probe/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/port/esp32s3/."
  "/home/ryo/esp/esp-idf-v5.4/components/esp_hw_support/port/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/heap/include"
  "/home/ryo/esp/esp-idf-v5.4/components/heap/tlsf"
  "/home/ryo/esp/esp-idf-v5.4/components/log/include"
  "/home/ryo/esp/esp-idf-v5.4/components/soc/include"
  "/home/ryo/esp/esp-idf-v5.4/components/soc/esp32s3"
  "/home/ryo/esp/esp-idf-v5.4/components/soc/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/soc/esp32s3/register"
  "/home/ryo/esp/esp-idf-v5.4/components/hal/platform_port/include"
  "/home/ryo/esp/esp-idf-v5.4/components/hal/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/hal/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_rom/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_rom/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_rom/esp32s3/include/esp32s3"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_rom/esp32s3"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_common/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_system/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_system/port/soc"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_system/port/include/private"
  "/home/ryo/esp/esp-idf-v5.4/components/xtensa/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/xtensa/include"
  "/home/ryo/esp/esp-idf-v5.4/components/xtensa/deprecated_include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/include/apps"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/include/apps/sntp"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/lwip/src/include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/port/include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/port/freertos/include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/port/esp32xx/include"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/port/esp32xx/include/arch"
  "/home/ryo/esp/esp-idf-v5.4/components/lwip/port/esp32xx/include/sys"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_partition/include"
  "/home/ryo/esp/esp-idf-v5.4/components/spi_flash/include"
  "/home/ryo/esp/esp-idf-v5.4/components/bootloader_support/include"
  "/home/ryo/esp/esp-idf-v5.4/components/bootloader_support/bootloader_flash/include"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/port/include"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/mbedtls/include"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/mbedtls/library"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/esp_crt_bundle/include"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/mbedtls/3rdparty/everest/include"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/mbedtls/3rdparty/p256-m"
  "/home/ryo/esp/esp-idf-v5.4/components/mbedtls/mbedtls/3rdparty/p256-m/p256-m"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_gpio/include"
  "/home/ryo/esp/esp-idf-v5.4/components/driver/deprecated"
  "/home/ryo/esp/esp-idf-v5.4/components/driver/i2c/include"
  "/home/ryo/esp/esp-idf-v5.4/components/driver/touch_sensor/include"
  "/home/ryo/esp/esp-idf-v5.4/components/driver/twai/include"
  "/home/ryo/esp/esp-idf-v5.4/components/driver/touch_sensor/esp32s3/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_pm/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_ringbuf/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_pcnt/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_gptimer/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_spi/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_mcpwm/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_ana_cmpr/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_i2s/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_sdmmc/include"
  "/home/ryo/esp/esp-idf-v5.4/components/sdmmc/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_sdspi/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_sdio/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_dac/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_rmt/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_tsens/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_sdm/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_i2c/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_uart/include"
  "/home/ryo/esp/esp-idf-v5.4/components/vfs/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_ledc/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_parlio/include"
  "/home/ryo/esp/esp-idf-v5.4/components/esp_driver_usb_serial_jtag/include"
  )

# The set of dependency files which are needed:
set(CMAKE_DEPENDS_DEPENDENCY_FILES
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_binary.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_binary.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_binary.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_common.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_common.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_common.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_crc.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_crc.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_crc.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_elf.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_elf.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_elf.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_flash.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_flash.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_flash.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_init.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_init.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_init.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_sha.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_sha.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_sha.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/core_dump_uart.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_uart.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/core_dump_uart.c.obj.d"
  "/home/ryo/esp/esp-idf-v5.4/components/espcoredump/src/port/xtensa/core_dump_port.c" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/port/xtensa/core_dump_port.c.obj" "gcc" "esp-idf/espcoredump/CMakeFiles/__idf_espcoredump.dir/src/port/xtensa/core_dump_port.c.obj.d"
  )

# Targets to which this target links which contain Fortran sources.
set(CMAKE_Fortran_TARGET_LINKED_INFO_FILES
  )

# Targets to which this target links which contain Fortran sources.
set(CMAKE_Fortran_TARGET_FORWARD_LINKED_INFO_FILES
  )

# Fortran module output directory.
set(CMAKE_Fortran_TARGET_MODULE_DIR "")
