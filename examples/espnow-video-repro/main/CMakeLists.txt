option(REPRO_PIE "Use ESP32-S3 PIE mega_vec backend for FEC repro" ON)

idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS ".")

if(IDF_TARGET STREQUAL "esp32s3")
    target_sources(${COMPONENT_LIB} PRIVATE
        "../../../components/espnow_mega_core/src/fec_rs2.c"
        "../../../components/espnow_mega_core/src/mega_vec_c.c")
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "../../../components/espnow_mega_core/include"
        "../../../components/espnow_mega_core/src"
        "../../../components/espnow_mega_core/src/arch/esp32s3")
    if(REPRO_PIE AND NOT CONFIG_REPRO_FEC_FORCE_C)
        target_sources(${COMPONENT_LIB} PRIVATE
            "../../../components/espnow_mega_core/src/arch/esp32s3/mega_vec_s3.c"
            "../../../components/espnow_mega_core/src/arch/esp32s3/mega_vec_s3.S")
        target_compile_definitions(${COMPONENT_LIB} PRIVATE MEGA_VEC_USE_ESP32S3_PIE=1)
    endif()
endif()
