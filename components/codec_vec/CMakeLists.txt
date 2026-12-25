set(CODEC_VEC_SRCS
    "src/codec_vec.c"
)

set(CODEC_VEC_DEFS "")
if(IDF_TARGET STREQUAL "esp32s3"
   AND EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/arch/esp32s3/codec_vec_s3.S")
    list(APPEND CODEC_VEC_SRCS "src/arch/esp32s3/codec_vec_s3.S")
    list(APPEND CODEC_VEC_DEFS "CODEC_VEC_USE_ESP32S3_PIE=1")
endif()

idf_component_register(
    SRCS ${CODEC_VEC_SRCS}
    INCLUDE_DIRS "include"
)

if(CODEC_VEC_DEFS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE ${CODEC_VEC_DEFS})
endif()
