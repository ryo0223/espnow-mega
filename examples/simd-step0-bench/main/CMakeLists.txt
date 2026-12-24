idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES espnow_mega_core mbedtls esp_rom
)
