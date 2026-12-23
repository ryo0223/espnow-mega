# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "../components")
# Trim unused leaf ESP-IDF components to speed up builds and keep image lean
set(EXCLUDE_COMPONENTS
    bt
    ieee802154
    openthread
    mqtt
    fatfs
    spiffs
    wear_levelling
    wifi_provisioning
    esp_https_server
    esp_https_ota
    esp_http_client
    esp_http_server
    esp_local_ctrl
    espcoredump
    unity
    cmock
    protobuf-c
    protocomm
    json
    esp_lcd
    esp_hid
    esp_eth
    ulp
    perfmon
    touch_element
)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(espnow-mega-unified)
