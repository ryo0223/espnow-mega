// SPDX-License-Identifier: Apache-2.0
#include <esp_now.h>
#include <WiFi.h>

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    char macStr[18];
    snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
             info->src_addr[0], info->src_addr[1], info->src_addr[2],
             info->src_addr[3], info->src_addr[4], info->src_addr[5]);

    Serial.printf("Recv from %s (%d bytes): %.*s\n", macStr, len, len, (const char *)data);

    // Echo back to sender
    if (!esp_now_is_peer_exist(info->src_addr)) {
        esp_now_peer_info_t peerInfo = {};
        memcpy(peerInfo.peer_addr, info->src_addr, 6);
        peerInfo.channel = 0;
        peerInfo.encrypt = false;
        esp_now_add_peer(&peerInfo);
    }
    esp_now_send(info->src_addr, data, len);
}

void setup() {
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        return;
    }

    esp_now_register_recv_cb(onDataRecv);
    Serial.print("ESP32 ready. MAC: ");
    Serial.println(WiFi.macAddress());
}

void loop() {
    delay(100);
}
