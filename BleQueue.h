#pragma once
#include <Arduino.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

// Light BLE callback queue (NimBLE task -> loop)
struct BlePending {
    char addr[18];
    char name[40];
    char serviceUUIDs[72];
    char mfgHex[44];
    int8_t rssi;
    uint16_t mfgId;
    bool hasFastPair;
    uint32_t fastPairModelId;
};

static const int BLE_QUEUE_SIZE = 96;  // SoftAP: Continuity floods — a bit more room for wearables
static BlePending bleQueue[BLE_QUEUE_SIZE];
static volatile uint8_t bleQHead = 0;
static volatile uint8_t bleQTail = 0;
static portMUX_TYPE bleQMux = portMUX_INITIALIZER_UNLOCKED;

// Higher = keep when queue is full (wearables / named / non-Continuity mfg)
static inline int blePendingPriority(const BlePending& it) {
    int p = 0;
    if (it.name[0]) p += 8;
    if (it.hasFastPair) p += 6;
    if (it.serviceUUIDs[0]) p += 3;
    if (it.mfgId != 0 && it.mfgId != 0x004C) p += 5;  // not Apple Continuity spam
    if (it.mfgId == 0x038F || it.mfgId == 0x0310 || it.mfgId == 0x0087 ||
        it.mfgId == 0x006B || it.mfgId == 0x009F || it.mfgId == 0x00D0 ||
        it.mfgId == 0x009E || it.mfgId == 0x0131) p += 10;  // known wearables/tags
    if (it.mfgId == 0x004C && strncmp(it.mfgHex, "4C0012", 6) == 0) p += 12;  // Find My / AirTag
    else if (it.mfgId == 0x004C && !it.name[0]) p -= 2;  // Continuity anonymous — drop first
    return p;
}

static inline bool bleQueuePush(const BlePending& item) {
    portENTER_CRITICAL(&bleQMux);
    uint8_t next = (uint8_t)((bleQHead + 1) % BLE_QUEUE_SIZE);
    if (next == bleQTail) {
        // Full: replace lowest-priority buffered ad if this one is richer (wearable etc.)
        const int incom = blePendingPriority(item);
        int worstPri = 1000;
        int worstIdx = -1;
        for (uint8_t i = bleQTail; i != bleQHead; i = (uint8_t)((i + 1) % BLE_QUEUE_SIZE)) {
            int pr = blePendingPriority(bleQueue[i]);
            if (pr < worstPri) {
                worstPri = pr;
                worstIdx = (int)i;
            }
        }
        if (worstIdx >= 0 && incom > worstPri) {
            bleQueue[(uint8_t)worstIdx] = item;
            portEXIT_CRITICAL(&bleQMux);
            return true;
        }
        portEXIT_CRITICAL(&bleQMux);
        return false;
    }
    bleQueue[bleQHead] = item;
    bleQHead = next;
    portEXIT_CRITICAL(&bleQMux);
    return true;
}

static inline bool bleQueuePop(BlePending& out) {
    portENTER_CRITICAL(&bleQMux);
    if (bleQTail == bleQHead) {
        portEXIT_CRITICAL(&bleQMux);
        return false;
    }
    out = bleQueue[bleQTail];
    bleQTail = (uint8_t)((bleQTail + 1) % BLE_QUEUE_SIZE);
    portEXIT_CRITICAL(&bleQMux);
    return true;
}
