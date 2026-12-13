#include "frame_bus.hpp"

#include <cstring>

#include "app_config.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "BUS";

static FrameSlot s_slots[cfg::BUS_SLOTS];
static SemaphoreHandle_t s_mtx;
static SemaphoreHandle_t s_stream_sem;
static SemaphoreHandle_t s_infer_sem;
static int s_current = -1;
static uint32_t s_seq = 0;

bool bus_init()
{
    s_mtx = xSemaphoreCreateMutex();
    s_stream_sem = xSemaphoreCreateBinary();
    s_infer_sem = xSemaphoreCreateBinary();
    if (!s_mtx || !s_stream_sem || !s_infer_sem) {
        ESP_LOGE(TAG, "sync alloc failed");
        return false;
    }
    for (int i = 0; i < cfg::BUS_SLOTS; i++) {
        s_slots[i].data = (uint8_t *)heap_caps_malloc(cfg::BUS_SLOT_BYTES, MALLOC_CAP_SPIRAM);
        if (!s_slots[i].data) {
            ESP_LOGE(TAG, "slot %d alloc failed", i);
            return false;
        }
        s_slots[i].cap = cfg::BUS_SLOT_BYTES;
        s_slots[i].len = 0;
        s_slots[i].seq = 0;
        s_slots[i].ts_us = 0;
        s_slots[i].w = 0;
        s_slots[i].h = 0;
        s_slots[i].fmt = FRAME_FMT_JPEG;
        s_slots[i].refs = 0;
    }
    ESP_LOGI(TAG, "ready: %d slots x %uKB in PSRAM", cfg::BUS_SLOTS, (unsigned)(cfg::BUS_SLOT_BYTES / 1024));
    return true;
}

bool bus_publish(const uint8_t *data, size_t len, uint16_t w, uint16_t h, int64_t ts_us)
{
    if (!data || len == 0 || len > cfg::BUS_SLOT_BYTES) {
        return false;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    int idx = -1;
    for (int i = 0; i < cfg::BUS_SLOTS; i++) {
        if (i != s_current && s_slots[i].refs == 0) {
            idx = i;
            break;
        }
    }
    if (idx < 0) {
        xSemaphoreGive(s_mtx);
        return false;
    }
    FrameSlot &slot = s_slots[idx];
    memcpy(slot.data, data, len);
    slot.len = len;
    slot.seq = ++s_seq;
    slot.ts_us = ts_us;
    slot.w = w;
    slot.h = h;
    s_current = idx;
    xSemaphoreGive(s_mtx);
    xSemaphoreGive(s_stream_sem);
    xSemaphoreGive(s_infer_sem);
    return true;
}

FrameSlot *bus_acquire_latest(uint32_t after_seq)
{
    FrameSlot *ret = nullptr;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_current >= 0 && s_slots[s_current].seq > after_seq) {
        s_slots[s_current].refs++;
        ret = &s_slots[s_current];
    }
    xSemaphoreGive(s_mtx);
    return ret;
}

void bus_release(FrameSlot *slot)
{
    if (!slot) {
        return;
    }
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (slot->refs > 0) {
        slot->refs--;
    }
    xSemaphoreGive(s_mtx);
}

uint32_t bus_latest_seq()
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    uint32_t v = s_current >= 0 ? s_slots[s_current].seq : 0;
    xSemaphoreGive(s_mtx);
    return v;
}

SemaphoreHandle_t bus_stream_sem()
{
    return s_stream_sem;
}

SemaphoreHandle_t bus_infer_sem()
{
    return s_infer_sem;
}
