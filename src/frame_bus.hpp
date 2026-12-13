#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

struct FrameSlot {
    uint8_t *data;
    size_t cap;
    size_t len;
    uint32_t seq;
    int64_t ts_us;
    uint16_t w;
    uint16_t h;
    uint8_t fmt;
    int refs;
};

enum : uint8_t { FRAME_FMT_JPEG = 1 };

bool bus_init();
bool bus_publish(const uint8_t *data, size_t len, uint16_t w, uint16_t h, int64_t ts_us);
FrameSlot *bus_acquire_latest(uint32_t after_seq);
void bus_release(FrameSlot *slot);
uint32_t bus_latest_seq();
SemaphoreHandle_t bus_stream_sem();
SemaphoreHandle_t bus_infer_sem();
