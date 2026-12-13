#pragma once

#include <cstdint>

#include "app_config.hpp"

struct DetectionBox {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
    uint16_t score_milli;
};

struct DetSnapshot {
    DetectionBox dets[cfg::MAX_DETS];
    int count;
    uint32_t frame_seq;
    int64_t result_us;
    uint32_t infer_us;
    float model_ms;
    int src_w;
    int src_h;
    bool valid;
};

bool detector_init();
void detector_task(void *arg);
void detector_snapshot(DetSnapshot *out);
void detector_invalidate();
