#include <cstring>

#include "app_config.hpp"
#include "camera_uvc.hpp"
#include "detector.hpp"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ethernet.hpp"
#include "frame_bus.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "metrics.hpp"
#include "profiler.hpp"
#include "ws_server.hpp"

static const char *TAG = "APP";

static double psram_bench()
{
    const size_t n = 2 * 1024 * 1024;
    const int iters = 8;
    uint8_t *a = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    uint8_t *b = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    if (!a || !b) {
        ESP_LOGW(TAG, "psram bench alloc failed");
        if (a) {
            heap_caps_free(a);
        }
        if (b) {
            heap_caps_free(b);
        }
        return 0.0;
    }
    memset(a, 0x5a, n);
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < iters; i++) {
        memcpy(b, a, n);
    }
    int64_t t1 = esp_timer_get_time();
    double mbps = (double)n * iters / ((t1 - t0) / 1e6) / 1e6;
    heap_caps_free(a);
    heap_caps_free(b);
    ESP_LOGI(TAG, "psram memcpy: %.1f MB/s", mbps);
    return mbps;
}

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    ESP_LOGI(TAG, "%s %s | chip rev v%d.%d | cores %d", cfg::FW_NAME, cfg::FW_VERSION, chip.revision / 100,
             chip.revision % 100, chip.cores);

    metrics_init();
    metrics_set_psram_bw(psram_bench());

    if (!bus_init()) {
        ESP_LOGE(TAG, "frame bus init failed");
        return;
    }
    if (!detector_init()) {
        ESP_LOGE(TAG, "detector init failed");
    }
    xTaskCreatePinnedToCore(detector_task, "detect", 8192, nullptr, cfg::PRIO_DETECT, nullptr, cfg::CORE_AI);

    if (!eth_start()) {
        ESP_LOGE(TAG, "ethernet init failed");
    }
    if (!ws_start()) {
        ESP_LOGE(TAG, "web server init failed");
    }
    if (!camera_start()) {
        ESP_LOGE(TAG, "camera init failed");
    }
    profiler_start();
    ESP_LOGI(TAG, "init done");
}
