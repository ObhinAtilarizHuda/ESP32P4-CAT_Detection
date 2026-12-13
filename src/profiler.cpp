#include "profiler.hpp"

#include "app_config.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "metrics.hpp"

static void profiler_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(cfg::STATS_INTERVAL_MS));
        metrics_report();
    }
}

void profiler_start()
{
    xTaskCreatePinnedToCore(profiler_task, "prof", 4096, nullptr, cfg::PRIO_PROFILER, nullptr, cfg::CORE_USB);
}
