#include "metrics.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "app_config.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "STAT";

enum {
    ST_USBCOPY = 0,
    ST_DECODE,
    ST_PPA,
    ST_PRE,
    ST_MODEL,
    ST_POST,
    ST_INFER,
    ST_LAT,
    ST_TX,
    ST_N,
};

static const char *kStageName[ST_N] = {"usbcopy", "decode", "ppa", "pre", "model", "post", "infer", "lat", "tx"};

struct Win {
    double sum;
    uint32_t n;
    float last;
    float mn;
    float mx;
};

struct Snap {
    float avg[ST_N];
    float mn[ST_N];
    float mx[ST_N];
    float last[ST_N];
    float fps_cam;
    float fps_infer;
    float fps_ws;
    float ws_mbps;
    float cpu0;
    float cpu1;
};

static Win s_win[ST_N];
static Snap s_snap;
static SemaphoreHandle_t s_mtx;
static std::atomic<uint32_t> s_cam_frames{0};
static std::atomic<uint32_t> s_infer_frames{0};
static std::atomic<uint32_t> s_ws_frames{0};
static std::atomic<uint32_t> s_ws_bytes{0};
static std::atomic<uint32_t> s_ws_clients{0};
static std::atomic<uint32_t> s_ws_errors{0};
static std::atomic<uint32_t> s_bus_drops{0};
static std::atomic<uint32_t> s_ws_skip{0};
static std::atomic<uint32_t> s_infer_skip{0};
static std::atomic<int> s_det_count{0};
static std::atomic<int> s_det_score{0};
static std::atomic<int> s_det_age{-1};
static std::atomic<int> s_usb_speed{-1};
static std::atomic<int> s_cam_w{0};
static std::atomic<int> s_cam_h{0};
static char s_cam_fmt[16] = "none";
static char s_eth_speed[16] = "-";
static char s_eth_duplex[8] = "-";
static char s_eth_ip[16] = "-";
static bool s_eth_link = false;
static double s_psram_bw = 0.0;
static int s_model_in_w = cfg::MODEL_W;
static int s_model_in_h = cfg::MODEL_H;
static int s_model_cw = cfg::MODEL_W;
static int s_model_ch = cfg::MODEL_H;
static bool s_model_ppa = false;
static char s_tasks_core0[256] = "-";
static char s_tasks_core1[256] = "-";
static int64_t s_prev_report_us = 0;
static uint32_t s_prev_cam = 0;
static uint32_t s_prev_infer = 0;
static uint32_t s_prev_ws = 0;
static uint32_t s_prev_ws_bytes = 0;
static uint32_t s_prev_idle0 = 0;
static uint32_t s_prev_idle1 = 0;

static void win_add(int idx, float v)
{
    Win &w = s_win[idx];
    w.sum += v;
    w.n++;
    w.last = v;
    if (v < w.mn) {
        w.mn = v;
    }
    if (v > w.mx) {
        w.mx = v;
    }
}

static float win_avg(int idx)
{
    return s_win[idx].n ? (float)(s_win[idx].sum / s_win[idx].n) : 0.0f;
}

static void win_reset(int idx)
{
    s_win[idx].sum = 0.0;
    s_win[idx].n = 0;
    s_win[idx].mn = 1e9f;
    s_win[idx].mx = 0.0f;
}

static void snap_read(char *cam_fmt, size_t cam_fmt_n, char *eth_speed, size_t eth_speed_n, char *eth_duplex,
                      size_t eth_duplex_n, char *eth_ip, size_t eth_ip_n, bool *eth_link, double *psram_bw, Snap *out)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    memcpy(out, &s_snap, sizeof(Snap));
    strncpy(cam_fmt, s_cam_fmt, cam_fmt_n - 1);
    cam_fmt[cam_fmt_n - 1] = 0;
    strncpy(eth_speed, s_eth_speed, eth_speed_n - 1);
    eth_speed[eth_speed_n - 1] = 0;
    strncpy(eth_duplex, s_eth_duplex, eth_duplex_n - 1);
    eth_duplex[eth_duplex_n - 1] = 0;
    strncpy(eth_ip, s_eth_ip, eth_ip_n - 1);
    eth_ip[eth_ip_n - 1] = 0;
    *eth_link = s_eth_link;
    *psram_bw = s_psram_bw;
    xSemaphoreGive(s_mtx);
}

void metrics_init()
{
    s_mtx = xSemaphoreCreateMutex();
    for (int i = 0; i < ST_N; i++) {
        win_reset(i);
    }
    memset(&s_snap, 0, sizeof(s_snap));
    s_prev_report_us = esp_timer_get_time();
}

void metrics_cam_frame(uint16_t w, uint16_t h)
{
    s_cam_frames.fetch_add(1, std::memory_order_relaxed);
    s_cam_w.store(w);
    s_cam_h.store(h);
}

void metrics_usb_copy(float ms)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    win_add(ST_USBCOPY, ms);
    xSemaphoreGive(s_mtx);
}

void metrics_infer_frame(float decode_ms, float ppa_ms, float pre_ms, float model_ms, float post_ms, float total_ms,
                         float latency_ms)
{
    s_infer_frames.fetch_add(1, std::memory_order_relaxed);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    win_add(ST_DECODE, decode_ms);
    win_add(ST_PPA, ppa_ms);
    win_add(ST_PRE, pre_ms);
    win_add(ST_MODEL, model_ms);
    win_add(ST_POST, post_ms);
    win_add(ST_INFER, total_ms);
    win_add(ST_LAT, latency_ms);
    xSemaphoreGive(s_mtx);
}

void metrics_ws_sent(size_t bytes, float tx_ms)
{
    s_ws_frames.fetch_add(1, std::memory_order_relaxed);
    s_ws_bytes.fetch_add((uint32_t)bytes, std::memory_order_relaxed);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    win_add(ST_TX, tx_ms);
    xSemaphoreGive(s_mtx);
}

void metrics_ws_error()
{
    s_ws_errors.fetch_add(1, std::memory_order_relaxed);
}

void metrics_bus_drop()
{
    s_bus_drops.fetch_add(1, std::memory_order_relaxed);
}

void metrics_ws_skip(uint32_t n)
{
    s_ws_skip.fetch_add(n, std::memory_order_relaxed);
}

void metrics_infer_skip(uint32_t n)
{
    s_infer_skip.fetch_add(n, std::memory_order_relaxed);
}

void metrics_set_det(int count, int score_milli, int age_ms)
{
    s_det_count.store(count);
    s_det_score.store(score_milli);
    s_det_age.store(age_ms);
}

void metrics_set_usb_speed(int speed)
{
    s_usb_speed.store(speed);
}

void metrics_set_clients(int n)
{
    s_ws_clients.store(n);
}

void metrics_set_cam_info(int w, int h, const char *fmt)
{
    s_cam_w.store(w);
    s_cam_h.store(h);
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    strncpy(s_cam_fmt, fmt, sizeof(s_cam_fmt) - 1);
    s_cam_fmt[sizeof(s_cam_fmt) - 1] = 0;
    xSemaphoreGive(s_mtx);
}

void metrics_set_eth(bool link, const char *speed, const char *duplex)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_eth_link = link;
    strncpy(s_eth_speed, speed, sizeof(s_eth_speed) - 1);
    s_eth_speed[sizeof(s_eth_speed) - 1] = 0;
    strncpy(s_eth_duplex, duplex, sizeof(s_eth_duplex) - 1);
    s_eth_duplex[sizeof(s_eth_duplex) - 1] = 0;
    xSemaphoreGive(s_mtx);
}

void metrics_set_eth_ip(const char *ip)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    strncpy(s_eth_ip, ip, sizeof(s_eth_ip) - 1);
    s_eth_ip[sizeof(s_eth_ip) - 1] = 0;
    xSemaphoreGive(s_mtx);
}

void metrics_set_psram_bw(double mbps)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_psram_bw = mbps;
    xSemaphoreGive(s_mtx);
}

void metrics_set_model_input(int w, int h, int content_w, int content_h, bool ppa)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_model_in_w = w;
    s_model_in_h = h;
    s_model_cw = content_w;
    s_model_ch = content_h;
    s_model_ppa = ppa;
    xSemaphoreGive(s_mtx);
}

uint32_t metrics_cam_frames()
{
    return s_cam_frames.load();
}

uint32_t metrics_infer_frames()
{
    return s_infer_frames.load();
}

uint32_t metrics_ws_frames()
{
    return s_ws_frames.load();
}

uint32_t metrics_bus_drops()
{
    return s_bus_drops.load();
}

int metrics_usb_speed()
{
    return s_usb_speed.load();
}

double metrics_psram_bw()
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    double v = s_psram_bw;
    xSemaphoreGive(s_mtx);
    return v;
}

static const char *usb_speed_name(int speed)
{
    switch (speed) {
    case 2:
        return "HIGH";
    case 1:
        return "FULL";
    case 0:
        return "LOW";
    default:
        return "?";
    }
}

static void append_task_name(char *dst, size_t cap, const char *name)
{
    size_t cur = strlen(dst);
    if (cur + 2 >= cap) {
        return;
    }
    if (cur > 0) {
        snprintf(dst + cur, cap - cur, ", %s", name);
    } else {
        snprintf(dst, cap, "%s", name);
    }
}

static void collect_core_tasks(char *c0, size_t c0_n, char *c1, size_t c1_n)
{
    c0[0] = 0;
    c1[0] = 0;
    TaskStatus_t st[32];
    UBaseType_t n = uxTaskGetSystemState(st, sizeof(st) / sizeof(st[0]), nullptr);
    for (UBaseType_t i = 0; i < n; i++) {
        const char *name = st[i].pcTaskName;
        if (!name || strncmp(name, "IDLE", 4) == 0 || strncmp(name, "ipc", 3) == 0) {
            continue;
        }
        BaseType_t core = xTaskGetCoreID(st[i].xHandle);
        if (core == 0) {
            append_task_name(c0, c0_n, name);
        } else if (core == 1) {
            append_task_name(c1, c1_n, name);
        } else {
            char buf[24];
            snprintf(buf, sizeof(buf), "%s*", name);
            append_task_name(c0, c0_n, buf);
        }
    }
    if (!c0[0]) {
        snprintf(c0, c0_n, "-");
    }
    if (!c1[0]) {
        snprintf(c1, c1_n, "-");
    }
}

void metrics_report()
{
    int64_t now = esp_timer_get_time();
    int64_t dt_us = now - s_prev_report_us;
    if (dt_us <= 0) {
        return;
    }
    double dt = dt_us / 1e6;
    uint32_t cam = s_cam_frames.load();
    uint32_t inf = s_infer_frames.load();
    uint32_t ws = s_ws_frames.load();
    uint32_t wsb = s_ws_bytes.load();

    float fps_cam = (float)((cam - s_prev_cam) / dt);
    float fps_inf = (float)((inf - s_prev_infer) / dt);
    float fps_ws = (float)((ws - s_prev_ws) / dt);
    float ws_mbps = (float)((wsb - s_prev_ws_bytes) / dt / 1e6);

    float cpu0 = 0.0f;
    float cpu1 = 0.0f;
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    uint32_t idle0 = (uint32_t)ulTaskGetIdleRunTimeCounterForCore(0);
    uint32_t idle1 = (uint32_t)ulTaskGetIdleRunTimeCounterForCore(1);
    if (s_prev_report_us != 0) {
        double busy0 = 1.0 - ((double)(idle0 - s_prev_idle0) / dt_us);
        double busy1 = 1.0 - ((double)(idle1 - s_prev_idle1) / dt_us);
        cpu0 = (float)(busy0 * 100.0);
        cpu1 = (float)(busy1 * 100.0);
        if (cpu0 < 0) {
            cpu0 = 0;
        }
        if (cpu1 < 0) {
            cpu1 = 0;
        }
        if (cpu0 > 100) {
            cpu0 = 100;
        }
        if (cpu1 > 100) {
            cpu1 = 100;
        }
    }
    s_prev_idle0 = idle0;
    s_prev_idle1 = idle1;
#endif

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    collect_core_tasks(s_tasks_core0, sizeof(s_tasks_core0), s_tasks_core1, sizeof(s_tasks_core1));
    for (int i = 0; i < ST_N; i++) {
        s_snap.avg[i] = win_avg(i);
        s_snap.mn[i] = s_win[i].n ? s_win[i].mn : 0.0f;
        s_snap.mx[i] = s_win[i].n ? s_win[i].mx : 0.0f;
        s_snap.last[i] = s_win[i].last;
        win_reset(i);
    }
    s_snap.fps_cam = fps_cam;
    s_snap.fps_infer = fps_inf;
    s_snap.fps_ws = fps_ws;
    s_snap.ws_mbps = ws_mbps;
    s_snap.cpu0 = cpu0;
    s_snap.cpu1 = cpu1;
    Snap snap = s_snap;
    char cam_fmt[16];
    char eth_speed[16];
    char eth_duplex[8];
    char eth_ip[16];
    bool eth_link;
    double psram_bw;
    strncpy(cam_fmt, s_cam_fmt, sizeof(cam_fmt) - 1);
    cam_fmt[sizeof(cam_fmt) - 1] = 0;
    strncpy(eth_speed, s_eth_speed, sizeof(eth_speed) - 1);
    eth_speed[sizeof(eth_speed) - 1] = 0;
    strncpy(eth_duplex, s_eth_duplex, sizeof(eth_duplex) - 1);
    eth_duplex[sizeof(eth_duplex) - 1] = 0;
    strncpy(eth_ip, s_eth_ip, sizeof(eth_ip) - 1);
    eth_ip[sizeof(eth_ip) - 1] = 0;
    eth_link = s_eth_link;
    psram_bw = s_psram_bw;
    xSemaphoreGive(s_mtx);

    uint32_t sram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t sram_min = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t psram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    uint32_t psram_total = (uint32_t)heap_caps_get_total_size(MALLOC_CAP_SPIRAM);

    ESP_LOGI(TAG, "cam %dx%d %s | usb %s | eth %s %s-%s ip %s | fps cam %.1f infer %.1f ws %.1f | clients %u",
             s_cam_w.load(), s_cam_h.load(), cam_fmt, usb_speed_name(s_usb_speed.load()), eth_link ? "up" : "down",
             eth_speed, eth_duplex, eth_ip, fps_cam, fps_inf, fps_ws, s_ws_clients.load());

    ESP_LOGI(TAG, "ms avg: usbcopy %.2f decode %.2f ppa %.2f pre %.2f model %.2f post %.2f | infer %.2f tx %.2f lat %.2f",
             snap.avg[ST_USBCOPY], snap.avg[ST_DECODE], snap.avg[ST_PPA], snap.avg[ST_PRE], snap.avg[ST_MODEL],
             snap.avg[ST_POST], snap.avg[ST_INFER], snap.avg[ST_TX], snap.avg[ST_LAT]);

    ESP_LOGI(TAG, "model min/avg/max %.1f/%.1f/%.1f ms | infer min/max %.1f/%.1f ms | latency min/max %.1f/%.1f ms",
             snap.mn[ST_MODEL], snap.avg[ST_MODEL], snap.mx[ST_MODEL], snap.mn[ST_INFER], snap.mx[ST_INFER],
             snap.mn[ST_LAT], snap.mx[ST_LAT]);

    ESP_LOGI(TAG, "mem: sram free %uK min %uK | psram free %uK/%uK | psram bw %.1f MB/s", sram_free / 1024,
             sram_min / 1024, psram_free / 1024, psram_total / 1024, psram_bw);

    ESP_LOGI(TAG, "cpu core0 %.1f%% core1 %.1f%% | ws %.2f MB/s | drops bus %u ws_skip %u infer_skip %u errors %u | det %d score %.2f age %dms",
             cpu0, cpu1, ws_mbps, s_bus_drops.load(), s_ws_skip.load(), s_infer_skip.load(), s_ws_errors.load(),
             s_det_count.load(), s_det_score.load() / 1000.0f, s_det_age.load());

    s_prev_report_us = now;
    s_prev_cam = cam;
    s_prev_infer = inf;
    s_prev_ws = ws;
    s_prev_ws_bytes = wsb;
}

void metrics_json(char *out, size_t n)
{
    Snap snap;
    char cam_fmt[16];
    char eth_speed[16];
    char eth_duplex[8];
    char eth_ip[16];
    bool eth_link;
    double psram_bw;
    snap_read(cam_fmt, sizeof(cam_fmt), eth_speed, sizeof(eth_speed), eth_duplex, sizeof(eth_duplex), eth_ip,
              sizeof(eth_ip), &eth_link, &psram_bw, &snap);

    char tasks0[256];
    char tasks1[256];
    int min_w, min_h, min_cw, min_ch;
    bool min_ppa;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    strncpy(tasks0, s_tasks_core0, sizeof(tasks0) - 1);
    tasks0[sizeof(tasks0) - 1] = 0;
    strncpy(tasks1, s_tasks_core1, sizeof(tasks1) - 1);
    tasks1[sizeof(tasks1) - 1] = 0;
    min_w = s_model_in_w;
    min_h = s_model_in_h;
    min_cw = s_model_cw;
    min_ch = s_model_ch;
    min_ppa = s_model_ppa;
    xSemaphoreGive(s_mtx);

    uint32_t sram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t sram_min = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t psram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    uint32_t psram_total = (uint32_t)heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    int64_t uptime = esp_timer_get_time() / 1000000;

    snprintf(out, n,
             "{\"fw\":\"%s\",\"ver\":\"%s\",\"uptime_s\":%lld,"
             "\"cam\":{\"w\":%d,\"h\":%d,\"format\":\"%s\",\"fps\":%.1f},"
             "\"usb\":{\"speed\":\"%s\"},"
             "\"eth\":{\"link\":%s,\"speed\":\"%s\",\"duplex\":\"%s\",\"ip\":\"%s\"},"
             "\"fps\":{\"cam\":%.1f,\"infer\":%.1f,\"ws\":%.1f},"
             "\"ms\":{\"usbcopy\":%.2f,\"decode\":%.2f,\"ppa\":%.2f,\"pre\":%.2f,\"model\":%.2f,\"post\":%.2f,"
             "\"infer\":%.2f,\"tx\":%.2f,\"lat\":%.2f},"
             "\"model_ms\":{\"last\":%.2f,\"avg\":%.2f,\"min\":%.2f,\"max\":%.2f},"
             "\"lat_ms\":{\"last\":%.2f,\"min\":%.2f,\"max\":%.2f},"
             "\"cpu\":{\"core0\":%.1f,\"core1\":%.1f},"
             "\"tasks\":{\"core0\":\"%s\",\"core1\":\"%s\"},"
             "\"model_in\":{\"w\":%d,\"h\":%d,\"cw\":%d,\"ch\":%d,\"ppa\":%s},"
             "\"mem\":{\"sram_free\":%u,\"sram_min\":%u,\"psram_free\":%u,\"psram_total\":%u,\"psram_bw_mbps\":%.1f},"
             "\"ws\":{\"clients\":%u,\"mbps\":%.2f,\"frames\":%u,\"skip\":%u,\"errors\":%u},"
             "\"drop\":{\"bus\":%u,\"infer_skip\":%u},"
             "\"det\":{\"count\":%d,\"score\":%.3f,\"age_ms\":%d}}",
             cfg::FW_NAME, cfg::FW_VERSION, (long long)uptime, s_cam_w.load(), s_cam_h.load(), cam_fmt,
             snap.fps_cam, usb_speed_name(s_usb_speed.load()), eth_link ? "true" : "false", eth_speed, eth_duplex,
             eth_ip, snap.fps_cam, snap.fps_infer, snap.fps_ws, snap.avg[ST_USBCOPY], snap.avg[ST_DECODE],
             snap.avg[ST_PPA], snap.avg[ST_PRE], snap.avg[ST_MODEL], snap.avg[ST_POST], snap.avg[ST_INFER],
             snap.avg[ST_TX], snap.avg[ST_LAT], snap.last[ST_MODEL], snap.avg[ST_MODEL], snap.mn[ST_MODEL],
             snap.mx[ST_MODEL], snap.last[ST_LAT], snap.mn[ST_LAT], snap.mx[ST_LAT], snap.cpu0, snap.cpu1,
             tasks0, tasks1, min_w, min_h, min_cw, min_ch, min_ppa ? "true" : "false", sram_free,
             sram_min, psram_free, psram_total, psram_bw, s_ws_clients.load(), snap.ws_mbps, s_ws_frames.load(),
             s_ws_skip.load(), s_ws_errors.load(), s_bus_drops.load(), s_infer_skip.load(), s_det_count.load(),
             s_det_score.load() / 1000.0f, s_det_age.load());
}
