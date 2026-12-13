#include "detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <list>

#include "dl_detect_base.hpp"
#include "dl_detect_espdet_postprocessor.hpp"
#include "dl_image_preprocessor.hpp"
#include "dl_model_base.hpp"
#include "driver/jpeg_decode.h"
#include "driver/ppa.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "frame_bus.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "metrics.hpp"

static const char *TAG = "CAT";

extern const uint8_t cat_detect_espdl[] asm("_binary_cat_detect_espdl_start");

class CatDetector : public dl::detect::DetectImpl {
public:
    CatDetector()
    {
        int64_t t0 = esp_timer_get_time();
        m_model = new dl::Model((const char *)cat_detect_espdl, "espdet_pico_416_416_cat.espdl",
                                fbs::MODEL_LOCATION_IN_FLASH_RODATA);
        m_model->minimize();
        m_image_preprocessor = new dl::image::ImagePreprocessor(m_model, {0, 0, 0}, {255, 255, 255});
        m_image_preprocessor->enable_letterbox({114, 114, 114});
        m_postprocessor =
            new dl::detect::ESPDetPostProcessor(m_model, m_image_preprocessor, cfg::SCORE_THR, cfg::NMS_THR, 10,
                                                {{8, 8, 4, 4}, {16, 16, 8, 8}, {32, 32, 16, 16}});
        ESP_LOGI(TAG, "model loaded in %.0f ms", (esp_timer_get_time() - t0) / 1000.0);
    }

    void run_timed(const dl::image::img_t &img, std::list<dl::detect::result_t> &out, float &pre_ms, float &model_ms,
                   float &post_ms)
    {
        int64_t a = esp_timer_get_time();
        m_image_preprocessor->preprocess(img);
        int64_t b = esp_timer_get_time();
        m_model->run();
        int64_t c = esp_timer_get_time();
        m_postprocessor->clear_result();
        m_postprocessor->postprocess();
        out.clear();
        for (auto &r : m_postprocessor->get_result(img.width, img.height)) {
            out.push_back(r);
        }
        int64_t d = esp_timer_get_time();
        pre_ms = (b - a) / 1000.0f;
        model_ms = (c - b) / 1000.0f;
        post_ms = (d - c) / 1000.0f;
    }
};

static CatDetector *s_det = nullptr;
static jpeg_decoder_handle_t s_jpgd = nullptr;
static ppa_client_handle_t s_ppa = nullptr;
static uint8_t *s_rgb = nullptr;
static size_t s_rgb_cap = 0;
static dl::image::img_t s_rgb_img = {};
static uint8_t *s_canvas = nullptr;
static int s_canvas_src_w = -1;
static int s_canvas_src_h = -1;
static SemaphoreHandle_t s_snap_mtx = nullptr;
static DetSnapshot s_snap = {};
static uint32_t s_last_seq = 0;
static bool s_have_last = false;
static float s_scale = 0.0f;
static int s_off_x = 0;
static int s_off_y = 0;

static size_t align_up(size_t v, size_t a)
{
    return (v + a - 1) / a * a;
}

bool detector_init()
{
    s_snap_mtx = xSemaphoreCreateMutex();
    if (!s_snap_mtx) {
        return false;
    }
    memset(&s_snap, 0, sizeof(s_snap));

    jpeg_decode_engine_cfg_t eng = {};
    eng.intr_priority = 0;
    eng.timeout_ms = cfg::JPEG_DECODE_TIMEOUT_MS;
    esp_err_t err = jpeg_new_decoder_engine(&eng, &s_jpgd);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "jpeg engine: %s", esp_err_to_name(err));
        return false;
    }

    ppa_client_config_t pc = {};
    pc.oper_type = PPA_OPERATION_SRM;
    pc.max_pending_trans_num = 1;
    pc.data_burst_length = PPA_DATA_BURST_LENGTH_128;
    err = ppa_register_client(&pc, &s_ppa);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PPA unavailable (%s), using ESP-DL resize path", esp_err_to_name(err));
        s_ppa = nullptr;
    }

    s_canvas = (uint8_t *)heap_caps_aligned_alloc(64, cfg::MODEL_W * cfg::MODEL_H * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (!s_canvas) {
        s_canvas = (uint8_t *)heap_caps_aligned_alloc(64, cfg::MODEL_W * cfg::MODEL_H * 3, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    }
    if (!s_canvas) {
        ESP_LOGE(TAG, "canvas alloc failed");
        return false;
    }
    memset(s_canvas, 114, cfg::MODEL_W * cfg::MODEL_H * 3);

    s_det = new CatDetector();
    if (!s_det) {
        return false;
    }
    metrics_set_model_input(cfg::MODEL_W, cfg::MODEL_H, cfg::MODEL_W, cfg::MODEL_H, s_ppa != nullptr);
    ESP_LOGI(TAG, "ready (ppa=%s)", s_ppa ? "on" : "off");
    return true;
}

static void canvas_prepare(int src_w, int src_h)
{
    if (src_w == s_canvas_src_w && src_h == s_canvas_src_h) {
        return;
    }
    s_canvas_src_w = src_w;
    s_canvas_src_h = src_h;
    if (!s_ppa) {
        metrics_set_model_input(cfg::MODEL_W, cfg::MODEL_H, cfg::MODEL_W, cfg::MODEL_H, false);
        return;
    }
    memset(s_canvas, 114, cfg::MODEL_W * cfg::MODEL_H * 3);
    float s = std::min((float)cfg::MODEL_W / src_w, (float)cfg::MODEL_H / src_h);
    s = std::floor(s * 16.0f) / 16.0f;
    if (s < 1.0f / 16.0f) {
        s = 1.0f / 16.0f;
    }
    int cw = (int)std::lround(src_w * s);
    int ch = (int)std::lround(src_h * s);
    if (cw > cfg::MODEL_W) {
        cw = cfg::MODEL_W;
    }
    if (ch > cfg::MODEL_H) {
        ch = cfg::MODEL_H;
    }
    s_scale = s;
    s_off_x = (cfg::MODEL_W - cw) / 2;
    s_off_y = (cfg::MODEL_H - ch) / 2;
    metrics_set_model_input(cfg::MODEL_W, cfg::MODEL_H, cw, ch, true);
    ESP_LOGI(TAG, "ppa letterbox %dx%d -> %dx%d at (%d,%d) scale %.4f", src_w, src_h, cw, ch, s_off_x, s_off_y,
             s_scale);
}

static bool decode_to_rgb(FrameSlot *f, float &decode_ms)
{
    jpeg_decode_picture_info_t info;
    esp_err_t err = jpeg_decoder_get_info(f->data, f->len, &info);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "jpeg header: %s", esp_err_to_name(err));
        return false;
    }
    int aw = info.width;
    int ah = info.height;
    if (info.sample_method == JPEG_DOWN_SAMPLING_YUV420) {
        aw = (int)align_up(info.width, 16);
        ah = (int)align_up(info.height, 16);
    } else if (info.sample_method == JPEG_DOWN_SAMPLING_YUV422) {
        aw = (int)align_up(info.width, 16);
        ah = (int)align_up(info.height, 8);
    }
    size_t need = align_up((size_t)aw * ah * 3, 64);
    if (need > s_rgb_cap) {
        if (s_rgb) {
            heap_caps_free(s_rgb);
            s_rgb = nullptr;
            s_rgb_cap = 0;
        }
        s_rgb = (uint8_t *)heap_caps_aligned_calloc(64, 1, need, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        if (!s_rgb) {
            ESP_LOGE(TAG, "rgb buffer alloc %u failed", (unsigned)need);
            return false;
        }
        s_rgb_cap = need;
    }
    jpeg_decode_cfg_t cfg = {};
    cfg.output_format = JPEG_DECODE_OUT_FORMAT_RGB888;
    cfg.rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_RGB;
    cfg.conv_std = JPEG_YUV_RGB_CONV_STD_BT601;
    uint32_t out_len = 0;
    int64_t t0 = esp_timer_get_time();
    err = jpeg_decoder_process(s_jpgd, &cfg, f->data, f->len, s_rgb, (uint32_t)s_rgb_cap, &out_len);
    decode_ms = (esp_timer_get_time() - t0) / 1000.0f;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "jpeg decode: %s", esp_err_to_name(err));
        return false;
    }
    s_rgb_img = dl::image::img_t(s_rgb, aw, ah, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
    return true;
}

static bool ppa_letterbox(int src_w, int src_h, float &ppa_ms)
{
    canvas_prepare(src_w, src_h);
    int cw = (int)std::lround(src_w * s_scale);
    int ch = (int)std::lround(src_h * s_scale);
    ppa_srm_oper_config_t op = {};
    op.in.buffer = s_rgb;
    op.in.pic_w = (uint32_t)src_w;
    op.in.pic_h = (uint32_t)src_h;
    op.in.block_w = (uint32_t)src_w;
    op.in.block_h = (uint32_t)src_h;
    op.in.block_offset_x = 0;
    op.in.block_offset_y = 0;
    op.in.srm_cm = PPA_SRM_COLOR_MODE_RGB888;

    op.out.buffer = s_canvas;
    op.out.buffer_size = cfg::MODEL_W * cfg::MODEL_H * 3;
    op.out.pic_w = cfg::MODEL_W;
    op.out.pic_h = cfg::MODEL_H;
    op.out.block_offset_x = s_off_x;
    op.out.block_offset_y = s_off_y;
    op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB888;

    op.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
    op.scale_x = s_scale;
    op.scale_y = s_scale;
    op.mirror_x = false;
    op.mirror_y = false;
    op.rgb_swap = false;
    op.byte_swap = false;
    op.alpha_update_mode = PPA_ALPHA_NO_CHANGE;
    op.alpha_fix_val = 0;
    op.mode = PPA_TRANS_MODE_BLOCKING;
    op.user_data = nullptr;

    (void)cw;
    (void)ch;
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = ppa_do_scale_rotate_mirror(s_ppa, &op);
    ppa_ms = (esp_timer_get_time() - t0) / 1000.0f;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ppa: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static int clamp_i(int v, int lo, int hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void detector_invalidate()
{
    xSemaphoreTake(s_snap_mtx, portMAX_DELAY);
    s_snap.valid = false;
    s_snap.count = 0;
    xSemaphoreGive(s_snap_mtx);
}

void detector_snapshot(DetSnapshot *out)
{
    xSemaphoreTake(s_snap_mtx, portMAX_DELAY);
    memcpy(out, &s_snap, sizeof(s_snap));
    xSemaphoreGive(s_snap_mtx);
}

void detector_task(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(bus_infer_sem(), pdMS_TO_TICKS(1000));
        FrameSlot *f = bus_acquire_latest(s_last_seq);
        if (!f) {
            continue;
        }
        if (s_have_last && f->seq > s_last_seq + 1) {
            metrics_infer_skip(f->seq - s_last_seq - 1);
        }
        s_have_last = true;
        s_last_seq = f->seq;

        int64_t t_start = esp_timer_get_time();
        float decode_ms = 0.0f;
        float ppa_ms = 0.0f;
        float pre_ms = 0.0f;
        float model_ms = 0.0f;
        float post_ms = 0.0f;

        bool ok = decode_to_rgb(f, decode_ms);
        dl::image::img_t img = s_rgb_img;
        if (ok && s_ppa) {
            ok = ppa_letterbox(s_rgb_img.width, s_rgb_img.height, ppa_ms);
            if (ok) {
                img = dl::image::img_t(s_canvas, cfg::MODEL_W, cfg::MODEL_H, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
            }
        }

        if (ok) {
            std::list<dl::detect::result_t> results;
            s_det->run_timed(img, results, pre_ms, model_ms, post_ms);

            DetSnapshot snap = {};
            snap.frame_seq = f->seq;
            snap.result_us = esp_timer_get_time();
            snap.infer_us = (uint32_t)(snap.result_us - t_start);
            snap.model_ms = model_ms;
            snap.src_w = f->w;
            snap.src_h = f->h;
            snap.valid = true;

            int ox = s_ppa ? s_off_x : 0;
            int oy = s_ppa ? s_off_y : 0;
            float inv_s = s_ppa ? (1.0f / s_scale) : 1.0f;
            int score_milli = 0;
            for (auto &r : results) {
                if (snap.count >= cfg::MAX_DETS) {
                    break;
                }
                int x1 = clamp_i((int)std::lround((r.box[0] - ox) * inv_s), 0, f->w - 1);
                int y1 = clamp_i((int)std::lround((r.box[1] - oy) * inv_s), 0, f->h - 1);
                int x2 = clamp_i((int)std::lround((r.box[2] - ox) * inv_s), 0, f->w - 1);
                int y2 = clamp_i((int)std::lround((r.box[3] - oy) * inv_s), 0, f->h - 1);
                if (x2 <= x1 || y2 <= y1) {
                    continue;
                }
                DetectionBox &d = snap.dets[snap.count++];
                d.x = (uint16_t)x1;
                d.y = (uint16_t)y1;
                d.w = (uint16_t)(x2 - x1);
                d.h = (uint16_t)(y2 - y1);
                d.score_milli = (uint16_t)clamp_i((int)std::lround(r.score * 1000.0f), 0, 1000);
                if (d.score_milli > score_milli) {
                    score_milli = d.score_milli;
                }
            }

            int age_ms = (int)((snap.result_us - f->ts_us) / 1000);
            metrics_set_det(snap.count, score_milli, age_ms);
            metrics_infer_frame(decode_ms, ppa_ms, pre_ms, model_ms, post_ms, snap.infer_us / 1000.0f,
                                (float)age_ms);

            xSemaphoreTake(s_snap_mtx, portMAX_DELAY);
            s_snap = snap;
            xSemaphoreGive(s_snap_mtx);
        } else {
            metrics_infer_frame(decode_ms, ppa_ms, 0, 0, 0, (esp_timer_get_time() - t_start) / 1000.0f, 0.0f);
        }
        bus_release(f);
    }
}
