#include "ws_server.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "app_config.hpp"
#include "camera_uvc.hpp"
#include "detector.hpp"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "frame_bus.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "metrics.hpp"

static const char *TAG = "WS";

extern const unsigned char web_index_html[];
extern const unsigned int web_index_html_len;

struct __attribute__((packed)) WsHdr {
    uint32_t magic;
    uint16_t version;
    uint16_t header_len;
    uint32_t frame_seq;
    uint32_t ts_ms;
    uint16_t width;
    uint16_t height;
    uint32_t jpeg_len;
    uint8_t det_count;
    uint8_t flags;
    uint16_t det_age_ms;
    uint32_t infer_us;
    uint32_t det_frame_seq;
    uint32_t dropped_total;
};
static_assert(sizeof(WsHdr) == 40, "WsHdr must be 40 bytes");

static httpd_handle_t s_hd = nullptr;

static esp_err_t index_handler(httpd_req_t *req)
{
    size_t len = web_index_html_len;
    while (len > 0 && web_index_html[len - 1] == 0) {
        len--;
    }
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)web_index_html, len);
}

static esp_err_t stats_handler(httpd_req_t *req)
{
    char buf[2048];
    metrics_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, strlen(buf));
}

static esp_err_t ctl_handler(httpd_req_t *req)
{
    char query[128];
    char val[24];
    unsigned w = 0;
    unsigned h = 0;
    float fps = -1.0f;
    bool stop = false;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "stop", val, sizeof(val)) == ESP_OK) {
            stop = true;
        }
        if (httpd_query_key_value(query, "w", val, sizeof(val)) == ESP_OK) {
            w = (unsigned)atoi(val);
        }
        if (httpd_query_key_value(query, "h", val, sizeof(val)) == ESP_OK) {
            h = (unsigned)atoi(val);
        }
        if (httpd_query_key_value(query, "fps", val, sizeof(val)) == ESP_OK) {
            fps = strtof(val, nullptr);
        }
    }

    if (stop) {
        camera_request_stop();
    } else if (w && h) {
        w = std::max(160u, std::min(w, 1920u));
        h = std::max(96u, std::min(h, 1080u));
        camera_request_format(w, h, fps);
    } else {
        httpd_resp_set_status(req, "400 Bad Request");
        const char *msg = "{\"ok\":false,\"err\":\"need w&h or stop\"}";
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_send(req, msg, strlen(msg));
    }

    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"w\":%u,\"h\":%u}", w, h);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, strlen(resp));
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "ws handshake fd=%d", httpd_req_to_sockfd(req));
        return ESP_OK;
    }
    uint8_t buf[128];
    httpd_ws_frame_t frame = {};
    frame.payload = buf;
    esp_err_t err = httpd_ws_recv_frame(req, &frame, sizeof(buf));
    if (err != ESP_OK) {
        return err;
    }
    return ESP_OK;
}

static size_t build_frame(uint8_t *out, size_t cap, FrameSlot *f, const DetSnapshot *ds, bool det_valid)
{
    size_t ndet = 0;
    if (det_valid) {
        ndet = (size_t)std::min(ds->count, cfg::MAX_DETS);
    }
    size_t need = sizeof(WsHdr) + ndet * 10 + f->len;
    if (need > cap) {
        return 0;
    }
    int64_t now = esp_timer_get_time();

    WsHdr h = {};
    h.magic = 0x50544143;
    h.version = 1;
    h.header_len = (uint16_t)sizeof(WsHdr);
    h.frame_seq = f->seq;
    h.ts_ms = (uint32_t)(f->ts_us / 1000);
    h.width = f->w;
    h.height = f->h;
    h.jpeg_len = (uint32_t)f->len;
    h.det_count = (uint8_t)ndet;
    h.flags = det_valid ? 1 : 0;
    if (det_valid) {
        int64_t age = (now - ds->result_us) / 1000;
        h.det_age_ms = (uint16_t)std::min<int64_t>(std::max<int64_t>(age, 0), 65535);
        h.infer_us = ds->infer_us;
        h.det_frame_seq = ds->frame_seq;
    }
    h.dropped_total = metrics_bus_drops();

    memcpy(out, &h, sizeof(h));
    uint8_t *p = out + sizeof(h);
    for (size_t i = 0; i < ndet; i++) {
        const DetectionBox &d = ds->dets[i];
        memcpy(p + 0, &d.x, 2);
        memcpy(p + 2, &d.y, 2);
        memcpy(p + 4, &d.w, 2);
        memcpy(p + 6, &d.h, 2);
        memcpy(p + 8, &d.score_milli, 2);
        p += 10;
    }
    memcpy(p, f->data, f->len);
    return need;
}

static void ws_stream_task(void *arg)
{
    (void)arg;
    uint8_t *out = (uint8_t *)heap_caps_malloc(cfg::WS_TX_BYTES, MALLOC_CAP_SPIRAM);
    if (!out) {
        ESP_LOGE(TAG, "tx buffer alloc failed");
        vTaskDelete(nullptr);
        return;
    }
    uint32_t last_seq = 0;
    bool first = true;
    int fds[8];

    for (;;) {
        xSemaphoreTake(bus_stream_sem(), pdMS_TO_TICKS(500));
        FrameSlot *f = bus_acquire_latest(last_seq);
        if (!f) {
            continue;
        }

        size_t nfds = sizeof(fds) / sizeof(fds[0]);
        int nsent = 0;
        size_t total = 0;
        int64_t tx_max_us = 0;

        if (httpd_get_client_list(s_hd, &nfds, fds) == ESP_OK) {
            DetSnapshot ds;
            detector_snapshot(&ds);
            bool det_ok = ds.valid && ds.src_w == f->w && ds.src_h == f->h &&
                          (esp_timer_get_time() - ds.result_us) < 1000000;
            total = build_frame(out, cfg::WS_TX_BYTES, f, &ds, det_ok);
            for (size_t i = 0; i < nfds && total > 0; i++) {
                int fd = fds[i];
                if (httpd_ws_get_fd_info(s_hd, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
                    continue;
                }
                httpd_ws_frame_t wf = {};
                wf.final = true;
                wf.type = HTTPD_WS_TYPE_BINARY;
                wf.payload = out;
                wf.len = total;
                int64_t t0 = esp_timer_get_time();
                esp_err_t err = httpd_ws_send_data(s_hd, fd, &wf);
                int64_t dt = esp_timer_get_time() - t0;
                if (err == ESP_OK) {
                    nsent++;
                    if (dt > tx_max_us) {
                        tx_max_us = dt;
                    }
                } else {
                    metrics_ws_error();
                }
            }
        }

        if (nsent > 0) {
            metrics_ws_sent(total * (size_t)nsent, tx_max_us / 1000.0f);
        }
        metrics_set_clients(nsent);
        if (first) {
            first = false;
        } else if (nsent > 0 && f->seq > last_seq + 1) {
            metrics_ws_skip(f->seq - last_seq - 1);
        }
        last_seq = f->seq;
        bus_release(f);
    }
}

bool ws_start()
{
    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.server_port = 80;
    hc.max_open_sockets = 8;
    hc.max_uri_handlers = 8;
    hc.stack_size = 8192;
    hc.task_priority = cfg::PRIO_HTTPD;
    hc.core_id = cfg::CORE_USB;
    hc.lru_purge_enable = true;
    hc.send_wait_timeout = 5;
    hc.recv_wait_timeout = 5;

    esp_err_t err = httpd_start(&s_hd, &hc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd start: %s", esp_err_to_name(err));
        return false;
    }

    httpd_uri_t root = {};
    root.uri = "/";
    root.method = HTTP_GET;
    root.handler = index_handler;
    httpd_register_uri_handler(s_hd, &root);

    httpd_uri_t stats = {};
    stats.uri = "/stats";
    stats.method = HTTP_GET;
    stats.handler = stats_handler;
    httpd_register_uri_handler(s_hd, &stats);

    httpd_uri_t ctl = {};
    ctl.uri = "/ctl";
    ctl.method = HTTP_GET;
    ctl.handler = ctl_handler;
    httpd_register_uri_handler(s_hd, &ctl);

    httpd_uri_t ws = {};
    ws.uri = "/ws";
    ws.method = HTTP_GET;
    ws.handler = ws_handler;
    ws.is_websocket = true;
    ws.handle_ws_control_frames = false;
    httpd_register_uri_handler(s_hd, &ws);

    xTaskCreatePinnedToCore(ws_stream_task, "wsstream", 6144, nullptr, cfg::PRIO_STREAM, nullptr, cfg::CORE_USB);
    ESP_LOGI(TAG, "http server started on port 80");
    return true;
}
