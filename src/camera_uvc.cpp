#include "camera_uvc.hpp"

#include <atomic>
#include <cmath>
#include <cstring>

#include "app_config.hpp"
#include "detector.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "frame_bus.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "metrics.hpp"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"

static const char *TAG = "CAM";

struct FormatReq {
    unsigned w;
    unsigned h;
    float fps;
    bool stop;
};

static QueueHandle_t s_ctl_q = nullptr;
static SemaphoreHandle_t s_dev_sem = nullptr;
static std::atomic<bool> s_connected{false};
static std::atomic<bool> s_disconnected{false};
static uint8_t s_dev_addr = 0;
static uint8_t s_stream_index = 0;
static uvc_host_frame_info_t s_formats[24];
static size_t s_formats_n = 0;
static std::atomic<unsigned> s_want_w{cfg::CAM_DEFAULT_W};
static std::atomic<unsigned> s_want_h{cfg::CAM_DEFAULT_H};
static std::atomic<float> s_want_fps{cfg::CAM_DEFAULT_FPS};
static uvc_host_stream_hdl_t s_stream = nullptr;

static const char *format_name(enum uvc_host_stream_format f)
{
    switch (f) {
    case UVC_VS_FORMAT_MJPEG:
        return "MJPEG";
    case UVC_VS_FORMAT_YUY2:
        return "YUY2";
    case UVC_VS_FORMAT_H264:
        return "H264";
    case UVC_VS_FORMAT_H265:
        return "H265";
    case UVC_VS_FORMAT_NV12:
        return "NV12";
    default:
        return "default";
    }
}

static void usb_monitor_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    usb_host_client_handle_t client = (usb_host_client_handle_t)arg;
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        uint8_t addr = msg->new_dev.address;
        ESP_LOGI(TAG, "USB new device addr=%u", addr);
        usb_device_handle_t dev = nullptr;
        if (usb_host_device_open(client, addr, &dev) != ESP_OK) {
            ESP_LOGW(TAG, "  device open failed");
            return;
        }
        const usb_device_desc_t *dd = nullptr;
        if (usb_host_get_device_descriptor(dev, &dd) == ESP_OK && dd) {
            ESP_LOGI(TAG, "  vid=0x%04x pid=0x%04x class=%u bcdUSB=0x%04x", dd->idVendor, dd->idProduct,
                     dd->bDeviceClass, dd->bcdUSB);
        }
        usb_device_info_t info = {};
        if (usb_host_device_info(dev, &info) == ESP_OK) {
            metrics_set_usb_speed((int)info.speed);
            ESP_LOGI(TAG, "  speed=%s cfg=%u port=%u", info.speed == USB_SPEED_HIGH ? "HIGH 480M" : (info.speed == USB_SPEED_FULL ? "FULL 12M" : "LOW 1.5M"),
                     info.bConfigurationValue, info.parent.port_num);
        }
        usb_host_device_close(client, dev);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        ESP_LOGW(TAG, "USB device gone");
    }
}

static void usb_monitor_task(void *arg)
{
    (void)arg;
    usb_host_client_config_t cc = {};
    cc.is_synchronous = false;
    cc.max_num_event_msg = 4;
    cc.async.client_event_callback = usb_monitor_cb;
    usb_host_client_handle_t client = nullptr;
    if (usb_host_client_register(&cc, &client) != ESP_OK) {
        ESP_LOGE(TAG, "monitor client register failed");
        vTaskDelete(nullptr);
        return;
    }
    for (;;) {
        usb_host_client_handle_events(client, portMAX_DELAY);
    }
}

bool frame_cb(const uvc_host_frame_t *frame, void *user_ctx)
{
    (void)user_ctx;
    int64_t t0 = esp_timer_get_time();
    uint16_t w = (uint16_t)frame->vs_format.h_res;
    uint16_t h = (uint16_t)frame->vs_format.v_res;
    metrics_cam_frame(w, h);
    if (!bus_publish(frame->data, frame->data_len, w, h, t0)) {
        metrics_bus_drop();
    }
    metrics_usb_copy((esp_timer_get_time() - t0) / 1000.0f);
    return true;
}

static void stream_event_cb(const uvc_host_stream_event_data_t *event, void *user_ctx)
{
    (void)user_ctx;
    switch (event->type) {
    case UVC_HOST_DEVICE_DISCONNECTED:
        s_disconnected.store(true);
        s_connected.store(false);
        ESP_LOGW(TAG, "device disconnected");
        break;
    case UVC_HOST_TRANSFER_ERROR:
        ESP_LOGW(TAG, "transfer error %s", esp_err_to_name(event->transfer_error.error));
        break;
    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
        ESP_LOGW(TAG, "frame buffer overflow");
        break;
    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
        ESP_LOGW(TAG, "frame buffer underflow");
        break;
    default:
        break;
    }
}

static void driver_event_cb(const uvc_host_driver_event_data_t *event, void *user_ctx)
{
    (void)user_ctx;
    if (event->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
        s_dev_addr = event->device_connected.dev_addr;
        s_stream_index = event->device_connected.uvc_stream_index;
        s_connected.store(true);
        s_disconnected.store(false);
        ESP_LOGI(TAG, "device connected addr=%u stream=%u formats=%u", s_dev_addr, s_stream_index,
                 (unsigned)event->device_connected.frame_info_num);
        xSemaphoreGive(s_dev_sem);
    }
}

static bool formats_load()
{
    size_t cnt = 0;
    esp_err_t err = uvc_host_get_frame_list(s_dev_addr, s_stream_index, nullptr, &cnt);
    if (err != ESP_OK || cnt == 0) {
        ESP_LOGE(TAG, "frame list query failed: %s cnt=%u", esp_err_to_name(err), (unsigned)cnt);
        return false;
    }
    if (cnt > sizeof(s_formats) / sizeof(s_formats[0])) {
        cnt = sizeof(s_formats) / sizeof(s_formats[0]);
    }
    size_t cap = cnt;
    err = uvc_host_get_frame_list(s_dev_addr, s_stream_index, &s_formats, &cap);
    if (err != ESP_OK || cap == 0) {
        ESP_LOGE(TAG, "frame list fetch failed: %s", esp_err_to_name(err));
        return false;
    }
    s_formats_n = cap;
    ESP_LOGI(TAG, "camera exposes %u formats:", (unsigned)s_formats_n);
    for (size_t i = 0; i < s_formats_n; i++) {
        float fps = s_formats[i].default_interval ? 10000000.0f / s_formats[i].default_interval : 0.0f;
        ESP_LOGI(TAG, "  [%u] %s %ux%u default %.1f fps", (unsigned)i, format_name(s_formats[i].format),
                 s_formats[i].h_res, s_formats[i].v_res, fps);
    }
    return true;
}

static void fill_format(uvc_host_stream_format_t *out, const uvc_host_frame_info_t &fi, float fps)
{
    out->h_res = fi.h_res;
    out->v_res = fi.v_res;
    out->format = fi.format;
    out->fps = fps;
}

static bool pick_format(uvc_host_stream_format_t *out)
{
    unsigned w = s_want_w.load();
    unsigned h = s_want_h.load();
    float fps = s_want_fps.load();
    if (fps < 0.0f) {
        fps = 0.0f;
    }
    for (size_t i = 0; i < s_formats_n; i++) {
        if (s_formats[i].format == UVC_VS_FORMAT_MJPEG && s_formats[i].h_res == w && s_formats[i].v_res == h) {
            fill_format(out, s_formats[i], fps);
            return true;
        }
    }
    for (size_t i = 0; i < s_formats_n; i++) {
        if (s_formats[i].format == UVC_VS_FORMAT_MJPEG) {
            fill_format(out, s_formats[i], fps);
            ESP_LOGW(TAG, "requested %ux%u MJPEG not found, falling back to %ux%u", w, h, s_formats[i].h_res,
                     s_formats[i].v_res);
            return true;
        }
    }
    return false;
}

static bool stream_open(uvc_host_stream_format_t *fmt)
{
    uvc_host_stream_config_t sc = {};
    sc.event_cb = stream_event_cb;
    sc.frame_cb = frame_cb;
    sc.user_ctx = nullptr;
    sc.usb.dev_addr = s_dev_addr;
    sc.usb.uvc_stream_index = s_stream_index;
    sc.vs_format = *fmt;
    sc.advanced.number_of_frame_buffers = cfg::UVC_FRAME_BUFFERS;
    sc.advanced.frame_size = cfg::UVC_FRAME_SIZE;
    sc.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM;
    sc.advanced.number_of_urbs = cfg::UVC_URBS;
    sc.advanced.urb_size = cfg::UVC_URB_SIZE;
    sc.advanced.user_frame_buffers = nullptr;

    esp_err_t err = uvc_host_stream_open(&sc, 5000, &s_stream);
    if (err != ESP_OK && fmt->fps > 0.0f) {
        ESP_LOGW(TAG, "open %ux%u@%.1f failed (%s), retry with default fps", fmt->h_res, fmt->v_res, fmt->fps,
                 esp_err_to_name(err));
        fmt->fps = 0.0f;
        err = uvc_host_stream_open(&sc, 5000, &s_stream);
    }
    if (err != ESP_OK) {
        s_stream = nullptr;
        ESP_LOGE(TAG, "stream open failed: %s", esp_err_to_name(err));
        return false;
    }
    err = uvc_host_stream_start(s_stream);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "stream start failed: %s", esp_err_to_name(err));
        uvc_host_stream_close(s_stream);
        s_stream = nullptr;
        return false;
    }
    uvc_host_stream_format_t got = {};
    if (uvc_host_stream_format_get(s_stream, &got) == ESP_OK) {
        metrics_set_cam_info(got.h_res, got.v_res, format_name(got.format));
        ESP_LOGI(TAG, "streaming %s %ux%u @ %.1f fps", format_name(got.format), got.h_res, got.v_res, got.fps);
    }
    return true;
}

static void stream_close()
{
    if (s_stream) {
        uvc_host_stream_stop(s_stream);
        uvc_host_stream_close(s_stream);
        s_stream = nullptr;
    }
    metrics_set_cam_info(0, 0, "none");
}

void camera_request_format(unsigned w, unsigned h, float fps)
{
    if (!s_ctl_q) {
        return;
    }
    FormatReq r = {w, h, fps, false};
    if (xQueueSend(s_ctl_q, &r, 0) != pdTRUE) {
        ESP_LOGW(TAG, "ctl queue full");
    }
}

void camera_request_stop()
{
    if (!s_ctl_q) {
        return;
    }
    FormatReq r = {0, 0, 0, true};
    xQueueSend(s_ctl_q, &r, 0);
}

static void camera_ctl_task(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(s_dev_sem, portMAX_DELAY);
        if (!s_connected.load()) {
            continue;
        }
        if (!formats_load()) {
            s_connected.store(false);
            continue;
        }
        uvc_host_stream_format_t fmt = {};
        if (!pick_format(&fmt)) {
            ESP_LOGE(TAG, "no MJPEG format available on this camera");
            s_connected.store(false);
            continue;
        }
        if (!stream_open(&fmt)) {
            s_connected.store(false);
            continue;
        }
        detector_invalidate();

        for (;;) {
            FormatReq r;
            if (xQueueReceive(s_ctl_q, &r, pdMS_TO_TICKS(200)) == pdTRUE) {
                if (r.stop) {
                    break;
                }
                s_want_w.store(r.w);
                s_want_h.store(r.h);
                s_want_fps.store(r.fps);
                uvc_host_stream_format_t nf = {};
                if (!pick_format(&nf)) {
                    ESP_LOGE(TAG, "requested format not supported");
                    continue;
                }
                esp_err_t err = uvc_host_stream_format_select(s_stream, &nf);
                if (err == ESP_OK) {
                    detector_invalidate();
                    uvc_host_stream_format_t got = {};
                    if (uvc_host_stream_format_get(s_stream, &got) == ESP_OK) {
                        metrics_set_cam_info(got.h_res, got.v_res, format_name(got.format));
                    }
                    ESP_LOGI(TAG, "format switched to %s %ux%u @ %.1f", format_name(nf.format), nf.h_res, nf.v_res,
                             nf.fps);
                } else {
                    ESP_LOGE(TAG, "format switch failed: %s", esp_err_to_name(err));
                }
            }
            if (s_disconnected.load()) {
                break;
            }
        }
        stream_close();
        s_disconnected.store(false);
    }
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

bool camera_start()
{
    s_ctl_q = xQueueCreate(4, sizeof(FormatReq));
    s_dev_sem = xSemaphoreCreateBinary();
    if (!s_ctl_q || !s_dev_sem) {
        ESP_LOGE(TAG, "sync alloc failed");
        return false;
    }

    usb_host_config_t host_cfg = {};
    host_cfg.skip_phy_setup = false;
    host_cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(err));
        return false;
    }
    xTaskCreatePinnedToCore(usb_lib_task, "usblib", 4096, nullptr, cfg::PRIO_USB_LIB, nullptr, cfg::CORE_USB);
    xTaskCreatePinnedToCore(usb_monitor_task, "usbmon", 4096, nullptr, cfg::PRIO_USB_LIB, nullptr, cfg::CORE_USB);

    esp_log_level_set("USB_HOST", ESP_LOG_DEBUG);
    esp_log_level_set("USBH", ESP_LOG_DEBUG);
    esp_log_level_set("UVC", ESP_LOG_DEBUG);

    uvc_host_driver_config_t drv = {};
    drv.driver_task_stack_size = 6144;
    drv.driver_task_priority = cfg::PRIO_UVC;
    drv.xCoreID = cfg::CORE_USB;
    drv.create_background_task = true;
    drv.event_cb = driver_event_cb;
    drv.user_ctx = nullptr;
    err = uvc_host_install(&drv);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uvc_host_install: %s", esp_err_to_name(err));
        return false;
    }
    xTaskCreatePinnedToCore(camera_ctl_task, "camctl", 4096, nullptr, cfg::PRIO_CAMERA_CTL, nullptr, cfg::CORE_USB);
    ESP_LOGI(TAG, "USB host + UVC installed");
    return true;
}
