#pragma once

#include <cstddef>
#include <cstdint>

namespace cfg {

constexpr const char *FW_NAME = "ESP32-P4 CAT DETECT";
constexpr const char *FW_VERSION = "1.0.0";

constexpr int ETH_PHY_ADDR = 1;
constexpr int ETH_PHY_RST_GPIO = 51;
constexpr int ETH_MDC_GPIO = 31;
constexpr int ETH_MDIO_GPIO = 52;

constexpr unsigned CAM_DEFAULT_W = 640;
constexpr unsigned CAM_DEFAULT_H = 480;
constexpr float CAM_DEFAULT_FPS = 30.0f;

constexpr int UVC_FRAME_BUFFERS = 3;
constexpr size_t UVC_FRAME_SIZE = 1024 * 1024;
constexpr int UVC_URBS = 4;
constexpr size_t UVC_URB_SIZE = 10 * 1024;

constexpr int BUS_SLOTS = 4;
constexpr size_t BUS_SLOT_BYTES = 1024 * 1024;

constexpr int MODEL_W = 416;
constexpr int MODEL_H = 416;
constexpr float SCORE_THR = 0.6f;
constexpr float NMS_THR = 0.7f;
constexpr int MAX_DETS = 16;

constexpr int CORE_USB = 0;
constexpr int CORE_AI = 1;

constexpr int PRIO_USB_LIB = 5;
constexpr int PRIO_UVC = 12;
constexpr int PRIO_CAMERA_CTL = 4;
constexpr int PRIO_HTTPD = 5;
constexpr int PRIO_STREAM = 6;
constexpr int PRIO_DETECT = 8;
constexpr int PRIO_PROFILER = 2;

constexpr size_t WS_TX_BYTES = 1024 * 1024 + 4096;
constexpr int STATS_INTERVAL_MS = 2000;
constexpr int JPEG_DECODE_TIMEOUT_MS = 60;

} // namespace cfg
