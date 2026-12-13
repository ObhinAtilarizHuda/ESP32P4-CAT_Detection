#pragma once

#include <cstddef>
#include <cstdint>

void metrics_init();

void metrics_cam_frame(uint16_t w, uint16_t h);
void metrics_usb_copy(float ms);
void metrics_infer_frame(float decode_ms, float ppa_ms, float pre_ms, float model_ms, float post_ms, float total_ms,
                         float latency_ms);
void metrics_ws_sent(size_t bytes, float tx_ms);
void metrics_ws_error();
void metrics_bus_drop();
void metrics_ws_skip(uint32_t n);
void metrics_infer_skip(uint32_t n);
void metrics_set_det(int count, int score_milli, int age_ms);
void metrics_set_usb_speed(int speed);
void metrics_set_clients(int n);
void metrics_set_cam_info(int w, int h, const char *fmt);
void metrics_set_eth(bool link, const char *speed, const char *duplex);
void metrics_set_eth_ip(const char *ip);
void metrics_set_psram_bw(double mbps);
void metrics_set_model_input(int w, int h, int content_w, int content_h, bool ppa);

uint32_t metrics_cam_frames();
uint32_t metrics_infer_frames();
uint32_t metrics_ws_frames();
uint32_t metrics_bus_drops();
int metrics_usb_speed();
double metrics_psram_bw();

void metrics_report();
void metrics_json(char *out, size_t n);
