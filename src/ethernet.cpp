#include "ethernet.hpp"

#include <cstring>

#include "app_config.hpp"
#include "esp_eth.h"
#include "esp_eth_mac.h"
#include "esp_eth_phy.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_types.h"
#include "esp_timer.h"
#include "lwip/ip4_addr.h"
#include "metrics.hpp"

static const char *TAG = "ETH";
static esp_eth_handle_t s_eth = nullptr;
static esp_netif_t *s_netif = nullptr;
static bool s_got_ip = false;
static esp_timer_handle_t s_static_timer = nullptr;

static void static_fallback_cb(void *arg)
{
    (void)arg;
    if (s_got_ip) {
        return;
    }
    esp_netif_dhcpc_stop(s_netif);
    esp_netif_ip_info_t ip;
    memset(&ip, 0, sizeof(ip));
    IP4_ADDR(&ip.ip, 192, 168, 4, 1);
    IP4_ADDR(&ip.gw, 192, 168, 4, 1);
    IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
    esp_err_t err = esp_netif_set_ip_info(s_netif, &ip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "static ip: %s", esp_err_to_name(err));
        return;
    }
    metrics_set_eth_ip("192.168.4.1");
    ESP_LOGW(TAG, "no dhcp, static fallback 192.168.4.1/24 (set PC NIC 192.168.4.2)");
}

static void eth_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    (void)event_data;
    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED: {
        eth_speed_t speed = ETH_SPEED_10M;
        eth_duplex_t duplex = ETH_DUPLEX_HALF;
        esp_eth_ioctl(s_eth, ETH_CMD_G_SPEED, &speed);
        esp_eth_ioctl(s_eth, ETH_CMD_G_DUPLEX_MODE, &duplex);
        metrics_set_eth(true, speed == ETH_SPEED_100M ? "100M" : "10M", duplex == ETH_DUPLEX_FULL ? "full" : "half");
        ESP_LOGI(TAG, "link up: %s %s duplex", speed == ETH_SPEED_100M ? "100M" : "10M",
                 duplex == ETH_DUPLEX_FULL ? "full" : "half");
        break;
    }
    case ETHERNET_EVENT_DISCONNECTED:
        metrics_set_eth(false, "-", "-");
        ESP_LOGW(TAG, "link down");
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "started");
        break;
    case ETHERNET_EVENT_STOP:
        ESP_LOGI(TAG, "stopped");
        break;
    default:
        break;
    }
}

static void ip_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;
    if (event_id == IP_EVENT_ETH_LOST_IP) {
        s_got_ip = false;
        metrics_set_eth_ip("-");
        ESP_LOGW(TAG, "lost ip");
        return;
    }
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    char ip[16];
    snprintf(ip, sizeof(ip), IPSTR, IP2STR(&event->ip_info.ip));
    s_got_ip = true;
    if (s_static_timer) {
        esp_timer_stop(s_static_timer);
    }
    metrics_set_eth_ip(ip);
    ESP_LOGI(TAG, "got ip: " IPSTR " netmask " IPSTR " gw " IPSTR, IP2STR(&event->ip_info.ip),
             IP2STR(&event->ip_info.netmask), IP2STR(&event->ip_info.gw));
    ESP_LOGI(TAG, "open http://" IPSTR "/", IP2STR(&event->ip_info.ip));
}

bool eth_start()
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "netif init: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "event loop: %s", esp_err_to_name(err));
        return false;
    }

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&netif_cfg);
    if (!s_netif) {
        ESP_LOGE(TAG, "netif alloc failed");
        return false;
    }

    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num = cfg::ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num = cfg::ETH_MDIO_GPIO;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    if (!mac) {
        ESP_LOGE(TAG, "mac alloc failed");
        return false;
    }

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = cfg::ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = cfg::ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!phy) {
        ESP_LOGE(TAG, "phy alloc failed");
        return false;
    }

    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    err = esp_eth_driver_install(&eth_cfg, &s_eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "driver install: %s", esp_err_to_name(err));
        return false;
    }

    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(s_eth);
    esp_netif_attach(s_netif, glue);

    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, nullptr);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &ip_event_handler, nullptr);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, &ip_event_handler, nullptr);

    err = esp_eth_start(s_eth);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "eth start: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_netif_dhcpc_start(s_netif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED) {
        ESP_LOGW(TAG, "dhcpc start: %s", esp_err_to_name(err));
    }

    if (!s_static_timer) {
        esp_timer_create_args_t targs = {};
        targs.callback = &static_fallback_cb;
        targs.dispatch_method = ESP_TIMER_TASK;
        targs.name = "eth_static";
        if (esp_timer_create(&targs, &s_static_timer) == ESP_OK) {
            esp_timer_start_once(s_static_timer, 10ULL * 1000 * 1000);
        }
    }

    uint8_t mac_addr[6];
    if (esp_eth_ioctl(s_eth, ETH_CMD_G_MAC_ADDR, mac_addr) == ESP_OK) {
        ESP_LOGI(TAG, "mac %02x:%02x:%02x:%02x:%02x:%02x", mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3],
                 mac_addr[4], mac_addr[5]);
    }
    ESP_LOGI(TAG, "started, waiting for link");
    return true;
}
