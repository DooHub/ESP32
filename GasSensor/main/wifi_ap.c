#include "wifi_ap.h"

#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "sdkconfig.h"

static const char *TAG = "wifi";

/* 끝의 NUL을 뺀 길이. SSID는 32자, WPA2 비밀번호는 8~63자까지 가능하다. */
_Static_assert(sizeof(CONFIG_GAS_AP_SSID) - 1 >= 1 && sizeof(CONFIG_GAS_AP_SSID) - 1 <= 32,
               "SSID must be 1-32 characters");
_Static_assert(sizeof(CONFIG_GAS_AP_PASSWORD) - 1 >= 8 && sizeof(CONFIG_GAS_AP_PASSWORD) - 1 <= 63,
               "AP password must be 8-63 characters");

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "phone connected");
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        ESP_LOGI(TAG, "phone disconnected");
    }
}

esp_err_t wifi_ap_start(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    esp_netif_create_default_wifi_ap();   /* IP 192.168.4.1과 DHCP 서버 포함 */

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                            on_wifi_event, NULL, NULL), TAG, "event");
    wifi_config_t cfg = {
        .ap = {
            .ssid_len = strlen(CONFIG_GAS_AP_SSID),
            .channel = CONFIG_GAS_AP_CHANNEL,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .max_connection = 4,
        },
    };
    memcpy(cfg.ap.ssid, CONFIG_GAS_AP_SSID, strlen(CONFIG_GAS_AP_SSID));
    memcpy(cfg.ap.password, CONFIG_GAS_AP_PASSWORD, strlen(CONFIG_GAS_AP_PASSWORD));

    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &cfg), TAG, "config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");
    ESP_LOGI(TAG, "AP \"%s\" ready -> http://192.168.4.1", CONFIG_GAS_AP_SSID);
    return ESP_OK;
}
