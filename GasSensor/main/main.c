/* MQ-2 가스 센서 + 휴대폰 화면 + RGB LED
   처음 한 번 준비만 하고 끝난다. 이후 일은 각 Task가 계속한다.
   자세한 설명: ../guide.html */
#include "esp_err.h"
#include "gas_monitor.h"
#include "mq2.h"
#include "nvs_flash.h"
#include "status_led.h"
#include "web_server.h"
#include "wifi_ap.h"

void app_main(void)
{
    /* NVS: WiFi 드라이버와 R0 저장에 필요 */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(mq2_init());
    ESP_ERROR_CHECK(gas_monitor_start());   /* 센서 읽기 + 상태 결정 */
    ESP_ERROR_CHECK(status_led_start());    /* 상태 -> LED */
    ESP_ERROR_CHECK(wifi_ap_start());       /* WiFi 만들기 */
    ESP_ERROR_CHECK(web_server_start());    /* 휴대폰 화면 */
}
