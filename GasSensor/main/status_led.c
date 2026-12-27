/* 상태 -> LED 색
     파랑: 준비 과정 (예열 = 느린 점멸, 보정 필요 = 켜짐, 보정 중 = 빠른 점멸)
     초록: 정상     (ready = 켜짐, 측정 중 = 2초마다 짧게 꺼짐)
     빨강: 가스 경보 (빠른 점멸)
     빨강/파랑 교대: 센서 신호 없음 */
#include "status_led.h"

#include <stdbool.h>
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gas_monitor.h"
#include "led_strip.h"
#include "sdkconfig.h"

#define TICK_MS 50
#define LEVEL   40   /* 밝기 0~255. 내장 LED는 매우 밝아 낮게 쓴다. */

static const char *TAG = "led";
static led_strip_handle_t s_strip;

static void led_task(void *arg)
{
    uint32_t ms = 0;
    while (1) {
        gas_status_t st;
        gas_monitor_get(&st);

        uint8_t r = 0, g = 0, b = 0;
        switch (st.state) {
        case GAS_WARMUP:      b = (ms % 1000 < 500) ? LEVEL : 0; break;
        case GAS_NEED_CAL:    b = LEVEL; break;
        case GAS_CALIBRATING: b = (ms % 200 < 100) ? LEVEL : 0; break;
        case GAS_READY:       g = LEVEL; break;
        case GAS_MEASURING:   g = (ms % 2000 < 1800) ? LEVEL : 0; break;
        case GAS_ALARM:       r = (ms % 300 < 150) ? LEVEL * 3 : 0; break;
        case GAS_FAULT:       if (ms % 1000 < 500) r = LEVEL; else b = LEVEL; break;
        }
        led_strip_set_pixel(s_strip, 0, r, g, b);
        led_strip_refresh(s_strip);

        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        ms = (ms + TICK_MS) % 6000;   /* 모든 주기의 공배수 */
    }
}

esp_err_t status_led_start(void)
{
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = CONFIG_GAS_LED_GPIO,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rmt_cfg = { .resolution_hz = 10 * 1000 * 1000 };
    ESP_RETURN_ON_ERROR(led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip), TAG, "led strip");
    ESP_RETURN_ON_FALSE(xTaskCreate(led_task, "led", 3072, NULL, 4, NULL) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "task");
    return ESP_OK;
}
