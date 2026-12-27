/* 프로그램의 중심: 0.5초마다 센서를 읽고 상태를 결정한다.
   웹 서버와 LED는 여기서 만든 gas_status_t를 읽기만 한다. */
#include "gas_monitor.h"

#include <math.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

#define SAMPLE_MS         500
#define FAULT_SAMPLES     3      /* 연속 3회(1.5초) 신호 없음 -> 센서 이상 */
#define ALARM_ON_SAMPLES  3      /* 연속 3회(1.5초) 초과 -> 경보 */
#define ALARM_OFF_SAMPLES 10     /* 연속 10회(5초) 정상 -> 경보 해제 */
#define CAL_MAX_SPREAD    0.15f  /* 보정 중 Rs 변동 허용 폭 15% */
#define CAL_MAX_AO_MV     3500   /* 깨끗한 공기라고 보기 어려운 전압 */

_Static_assert(CONFIG_GAS_ALARM_OFF_PPM < CONFIG_GAS_ALARM_ON_PPM,
               "Alarm OFF level must be lower than ON level");

static const char *TAG = "gas";
static SemaphoreHandle_t s_lock;
static gas_status_t s_st;        /* s_lock으로 보호 */
static int64_t s_deadline_us;    /* 예열 또는 보정이 끝나는 시각 */
static int s_low_count, s_over_count, s_under_count;

static struct {
    float sum, min, max;
    int count;
} s_cal;

/* ---- R0를 전원이 꺼져도 남는 저장소(NVS)에 보관 ---- */
static float load_r0(void)
{
    nvs_handle_t h;
    uint32_t ohm = 0;
    if (nvs_open("gas", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u32(h, "r0", &ohm);   /* 저장된 값이 없으면 0 그대로 */
        nvs_close(h);
    }
    return (float)ohm;
}

static esp_err_t save_r0(float r0)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open("gas", NVS_READWRITE, &h), TAG, "nvs open");
    esp_err_t err = nvs_set_u32(h, "r0", (uint32_t)lroundf(r0));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

/* ---- 상태 머신: 아래 함수들은 s_lock을 잡은 상태에서 호출 ---- */
static void enter_warmup(void)
{
    s_st.state = GAS_WARMUP;
    s_deadline_us = esp_timer_get_time() + CONFIG_GAS_WARMUP_SEC * 1000000LL;
}

static gas_state_t idle_state(void)
{
    return s_st.r0_ohm > 0 ? GAS_READY : GAS_NEED_CAL;
}

static int remaining_sec(void)
{
    int64_t us = s_deadline_us - esp_timer_get_time();
    return us > 0 ? (int)((us + 999999) / 1000000) : 0;
}

static void finish_calibration(void)
{
    float mean = s_cal.sum / s_cal.count;

    if (s_st.sample.ao_mv > CAL_MAX_AO_MV) {
        s_st.cal_result = CAL_TOO_HIGH;
    } else if ((s_cal.max - s_cal.min) / mean > CAL_MAX_SPREAD) {
        s_st.cal_result = CAL_UNSTABLE;
    } else {
        s_st.r0_ohm = mq2_r0_from_clean_air(mean);
        s_st.cal_result = save_r0(s_st.r0_ohm) == ESP_OK ? CAL_OK : CAL_SAVE_FAILED;
    }
    ESP_LOGI(TAG, "calibration result=%d R0=%.0f ohm", s_st.cal_result, s_st.r0_ohm);
    s_st.state = idle_state();   /* 실패하면 이전 R0를 그대로 쓴다 */
}

static void update_alarm(void)
{
    s_st.ppm = mq2_ratio_to_ppm(s_st.ratio);
    s_st.peak_ppm = fmaxf(s_st.peak_ppm, s_st.ppm);

    /* 켜는 기준과 끄는 기준을 다르게 둬 경계에서 깜빡이지 않게 한다. */
    s_over_count = s_st.ppm >= CONFIG_GAS_ALARM_ON_PPM ? s_over_count + 1 : 0;
    s_under_count = s_st.ppm < CONFIG_GAS_ALARM_OFF_PPM ? s_under_count + 1 : 0;

    if (s_st.state == GAS_MEASURING && s_over_count >= ALARM_ON_SAMPLES) {
        s_st.state = GAS_ALARM;
        ESP_LOGW(TAG, "GAS ALARM: %.0f ppm", s_st.ppm);
    } else if (s_st.state == GAS_ALARM && s_under_count >= ALARM_OFF_SAMPLES) {
        s_st.state = GAS_MEASURING;
        ESP_LOGI(TAG, "alarm cleared: %.0f ppm", s_st.ppm);
    }
}

static void step(const mq2_sample_t *sample, bool read_ok)
{
    if (read_ok) {
        s_st.sample = *sample;
    }
    s_st.seq++;

    bool low = !read_ok || s_st.sample.ao_mv < CONFIG_GAS_FAULT_MV;
    s_low_count = low ? s_low_count + 1 : 0;
    if (s_low_count >= FAULT_SAMPLES && s_st.state != GAS_FAULT) {
        ESP_LOGE(TAG, "no sensor signal: check wiring");
        s_st.state = GAS_FAULT;
    }

    s_st.ratio = s_st.r0_ohm > 0 ? s_st.sample.rs_ohm / s_st.r0_ohm : 0;
    s_st.remain_sec = 0;

    switch (s_st.state) {
    case GAS_WARMUP:
        s_st.remain_sec = remaining_sec();
        if (s_st.remain_sec == 0) {
            s_st.state = idle_state();
        }
        break;
    case GAS_CALIBRATING:
        if (!low) {
            float rs = s_st.sample.rs_ohm;
            s_cal.min = s_cal.count ? fminf(s_cal.min, rs) : rs;
            s_cal.max = s_cal.count ? fmaxf(s_cal.max, rs) : rs;
            s_cal.sum += rs;
            s_cal.count++;
        }
        s_st.remain_sec = remaining_sec();
        if (s_st.remain_sec == 0 && s_cal.count > 0) {
            finish_calibration();
        }
        break;
    case GAS_MEASURING:
    case GAS_ALARM:
        if (!low) {
            update_alarm();
        }
        break;
    case GAS_FAULT:
        if (!low) {
            enter_warmup();   /* 센서 전원이 끊겼을 수 있으므로 예열부터 다시 */
        }
        break;
    default:
        break;
    }
}

static void gas_task(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    while (1) {
        mq2_sample_t sample = { 0 };
        bool ok = mq2_read(&sample) == ESP_OK;   /* 느린 작업은 잠금 밖에서 */

        xSemaphoreTake(s_lock, portMAX_DELAY);
        step(&sample, ok);
        gas_status_t st = s_st;
        xSemaphoreGive(s_lock);

        if (st.seq % 10 == 0) {   /* 5초마다 시리얼 출력 */
            ESP_LOGI(TAG, "state=%d AO=%dmV Rs=%.0f Rs/R0=%.2f ppm=%.0f",
                     st.state, st.sample.ao_mv, st.sample.rs_ohm, st.ratio, st.ppm);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SAMPLE_MS));
    }
}

/* ---- 다른 파일에서 부르는 함수 ---- */
esp_err_t gas_monitor_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_NO_MEM, TAG, "mutex");
    s_st.r0_ohm = load_r0();
    enter_warmup();
    s_st.remain_sec = remaining_sec();
    ESP_LOGI(TAG, "warm-up %d s, saved R0=%.0f ohm", CONFIG_GAS_WARMUP_SEC, s_st.r0_ohm);
    ESP_RETURN_ON_FALSE(xTaskCreate(gas_task, "gas", 4096, NULL, 5, NULL) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "task");
    return ESP_OK;
}

void gas_monitor_get(gas_status_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_st;
    xSemaphoreGive(s_lock);
}

esp_err_t gas_monitor_calibrate(void)
{
    esp_err_t err = ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_st.state == GAS_NEED_CAL || s_st.state == GAS_READY) {
        s_cal.sum = 0;
        s_cal.count = 0;
        s_deadline_us = esp_timer_get_time() + CONFIG_GAS_CALIBRATION_SEC * 1000000LL;
        s_st.remain_sec = remaining_sec();
        s_st.cal_result = CAL_NONE;
        s_st.state = GAS_CALIBRATING;
        err = ESP_OK;
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t gas_monitor_measure(bool on)
{
    esp_err_t err = ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool running = s_st.state == GAS_MEASURING || s_st.state == GAS_ALARM;
    if (on && s_st.state == GAS_READY) {
        s_over_count = s_under_count = 0;
        s_st.ppm = mq2_ratio_to_ppm(s_st.ratio);
        s_st.peak_ppm = s_st.ppm;
        s_st.cal_result = CAL_NONE;
        s_st.state = GAS_MEASURING;
        err = ESP_OK;
    } else if (!on && running) {
        s_st.state = GAS_READY;
        err = ESP_OK;
    } else if (on == running) {
        err = ESP_OK;   /* 이미 원하는 상태 */
    }
    xSemaphoreGive(s_lock);
    return err;
}
