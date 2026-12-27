/* MQ-2 읽기: ADC -> 전압 -> 센서 저항 Rs -> ppm */
#include "mq2.h"

#include <math.h>
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define OVERSAMPLE 64   /* 64번 읽어 평균 -> 잡음 감소 */

/* 데이터시트 그래프를 근사한 값. 센서마다 오차가 크므로 "추정"이다. */
#define CLEAN_AIR_RATIO 9.83f     /* 깨끗한 공기에서 Rs/R0 */
#define LPG_A           574.25f   /* ppm = A * (Rs/R0)^B */
#define LPG_B           (-2.222f)
#define PPM_MAX         10000.0f  /* 데이터시트 측정 범위의 상한 */

static const char *TAG = "mq2";
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;   /* NULL이면 근사식 사용 */
static adc_channel_t s_channel;

esp_err_t mq2_init(void)
{
    adc_unit_t unit;
    ESP_RETURN_ON_ERROR(adc_oneshot_io_to_channel(CONFIG_GAS_ADC_GPIO, &unit, &s_channel),
                        TAG, "GPIO%d is not an ADC pin", CONFIG_GAS_ADC_GPIO);
    ESP_RETURN_ON_FALSE(unit == ADC_UNIT_1, ESP_ERR_INVALID_ARG, TAG,
                        "use an ADC1 pin: ADC2 conflicts with WiFi");

    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = unit };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &s_adc), TAG, "adc unit");

    /* 12dB 감쇠: 약 3.1V까지 읽는다. 분압 후 최대 2.5V이므로 여유가 있다. */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(s_adc, s_channel, &chan_cfg), TAG, "adc channel");

    /* 칩마다 다른 ADC 오차를 공장 보정값으로 고친다. (가스 calibration과는 별개) */
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = unit,
        .chan = s_channel,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        s_cali = NULL;
        ESP_LOGW(TAG, "no factory ADC calibration, using an approximation");
    }
    return ESP_OK;
}

esp_err_t mq2_read(mq2_sample_t *out)
{
    int sum = 0;
    for (int i = 0; i < OVERSAMPLE; i++) {
        int raw;
        ESP_RETURN_ON_ERROR(adc_oneshot_read(s_adc, s_channel, &raw), TAG, "adc read");
        sum += raw;
    }
    out->raw = sum / OVERSAMPLE;

    if (s_cali) {
        ESP_RETURN_ON_ERROR(adc_cali_raw_to_voltage(s_cali, out->raw, &out->pin_mv), TAG, "adc cali");
    } else {
        out->pin_mv = out->raw * 3100 / 4095;
    }

    /* 분압 되돌리기: AO = Vpin * (R1 + R2) / R2 */
    const float r1 = CONFIG_GAS_DIVIDER_TOP_OHM, r2 = CONFIG_GAS_DIVIDER_BOTTOM_OHM;
    float ao = out->pin_mv * (r1 + r2) / r2;
    out->ao_mv = (int)lroundf(ao);

    /* 0으로 나누거나 음수 저항이 나오지 않도록 계산에 쓰는 전압만 제한한다. */
    const float vc = CONFIG_GAS_SENSOR_VC_MV;
    ao = fminf(fmaxf(ao, 1.0f), vc * 0.99f);

    /* 분압 저항(R1+R2)이 모듈의 RL과 병렬이 되므로 합성값을 쓴다. */
    const float rl = CONFIG_GAS_SENSOR_RL_OHM;
    const float rl_eff = rl * (r1 + r2) / (rl + r1 + r2);
    out->rs_ohm = rl_eff * (vc - ao) / ao;
    return ESP_OK;
}

float mq2_r0_from_clean_air(float rs_ohm)
{
    return rs_ohm / CLEAN_AIR_RATIO;
}

float mq2_ratio_to_ppm(float ratio)
{
    if (ratio <= 0.0f) {
        return PPM_MAX;
    }
    return fminf(LPG_A * powf(ratio, LPG_B), PPM_MAX);
}
