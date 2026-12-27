#pragma once
#include "esp_err.h"

/* 센서를 한 번 읽은 결과 */
typedef struct {
    int raw;       /* ADC 원시값 0~4095 (평균) */
    int pin_mv;    /* GPIO에 걸린 전압 */
    int ao_mv;     /* 분압 전, 센서 AO의 전압 */
    float rs_ohm;  /* 센서 저항 Rs */
} mq2_sample_t;

esp_err_t mq2_init(void);
esp_err_t mq2_read(mq2_sample_t *out);

/* 깨끗한 공기에서 측정한 Rs로 기준 저항 R0를 구한다. */
float mq2_r0_from_clean_air(float rs_ohm);
/* 저항비 Rs/R0를 LPG 환산 농도(ppm)로 바꾼다. */
float mq2_ratio_to_ppm(float ratio);
