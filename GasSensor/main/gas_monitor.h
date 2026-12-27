#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "mq2.h"

typedef enum {
    GAS_WARMUP,       /* 히터 예열 중 */
    GAS_NEED_CAL,     /* 예열 완료, 기준값 R0가 없음 */
    GAS_CALIBRATING,  /* 깨끗한 공기에서 R0 측정 중 */
    GAS_READY,        /* 측정 시작 가능 */
    GAS_MEASURING,    /* 측정 중, 정상 */
    GAS_ALARM,        /* 측정 중, 가스 경보 */
    GAS_FAULT,        /* 센서 신호 없음 */
} gas_state_t;

typedef enum { CAL_NONE, CAL_OK, CAL_UNSTABLE, CAL_TOO_HIGH, CAL_SAVE_FAILED } cal_result_t;

typedef struct {
    gas_state_t state;
    cal_result_t cal_result;
    mq2_sample_t sample;
    float r0_ohm;       /* 0이면 보정 전 */
    float ratio;        /* Rs/R0, 보정 전에는 0 */
    float ppm;          /* 측정 중에만 유효 */
    float peak_ppm;     /* 이번 측정의 최댓값 */
    int remain_sec;     /* 예열/보정의 남은 시간 */
    uint32_t seq;       /* 샘플 번호 */
} gas_status_t;

esp_err_t gas_monitor_start(void);
void gas_monitor_get(gas_status_t *out);

/* 현재 상태에서 할 수 없는 명령이면 ESP_ERR_INVALID_STATE */
esp_err_t gas_monitor_calibrate(void);
esp_err_t gas_monitor_measure(bool on);
