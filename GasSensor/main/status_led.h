#pragma once
#include "esp_err.h"

/* 내장 RGB LED로 현재 상태를 표시하는 Task를 시작한다. */
esp_err_t status_led_start(void);
