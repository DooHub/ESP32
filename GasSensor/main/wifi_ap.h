#pragma once
#include "esp_err.h"

/* ESP32가 직접 WiFi를 만든다. 휴대폰은 http://192.168.4.1 로 접속한다. */
esp_err_t wifi_ap_start(void);
