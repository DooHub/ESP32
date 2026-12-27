/* 휴대폰과 통신하는 HTTP 서버
     GET  /                   화면(index.html)
     GET  /api/status         현재 상태와 수치 (JSON)
     POST /api/calibrate      Calibration 시작
     POST /api/measure/start  Measurement 시작
     POST /api/measure/stop   Measurement 정지 */
#include "web_server.h"

#include <stdio.h>
#include "esp_check.h"
#include "esp_http_server.h"
#include "gas_monitor.h"
#include "sdkconfig.h"

static const char *TAG = "web";

/* CMake의 EMBED_TXTFILES가 index.html을 펌웨어에 넣고 이 이름을 만든다. */
extern const char index_html[] asm("_binary_index_html_start");

/* enum 순서와 같아야 한다. */
static const char *const STATE_NAMES[] = {
    [GAS_WARMUP] = "warmup",       [GAS_NEED_CAL] = "need_cal",
    [GAS_CALIBRATING] = "calibrating", [GAS_READY] = "ready",
    [GAS_MEASURING] = "measuring", [GAS_ALARM] = "alarm",
    [GAS_FAULT] = "fault",
};
static const char *const CAL_NAMES[] = {
    [CAL_NONE] = "none", [CAL_OK] = "ok", [CAL_UNSTABLE] = "unstable",
    [CAL_TOO_HIGH] = "too_high", [CAL_SAVE_FAILED] = "save_failed",
};

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, index_html);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    gas_status_t st;
    gas_monitor_get(&st);

    char json[448];
    int n = snprintf(json, sizeof(json),
        "{\"state\":\"%s\",\"cal\":\"%s\",\"remain\":%d,\"seq\":%lu,"
        "\"raw\":%d,\"pin_mv\":%d,\"ao_mv\":%d,"
        "\"rs\":%.0f,\"r0\":%.0f,\"ratio\":%.3f,\"ppm\":%.0f,\"peak\":%.0f,"
        "\"on_ppm\":%d,\"off_ppm\":%d,\"warmup_sec\":%d,\"cal_sec\":%d}",
        STATE_NAMES[st.state], CAL_NAMES[st.cal_result], st.remain_sec, (unsigned long)st.seq,
        st.sample.raw, st.sample.pin_mv, st.sample.ao_mv,
        st.sample.rs_ohm, st.r0_ohm, st.ratio, st.ppm, st.peak_ppm,
        CONFIG_GAS_ALARM_ON_PPM, CONFIG_GAS_ALARM_OFF_PPM,
        CONFIG_GAS_WARMUP_SEC, CONFIG_GAS_CALIBRATION_SEC);
    if (n < 0 || n >= (int)sizeof(json)) {
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, n);
}

/* 명령 성공이면 최신 상태를, 지금 할 수 없는 명령이면 409를 돌려준다. */
static esp_err_t reply_command(httpd_req_t *req, esp_err_t result)
{
    if (result != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "not allowed in the current state");
    }
    return status_handler(req);
}

static esp_err_t calibrate_handler(httpd_req_t *req)
{
    return reply_command(req, gas_monitor_calibrate());
}

static esp_err_t measure_start_handler(httpd_req_t *req)
{
    return reply_command(req, gas_monitor_measure(true));
}

static esp_err_t measure_stop_handler(httpd_req_t *req)
{
    return reply_command(req, gas_monitor_measure(false));
}

esp_err_t web_server_start(void)
{
    static const httpd_uri_t routes[] = {
        { .uri = "/",                  .method = HTTP_GET,  .handler = index_handler },
        { .uri = "/api/status",        .method = HTTP_GET,  .handler = status_handler },
        { .uri = "/api/calibrate",     .method = HTTP_POST, .handler = calibrate_handler },
        { .uri = "/api/measure/start", .method = HTTP_POST, .handler = measure_start_handler },
        { .uri = "/api/measure/stop",  .method = HTTP_POST, .handler = measure_stop_handler },
    };

    httpd_handle_t server;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.lru_purge_enable = true;   /* 연결이 가득 차면 오래된 것부터 닫는다 */
    ESP_RETURN_ON_ERROR(httpd_start(&server, &cfg), TAG, "start");
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server, &routes[i]), TAG, "route");
    }
    return ESP_OK;
}
