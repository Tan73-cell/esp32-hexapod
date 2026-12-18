#include "robot_wifi.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>
#include <string.h>

#include "sdkconfig.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "robot_control.h"

#define ROBOT_WIFI_SSID      "HexapodRobot"
#define ROBOT_WIFI_PASSWORD  CONFIG_HEXAPOD_AP_PASSWORD
#define ROBOT_WIFI_CHANNEL   1U
#define ROBOT_WIFI_MAX_STA   4U

static const char *TAG = "ROBOT_WIFI";
static httpd_handle_t s_http_server;
extern const char page[] asm("_binary_index_html_start");

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, page);
}

static esp_err_t send_status(httpd_req_t *req, bool ws)
{
    static const char *names[] = {
        "locked", "arming", "ready", "walking", "stopping", "halted", "fault"
    };
    RobotStatus s = RobotControl_Status();
    char buf[256];
    int n = snprintf(buf, sizeof(buf),
        "{\"mode\":\"%s\",\"epoch\":%lu,\"tick\":%lu,\"busy\":%d,"
        "\"error\":%d,\"board\":%u,\"off\":%d}",
        names[s.mode], (unsigned long)s.epoch, (unsigned long)xTaskGetTickCount(),
        s.owner >= 0 && s.owner != httpd_req_to_sockfd(req),
        s.error, s.failed_board, s.off_confirmed);
    if (n < 0 || (size_t)n >= sizeof(buf)) return ESP_FAIL;
    if (ws) {
        httpd_ws_frame_t out = {.type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)buf,
                                .len = (size_t)n};
        return httpd_ws_send_frame(req, &out);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, n);
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    return send_status(req, false);
}

static esp_err_t stop_handler(httpd_req_t *req)
{
    RobotControl_Stop(-1);
    return send_status(req, false);
}

// ASCII frames: A epoch tick, D epoch tick forward left yaw speed.
// Echo a recent server tick to reject commands delayed in the TCP queue.
static bool handle_motion(int fd, char *data)
{
    char op = data[0];
    if (op != 'A' && op != 'D') return false;
    char *end = data + 1;
    if (*end != ' ') return false;
    unsigned long epoch = strtoul(end+1, &end, 10);
    if (*end != ' ') return false;
    unsigned long tick = strtoul(end+1, &end, 10);
    if ((TickType_t)(xTaskGetTickCount() - tick) > pdMS_TO_TICKS(350)) return false;
    if (op == 'A') return !*end && RobotControl_Arm(fd, epoch);
    int axes[4];
    for (int i = 0; i < 4; i++) {
        if (*end != ' ') return false;
        char *start = end + 1;
        long value = strtol(start, &end, 10);
        if (end == start || value < -100 || value > 100) return false;
        axes[i] = (int)value;
    }
    return !*end && RobotControl_Drive(fd, epoch, axes[0], axes[1], axes[2], axes[3]);
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) return ESP_OK;
    int fd = httpd_req_to_sockfd(req);
    char msg[64] = {0};
    httpd_ws_frame_t frame = {.payload = (uint8_t *)msg};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, sizeof(msg)-1);
    if (err != ESP_OK || frame.type != HTTPD_WS_TYPE_TEXT || !frame.final ||
        !frame.len || memchr(msg, 0, frame.len)) {
        RobotControl_Stop(fd);
        return ESP_FAIL;
    }
    if (!strcmp(msg, "X")) RobotControl_EmergencyStop();
    else if (!strcmp(msg, "S")) RobotControl_Stop(fd);
    else if (strcmp(msg, "?") && !handle_motion(fd, msg)) RobotControl_Stop(fd);
    return send_status(req, true);
}

static void close_session(httpd_handle_t server, int fd)
{
    (void)server;
    RobotControl_Stop(fd);
    close(fd);
}

static void wifi_event_handler(
    void *argument,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data)
{
    (void)argument;
    (void)event_base;

    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const wifi_event_ap_staconnected_t *event = event_data;
        ESP_LOGI(TAG,
                 "Phone connected: " MACSTR ", AID=%d",
                 MAC2STR(event->mac),
                 event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const wifi_event_ap_stadisconnected_t *event = event_data;
        ESP_LOGI(TAG,
                 "Phone disconnected: " MACSTR ", AID=%d, reason=%d",
                 MAC2STR(event->mac),
                 event->aid,
                 event->reason);
        // Socket closure or the command timeout stops only the driving client.
    }
}

static esp_err_t init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }

    return err;
}

static esp_err_t start_softap(void)
{
    const size_t password_bytes = sizeof(ROBOT_WIFI_PASSWORD) - 1U;
    if (password_bytes < 8 || password_bytes > 63) {
        ESP_LOGE(TAG, "Set an 8-63 byte SoftAP password in menuconfig > Hexapod Wi-Fi");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = init_nvs();
    if (err != ESP_OK) {
        return err;
    }

    err = esp_netif_init();
    if (err != ESP_OK) {
        return err;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    if (esp_netif_create_default_wifi_ap() == NULL) {
        return ESP_FAIL;
    }

    wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_config);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_event_handler_instance_register(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        wifi_event_handler,
        NULL,
        NULL);
    if (err != ESP_OK) {
        return err;
    }

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = ROBOT_WIFI_SSID,
            .ssid_len = sizeof(ROBOT_WIFI_SSID) - 1U,
            .channel = ROBOT_WIFI_CHANNEL,
            .max_connection = ROBOT_WIFI_MAX_STA,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = {
                .required = false,
            },
        },
    };

    memcpy(wifi_config.ap.password, ROBOT_WIFI_PASSWORD, password_bytes);
    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "SoftAP started: %s", ROBOT_WIFI_SSID);
    return ESP_OK;
}

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;
    config.close_fn = close_session;
    config.stack_size = 6144;
    config.recv_wait_timeout = 1;
    config.send_wait_timeout = 1;
    static const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = root_get_handler},
        {.uri = "/status", .method = HTTP_GET, .handler = status_get_handler},
        {.uri = "/stop", .method = HTTP_GET, .handler = stop_handler},
        {.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true}
    };
    esp_err_t err = httpd_start(&s_http_server, &config);
    if (err != ESP_OK) {
        s_http_server = NULL;
        return err;
    }
    for (size_t i = 0; i < sizeof(routes)/sizeof(routes[0]); i++) {
        err = httpd_register_uri_handler(s_http_server, &routes[i]);
        if (err != ESP_OK) break;
    }
    if (err != ESP_OK) {
        (void)httpd_stop(s_http_server);
        s_http_server = NULL;
    }

    return err;
}

esp_err_t RobotWifi_Start(void)
{
    if (s_http_server != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = start_softap();
    if (err != ESP_OK) {
        return err;
    }

    err = start_http_server();
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "Control page: http://192.168.4.1");
    return ESP_OK;
}
