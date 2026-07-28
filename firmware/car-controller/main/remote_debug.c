#include "remote_debug.h"
#include "wifi_config.h"

#include <string.h>
#include <stdarg.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "mdns.h"
#include "esp_https_ota.h"
#include "esp_ota_ops.h"

#define TAG "RDBG"
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static EventGroupHandle_t s_wifi_evt;
static int s_retry = 0;
static char s_ip[16] = {0};

static int s_client_sock = -1;
static SemaphoreHandle_t s_log_mutex = NULL;
static SemaphoreHandle_t s_sock_mutex = NULL;
static cmd_handler_t s_handler = NULL;

typedef int (*vprintf_like_t)(const char *, va_list);
static vprintf_like_t s_prev_log = NULL;

static void set_client_sock(int sock)
{
    xSemaphoreTake(s_sock_mutex, portMAX_DELAY);
    if (s_client_sock >= 0 && sock != s_client_sock) {
        close(s_client_sock);
    }
    s_client_sock = sock;
    xSemaphoreGive(s_sock_mutex);
}

static int get_client_sock(void)
{
    int s;
    xSemaphoreTake(s_sock_mutex, portMAX_DELAY);
    s = s_client_sock;
    xSemaphoreGive(s_sock_mutex);
    return s;
}

static void tcp_send(const char *data, int len)
{
    int s = get_client_sock();
    if (s < 0) return;
    xSemaphoreTake(s_log_mutex, portMAX_DELAY);
    if (write(s, data, len) < 0) {
        ESP_LOGW(TAG, "client write failed, closing");
        set_client_sock(-1);
    }
    xSemaphoreGive(s_log_mutex);
}

static int log_redirect(const char *fmt, va_list ap)
{
    va_list ap2;
    va_copy(ap2, ap);
    char buf[256];
    int n = vsnprintf(buf, sizeof(buf), fmt, ap2);
    va_end(ap2);
    tcp_send(buf, n);
    if (s_prev_log) {
        s_prev_log(fmt, ap);
    }
    return n;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry < 20) {
            esp_wifi_connect();
            s_retry++;
            ESP_LOGI(TAG, "retry wifi (%d)", s_retry);
        } else {
            xEventGroupSetBits(s_wifi_evt, WIFI_FAIL_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        s_retry = 0;
        ESP_LOGI(TAG, "wifi connected, ip=%s", s_ip);
        xEventGroupSetBits(s_wifi_evt, WIFI_CONNECTED_BIT);
    }
}

static void wifi_start(void)
{
    s_wifi_evt = xEventGroupCreate();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t any, got;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, &any));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, &got));

    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, CAR_WIFI_SSID, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, CAR_WIFI_PASS, sizeof(wc.sta.password) - 1);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(s_wifi_evt,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));
    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "ready on %s, debug port %d", s_ip, CAR_DEBUG_PORT);
    } else {
        ESP_LOGW(TAG, "wifi not connected, remote debug disabled (will retry)");
    }
}

static void do_ota(const char *url)
{
    ESP_LOGI(TAG, "OTA start: %s", url);
    esp_http_client_config_t http_cfg = {
        .url = url,
        .timeout_ms = 30000,
        .buffer_size = 4096,
        .buffer_size_tx = 4096,
    };
    esp_https_ota_config_t ota_cfg = { .http_config = &http_cfg };
    esp_err_t err = esp_https_ota(&ota_cfg);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "OTA success, restarting...");
        vTaskDelay(pdMS_TO_TICKS(300));
        esp_restart();
    } else {
        ESP_LOGE(TAG, "OTA failed: 0x%x", err);
    }
}

static void tcp_server_task(void *arg)
{
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in dst = {
        .sin_family = AF_INET,
        .sin_port = htons(CAR_DEBUG_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(srv, (struct sockaddr *)&dst, sizeof(dst)) != 0) {
        ESP_LOGE(TAG, "bind %d failed", CAR_DEBUG_PORT);
        vTaskDelete(NULL);
        return;
    }
    listen(srv, 1);
    ESP_LOGI(TAG, "TCP debug server on port %d", CAR_DEBUG_PORT);

    char rxbuf[160];
    while (1) {
        struct sockaddr_in src;
        socklen_t slen = sizeof(src);
        int cli = accept(srv, (struct sockaddr *)&src, &slen);
        if (cli < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        struct timeval to = { .tv_sec = 0, .tv_usec = 50000 };
        setsockopt(cli, SOL_SOCKET, SO_SNDTIMEO, &to, sizeof(to));
        set_client_sock(cli);
        ESP_LOGI(TAG, "client %s:%d connected", inet_ntoa(src.sin_addr), src.sin_port);

        int pos = 0;
        while (1) {
            uint8_t ch;
            int n = recv(cli, &ch, 1, 0);
            if (n <= 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            if (ch == '\n' || ch == '\r') {
                if (pos > 0) {
                    rxbuf[pos] = 0;
                    if (strncmp(rxbuf, "OTA ", 4) == 0) {
                        do_ota(rxbuf + 4);
                        tcp_send("OTA result logged above\n", 24);
                    } else if (strncmp(rxbuf, "reboot", 6) == 0) {
                        tcp_send("rebooting\n", 10);
                        vTaskDelay(pdMS_TO_TICKS(200));
                        esp_restart();
                    } else if (strncmp(rxbuf, "bye", 3) == 0) {
                        tcp_send("bye\n", 4);
                        break;
                    } else if (s_handler) {
                        char reply[160];
                        reply[0] = 0;
                        s_handler(rxbuf, reply, sizeof(reply));
                        int rl = strlen(reply);
                        if (rl > 0) {
                            if (reply[rl - 1] != '\n') {
                                if (rl < (int)sizeof(reply) - 1) {
                                    reply[rl] = '\n';
                                    reply[rl + 1] = 0;
                                    rl++;
                                }
                            }
                            tcp_send(reply, rl);
                        }
                    }
                    pos = 0;
                }
            } else if (pos < (int)sizeof(rxbuf) - 1) {
                rxbuf[pos++] = ch;
            }
        }
        set_client_sock(-1);
        ESP_LOGI(TAG, "client disconnected");
    }
}

void remote_debug_init(cmd_handler_t handler)
{
    s_handler = handler;
    s_log_mutex = xSemaphoreCreateMutex();
    s_sock_mutex = xSemaphoreCreateMutex();

    esp_err_t nvs = nvs_flash_init();
    if (nvs == ESP_ERR_NVS_NO_FREE_PAGES || nvs == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_prev_log = esp_log_set_vprintf(log_redirect);

    wifi_start();

    mdns_init();
    mdns_hostname_set(CAR_MDNS_NAME);
    mdns_service_add(CAR_MDNS_NAME, "_tcp", CAR_MDNS_NAME, CAR_DEBUG_PORT, NULL, 0);
    ESP_LOGI(TAG, "mDNS: %s.local", CAR_MDNS_NAME);

    xTaskCreate(tcp_server_task, "tcpsrv", 8192, NULL, 4, NULL);
}
