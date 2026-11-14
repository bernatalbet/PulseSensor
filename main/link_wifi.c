#include "link_wifi.h"
#include "proto.h"

#include <errno.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>

#include "ctrl.h"
#include "stream.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#if __has_include("mdns.h")
#include "mdns.h"
#define HAVE_MDNS 1
#else
#define HAVE_MDNS 0
#endif

static const char *TAG = "wifi";

static bool s_inited, s_started;
static esp_netif_t *s_netif;
static volatile bool s_got_ip;
static volatile bool s_client;
static char s_ssid[33];
static esp_ip4_addr_t s_ip;
static TaskHandle_t s_srv_task;

/* ------------------------------------------------------------------ TCP client io */

typedef struct {
    proto_io_t io;
    int sock;
    SemaphoreHandle_t lock;
} tcp_io_t;

static tcp_io_t s_tio;

static void link_tcp_write(proto_io_t *io, const char *s, size_t n)
{
    tcp_io_t *t = (tcp_io_t *)io;
    xSemaphoreTake(t->lock, portMAX_DELAY);
    while (n > 0 && t->sock >= 0) {
        int w = send(t->sock, s, n, 0);
        if (w <= 0) {
            break;                  /* timeout / error: drop the rest (stream lines are expendable) */
        }
        s += w;
        n -= (size_t)w;
    }
    xSemaphoreGive(t->lock);
}

static void serve_client(int sock)
{
    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    s_tio.sock = sock;
    s_client = true;
    /* Stay in modem sleep: the stream is batched (stream.c), so the radio sleeps
     * between bursts. Host commands may wait up to one beacon interval (~100 ms). */
    proto_printf(&s_tio.io, "#EVT ready\n");

    char line[256];
    size_t len = 0;
    char buf[128];
    for (;;) {
        int n = recv(sock, buf, sizeof(buf), 0);
        if (n <= 0) {
            break;
        }
        for (int i = 0; i < n; i++) {
            char c = buf[i];
            if (c == '\r' || c == '\n') {
                if (len) {
                    line[len] = 0;
                    proto_exec(&s_tio.io, line);
                    len = 0;
                }
            } else if (c >= 0x20 && len < sizeof(line) - 1) {
                line[len++] = c;
            }
        }
    }

    ESP_LOGI(TAG, "client disconnected");
    if (stream_sink() == &s_tio.io) {
        stream_stop();
    }
    ctrl_link_lost();
    xSemaphoreTake(s_tio.lock, portMAX_DELAY);
    s_tio.sock = -1;
    xSemaphoreGive(s_tio.lock);
    s_client = false;
    close(sock);
}

static void server_task(void *arg)
{
    (void)arg;
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(LINK_WIFI_PORT),
                            .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(ls, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(ls, 1) != 0) {
        ESP_LOGE(TAG, "TCP server: bind/listen failed (%d)", errno);
        close(ls);
        s_srv_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "TCP server on port %d", LINK_WIFI_PORT);
    for (;;) {
        struct sockaddr_in peer;
        socklen_t pl = sizeof(peer);
        int cs = accept(ls, (struct sockaddr *)&peer, &pl);
        if (cs < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        ESP_LOGI(TAG, "client connected");
        serve_client(cs);
    }
}

/* ------------------------------------------------------------------ WiFi */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_got_ip = false;
        if (s_started) {
            vTaskDelay(pdMS_TO_TICKS(1000));    /* simple back-off, then retry */
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        s_ip = e->ip_info.ip;
        s_got_ip = true;
        ESP_LOGI(TAG, "connected to '%s', ip " IPSTR, s_ssid, IP2STR(&s_ip));
#if HAVE_MDNS
        static bool mdns_up;
        if (!mdns_up && mdns_init() == ESP_OK) {
            mdns_hostname_set(LINK_WIFI_HOSTNAME);
            mdns_instance_name_set("PulseSensor");
            mdns_service_add(NULL, "_pulsesensor", "_tcp", LINK_WIFI_PORT, NULL, 0);
            mdns_up = true;
        }
#endif
    }
}

static bool load_creds(char *ssid, size_t sn, char *pass, size_t pn)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    bool ok = nvs_get_str(h, "ssid", ssid, &sn) == ESP_OK && ssid[0];
    if (ok && nvs_get_str(h, "pass", pass, &pn) != ESP_OK) {
        pass[0] = 0;
    }
    nvs_close(h);
    return ok;
}

void link_wifi_start(void)
{
    char pass[65] = "";
    if (s_started || !load_creds(s_ssid, sizeof(s_ssid), pass, sizeof(pass))) {
        return;
    }
    if (!s_inited) {
        ESP_ERROR_CHECK(esp_netif_init());
        esp_err_t e = esp_event_loop_create_default();
        if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
            ESP_ERROR_CHECK(e);
        }
        s_netif = esp_netif_create_default_wifi_sta();
        esp_netif_set_hostname(s_netif, LINK_WIFI_HOSTNAME);
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));
        ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
        ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        s_tio.io.write = link_tcp_write;
        s_tio.io.echo = 0;
        s_tio.sock = -1;
        s_tio.lock = xSemaphoreCreateMutex();
        s_inited = true;
    }
    wifi_config_t wc = {0};
    /* fixed-size fields, not necessarily NUL terminated */
    memcpy(wc.sta.ssid, s_ssid, strnlen(s_ssid, sizeof(wc.sta.ssid)));
    memcpy(wc.sta.password, pass, strnlen(pass, sizeof(wc.sta.password)));
    wc.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    s_started = true;
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_wifi_set_max_tx_power(LINK_WIFI_TX_POWER_QDBM);
    if (!s_srv_task) {
        xTaskCreatePinnedToCore(server_task, "tcp_srv", 6144, NULL, 5, &s_srv_task, 0);
    }
    ESP_LOGI(TAG, "connecting to '%s'", s_ssid);
}

void link_wifi_stop(void)
{
    if (s_started) {
        s_started = false;
        esp_wifi_stop();
        s_got_ip = false;
    }
}

bool link_wifi_client_connected(void) { return s_client; }

esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !*ssid || strlen(ssid) > 32 || strlen(pass) > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    esp_err_t e = nvs_open("wifi", NVS_READWRITE, &h);
    if (e != ESP_OK) {
        return e;
    }
    nvs_set_str(h, "ssid", ssid);
    nvs_set_str(h, "pass", pass);
    e = nvs_commit(h);
    nvs_close(h);
    link_wifi_stop();
    link_wifi_start();
    return e;
}

void link_wifi_clear_credentials(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    link_wifi_stop();
    s_ssid[0] = 0;
}

int link_wifi_status(char *buf, size_t n)
{
    int rssi = 0;
    wifi_ap_record_t ap;
    if (s_got_ip && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        rssi = ap.rssi;
    }
    return snprintf(buf, n, "enabled=%d ssid=%s connected=%d ip=" IPSTR " rssi=%d client=%d port=%d mdns=%s",
                    s_started, s_ssid[0] ? s_ssid : "-", s_got_ip, IP2STR(&s_ip), rssi, s_client,
                    LINK_WIFI_PORT, HAVE_MDNS ? LINK_WIFI_HOSTNAME ".local" : "-");
}
