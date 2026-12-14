#include "link_wifi.h"
#include "proto.h"
#include "proto_args.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>

#include "ctrl.h"
#include "stream.h"
#include "sys.h"

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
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

static volatile bool s_client;

/* ------------------------------------------------------------------ TCP client io */

typedef struct {
    proto_io_t io;
    int sock;
    SemaphoreHandle_t lock;
    bool cut;                       /* the last write stopped inside a line */
    bool reply_failed;              /* ... and so did the last reply */
} tcp_io_t;

static tcp_io_t s_tio;
static TaskHandle_t s_srv_task;

/* Called by the server task (replies) and by the stream task, which has the higher
 * priority. On a bad link only the first failing write may block (SO_SNDTIMEO, ~1 s in
 * practice). Until data flows again the following ones give up at once: otherwise the
 * stream would keep the lock and the server task could not notice that the client is gone. */
static void link_tcp_write(proto_io_t *io, const char *s, size_t n)
{
    tcp_io_t *t = (tcp_io_t *)io;
    bool reply = xTaskGetCurrentTaskHandle() == s_srv_task;
    xSemaphoreTake(t->lock, portMAX_DELAY);
    if (t->cut && n > 0 && t->sock >= 0) {
        /* End the broken line first, or it would swallow the next one (maybe a reply).
         * A reply is worth one more wait, stream data is not. */
        int flags = reply && !t->reply_failed ? 0 : MSG_DONTWAIT;
        t->cut = send(t->sock, "\n", 1, flags) != 1;
    }
    while (n > 0 && t->sock >= 0 && !t->cut) {
        int w = send(t->sock, s, n, 0);
        if (w <= 0) {
            t->cut = true;
            break;
        }
        s += w;
        n -= (size_t)w;
    }
    if (reply) {
        t->reply_failed = t->cut;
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

    struct timeval rtv = {.tv_sec = LINK_WIFI_SILENCE_S, .tv_usec = 0};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));

    s_tio.cut = s_tio.reply_failed = false;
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
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            ESP_LOGW(TAG, "client silent for %d s: link lost", LINK_WIFI_SILENCE_S);
            /* abort: don't keep resending the buffered stream to it for minutes */
            struct linger lg = {.l_onoff = 1, .l_linger = 0};
            setsockopt(sock, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
            break;
        }
        if (n <= 0) {
            ESP_LOGI(TAG, "client disconnected");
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

    if (stream_sink() == &s_tio.io) {
        stream_stop();
    }
    xSemaphoreTake(s_tio.lock, portMAX_DELAY);
    s_tio.sock = -1;
    xSemaphoreGive(s_tio.lock);
    close(sock);
    /* Arms to the top, also when the client said "stream off" first: that ends the control
     * with the arms where they are. Still counts as a client, so the device stays awake. */
    if (stream_active()) {
        ctrl_link_lost();           /* a USB host is streaming: don't end its control */
    } else {
        sys_park();
    }
    s_client = false;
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

/* ------------------------------------------------------------------ saved networks */

typedef struct {
    char ssid[33];
    char pass[65];
} net_t;

static net_t s_nets[LINK_WIFI_MAX_NETS];        /* packed: an empty ssid ends the list */
static SemaphoreHandle_t s_nets_lock;
static char s_name[LINK_WIFI_NAME_MAX + 1] = LINK_WIFI_HOSTNAME;

static int nets_find(const char *ssid)          /* call with s_nets_lock held */
{
    for (int i = 0; i < LINK_WIFI_MAX_NETS && s_nets[i].ssid[0]; i++) {
        if (!strcmp(s_nets[i].ssid, ssid)) {
            return i;
        }
    }
    return -1;
}

static int nets_count(void)
{
    int n = 0;
    while (n < LINK_WIFI_MAX_NETS && s_nets[n].ssid[0]) {
        n++;
    }
    return n;
}

static esp_err_t nets_save(void)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open("wifi", NVS_READWRITE, &h);
    if (e != ESP_OK) {
        return e;
    }
    e = nvs_set_blob(h, "nets", s_nets, sizeof(s_nets));
    if (e == ESP_OK) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return e;
}

static void nets_load(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t nn = sizeof(s_name);
    if (nvs_get_str(h, "name", s_name, &nn) != ESP_OK) {
        strlcpy(s_name, LINK_WIFI_HOSTNAME, sizeof(s_name));
    }
    size_t n = sizeof(s_nets);
    if (nvs_get_blob(h, "nets", s_nets, &n) != ESP_OK || n != sizeof(s_nets)) {
        memset(s_nets, 0, sizeof(s_nets));
        /* single network stored by older firmware */
        size_t sn = sizeof(s_nets[0].ssid), pn = sizeof(s_nets[0].pass);
        if (nvs_get_str(h, "ssid", s_nets[0].ssid, &sn) != ESP_OK ||
            nvs_get_str(h, "pass", s_nets[0].pass, &pn) != ESP_OK) {
            memset(s_nets, 0, sizeof(s_nets));
        }
    }
    nvs_close(h);
}

/* ------------------------------------------------------------------ WiFi */

#define BIT_KICK    BIT0        /* saved networks changed: reconnect */
#define BIT_GOT_IP  BIT1
#define BIT_DISC    BIT2

#define CONNECT_TIMEOUT_MS  15000
#define RETRY_MIN_MS        2000
#define RETRY_MAX_MS        10000
#define SCAN_MAX_AP         32
#define TX_ADAPT_MS         5000

static EventGroupHandle_t s_ev;
static SemaphoreHandle_t s_radio;       /* scan and connect exclude each other */
static bool s_inited, s_on;             /* driver initialized / started (under s_radio) */
static volatile bool s_stop;
static volatile bool s_got_ip;
static volatile uint8_t s_reason;       /* last disconnect reason */
static const char *volatile s_state = "off";
static esp_ip4_addr_t s_ip;
static esp_netif_t *s_netif;
static bool s_mdns_up;
static char s_ssid[33];                 /* network in use or being tried */
static char s_want[33];                 /* try this one first (wifi set) */
static char s_err_ssid[33];
static const char *volatile s_err = "-";

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        s_got_ip = false;
        xEventGroupSetBits(s_ev, BIT_DISC);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        s_ip = ((ip_event_got_ip_t *)data)->ip_info.ip;
        s_got_ip = true;
        xEventGroupSetBits(s_ev, BIT_GOT_IP);
#if HAVE_MDNS
        if (!s_mdns_up && mdns_init() == ESP_OK) {
            mdns_hostname_set(s_name);
            mdns_instance_name_set("PulseSensor");
            mdns_service_add(NULL, "_pulsesensor", "_tcp", LINK_WIFI_PORT, NULL, 0);
            s_mdns_up = true;
        }
#endif
    }
}

static esp_err_t radio_on(void)         /* call with s_radio held */
{
    if (s_stop) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_on) {
        return ESP_OK;
    }
    if (!s_inited) {
        ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
        esp_err_t e = esp_event_loop_create_default();
        if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
            return e;
        }
        if (!s_netif) {
            s_netif = esp_netif_create_default_wifi_sta();
            esp_netif_set_hostname(s_netif, s_name);
        }
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "wifi init");
        ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
        ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
        ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        s_tio.io.write = link_tcp_write;
        s_tio.sock = -1;
        s_tio.lock = xSemaphoreCreateMutex();
        xTaskCreatePinnedToCore(server_task, "tcp_srv", 6144, NULL, 5, &s_srv_task, 0);
        s_inited = true;
    }
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi start");
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    esp_wifi_set_max_tx_power(LINK_WIFI_TX_MAX_QDBM);
    s_on = true;
    return ESP_OK;
}

/* Full power only when the signal is weak. The path loss is the same both ways, so the
 * router's signal tells how well it hears us. */
static void adapt_tx_power(void)
{
    static int now;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        return;
    }
    int p = ap.rssi >= -55 ? LINK_WIFI_TX_MIN_QDBM : ap.rssi <= -62 ? LINK_WIFI_TX_MAX_QDBM : now;
    if (p && esp_wifi_set_max_tx_power(p) == ESP_OK && p != now) {
        ESP_LOGI(TAG, "signal %d dBm: TX power %d.%d dBm", ap.rssi, p / 4, p % 4 * 25);
        now = p;
    }
}

static void radio_off(void)             /* call with s_radio held */
{
    if (s_on) {
        esp_wifi_stop();
        s_on = false;
        s_got_ip = false;
    }
}

/* Strongest first. The caller frees *out. */
static esp_err_t scan(wifi_ap_record_t **out, uint16_t *n)
{
    *out = NULL;
    *n = SCAN_MAX_AP;
    wifi_scan_config_t sc = {0};
    ESP_RETURN_ON_ERROR(esp_wifi_scan_start(&sc, true), TAG, "scan");
    wifi_ap_record_t *ap = calloc(SCAN_MAX_AP, sizeof(*ap));
    if (!ap) {
        esp_wifi_clear_ap_list();
        return ESP_ERR_NO_MEM;
    }
    esp_err_t e = esp_wifi_scan_get_ap_records(n, ap);
    if (e != ESP_OK) {
        free(ap);
        return e;
    }
    *out = ap;
    return ESP_OK;
}

static const char *reason_str(uint8_t r)
{
    switch (r) {
    case WIFI_REASON_MIC_FAILURE:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_AUTH_FAIL:
        return "password";
    case WIFI_REASON_NO_AP_FOUND:
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
        return "not_found";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
    case WIFI_REASON_802_1X_AUTH_FAILED:
        return "security";
    default:
        return "refused";
    }
}

/* Connect to a saved network and wait for an IP. channel 0 = unknown. */
static bool try_connect(const char *ssid, uint8_t channel)
{
    wifi_config_t wc = {0};
    xSemaphoreTake(s_nets_lock, portMAX_DELAY);
    int i = nets_find(ssid);
    if (i >= 0) {
        /* fixed-size fields, not necessarily NUL terminated */
        memcpy(wc.sta.ssid, s_nets[i].ssid, strnlen(s_nets[i].ssid, sizeof(wc.sta.ssid)));
        memcpy(wc.sta.password, s_nets[i].pass, strnlen(s_nets[i].pass, sizeof(wc.sta.password)));
        strlcpy(s_ssid, s_nets[i].ssid, sizeof(s_ssid));
    }
    xSemaphoreGive(s_nets_lock);
    if (i < 0) {
        return false;
    }
    wc.sta.threshold.authmode = wc.sta.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    wc.sta.channel = channel;

    s_state = "connecting";
    ESP_LOGI(TAG, "connecting to '%s'", s_ssid);
    const char *err = "refused";
    if (esp_wifi_set_config(WIFI_IF_STA, &wc) == ESP_OK) {
        for (int k = 0; k < 2; k++) {       /* the first try after a wake often just times out */
            xEventGroupClearBits(s_ev, BIT_GOT_IP | BIT_DISC);
            if (esp_wifi_connect() != ESP_OK) {
                break;
            }
            EventBits_t b = xEventGroupWaitBits(s_ev, BIT_GOT_IP | BIT_DISC | BIT_KICK, pdFALSE, pdFALSE,
                                                pdMS_TO_TICKS(CONNECT_TIMEOUT_MS));
            if (b & BIT_GOT_IP) {
                s_state = "connected";
                if (!strcmp(s_err_ssid, s_ssid)) {
                    s_err = "-";
                    s_err_ssid[0] = 0;
                }
                ESP_LOGI(TAG, "connected to '%s', ip " IPSTR, s_ssid, IP2STR(&s_ip));
                return true;
            }
            if (b & BIT_KICK) {             /* the user changed the networks meanwhile */
                esp_wifi_disconnect();
                return false;
            }
            if (!(b & BIT_DISC)) {          /* joined, but no DHCP answer */
                esp_wifi_disconnect();
                err = "no_ip";
                break;
            }
            err = reason_str(s_reason);
            if (s_reason == WIFI_REASON_NO_AP_FOUND) {
                break;
            }
        }
    }
    ESP_LOGW(TAG, "'%s': %s (reason %d)", s_ssid, err, s_reason);
    strlcpy(s_err_ssid, s_ssid, sizeof(s_err_ssid));
    s_err = err;
    return false;
}

static bool kicked(void) { return s_stop || (xEventGroupGetBits(s_ev) & BIT_KICK); }

/* Strongest saved network first. If none is visible, one of them is tried anyway,
 * in turns: it may be hidden. */
static bool connect_best(void)
{
    static int turn;
    char names[LINK_WIFI_MAX_NETS][33];
    int n = link_wifi_saved(names);
    if (n <= 1) {
        return n == 1 && try_connect(names[0], 0);      /* no scan needed */
    }
    s_state = "scanning";
    wifi_ap_record_t *ap;
    uint16_t na;
    if (scan(&ap, &na) != ESP_OK) {
        return false;
    }
    bool tried[LINK_WIFI_MAX_NETS] = {0}, any = false, ok = false;
    for (int i = 0; i < na && !ok && !kicked(); i++) {
        for (int k = 0; k < n; k++) {
            if (!tried[k] && !strcmp((char *)ap[i].ssid, names[k])) {
                tried[k] = any = true;
                ok = try_connect(names[k], ap[i].primary);
                break;
            }
        }
    }
    free(ap);
    if (!any && !kicked()) {
        ok = try_connect(names[turn++ % n], 0);
    }
    return ok;
}

/* Owns the connection: picks a network, reconnects after a loss. */
static void wifi_task(void *arg)
{
    (void)arg;
    uint32_t retry_ms = RETRY_MIN_MS;
    TickType_t wait = 0;                /* first pass: connect right away */
    for (;;) {
        EventBits_t b = xEventGroupWaitBits(s_ev, BIT_KICK | BIT_DISC, pdTRUE, pdFALSE, wait);
        if (s_stop) {
            vTaskDelete(NULL);
        }
        if (b & BIT_KICK) {
            retry_ms = RETRY_MIN_MS;
            vTaskDelay(pdMS_TO_TICKS(300));     /* let the reply reach a WiFi client first */
        } else if (s_got_ip) {
            adapt_tx_power();
            wait = pdMS_TO_TICKS(TX_ADAPT_MS);
            continue;
        }

        xSemaphoreTake(s_radio, portMAX_DELAY);
        char want[33];
        xSemaphoreTake(s_nets_lock, portMAX_DELAY);
        int n = nets_count();
        strlcpy(want, s_want, sizeof(want));
        s_want[0] = 0;
        xSemaphoreGive(s_nets_lock);

        bool ok = false;
        if (b & BIT_KICK) {
            if (s_got_ip) {
                xEventGroupClearBits(s_ev, BIT_DISC);
                if (esp_wifi_disconnect() == ESP_OK) {
                    xEventGroupWaitBits(s_ev, BIT_DISC, pdTRUE, pdFALSE, pdMS_TO_TICKS(1000));
                }
            }
            s_got_ip = false;
        }
        if (n == 0) {
            radio_off();
            s_ssid[0] = 0;
            s_state = "off";
            wait = portMAX_DELAY;
        } else {
            ok = radio_on() == ESP_OK && ((want[0] && try_connect(want, 0)) || (!kicked() && connect_best()));
            if (ok) {
                wait = 0;
                retry_ms = RETRY_MIN_MS;
            } else {
                s_state = "waiting";
                wait = pdMS_TO_TICKS(retry_ms);
                retry_ms = retry_ms * 2 > RETRY_MAX_MS ? RETRY_MAX_MS : retry_ms * 2;
                xEventGroupClearBits(s_ev, BIT_DISC);   /* ours: wait before the next try */
            }
        }
        xSemaphoreGive(s_radio);
    }
}

/* ------------------------------------------------------------------ API */

void link_wifi_start(void)
{
    if (s_ev) {
        return;
    }
    nets_load();
    s_nets_lock = xSemaphoreCreateMutex();
    s_radio = xSemaphoreCreateMutex();
    s_ev = xEventGroupCreate();
    xTaskCreatePinnedToCore(wifi_task, "wifi_mgr", 5120, NULL, 4, NULL, 0);
}

void link_wifi_stop(void)
{
    if (!s_ev) {
        return;
    }
    s_stop = true;
    xEventGroupSetBits(s_ev, BIT_KICK);     /* ends a connection attempt */
    if (s_on) {
        esp_wifi_stop();
    }
    s_got_ip = false;
}

void link_wifi_name(char out[LINK_WIFI_NAME_BUF])
{
    strlcpy(out, s_name, LINK_WIFI_NAME_BUF);
#if HAVE_MDNS
    char m[MDNS_NAME_BUF_LEN];
    if (s_mdns_up && mdns_hostname_get(m) == ESP_OK && m[0]) {
        strlcpy(out, m, LINK_WIFI_NAME_BUF);
    }
#endif
}

esp_err_t link_wifi_set_name(const char *name)
{
    char v[LINK_WIFI_NAME_MAX + 1];
    size_t n = strlen(name);
    if (n < 1 || n > LINK_WIFI_NAME_MAX || name[0] == '-' || name[n - 1] == '-') {
        return ESP_ERR_INVALID_ARG;
    }
    for (size_t i = 0; i <= n; i++) {
        char c = name[i];
        v[i] = c >= 'A' && c <= 'Z' ? (char)(c + 32) : c;
        if (c && !(v[i] >= 'a' && v[i] <= 'z') && !(c >= '0' && c <= '9') && c != '-') {
            return ESP_ERR_INVALID_ARG;
        }
    }
    nvs_handle_t h;
    esp_err_t e = nvs_open("wifi", NVS_READWRITE, &h);
    if (e != ESP_OK) {
        return e;
    }
    e = nvs_set_str(h, "name", v);
    if (e == ESP_OK) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    if (e != ESP_OK) {
        return e;
    }
    strlcpy(s_name, v, sizeof(s_name));
    if (s_netif) {
        esp_netif_set_hostname(s_netif, s_name);    /* the router learns it at the next connection */
    }
#if HAVE_MDNS
    if (s_mdns_up) {
        e = mdns_hostname_set(s_name);
    }
#endif
    return e;
}

bool link_wifi_client_connected(void) { return s_client; }

esp_err_t link_wifi_set(const char *ssid, const char *pass)
{
    size_t sl = strlen(ssid), pl = strlen(pass);
    if (sl < 1 || sl > 32 || (pl != 0 && pl < 8) || pl > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_ev) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_nets_lock, portMAX_DELAY);
    int i = nets_find(ssid);
    if (i < 0) {
        i = nets_count();
    }
    esp_err_t e = ESP_ERR_NO_MEM;
    if (i < LINK_WIFI_MAX_NETS) {
        memset(&s_nets[i], 0, sizeof(s_nets[i]));
        strlcpy(s_nets[i].ssid, ssid, sizeof(s_nets[i].ssid));
        strlcpy(s_nets[i].pass, pass, sizeof(s_nets[i].pass));
        strlcpy(s_want, ssid, sizeof(s_want));
        s_err = "-";
        s_err_ssid[0] = 0;
        s_state = "connecting";
        e = nets_save();
    }
    xSemaphoreGive(s_nets_lock);
    if (i < LINK_WIFI_MAX_NETS) {
        xEventGroupSetBits(s_ev, BIT_KICK);
    }
    return e;
}

esp_err_t link_wifi_forget(const char *ssid)
{
    if (!s_ev) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t e = ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_nets_lock, portMAX_DELAY);
    bool current = !ssid || !strcmp(ssid, s_ssid);
    if (!ssid) {
        memset(s_nets, 0, sizeof(s_nets));
        e = nets_save();
    } else {
        int i = nets_find(ssid);
        if (i >= 0) {
            memmove(&s_nets[i], &s_nets[i + 1], (size_t)(LINK_WIFI_MAX_NETS - 1 - i) * sizeof(s_nets[0]));
            memset(&s_nets[LINK_WIFI_MAX_NETS - 1], 0, sizeof(s_nets[0]));
            e = nets_save();
        }
    }
    if (e == ESP_OK && (!ssid || !strcmp(ssid, s_err_ssid))) {
        s_err = "-";
        s_err_ssid[0] = 0;
    }
    xSemaphoreGive(s_nets_lock);
    if (e == ESP_OK && current) {
        xEventGroupSetBits(s_ev, BIT_KICK);
    }
    return e;
}

int link_wifi_saved(char ssid[LINK_WIFI_MAX_NETS][33])
{
    if (!s_ev) {
        return 0;
    }
    xSemaphoreTake(s_nets_lock, portMAX_DELAY);
    int n = nets_count();
    for (int i = 0; i < n; i++) {
        strlcpy(ssid[i], s_nets[i].ssid, 33);
    }
    xSemaphoreGive(s_nets_lock);
    return n;
}

static const char *auth_str(wifi_auth_mode_t a)
{
    switch (a) {
    case WIFI_AUTH_OPEN:            return "open";
    case WIFI_AUTH_WEP:             return "wep";
    case WIFI_AUTH_WPA_PSK:         return "wpa";
    case WIFI_AUTH_WPA2_PSK:
    case WIFI_AUTH_WPA_WPA2_PSK:    return "wpa2";
    case WIFI_AUTH_WPA3_PSK:
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "wpa3";
    case WIFI_AUTH_WPA_ENTERPRISE:
    case WIFI_AUTH_WPA2_ENTERPRISE:
    case WIFI_AUTH_WPA3_ENTERPRISE:
    case WIFI_AUTH_WPA2_WPA3_ENTERPRISE:
    case WIFI_AUTH_WPA3_ENT_192:    return "enterprise";
    default:                        return "other";
    }
}

esp_err_t link_wifi_scan(link_wifi_net_t *out, int max, int *n)
{
    *n = 0;
    if (!s_ev) {
        return ESP_ERR_INVALID_STATE;
    }
    /* A connection attempt in progress holds the radio: wait for the retry pause. */
    if (xSemaphoreTake(s_radio, pdMS_TO_TICKS(35000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    wifi_ap_record_t *ap = NULL;
    uint16_t na = 0;
    esp_err_t e = radio_on();
    if (e == ESP_OK) {
        e = scan(&ap, &na);
    }
    xSemaphoreTake(s_nets_lock, portMAX_DELAY);
    for (int i = 0; e == ESP_OK && i < na && *n < max; i++) {
        bool dup = !ap[i].ssid[0];                      /* hidden */
        for (int k = 0; k < *n && !dup; k++) {
            dup = !strcmp(out[k].ssid, (char *)ap[i].ssid);
        }
        if (dup) {
            continue;
        }
        link_wifi_net_t *o = &out[(*n)++];
        strlcpy(o->ssid, (char *)ap[i].ssid, sizeof(o->ssid));
        o->rssi = ap[i].rssi;
        o->channel = ap[i].primary;
        o->auth = auth_str(ap[i].authmode);
        o->saved = nets_find(o->ssid) >= 0;
    }
    bool idle = nets_count() == 0;
    xSemaphoreGive(s_nets_lock);
    free(ap);
    if (idle) {
        radio_off();
    }
    xSemaphoreGive(s_radio);
    return e;
}

int link_wifi_status(char *buf, size_t n)
{
    int rssi = 0;
    wifi_ap_record_t ap;
    bool up = s_got_ip;
    if (up && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        rssi = ap.rssi;
    }
    char ssid[97], es[97], name[LINK_WIFI_NAME_BUF];
    link_wifi_name(name);
    proto_pct(ssid, sizeof(ssid), s_ssid[0] ? s_ssid : "-");
    proto_pct(es, sizeof(es), s_err_ssid[0] ? s_err_ssid : "-");
    esp_ip4_addr_t ip = {0};
    if (up) {
        ip = s_ip;
    }
    return snprintf(buf, n, "state=%s connected=%d ssid=%s ip=" IPSTR " rssi=%d client=%d port=%d mdns=%s.local "
                            "saved=%d err=%s err_ssid=%s",
                    s_state, up, ssid, IP2STR(&ip), rssi, s_client, LINK_WIFI_PORT,
                    name, nets_count(), s_err, es);
}
