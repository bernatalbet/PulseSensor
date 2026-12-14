/*
 * WiFi station + TCP server for the ASCII protocol (same commands and stream as USB).
 *
 *   wifi set "<ssid>" "<pass>"   save the network (NVS, up to 4) and connect to it now
 *   name <name>                  network name, default "pulsesensor"
 *   host: <name>.local:3333  (mDNS, service _pulsesensor._tcp)
 *
 * The device joins the strongest saved network it finds and keeps retrying.
 *
 * One client at a time. The client must send something (an empty line is enough) at
 * least every LINK_WIFI_SILENCE_S. When it disconnects or goes silent, its stream stops
 * and the arms go back to the top.
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define LINK_WIFI_PORT      3333
#define LINK_WIFI_HOSTNAME  "pulsesensor"   /* default name, see link_wifi_set_name */
#define LINK_WIFI_NAME_MAX  24
#define LINK_WIFI_NAME_BUF  33              /* a name taken on the network gets a suffix (-2) */
#define LINK_WIFI_MAX_NETS  4

/* A client silent for this long is gone (PC asleep, router off): TCP alone would
 * need minutes to notice. The host tools send a keep-alive every second. */
#define LINK_WIFI_SILENCE_S 5

/* TX power in 0.25 dBm units: low (8.5 dBm) with a good signal, which cuts the TX
 * current peaks, high (17 dBm) with a weak one. */
#define LINK_WIFI_TX_MIN_QDBM 34
#define LINK_WIFI_TX_MAX_QDBM 68

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t channel;
    const char *auth;       /* open, wep, wpa, wpa2, wpa3, enterprise, other */
    bool saved;
} link_wifi_net_t;

void      link_wifi_start(void);            /* the radio stays off without saved networks */
void      link_wifi_stop(void);             /* before deep sleep; not restartable */
bool      link_wifi_client_connected(void);

/* Save (or update) a network and connect to it now; the connection itself is
 * asynchronous, see link_wifi_status. ESP_ERR_NO_MEM: all slots are used. */
esp_err_t link_wifi_set(const char *ssid, const char *pass);
esp_err_t link_wifi_forget(const char *ssid);       /* NULL = all */
int       link_wifi_saved(char ssid[LINK_WIFI_MAX_NETS][33]);

/* Blocking scan (2.4 GHz), strongest first, one entry per name. */
esp_err_t link_wifi_scan(link_wifi_net_t *out, int max, int *n);
/* Name on the network (<name>.local): letters, digits and '-'. */
void      link_wifi_name(char out[LINK_WIFI_NAME_BUF]);
esp_err_t link_wifi_set_name(const char *name);
int       link_wifi_status(char *buf, size_t n);    /* "key=value ..." */
