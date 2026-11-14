/*
 * WiFi station + TCP server for the ASCII protocol (same commands and stream as USB).
 *
 *   wifi set <ssid> <pass>   store credentials (NVS) and connect
 *   host: pulsesensor.local:3333  (mDNS, service _pulsesensor._tcp)
 *
 * One client at a time. When the client disconnects, its stream stops and any branch
 * under position/pressure control is released back to the top (ctrl_link_lost).
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#define LINK_WIFI_PORT      3333
#define LINK_WIFI_HOSTNAME  "pulsesensor"

/* Max TX power in 0.25 dBm units (34 = 8.5 dBm; default was 20 dBm). The host
 * is close: lower power cuts the TX current peaks. Raise if the link drops. */
#define LINK_WIFI_TX_POWER_QDBM 34

void      link_wifi_start(void);            /* no-op without stored credentials */
void      link_wifi_stop(void);
bool      link_wifi_client_connected(void);
esp_err_t link_wifi_set_credentials(const char *ssid, const char *pass);
void      link_wifi_clear_credentials(void);
int       link_wifi_status(char *buf, size_t n);
