/*
 * USB-Serial-JTAG transport for the ASCII protocol.
 */
#include "console_usb.h"
#include "proto.h"
#include "ctrl.h"
#include "sys.h"
#include "stream.h"

#include <stdbool.h>
#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"

#define CON_LINE_MAX 256

static SemaphoreHandle_t s_wlock;

/* Whole lines from the console and stream tasks must not interleave. */
static void usb_write(proto_io_t *io, const char *s, size_t n)
{
    (void)io;
    if (!usb_serial_jtag_is_connected()) {
        return;
    }
    xSemaphoreTake(s_wlock, portMAX_DELAY);
    usb_serial_jtag_write_bytes(s, n, pdMS_TO_TICKS(50));
    xSemaphoreGive(s_wlock);
}

static proto_io_t s_io = {.write = usb_write, .echo = 1};
static volatile int64_t s_last_cmd_us = -60000000;

bool console_usb_active(void)
{
    return usb_serial_jtag_is_connected() && (esp_timer_get_time() - s_last_cmd_us) < 30000000;
}

/* Host programs send an empty line every second (echo off); a person at a terminal does
 * not. Once seen, silence means that the program is gone: same rules as over WiFi. */
#define HOST_SILENCE_US 5000000
static volatile bool s_keepalive;

static void host_gone(void)
{
    s_keepalive = false;
    s_last_cmd_us = -60000000;
    s_io.echo = 1;
    if (stream_sink() == &s_io) {
        stream_stop();
    }
    if (!stream_active()) {     /* otherwise a WiFi client is in control */
        sys_park();
    }
}

void console_usb_unplugged(void)
{
    s_keepalive = false;
    s_last_cmd_us = -60000000;
    if (stream_sink() == &s_io) {
        stream_stop();
        ctrl_link_lost();
    }
}

static void console_task(void *arg)
{
    (void)arg;
    static char line[CON_LINE_MAX];
    size_t len = 0;
    char prev = 0;
    uint8_t buf[64];

    proto_printf(&s_io, "#EVT ready\n");
    int64_t last_rx = 0;
    for (;;) {
        int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(500));
        if (n <= 0) {
            if (s_keepalive && esp_timer_get_time() - last_rx > HOST_SILENCE_US) {
                host_gone();
            }
            continue;
        }
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            bool crlf = (c == '\n' && prev == '\r');
            prev = c;
            if (crlf) {
                continue;
            }
            if (c == '\r' || c == '\n') {
                if (s_io.echo) {
                    usb_write(&s_io, "\r\n", 2);
                }
                if (len > 0) {
                    line[len] = 0;
                    s_last_cmd_us = esp_timer_get_time();
                    proto_exec(&s_io, line);
                    len = 0;
                } else if (!s_io.echo) {
                    s_keepalive = true;
                    s_last_cmd_us = esp_timer_get_time();
                }
            } else if (c == 0x08 || c == 0x7F) {     /* backspace */
                if (len > 0) {
                    len--;
                    if (s_io.echo) {
                        usb_write(&s_io, "\b \b", 3);
                    }
                }
            } else if (c >= 0x20 && len < CON_LINE_MAX - 1) {
                line[len++] = c;
                if (s_io.echo) {
                    usb_write(&s_io, &c, 1);
                }
            }
        }
        last_rx = esp_timer_get_time();     /* after the commands: they may take seconds */
    }
}

void console_usb_start(void)
{
    s_wlock = xSemaphoreCreateMutex();
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size = 1024;
    cfg.tx_buffer_size = 8192;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();   /* ESP_LOG / printf through the same driver */
    xTaskCreatePinnedToCore(console_task, "con_usb", 6144, NULL, 5, NULL, 0);
}
