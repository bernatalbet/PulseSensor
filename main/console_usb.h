#pragma once

#include <stdbool.h>

void console_usb_start(void);
/* True while a host talks to us over USB (a command in the last 30 s, port open). */
bool console_usb_active(void);

/* Cable pulled: end the stream that went to USB and release the branches it controlled. */
void console_usb_unplugged(void);
