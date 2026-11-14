#pragma once

#include <stdbool.h>

void console_usb_start(void);
/* True while a host talks to us over USB (a command in the last 30 s, port open). */
bool console_usb_active(void);
