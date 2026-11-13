/*
 * Common ASCII protocol (transport independent: USB now, TCP later).
 *
 *   host -> device : "<cmd> [args...]\n"
 *   device -> host : zero or more data lines, then "OK [...]" or "ERR <code> <text>"
 *   async          : "#EVT <name> [...]"
 */
#pragma once
#include <stddef.h>

typedef struct proto_io {
    void (*write)(struct proto_io *io, const char *s, size_t n);
    void *ctx;
    int echo;
} proto_io_t;

void proto_printf(proto_io_t *io, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void proto_exec(proto_io_t *io, char *line);
