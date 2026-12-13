/*
 * Text helpers of the ASCII protocol (plain C, also compiled by the host tests).
 */
#pragma once
#include <stddef.h>

/* Split a line in place into at most max arguments. A token starting with '"' runs to
 * the closing quote and may contain spaces; inside it \" and \\ are escapes.
 * Returns the argument count, or -1 if a quote is not closed. */
int proto_split(char *line, char **argv, int max);

/* Percent-encode src so it fits a "key=value" reply: control characters, space, '%', '"'
 * and ',' become %XX (UTF-8 passes through). Always terminates dst. Returns dst. */
char *proto_pct(char *dst, size_t n, const char *src);
