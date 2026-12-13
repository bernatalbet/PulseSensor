#include "proto_args.h"

int proto_split(char *line, char **argv, int max)
{
    int argc = 0;
    char *p = line;
    for (;;) {
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (!*p || argc >= max) {
            return argc;
        }
        if (*p == '"') {
            char *w = ++p;                  /* unescape in place: w never passes p */
            argv[argc++] = w;
            while (*p && *p != '"') {
                if (*p == '\\' && (p[1] == '"' || p[1] == '\\')) {
                    p++;
                }
                *w++ = *p++;
            }
            if (!*p) {
                return -1;
            }
            p++;                            /* closing quote */
            *w = 0;
        } else {
            argv[argc++] = p;
            while (*p && *p != ' ' && *p != '\t') {
                p++;
            }
            if (*p) {
                *p++ = 0;
            }
        }
    }
}

char *proto_pct(char *dst, size_t n, const char *src)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t k = 0;
    for (; *src; src++) {
        unsigned char c = (unsigned char)*src;
        if (c <= ' ' || c == 0x7F || c == '%' || c == '"' || c == ',') {
            if (k + 3 >= n) {
                break;
            }
            dst[k++] = '%';
            dst[k++] = hex[c >> 4];
            dst[k++] = hex[c & 15];
        } else {
            if (k + 1 >= n) {
                break;
            }
            dst[k++] = (char)c;
        }
    }
    dst[k] = 0;
    return dst;
}
