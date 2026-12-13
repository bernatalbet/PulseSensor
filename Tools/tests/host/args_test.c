/* Host test of main/proto_args.c (run_args_test.sh). */
#include "proto_args.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    char *v[4], l1[] = "  motor A\t50 ", l2[] = "wifi set \"My Home\" \"a \\\"b\\\\ c\"", l3[] = "x \"open",
         l4[] = "", l5[] = "a b c d e", l6[] = "wifi set \"net\" \"\"", l7[] = "set it's 5\"", l8[] = "\"a\"b";
    CHECK(proto_split(l1, v, 4) == 3 && !strcmp(v[0], "motor") && !strcmp(v[1], "A") && !strcmp(v[2], "50"));
    CHECK(proto_split(l2, v, 4) == 4 && !strcmp(v[2], "My Home") && !strcmp(v[3], "a \"b\\ c"));
    CHECK(proto_split(l3, v, 4) == -1);
    CHECK(proto_split(l4, v, 4) == 0);
    CHECK(proto_split(l5, v, 4) == 4 && !strcmp(v[3], "d"));
    CHECK(proto_split(l6, v, 4) == 4 && !strcmp(v[2], "net") && !strcmp(v[3], ""));
    CHECK(proto_split(l7, v, 4) == 3 && !strcmp(v[1], "it's") && !strcmp(v[2], "5\""));
    CHECK(proto_split(l8, v, 4) == 2 && !strcmp(v[0], "a") && !strcmp(v[1], "b"));
    char b[16], s[6];
    CHECK(!strcmp(proto_pct(b, sizeof(b), "a b%\"\xC3\xB1"), "a%20b%25%22\xC3\xB1"));
    CHECK(!strcmp(proto_pct(s, sizeof(s), "ab cd"), "ab%20"));
    CHECK(!strcmp(proto_pct(s, sizeof(s), "abc d"), "abc"));
    CHECK(!strcmp(proto_pct(s, sizeof(s), "abcdefgh"), "abcde"));
    printf(fails ? "%d failed\n" : "args ok\n", fails);
    return fails != 0;
}
