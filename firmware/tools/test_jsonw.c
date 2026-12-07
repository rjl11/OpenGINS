/* Host test for firmware/core/web/jsonw.c: the structure and escapes, and
 * jw_num against "%.*f" over many values. Build and run from the repo root:
 *
 *   gcc -O2 -Wall -Wextra -I firmware/core/web firmware/tools/test_jsonw.c \
 *       firmware/core/web/jsonw.c -lm -o temp/test_jsonw && temp/test_jsonw
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "jsonw.h"

static int s_fail;

#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); \
                                       printf(__VA_ARGS__); printf("\n"); s_fail++; } } while (0)

static void test_structure(void)
{
    char buf[256];
    jw_t w;
    jw_init(&w, buf, sizeof buf);
    jw_obj(&w, NULL);
    jw_str(&w, "s", "a\"b\\c\n\x01z");
    jw_int(&w, "i", -1234567890123LL);
    jw_int(&w, "z", 0);
    jw_bool(&w, "t", true);
    jw_null(&w, "n");
    jw_arr(&w, "a");
    jw_num(&w, NULL, 1.5, 2);
    jw_num(&w, NULL, NAN, 2);
    jw_numg(&w, NULL, 1e-9);
    jw_end(&w, ']');
    jw_obj(&w, "o");
    jw_end(&w, '}');
    jw_end(&w, '}');
    const char *want = "{\"s\":\"a\\\"b\\\\c\\u000a\\u0001z\",\"i\":-1234567890123,\"z\":0,\"t\":true,"
                       "\"n\":null,\"a\":[1.50,null,1e-09],\"o\":{}}";
    CHECK(jw_ok(&w), "not ok");
    CHECK(strcmp(buf, want) == 0, "\n  got  %s\n  want %s", buf, want);
    CHECK(w.len == strlen(buf), "len %zu strlen %zu", w.len, strlen(buf));

    /* Overflow: cut, terminated, not ok. */
    char small[12];
    jw_init(&w, small, sizeof small);
    jw_obj(&w, NULL);
    jw_str(&w, "key", "a long value");
    jw_end(&w, '}');
    CHECK(!jw_ok(&w) && strlen(small) < sizeof small && w.len == strlen(small), "overflow: %s", small);
}

static int s_diff;

static void num_case(double v, int d)
{
    char got[64], want[64];
    jw_t w;
    jw_init(&w, got, sizeof got);
    jw_num(&w, NULL, v, d);
    snprintf(want, sizeof want, "%.*f", d, v);
    if (strcmp(got, want) != 0) {
        /* Allowed: one unit in the last place, where v * 10^d rounded onto a half. */
        double r = fabs(v) * pow(10, d);
        bool near_half = fabs(r - floor(r) - 0.5) < 1e-3;
        double unit = pow(10, -d);
        CHECK(near_half && fabs(strtod(got, NULL) - strtod(want, NULL)) < 1.5 * unit,
              "%.17g with %d: got %s, want %s", v, d, got, want);
        s_diff++;
    }
}

static void test_numbers(void)
{
    static const double fixed[] = { 0.0, -0.0, 0.5, 1.5, 2.5, -2.5, 0.125, 0.375, 1e-12, -1e-12, 59.123456789,
                                    17.987654321, -70.75, 9999.9999, 0.05, 0.15, 0.25, 0.35, 123456789.0,
                                    4.5e15, 1e20, -3.999999999 };
    for (size_t i = 0; i < sizeof fixed / sizeof fixed[0]; i++) {
        for (int d = 0; d <= 10; d++) {
            num_case(fixed[i], d);
        }
    }
    srand(1);
    for (int k = 0; k < 2000000; k++) {
        double m = (double)rand() / RAND_MAX * 2.0 - 1.0;
        double v = m * pow(10, rand() % 12 - 4);
        num_case(v, rand() % 10);
    }
    /* Floats as the firmware passes them. */
    for (int k = 0; k < 500000; k++) {
        float f = (float)((double)rand() / RAND_MAX * 200.0 - 100.0);
        num_case(f, rand() % 7);
    }
    printf("jw_num: last-digit differences from %%.*f on a half: %d of 2.5 M\n", s_diff);
}

int main(void)
{
    test_structure();
    test_numbers();
    if (s_fail) {
        printf("%d failure(s)\n", s_fail);
        return 1;
    }
    printf("test_jsonw: all passed\n");
    return 0;
}
