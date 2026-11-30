/* unit.h - minimal test harness (no external dependencies). */
#ifndef UNIT_H
#define UNIT_H

#include <stdio.h>

extern int g_checks;
extern int g_failures;
extern const char *g_current_test;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_checks++;                                                          \
        if (!(cond)) {                                                       \
            g_failures++;                                                    \
            fprintf(stderr, "FAIL %s (%s:%d): %s\n", g_current_test,         \
                    __FILE__, __LINE__, #cond);                              \
        }                                                                    \
    } while (0)

#define CHECK_EQ(a, b)                                                       \
    do {                                                                     \
        unsigned long long va_ = (unsigned long long)(a);                    \
        unsigned long long vb_ = (unsigned long long)(b);                    \
        g_checks++;                                                          \
        if (va_ != vb_) {                                                    \
            g_failures++;                                                    \
            fprintf(stderr, "FAIL %s (%s:%d): %s == %s (0x%llX != 0x%llX)\n", \
                    g_current_test, __FILE__, __LINE__, #a, #b, va_, vb_);   \
        }                                                                    \
    } while (0)

#define RUN_TEST(fn)                                                         \
    do {                                                                     \
        int before_ = g_failures;                                            \
        g_current_test = #fn;                                                \
        fn();                                                                \
        printf("%s %s\n", (g_failures == before_) ? "  ok  " : "  FAIL", #fn); \
    } while (0)

/* test groups */
void run_crc_tests(void);
void run_pdu_tests(void);
void run_timing_tests(void);
void run_fuzz_tests(void);

#endif
