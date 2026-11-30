#include <stdio.h>

#include "unit.h"

int g_checks = 0;
int g_failures = 0;
const char *g_current_test = "";

int main(void)
{
    printf("[crc]\n");
    run_crc_tests();
    printf("[pdu]\n");
    run_pdu_tests();
    printf("[timing]\n");
    run_timing_tests();
    printf("[fuzz]\n");
    run_fuzz_tests();

    printf("\n%d checks, %d failures\n", g_checks, g_failures);
    if (g_failures != 0) {
        printf("TESTS FAILED\n");
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
