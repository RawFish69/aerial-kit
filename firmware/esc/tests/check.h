/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef AK_ESC_TEST_CHECK_H
#define AK_ESC_TEST_CHECK_H

#include <stdio.h>

static unsigned check_count, check_failures;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        check_count++;                                                \
        if (!(cond)) {                                                \
            check_failures++;                                         \
            printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond);    \
            printf(__VA_ARGS__);                                      \
            printf("\n");                                             \
        }                                                             \
    } while (0)

static int check_result(const char *name)
{
    printf("%s: %u checks, %u failures\n", name, check_count, check_failures);
    return check_failures != 0u;
}

#endif
