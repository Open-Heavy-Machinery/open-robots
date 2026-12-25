/* SPDX-License-Identifier: Apache-2.0 */
#ifndef OPEN_ROBOTS_CHECK_H
#define OPEN_ROBOTS_CHECK_H
#include <stdio.h>

static int failures;

/* Unlike assert(), it stays in release builds and reports every failure. */
#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);      \
            failures++;                                                    \
        }                                                                  \
    } while (0)
#endif
