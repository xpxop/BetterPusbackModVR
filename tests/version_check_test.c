/*
 * Copyright 2026 xpxop. Supplied under the CDDL 1.0 (see COPYING).
 */

#include <stdio.h>
#include <stdlib.h>

#include "version_check.h"

static int failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, \
            #cond); \
        failures++; \
    } \
} while (0)

int
main(void)
{
    CHECK(bp_version_compare("v1.16-vr.5", "v1.16-vr.5") == 0);
    CHECK(bp_version_compare("v1.16-vr.6", "v1.16-vr.5") > 0);
    CHECK(bp_version_compare("v1.16-vr.10", "v1.16-vr.9") > 0);
    CHECK(bp_version_compare("v1.16", "v1.16-vr.5") < 0);
    CHECK(bp_version_compare("v1.17-vr.1", "v1.16-vr.9") > 0);
    CHECK(bp_version_compare("v2.0", "v1.99-vr.3") > 0);

    /* The bug report: upstream "v1.16" must not look newer than ours. */
    CHECK(!bp_version_is_newer("v1.16", "v1.16-vr.5"));
    CHECK(!bp_version_is_newer("v1.16-vr.5", "v1.16-vr.5"));
    CHECK(bp_version_is_newer("v1.16-vr.6", "v1.16-vr.5"));

    /* Unparsable or missing tags never report an update. */
    CHECK(!bp_version_is_newer("", "v1.16-vr.5"));
    CHECK(!bp_version_is_newer(NULL, "v1.16-vr.5"));
    CHECK(!bp_version_is_newer("latest", "v1.16-vr.5"));
    /* A build without a tag ("") still sees a real release as newer. */
    CHECK(bp_version_is_newer("v1.16-vr.6", ""));

    if (failures != 0) {
        fprintf(stderr, "%d version check test(s) failed\n", failures);
        return (EXIT_FAILURE);
    }
    printf("version check tests passed\n");
    return (EXIT_SUCCESS);
}
