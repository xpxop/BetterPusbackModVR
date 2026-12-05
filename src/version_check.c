/*
 * CDDL HEADER START
 *
 * This file and its contents are supplied under the terms of the
 * Common Development and Distribution License ("CDDL"), version 1.0.
 * You may only use this file in accordance with the terms of version
 * 1.0 of the CDDL.
 *
 * A full copy of the text of the CDDL should have accompanied this
 * source.  A copy of the CDDL is also available via the Internet at
 * http://www.illumos.org/license/CDDL.
 *
 * CDDL HEADER END
 */
/*
 * Copyright 2026 xpxop. All rights reserved.
 */

#include <ctype.h>
#include <stddef.h>

#include "version_check.h"

/*
 * Reads the next run of digits at or after *p. Returns false when the
 * string has no more digits.
 */
static bool
next_number(const char **p, unsigned long *out)
{
    const char *s = *p;
    unsigned long v = 0;

    while (*s != '\0' && !isdigit((unsigned char)*s))
        s++;
    if (*s == '\0') {
        *p = s;
        return (false);
    }
    while (isdigit((unsigned char)*s)) {
        if (v < 100000000UL)
            v = v * 10 + (unsigned long)(*s - '0');
        s++;
    }
    *p = s;
    *out = v;
    return (true);
}

int
bp_version_compare(const char *a, const char *b)
{
    if (a == NULL)
        a = "";
    if (b == NULL)
        b = "";

    for (;;) {
        unsigned long na = 0, nb = 0;
        bool ha = next_number(&a, &na);
        bool hb = next_number(&b, &nb);

        if (!ha && !hb)
            return (0);
        if (!ha)
            return (-1);
        if (!hb)
            return (1);
        if (na != nb)
            return (na < nb ? -1 : 1);
    }
}

bool
bp_version_is_newer(const char *latest, const char *current)
{
    const char *p = latest;
    unsigned long unused;

    if (latest == NULL || !next_number(&p, &unused))
        return (false);
    return (bp_version_compare(latest, current) > 0);
}
