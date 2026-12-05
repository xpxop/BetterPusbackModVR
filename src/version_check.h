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
/*
 * Release tag comparison for the update check. XPLM-free so it can be
 * unit tested.
 */

#ifndef _BP_VERSION_CHECK_H_
#define _BP_VERSION_CHECK_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Compares two release tags such as "v1.16-vr.5" by the numbers they
 * contain, in order ("v1.16-vr.5" -> 1, 16, 5). Missing numbers count as
 * older, so "v1.16" < "v1.16-vr.1" < "v1.16-vr.10" < "v1.17".
 * Returns <0, 0 or >0 like strcmp.
 */
int bp_version_compare(const char *a, const char *b);

/*
 * True only when `latest` is a parsable tag that is newer than `current`.
 */
bool bp_version_is_newer(const char *latest, const char *current);

#ifdef __cplusplus
}
#endif

#endif /* _BP_VERSION_CHECK_H_ */
