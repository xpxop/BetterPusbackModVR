#!/bin/sh
# Copyright 2026 xpxop. Supplied under the CDDL 1.0 (see COPYING).
set -eu

test_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_dir=$(CDPATH= cd -- "$test_dir/.." && pwd)
test_bin="${TMPDIR:-/tmp}/betterpushback-version-check-test"

cc -std=c99 -Wall -Wextra -Werror \
    -I"$repo_dir/src" \
    "$repo_dir/src/version_check.c" \
    "$test_dir/version_check_test.c" \
    -o "$test_bin"

"$test_bin"
rm -f "$test_bin"
