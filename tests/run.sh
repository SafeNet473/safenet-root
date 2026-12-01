#!/bin/sh
# Host tests for the root: the call manager and locator with simulated anchors.
#   tests/run.sh          (needs common/: git submodule update --init)
set -e
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -Icommon -Imain -o "$out/calls" \
	tests/test_sn_calls.c main/sn_calls.c main/sn_locate.c -lpthread
"$out/calls"
echo "safenet-root: all host tests passed"
