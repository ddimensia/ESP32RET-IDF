#!/bin/sh
# Builds and runs the host-side protocol tests with the system C compiler (Linux, macOS).
# Usage: sh test/host/run.sh
#   CC=clang sh test/host/run.sh    pick a compiler (default: cc)
#   SANITIZE= sh test/host/run.sh   build without AddressSanitizer/UBSan
set -eu
here=$(cd "$(dirname "$0")" && pwd)
proto="$here/../../components/can_proto"
sanitize=${SANITIZE--fsanitize=address,undefined -fno-sanitize-recover=all}
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

# shellcheck disable=SC2086 # $sanitize is a list of flags
"${CC:-cc}" -std=c11 -Wall -Wextra -Wpedantic -Werror -g $sanitize -I"$proto/include" \
    "$here/test_protocols.c" "$proto/gvret.c" "$proto/slcan.c" -o "$out/test_protocols"
"$out/test_protocols"
