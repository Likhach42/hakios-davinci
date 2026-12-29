#!/bin/bash
# Build libhakios-modem.dylib (arm64e, PAC-stripped, ad-hoc signed) for CommCenter injection.
# Usage: components/modem_fix/build.sh [OUT_PATH]
# Defaults to $OBJ/libhakios-modem.dylib from darwin/userland/env.sh.
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
# shellcheck source=../../darwin/userland/env.sh
source "$REPO/darwin/userland/env.sh"

OUT=${1:-${OBJ:-/tmp}/libhakios-modem.dylib}
mkdir -p "$(dirname "$OUT")"
# shellcheck disable=SC2086
$DYN -fblocks -dynamiclib \
	-install_name /hakios/lib/libhakios-modem.dylib \
	-o "$OUT" "$HERE/modem_fix.c" "$HERE/libTelephonyCapabilities.tbd"
if [ -z "${MODEM_FIX_NO_SIGN:-}" ]; then
	pac_strip "$OUT"
	"$LDID" -Cadhoc -S "$OUT"
fi
echo "built $OUT"
