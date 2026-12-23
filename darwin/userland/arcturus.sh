#!/bin/bash
# Arcturus Engine (arcturus-engine) for iOS 26/27, arm64e, into $OBJ (darwin/userland/env.sh): $OBJ/ArcturusEngine,
# the executable of ArcturusEngine.bundle, which root26-darwin.sh puts into /hakios/lib/ArcturusEngine.bundle
# (and symlinks HakiosMetal.bundle -> ArcturusEngine.bundle for flashed system volume compatibility).
#
# Built from graphics/arcturus/runtime/ArcturusEngineCA.m + runtime/ca_paths.c over out/ios/libarcturus-engine.a
# (make ios MESA=1) and Mesa's compiler archives (graphics/arcturus/tools/mk-mesa.sh).
set -e
RN=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=env.sh
source "$RN/userland/env.sh"
M=$IOS_REPO/graphics/arcturus
# Without cctools' ld64, env.sh builds arm64 +pauth code linked with ld64.lld (and pacstrip names it arm64e): ld64.lld
# does not accept the ARM64_RELOC_AUTHENTICATED_POINTER relocations clang emits for -arch arm64e objects, so the library
# and Mesa's archives are built for arm64 in that case too.
if [ "${DARWIN_LLD:-0}" = 1 ]; then export IOS_ARCH=arm64; else export IOS_ARCH=arm64e; fi
mkdir -p "$OBJ"
"$M/tools/mk-mesa.sh" > "$OBJ/mk-mesa.log" 2>&1 || { tail -20 "$OBJ/mk-mesa.log" >&2; exit 1; }
# (the library alone: the probe is not part of the plug-in, and building every target can pull in the AIR fixtures,
# which are host-test material and need a matching llvm-as)
make -s -C "$M" out/ios/libarcturus-engine.a MESA=1 IOS_ARCH=$IOS_ARCH XNUDEPS="$XNUDEPS" -j"$(nproc)"
TMPMK=$(mktemp /tmp/arcturus-mesa-libs.XXXXXX.mk)
trap 'rm -f "$TMPMK"' EXIT
printf 'include tools/compiler.mk\nprint:\n\t@echo $(ARCTURUS_ENGINE_IOS_MESA_LIBS)\n' > "$TMPMK"
MESA_LIBS=$(make -s -C "$M" -f "$TMPMK" IOS_ARCH=$IOS_ARCH XNUDEPS="$XNUDEPS" print)
# hm_quad_vs_bc.h: the built-in vertex function when a render pipeline names no vertex function. Generated into $OBJ
# from the repository's own fixture (validation/fixtures/tri_flat_vs_bc.hpp, made from tools/kernels/tri_flat_vs.ll),
# so no bitcode byte array is checked in and ArcturusEngineCA.m (plain C) does not read the C++ fixture.
python3 - "$M/validation/fixtures/tri_flat_vs_bc.hpp" "$OBJ/hm_quad_vs_bc.h" <<'PY'
import re
import sys

src = open(sys.argv[1], encoding='utf-8').read()
m = re.search(r'\btri_flat_vs_bc\[\]\s*=\s*\{(.*?)\};', src, re.S)
vals = re.findall(r'0x[0-9a-fA-F]{2}', m.group(1)) if m else []
if not vals:
    raise SystemExit('arcturus.sh: tri_flat_vs_bc array not found in fixture')
out = ['#ifndef HM_QUAD_VS_BC_H', '#define HM_QUAD_VS_BC_H', '#include <stddef.h>',
       'static const unsigned char hm_quad_vs_bc[] = {']
for i in range(0, len(vals), 12):
    out.append('\t' + ', '.join(vals[i:i + 12]) + ',')
out += ['};', 'static const size_t hm_quad_vs_bc_size = sizeof(hm_quad_vs_bc);', '#endif', '']
with open(sys.argv[2], 'w', encoding='utf-8') as f:
    f.write('\n'.join(out))
PY
# shellcheck disable=SC2086  # (DYN and MESA_LIBS are lists of words)
$DYN -bundle -framework Foundation -framework IOKit -framework IOSurface -framework Metal -lobjc \
	-I"$M/include" -I"$M/runtime" -I"$OBJ" -o "$OBJ/ArcturusEngine" "$M/runtime/ArcturusEngineCA.m" "$M/runtime/ca_paths.c" "$M/out/ios/libarcturus-engine.a" $MESA_LIBS -lc++
cp "$OBJ/ArcturusEngine" "$OBJ/ArcturusEngine.unstripped"
pac_strip "$OBJ/ArcturusEngine"
"$LDID" -S "$OBJ/ArcturusEngine"
if [ "$(uname -s)" = Darwin ]; then SIZE=$(stat -f %z "$OBJ/ArcturusEngine"); else SIZE=$(stat -c %s "$OBJ/ArcturusEngine"); fi
echo "  ArcturusEngine: $(file -b "$OBJ/ArcturusEngine" | cut -c1-60), $SIZE bytes"
