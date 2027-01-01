#!/bin/bash
# Build the driver of the phone's Wi-Fi radio for our kernel: ath11k, Qualcomm's driver for the
# WCN6750 (and its kin) as it is in Linux, unmodified, on a layer that gives it the kernel
# interfaces it expects. Three things meet here, and only the third is in the repository:
#
#   Linux's ath11k        drivers/net/wireless/ath/ath11k of a pinned release of Linux
#                         (BSD-3-Clause-Clear; the one header of ath/ it includes is ISC);
#   Linux's ath10k        drivers/net/wireless/ath/ath10k of the same release, with HakiOS's
#                         AWDL RX-filter/NDI patch in kernel/lx/patches-ath10k;
#   FreeBSD's LinuxKPI    the headers with which FreeBSD compiles Linux drivers, with the kernel
#                         headers those are written against (BSD-2-Clause, of a pinned release
#                         of FreeBSD); patched with kernel/lx/patches/*.patch. Its source files
#                         are not used: what they do is done in kernel/lx/src;
#   kernel/lx             ours: the headers LinuxKPI lacks (device tree, platform devices), the
#                         headers of FreeBSD that cannot serve under XNU as they are, and the
#                         functions underneath (locks, sleeping, work, memory, firmware, the
#                         radio's bus) written on the handful of calls that the kernel's
#                         bsd/dev/board/lx.c offers (bsd/sys/board/lx.h of the kernel tree).
#
# Not all of the driver is built yet: DRIVER below lists the files that are. What they call in
# the files that are not becomes a function that says its name in the log and answers 0
# (out/stubs.txt lists them), unless kernel/lx/src has one that does more.
#
# Everything is compiled as FreeBSD kernel code for an Apple arm64 kernel and tied into one
# object that shows nothing but its entry points; the kernel links it when it is there
# (kernel/build.sh, when $XNUDEPS/build/ath11k/out/ath11k.o is there).
#
#   VERSION   of Linux. 7.0.14: LinuxKPI's 802.11 headers follow the mac80211 of Linux 7.0, and
#             the driver has to be the one they were written for. For the WCN6750 the driver
#             asks the same of firmware and platform as in the 6.6 series.
#   FREEBSD   15.1-RELEASE, the first release whose LinuxKPI is at Linux 7.0.
#
# What comes out, in $XNUDEPS/build/ath11k (beside the kernel's tree, kernel/env.sh):
#   src/ath11k/        the driver's files, untouched       freebsd/sys/   FreeBSD's, patched
#   out/ath11k.o       the object for the kernel           out/stubs.txt  what is not there yet
# Needs on this machine: curl, tar, xz, sha256sum, patch, awk, clang, and the kernel's linker
# ($XNUDEPS/host/bin/ld64: kernel/build.sh first). The two archives are 150 and 253 MB and are kept.
#
# usage: kernel/lx/build.sh [fetch]        "fetch" stops when the driver's sources are there
set -e
VERSION=7.0.14
SHA256=de9999b784d2293f00d39c62d8f92a08ab8a54bc4e80ffd250a0c09cb07a0f98
ROOT=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)
# shellcheck source=../env.sh
source "$ROOT/makedefs/env.sh"
B=$XNUDEPS/build/ath11k
W=$ROOT/makedefs/lx
ATH=drivers/net/wireless/ath
mkdir -p "$B"
cd "$B"

if [ "$(cat src/.release 2>/dev/null)" != "$VERSION $SHA256" ]; then
	[ -f linux-$VERSION.tar.xz ] || curl -sL --fail -o linux-$VERSION.tar.xz \
		https://cdn.kernel.org/pub/linux/kernel/v${VERSION%%.*}.x/linux-$VERSION.tar.xz
	echo "$SHA256  linux-$VERSION.tar.xz" | sha256sum -c --quiet
	rm -rf src unpacked
	mkdir unpacked
	tar xJf linux-$VERSION.tar.xz -C unpacked --strip-components=1 linux-$VERSION/$ATH/ath11k \
		linux-$VERSION/$ATH/spectral_common.h
	# every file must say itself that it may be used so: the licence is checked, not assumed
	for f in unpacked/$ATH/ath11k/*.[ch] unpacked/$ATH/spectral_common.h; do
		case "$(head -6 "$f")" in
		*"SPDX-License-Identifier: BSD-3-Clause-Clear"*) ;;
		*"Permission to use, copy, modify, and/or distribute this software"*) ;;      # (ISC, spelt out)
		*) echo "lx/build.sh: $f does not carry the licence expected" >&2; exit 1 ;;
		esac
	done
	mkdir src
	mv unpacked/$ATH/ath11k src/ath11k
	mv unpacked/$ATH/spectral_common.h src/
	rm -rf unpacked
	echo "$VERSION $SHA256" > src/.release
fi
# ath10k and the ath common code, for a WCN3990-family radio on SNOC (the second radio this object carries)
A10PATCHES=$(cat "$W"/patches-ath10k/*.patch 2>/dev/null | sha256sum | cut -d' ' -f1)
if [ "$(cat src/ath10k/.release 2>/dev/null)" != "$VERSION $SHA256 $A10PATCHES" ]; then
	[ -f linux-$VERSION.tar.xz ] || curl -sL --fail -o linux-$VERSION.tar.xz \
		https://cdn.kernel.org/pub/linux/kernel/v${VERSION%%.*}.x/linux-$VERSION.tar.xz
	echo "$SHA256  linux-$VERSION.tar.xz" | sha256sum -c --quiet
	rm -rf src/ath10k src/ath10k-extract
	mkdir -p src/ath10k-extract
	tar xJf linux-$VERSION.tar.xz -C src/ath10k-extract --strip-components=5 \
		linux-$VERSION/drivers/net/wireless/ath/ath10k \
		linux-$VERSION/drivers/net/wireless/ath/ath.h \
		linux-$VERSION/drivers/net/wireless/ath/reg.h \
		linux-$VERSION/drivers/net/wireless/ath/regd.h linux-$VERSION/drivers/net/wireless/ath/regd_common.h \
		linux-$VERSION/drivers/net/wireless/ath/dfs_pattern_detector.h linux-$VERSION/drivers/net/wireless/ath/dfs_pri_detector.h \
		linux-$VERSION/drivers/net/wireless/ath/spectral_common.h \
		linux-$VERSION/drivers/net/wireless/ath/main.c linux-$VERSION/drivers/net/wireless/ath/regd.c \
		linux-$VERSION/drivers/net/wireless/ath/hw.c linux-$VERSION/drivers/net/wireless/ath/key.c \
		linux-$VERSION/drivers/net/wireless/ath/dfs_pattern_detector.c linux-$VERSION/drivers/net/wireless/ath/dfs_pri_detector.c \
		linux-$VERSION/drivers/net/wireless/ath/debug.c
	mv src/ath10k-extract/ath10k src/ath10k
	cp src/ath10k-extract/*.c src/ath10k-extract/*.h src/
	rm -rf src/ath10k-extract
	for p in "$W"/patches-ath10k/*.patch; do
		[ -f "$p" ] && patch -s --no-backup-if-mismatch -d src/ath10k -p1 < "$p"
	done
	echo "$VERSION $SHA256 $A10PATCHES" > src/ath10k/.release
fi
[ "$1" = fetch ] && { echo "lx/build.sh: ath10k of Linux $VERSION: $B/src/ath10k"; exit 0; }

# --- FreeBSD's LinuxKPI and the kernel headers under it, with our patches on top. When the patches
# change, the tree is taken from the archive again (as components/metal/tools/mk-mesa.sh does with Mesa's).
FREEBSD=15.1
FREEBSD_SHA256=cf5762da53fd52e1eaf0f9ceee9bf58cbe314c821031d0d9ffa76823185a89e1
FSYS="compat/linuxkpi sys arm64/include net net80211 netinet netinet6 vm kern tools libkern ddb
	security fs/pseudofs crypto opencrypto geom bsm isa cam rpc xdr x86/include ofed/include
	dev/pci dev/ofw dev/fdt dev/acpica dev/usb dev/iicbus dev/backlight
	contrib/ck/include contrib/dev/acpica/include contrib/libnv"
PATCHES=$(cat "$W"/patches/*.patch 2>/dev/null | sha256sum | cut -d' ' -f1)
if [ "$(cat freebsd/.release 2>/dev/null)" != "$FREEBSD $FREEBSD_SHA256 $PATCHES" ]; then
	[ -f freebsd-$FREEBSD-src.txz ] || curl -sL --fail -o freebsd-$FREEBSD-src.txz \
		https://download.freebsd.org/releases/amd64/$FREEBSD-RELEASE/src.txz
	echo "$FREEBSD_SHA256  freebsd-$FREEBSD-src.txz" | sha256sum -c --quiet
	rm -rf freebsd gen obj
	mkdir freebsd
	tar xJf freebsd-$FREEBSD-src.txz -C freebsd --strip-components=2 usr/src/COPYRIGHT \
		$(for d in $FSYS; do echo usr/src/sys/$d; done)
	for p in "$W"/patches/*.patch; do
		[ -f "$p" ] && patch -s --no-backup-if-mismatch -d freebsd -p1 < "$p"
	done
	echo "$FREEBSD $FREEBSD_SHA256 $PATCHES" > freebsd/.release
fi
S=$B/freebsd/sys

# --- what FreeBSD's build would have generated: the interfaces of its device framework, and the
# option headers, which here say only that there is an Internet
if [ ! -d gen ]; then
	mkdir gen
	(
		cd gen
		ln -s $S/arm64/include machine
		for m in kern/device_if.m kern/bus_if.m dev/pci/pci_if.m dev/pci/pci_iov_if.m dev/pci/pcib_if.m \
			dev/iicbus/iicbus_if.m dev/iicbus/iicbb_if.m dev/backlight/backlight_if.m dev/usb/usb_if.m \
			dev/ofw/ofw_bus_if.m; do
			awk -f $S/tools/makeobjops.awk $S/$m -h
		done
		for o in h p q; do awk -f $S/tools/vnode_if.awk $S/kern/vnode_if.src -$o; done
		for o in $(grep -rhoE "opt_[a-z0-9_]+\.h" $S | sort -u) lkpi_iic_if.h; do : > $o; done
		printf '#define INET 1\n#define INET6 1\n' > opt_inet.h
		printf '#define INET6 1\n' > opt_inet6.h
		printf '#define SMP 1\n' > opt_global.h
	)
fi

# --- SAE (WPA3) and PMF: hostap's SAE arithmetic on Mbed TLS, both fetched like Linux and FreeBSD above
SAE=$W/sae
HOSTAP=2.11
HOSTAP_SHA256=912ea06f74e30a8e36fbb68064d6cdff218d8d591db0fc5d75dee6c81ac7fc0a
MBEDTLS=3.6.7
MBEDTLS_SHA256=a7e8bcbec0e6f761b4af24f25677626b35f762f68eef79c08677a363212d11f6
if [ ! -f "$W/sae/sae.c" ]; then
	echo "lx/build.sh: no SAE sources in $W/sae" >&2
	exit 1
fi
for pair in "wpa_supplicant-$HOSTAP.tar.gz $HOSTAP $HOSTAP_SHA256" "mbedtls-$MBEDTLS.tar.bz2 $MBEDTLS $MBEDTLS_SHA256"; do
	set -- $pair
	arch=$1 ver=$2 sum=$3
	[ -f "$B/$arch" ] || curl -sL --fail -o "$B/$arch" "$( [ "$ver" = "$HOSTAP" ] && echo https://w1.fi/releases/$arch || echo https://github.com/Mbed-TLS/mbedtls/releases/download/mbedtls-$ver/$arch )"
	echo "$sum  $B/$arch" | sha256sum -c --quiet
	dir=$B/$(echo "$arch" | sed -e "s/\.tar\.gz$//" -e "s/\.tar\.bz2$//")
	if [ ! -f "$dir/.release" ] || [ "$(cat "$dir/.release")" != "$sum" ]; then
		rm -rf "$dir"
		mkdir "$dir"
		tar xf "$B/$arch" -C "$dir" --strip-components=1
		echo "$sum" > "$dir/.release"
	fi
done
HOSTAP_DIR=$B/wpa_supplicant-$HOSTAP
MBEDTLS_DIR=$B/mbedtls-$MBEDTLS

# --- compile: the driver's files that are built so far, and ours
DRIVER="core hal qmi ce hw fw htc wmi mac reg peer dp dp_rx dp_tx hal_rx hal_tx dbring p2p"
ATH10K_DRIVER="mac debug core htc htt htt_rx htt_tx txrx wmi wmi-tlv bmi hw p2p swap ce snoc qmi qmi_wlfw_v01"
ATH_COMMON_DRIVER="main regd hw key dfs_pattern_detector dfs_pri_detector"
export IPHONEOS_DEPLOYMENT_TARGET=16.5
CC="clang -target arm64-apple-darwin"
LD=$XNUDEPS/host/bin/ld64
CFLAGS="-mkernel -mgeneral-regs-only -fno-builtin -fno-common -ffreestanding -fno-strict-aliasing
	-funsigned-char -nostdinc -std=gnu17 -O2 -g -w
	-D__FreeBSD__=15 -D_KERNEL -DKLD_MODULE -DHAVE_KERNEL_OPTION_HEADERS -include opt_global.h
	-I$W/include -Igen -I$S -I$S/contrib/ck/include
	-I$S/compat/linuxkpi/common/include -I$S/compat/linuxkpi/dummy/include
	-include $S/compat/linuxkpi/common/include/linux/kconfig.h -DLINUXKPI_VERSION=70000"
DFLAGS="-Isrc/ath11k -Isrc -include $W/include/lx_prelude.h -DCONFIG_ATH11K_AHB -DCONFIG_ATH11K_DEBUG -DLX_HAVE_SAE
	-DKBUILD_MODNAME=\"ath11k\""
# two headers are the kernel's: what it offers this object (kernel/lx/include/lx_os.h), and its QMI
# helpers (kernel/lx/include/linux/soc/qcom/qmi.h)
for h in lx qmi; do
	[ -f "$XNU_SRC/bsd/sys/board/$h.h" ] || { echo "lx/build.sh: the kernel tree has no bsd/sys/board/$h.h (kernel/build.sh first)" >&2; exit 1; }
done
DFLAGS="$DFLAGS -DLX_DARWIN_LX_H=\"$XNU_SRC/bsd/sys/board/lx.h\" -DLX_DARWIN_QMI_H=\"$XNU_SRC/bsd/sys/board/qmi.h\""
W10FLAGS="-Isrc/ath10k -Isrc -include $W/include/lx_prelude.h -DCONFIG_ATH10K -DCONFIG_ATH10K_SNOC -DCONFIG_ATH10K_CE -DCONFIG_ATH10K_DEBUG -DCONFIG_ATH_COMMON -DKBUILD_MODNAME=\"ath10k\" -DLX_DARWIN_LX_H=\"$XNU_SRC/bsd/sys/board/lx.h\" -DLX_DARWIN_QMI_H=\"$XNU_SRC/bsd/sys/board/qmi.h\""
mkdir -p obj out
rm -f obj/*.err
compile() {		# compile SOURCE OBJECT [FLAGS]: only when the object is older than anything it was made of
	local src=$1 obj=$2
	shift 2
	if [ -f "$obj" ] && [ -f "$obj.d" ] && [ -z "$(find $(sed -e 's/^[^:]*://' -e 's/\\$//' "$obj.d") "$0" -newer "$obj" 2>/dev/null | head -1)" ]; then
		return
	fi
	$CC $CFLAGS "$@" -MMD -MF "$obj.d" -c "$src" -o "$obj" 2> "$obj.err" || rm -f "$obj"
}
for f in $DRIVER; do compile src/ath11k/$f.c obj/ath11k_$f.o $DFLAGS & done
for f in $ATH10K_DRIVER; do compile src/ath10k/$f.c obj/ath10k_${f//-/_}.o $W10FLAGS & done
for f in $ATH_COMMON_DRIVER; do compile src/$f.c obj/ath_$f.o $W10FLAGS & done
for f in "$W"/src/*.c; do [ -f "$f" ] && compile "$f" obj/lx_$(basename "$f" .c).o $DFLAGS -I$W/src -I$SAE & done
wait
# SAE's own objects: mbedtls primitives, hostap's SAE/dragonfly/sha256/wpabuf, and kernel/lx/sae's glue
SAE_SDK=${DARWIN_SDK:-$DARWIN/../sdks/iPhoneOS16.5.sdk}
[ -d "$SAE_SDK/usr/include" ] || SAE_SDK=${THEOS:-/nonexistent}/sdks/iPhoneOS16.5.sdk
SCC="clang -target arm64-apple-ios16.5 -isysroot $SAE_SDK"
SAECFLAGS="-O2 -g -std=gnu11 -fno-strict-aliasing -mkernel -mgeneral-regs-only -ffreestanding -fno-builtin -w -D_FORTIFY_SOURCE=0
	-DCONFIG_SAE -DCONFIG_ECC -DCONFIG_NO_STDOUT_DEBUG -DCONFIG_NO_WPA_MSG -DCONFIG_NO_RANDOM_POOL
	-DMBEDTLS_CONFIG_FILE=\"$SAE/mbedtls_config.h\" -include $SAE/platform.h -DLX_DARWIN_LX_H=\"$XNU_SRC/bsd/sys/board/lx.h\"
	-I$SAE -I$HOSTAP_DIR/src -I$HOSTAP_DIR/src/utils -I$MBEDTLS_DIR/include -I$MBEDTLS_DIR/library"
SAE_OBJS=
bad=
compile_sae() {
	local src=$1 obj=$2
	shift 2
	if [ -f "$obj" ] && [ -f "$obj.d" ] && [ -z "$(find $(sed -e 's/^[^:]*://' -e 's/\\$//' "$obj.d") "$0" -newer "$obj" 2>/dev/null | head -1)" ]; then return; fi
	$SCC $SAECFLAGS "$@" -MMD -MF "$obj.d" -c "$src" -o "$obj" 2> "$obj.err" || rm -f "$obj"
}
for f in bignum bignum_core bignum_mod bignum_mod_raw constant_time ecp ecp_curves platform platform_util sha256 aes cipher cipher_wrap cmac; do
	compile_sae "$MBEDTLS_DIR/library/$f.c" "obj/sae_mbedtls_$f.o" &
done
for f in common/sae common/dragonfly crypto/sha256 crypto/sha256-prf crypto/sha256-kdf utils/wpabuf; do
	compile_sae "$HOSTAP_DIR/src/$f.c" "obj/sae_hostap_$(basename "$f").o" &
done
for f in platform crypto sae; do compile_sae "$SAE/$f.c" "obj/sae_lx_$f.o" & done
wait
for f in obj/sae_*.err; do
	[ -e "$f" ] && [ -s "$f" ] && [ ! -f "${f%.err}" ] && { echo "--- $(basename "$f" .o.err)"; grep -m6 -A3 "error:" "$f"; bad=1; }
done
[ -z "$bad" ] || exit 1
SAE_OBJS=$(for f in obj/sae_*.o; do echo "$f"; done)
bad=
for f in obj/*.err; do
	[ -s "$f" ] && [ ! -f "${f%.err}" ] && { echo "--- $(basename "$f" .o.err)"; grep -m6 -A3 "error:" "$f"; bad=1; }
done
[ -z "$bad" ] || exit 1
OBJECTS=$(for f in $DRIVER; do echo obj/ath11k_$f.o; done; for f in $ATH10K_DRIVER; do echo obj/ath10k_${f//-/_}.o; done; for f in $ATH_COMMON_DRIVER; do echo obj/ath_$f.o; done; for f in "$W"/src/*.c; do echo obj/lx_$(basename "$f" .c).o; done; echo "$SAE_OBJS")

# --- tie it all into one Mach-O archive.  (ld64.lld does not implement relocatable `-r` linking, so the
# kernel links the archive with -force_load; the stubs for the driver's unbuilt files are made from the
# symbols every object leaves undefined.)  First rename the few global names of ours that the kernel
# already exports, so the archive's objects cannot collide with it.
OBJCOPY=${OBJCOPY:-llvm-objcopy}
RENAMES=(_printf=_lx_printf _kmem_free=_lx_kmem_free _log=_lx_log _hz=_lx_hz _crc32_tab=_lx_crc32_tab)
RFLAGS=()
for r in "${RENAMES[@]}"; do RFLAGS+=(--redefine-sym "$r"); done
for o in $OBJECTS; do
	"$OBJCOPY" "${RFLAGS[@]}" "$o" "$o.new" 2>/dev/null && mv "$o.new" "$o" || rm -f "$o.new"
done
# ath10k and ath11k both define module_param descriptors with the same generic names
A10RENAMES=(_linuxkpi_debug_mask_desc=_ath10k_linuxkpi_debug_mask_desc _linuxkpi_frame_mode_desc=_ath10k_linuxkpi_frame_mode_desc)
A10RFLAGS=()
for r in "${A10RENAMES[@]}"; do A10RFLAGS+=(--redefine-sym "$r"); done
for f in $ATH10K_DRIVER; do
	o=obj/ath10k_${f//-/_}.o
	"$OBJCOPY" "${A10RFLAGS[@]}" "$o" "$o.new" 2>/dev/null && mv "$o.new" "$o" || rm -f "$o.new"
done
for f in $ATH_COMMON_DRIVER; do
	o=obj/ath_$f.o
	"$OBJCOPY" "${A10RFLAGS[@]}" "$o" "$o.new" 2>/dev/null && mv "$o.new" "$o" || rm -f "$o.new"
done

# Undefined symbols no object of ours defines (looked at without the kernel/library names XNU supplies).
KERNEL="memcmp memcpy memmove memset strcmp strncmp strlen strnlen strchr strrchr strlcpy strlcat bzero
	snprintf vsnprintf nanouptime __stack_chk_fail __stack_chk_guard"
llvm-nm -g --defined-only --format=just-symbols $OBJECTS 2>/dev/null | sed 's/^_//' | sort -u > out/defined.txt
llvm-nm -u --format=just-symbols $OBJECTS 2>/dev/null | sed 's/^_//' | sort -u > out/undefined-all.txt
comm -23 out/undefined-all.txt out/defined.txt > out/undefined.txt
: > out/stubs.txt
: > out/stubs.s
missing=
for s in $(cat out/undefined.txt); do
	case " $(echo $KERNEL) " in *" $s "*) continue ;; esac
	case $s in
	lx_os_*|qmi_*|darwin_qmi_*|darwin_awdl_*|section\$*) continue ;;
	ath11k_*|__ath11k_*|ath10k_*|__ath10k_*|ath_*|__ath_*) ;;
	*) echo "lx/build.sh: nothing defines $s" >&2; missing=1; continue ;;
	esac
	echo $s >> out/stubs.txt
	printf '\t.globl _%s\n_%s:\n\tadrp x0, 1f@PAGE\n\tadd x0, x0, 1f@PAGEOFF\n\tb _lx_stub\n\t.cstring\n1:\t.asciz "%s"\n\t.text\n\t.p2align 2\n' \
		$s $s $s >> out/stubs.s
done
[ -z "$missing" ] || exit 1
$CC -c out/stubs.s -o out/stubs.o
# The archive at the name the kernel asks for.  Members are extracted in place when the kernel links:
# the kernel's build gives it -force_load, so the strong lx_start/lx_prepare/lx_stop/lx_transmit win over
# the weak stand-ins in board/lx.c, and the driver's objects come with them.
# relocatable Mach-O object (ld64.lld -r) as the new kernel build links directly, exported symbols restricted
printf '_lx_prepare\n_lx_start\n_lx_stop\n_lx_transmit\n' > out/exported.txt
rm -f out/ath11k.o
"$LD" -r -arch arm64 -exported_symbols_list out/exported.txt $OBJECTS out/stubs.o -o out/ath11k.o || exit 1
echo "lx/build.sh: out/ath11k.o: $(llvm-size out/ath11k.o | awk 'NR == 2 { print $1 + $2 }') bytes of code and data from" \
	"$(echo $DRIVER | wc -w) of the driver's files; $(wc -l < out/stubs.txt) functions of the others are stubs (out/stubs.txt);" \
	"asks the kernel for $(llvm-nm -u --format=just-symbols out/ath11k.o | grep -vc 'section\$') names"
