#!/bin/bash
# Build the Surface Duo 1 (4.14) kernel Image with AOSP Clang + GNU binutils 2.27
# and optionally repack boot.img using stock ramdisk + dtb.
#
# Usage:
#   ./build-kernel.sh [CLANG_BIN] [GNU_BIN] [OUT_DIR]
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
CLANG_BIN="${1:-/mnt/external/duo-de-a17/aosp/prebuilts/clang/host/linux-x86/clang-r547379/bin}"
GNU_BIN="${2:-/mnt/external/duo-de-a17/kernel_toolchains/aarch64-linux-android-4.9/bin}"
OUT="${3:-out_clang_gnu}"
JOBS="${JOBS:-4}"

export PATH="$CLANG_BIN:$GNU_BIN:$PATH"

cd "$ROOT"
mkdir -p "$OUT"
if [ ! -f "$OUT/.config" ]; then
    cp arch/arm64/configs/vendor/surfaceduo-duo-de_defconfig "$OUT/.config"
fi

nice -n 10 make -j"$JOBS" O="$OUT" ARCH=arm64 \
    CC=clang \
    CLANG_TRIPLE=aarch64-linux-gnu- \
    CROSS_COMPILE=aarch64-linux-android- \
    HOSTCC=gcc HOSTCXX=g++ \
    HOSTCFLAGS="-DOPENSSL_ENGINE_STUBS" \
    KCFLAGS="-gdwarf-4 -Wno-error -Wno-strict-prototypes -Wno-unused-but-set-variable" \
    olddefconfig Image

ls -lh "$OUT/arch/arm64/boot/Image"
