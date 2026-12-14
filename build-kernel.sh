#!/usr/bin/env bash
set -euo pipefail

KERNEL_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "${KERNEL_DIR}"
OUT_DIR="${KERNEL_DIR}/out"
CLANG_BIN="/mnt/external/duo-de-a17/aosp/prebuilts/clang/host/linux-x86/clang-r547379/bin"
GNU_BIN="/mnt/external/duo-de-a17/kernel_toolchains/aarch64-linux-android-4.9/bin"
JOBS="${JOBS:-4}"

export PATH="${CLANG_BIN}:${GNU_BIN}:${PATH}"
export ARCH=arm64
export SUBARCH=arm64

MAKE_ARGS=(
    O="${OUT_DIR}"
    ARCH=arm64
    CC=clang
    CLANG_TRIPLE=aarch64-linux-gnu-
    CROSS_COMPILE=aarch64-linux-android-
    LD=aarch64-linux-android-ld
    AR=llvm-ar
    NM=llvm-nm
    OBJCOPY=llvm-objcopy
    OBJDUMP=llvm-objdump
    STRIP=llvm-strip
    HOSTCFLAGS="-DOPENSSL_ENGINE_STUBS"
)

if [[ "${1:-}" == "defconfig" ]]; then
    make "${MAKE_ARGS[@]}" vendor/sm8150-qgki_defconfig vendor/surfaceduo.config
    exit 0
fi

if [[ ! -f "${OUT_DIR}/.config" ]]; then
    make "${MAKE_ARGS[@]}" vendor/sm8150-qgki_defconfig vendor/surfaceduo.config
fi

nice -n 10 make -j"${JOBS}" "${MAKE_ARGS[@]}" "${@:-Image}"
