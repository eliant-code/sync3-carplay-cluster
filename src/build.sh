#!/bin/sh
# Builds the bridge (cpnav) and logmask for SYNC 3 (QNX 6.5, ARMv7 softfp).
# Needs the arm-fmods-nto-qnx6.5.0eabi toolchain on PATH and a QNX 6.5 sysroot (see README).
set -e
SYSROOT=${SYSROOT:-$HOME/sysroot/qnx_6.5_sysroot-master}
CC=arm-fmods-nto-qnx6.5.0eabi-gcc
STRIP=arm-fmods-nto-qnx6.5.0eabi-strip
cd "$(dirname "$0")"
mkdir -p stub/out
# link-time stand-in for Ford's libNS_FrameworkUnified.so (the real one is on the car)
$CC --sysroot="$SYSROOT" -shared -fPIC -Wl,-soname,libNS_FrameworkUnified.so -o stub/out/libNS_FrameworkUnified.so stub/ns.c
$CC -std=gnu99 -O2 -Wall -Wno-unused-function --sysroot="$SYSROOT" -o cpnav cpnav.c pas_app_stubs.c \
    -Lstub/out -lNS_FrameworkUnified -static-libgcc -Wl,--export-dynamic
$STRIP cpnav
$CC -std=gnu99 -O2 -Wall --sysroot="$SYSROOT" -o ../tools/logmask ../tools/logmask.c
$STRIP ../tools/logmask
echo "built: src/cpnav tools/logmask"
