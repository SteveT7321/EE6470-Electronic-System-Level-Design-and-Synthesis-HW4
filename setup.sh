#!/usr/bin/env bash
# Build the HW4 platform (riscv-vp-acc) on upstream riscv-vp.
#   ./setup.sh                      clone riscv-vp into ./riscv-vp-upstream
#   RISCV_VP=/path/to/riscv-vp ./setup.sh   reuse an existing checkout (e.g. the
#                                   one Final-FFT/part2-riscv-vp/setup.sh made)
# Prerequisites (build tools, boost, CMake >= 3.18, xPack riscv-none-elf-gcc):
# see Final-FFT/part2-riscv-vp/setup.sh, which installs the same set.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
RISCV_VP_COMMIT=48b2f5877b2368cc466fb0da155db349e676c0b0   # same as Final-FFT
RISCV_VP=${RISCV_VP:-$HERE/riscv-vp-upstream}
export PATH=$HOME/.local/bin:$PATH   # user-local CMake on Ubuntu 20.04

if [ ! -d "$RISCV_VP" ]; then
	git clone https://github.com/agra-uni-bremen/riscv-vp.git "$RISCV_VP"
	git -C "$RISCV_VP" checkout -q "$RISCV_VP_COMMIT"
	git -C "$RISCV_VP" submodule update --init --recursive
fi
ln -sfn "$HERE/riscv-vp/vp/src/platform/basic-acc" "$RISCV_VP/vp/src/platform/basic-acc"
# re-run CMake on an existing build so the platform glob picks up basic-acc
if [ -f "$RISCV_VP/vp/build/Makefile" ]; then cmake "$RISCV_VP/vp/build" >/dev/null; fi
make -C "$RISCV_VP" -j"$(nproc)" vps
ls -l "$RISCV_VP/vp/build/bin/riscv-vp-acc"
echo "Next: cd $HERE/riscv-vp/sw/basic-mm && make check VP_BIN=$RISCV_VP/vp/build/bin"
