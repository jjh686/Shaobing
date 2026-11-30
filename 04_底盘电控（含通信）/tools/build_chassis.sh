#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
flash_dir=$(cd -- "$root/.." && pwd)/_flash
mkdir -p "$root/build/chassis" "$flash_dir"
cmake -S "$root" -B "$root/build/chassis" -G 'Unix Makefiles'
cmake --build "$root/build/chassis" -j"${JOBS:-4}"
for ext in elf hex; do
  cp "$root/build/chassis/basic_framework.$ext" "$flash_dir/DiPan_Board.$ext"
done
arm-none-eabi-size "$flash_dir/DiPan_Board.elf"
echo "Built chassis firmware: $flash_dir/DiPan_Board.elf (not flashed)"
