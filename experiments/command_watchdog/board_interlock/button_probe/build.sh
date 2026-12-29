#!/usr/bin/env bash
# Offline only. The input directory contains arduino-cli, OpenCR, data,
# downloads and tool/usr/bin/arm-none-eabi-* as described in README.md.
set -euo pipefail
root=$(realpath "${1:?pass the prepared offline tool directory}")
sketch=$(dirname "$(realpath "$0")")
rev=68ec75d8a400949580ecf263e0105ea9743b878e
test "$(git -C "$root/OpenCR" rev-parse HEAD)" = "$rev"
test -z "$(git -C "$root/OpenCR" status --porcelain --untracked-files=all --ignored)"
test -s "$root/data/package_index.json"
test -s "$root/data/library_index.json"
test -d "$root/downloads"
out=$(mktemp -d)
printf 'Output %s\n' "$out"
export HOME="$out" XDG_CACHE_HOME="$out/cache" XDG_CONFIG_HOME="$out/config"
export ARDUINO_DIRECTORIES_USER="$out/user" ARDUINO_DIRECTORIES_DATA="$out/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$root/downloads"
mkdir -p "$out/user/hardware/OpenCR"
cp -a "$root/data" "$out/data"
ln -s "$root/OpenCR/arduino/opencr_arduino/opencr" "$out/user/hardware/OpenCR/OpenCR"
gcc="$root/tool/usr"
cd "$out"
"$root/arduino-cli" compile --fqbn OpenCR:OpenCR:OpenCR --jobs 2 \
    --build-property "runtime.tools.opencr_gcc.path=$gcc" \
    --build-property "compiler.cpp.extra_flags=-DMOVEIT_BUTTON_PROBE_USB_ONLY" \
    --build-property 'compiler.c.elf.extra_flags=-Wl,--wrap=main' \
    --build-path "$out/build" "$sketch"
elf="$out/build/button_probe.ino.elf"
"$gcc/bin/arm-none-eabi-nm" -C "$elf" > "$out/symbols.txt"
test -z "$("$gcc/bin/arm-none-eabi-nm" -u "$elf")"
grep -w __wrap_main "$out/symbols.txt"
grep -w getPushButton "$out/symbols.txt"
grep -aFq MOVEIT_BUTTON_PROBE_V1 "$out/build/button_probe.ino.bin"
if grep -Ei '\b(main|hw_init|var_init|drv_dxl\w*|drv_eeprom\w*|turtlebot3\w*|dynamixel\w*)\b' "$out/symbols.txt"; then
    echo 'Unexpected startup or motor symbol' >&2
    exit 1
fi
sha256sum "$out/build/button_probe.ino.bin"
