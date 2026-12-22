#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
OUT_DIR="$SCRIPT_DIR/firmware"

mkdir -p "$OUT_DIR"

STM32_ELF="$REPO_ROOT/Car_Project/build/Debug/Car_Project.elf"
ESP_BOOT="$REPO_ROOT/ESP32_UI/build/bootloader/bootloader.bin"
ESP_PART="$REPO_ROOT/ESP32_UI/build/partition_table/partition-table.bin"
ESP_APP="$REPO_ROOT/ESP32_UI/build/ESP32_UI.bin"

for f in "$STM32_ELF" "$ESP_BOOT" "$ESP_PART" "$ESP_APP"; do
    if [[ ! -f "$f" ]]; then
        echo "[错误] 缺少固件文件: $f" >&2
        exit 1
    fi
done

cp -f "$STM32_ELF" "$OUT_DIR/Car_Project.elf"
cp -f "$ESP_BOOT"  "$OUT_DIR/bootloader.bin"
cp -f "$ESP_PART"  "$OUT_DIR/partition-table.bin"
cp -f "$ESP_APP"   "$OUT_DIR/ESP32_UI.bin"

echo "[OK] 已打包最新双端固件至: $OUT_DIR"
ls -lh "$OUT_DIR"
