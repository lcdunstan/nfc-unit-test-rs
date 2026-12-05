#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

CARGO="/home/luke/.cargo/bin/cargo"
TARGET_DIR="$("$CARGO" metadata --format-version 1 --no-deps | /home/luke/esp32/.venv/bin/python -c 'import json,sys; print(json.load(sys.stdin)["target_directory"])')"
ELF="$TARGET_DIR/riscv32imac-unknown-none-elf/release/nfc-unit-test-rs"
BIN="$TARGET_DIR/riscv32imac-unknown-none-elf/release/nfc-unit-test-rs.bin"
ESPTOOL="/home/luke/esp32/.venv/bin/esptool"
PORT="${1:-/dev/ttyACM0}"

echo "[1/3] Building bare-metal Rust firmware (release)..."
"$CARGO" build --release

echo "[2/3] Converting ELF to ESP32-C6 flash image..."
"$ESPTOOL" --chip esp32c6 elf2image \
    --flash-mode dio \
    --flash-freq 80m \
    --flash-size 8MB \
    --elf-sha256-offset 0xb0 \
    --flash-mmu-page-size 32KB \
    -o "$BIN" "$ELF"

echo "[3/3] Flashing application image to 0x10000 on $PORT..."
"$ESPTOOL" --chip esp32c6 --port "$PORT" --baud 460800 \
    --before default-reset --after hard-reset \
    write-flash -z --flash-mode dio --flash-freq 80m --flash-size detect \
    0x10000 "$BIN"
