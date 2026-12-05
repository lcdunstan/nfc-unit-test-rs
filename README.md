# ESP32-C6 Universal NFC / RFID 2 Tester — Bare-Metal Rust (`esp-hal`)

Universal bare-metal Rust (`#![no_std]`, `#![no_main]`, [`esp-hal`](https://github.com/esp-rs/esp-hal) `1.0.0`) firmware with **automatic board and reader detection**.

### Supported Boards (Auto-Detected at Boot)
- **M5Stack NanoC6 (ESP32-C6FH4)** — headless mode, WS2812 RGB LED (`GPIO20` + `GPIO19` power gate), Grove HY2.0-4P port.
- **Waveshare ESP32-C6-LCD-1.3 (ESP32-C6FH4)** — WS2812 RGB LED (`GPIO8`), live **240×240 ST7789V2 IPS LCD** UI (`SPI2 @ 40 MHz`), and `LEDC` PWM backlight (`GPIO22`).

### Supported I2C Readers (Auto-Detected at Boot)
- **M5Stack NFC Universal Unit** (SKU: U216 / **ST25R3916** @ `0x50`)
- **M5Stack RFID 2 Unit** (SKU: U031-B / **WS1850S** MFRC522-compatible @ `0x28`)

---

## 1. Wiring Diagram

![ESP32-C6-LCD-1.3 and NanoC6 NFC/RFID Wiring](docs/wiring-nfc-rfid2.svg)

Fixed I2C pinout on both boards: **`GPIO1 = SCL`**, **`GPIO2 = SDA`** (`400 kHz`).

> **Seeed vs M5Stack Grove cable note:** Both use the identical HY2.0-4P pin order (`GND | 5V | SDA | SCL`), but swap Yellow/White wire colors:
> - **Seeed Grove cable:** `Red → 5V`, `Black → GND`, **`Yellow (SCL) → GPIO1`**, **`White (SDA) → GPIO2`**
> - **M5Stack Grove cable:** `Red → 5V`, `Black → GND`, **`White (SCL) → GPIO1`**, **`Yellow (SDA) → GPIO2`**

---

## 2. Key Highlights

- **Zero C Toolchain / No ESP-IDF / No FreeRTOS:** Compiles directly with mainline `rustc` (`riscv32imac-unknown-none-elf`) against `esp-hal = "=1.0.0"`.
- **Direct Bootloader Compatibility (`EspAppDesc`):** Embeds the 256-byte ESP-IDF application descriptor in `.rodata_desc` so `esptool elf2image` produces an image that boots from the standard `0x10000` factory partition.
- **Hardware Board Auto-Detection:** Probes the external `10 kΩ` pull-up resistors on `GPIO5/6/7/21` (present on Waveshare ESP32-C6-LCD-1.3; NC / LED-to-GND on NanoC6) to automatically configure the RGB LED and optional LCD.
- **Pure Rust Drivers:**
  - **ST25R3916 (`0x50`) & WS1850S (`0x28`):** Identity/register verification, ISO14443A `WUPA`/anticollision (4B & 7B UIDs), `SELECT`, Type 2 `READ` (Pages 4–7), and `WRITE` (Page 4).
  - **ST25R3916 Passive Card Emulation (`src/tag_emu.rs`):** Emulates an ISO14443A **Type 2 Tag (NTAG213)** with configurable 4B/7B UID, NDEF Text & URL payloads, `READ`/`FAST_READ`/`GET_VERSION`/`WRITE`/`HLTA`, and dedicated LCD emulation status screen (Reader Mode remains the default at boot).
  - **ST7789V2 (`src/st7789.rs`, `src/lcd_ui.rs`, `src/font5x7.rs`):** 40 MHz SPI IPS driver with built-in 5×7 font, live tag dashboard (UID, tag type, ATQA/SAK, Pages 4–7 hex & ASCII, tap counter), and LEDC PWM backlight.
  - **WS2812B RGB LED (`RMT @ 80 MHz`):** Solid green = ready, blinking red = no reader, cyan flash = tag detected.
  - **Charger-Safe Non-Blocking USB-Serial/JTAG CLI (`nfc-rs>`):** Works untethered on a USB power bank without blocking when no host terminal is attached.

---

## 3. Build & Flash

```bash
# Build only
cargo build --release

# Build, convert ELF -> BIN, and flash to /dev/ttyACM0
./flash.sh
```

---

## 4. Interactive CLI Commands (`nfc-rs>`)

| Command | Description |
|---------|-------------|
| `help` | Show available commands |
| `status` | Show detected board, active reader, poll state, tap count, and LCD status |
| `tag` | Poll once for an ISO14443A NFC/RFID tag (`UID`, `ATQA`, `SAK`, `Pages 4-7`) |
| `tagwrite <8_hex_chars>` | Write 4 bytes to Page 4 of NTAG/Ultralight and verify readback |
| `poll` | Toggle continuous 250 ms background tag polling (`ON` by default) |
| `scan` | Scan I2C bus (`0x08`..`0x77`) |
| `probe` | Auto-detect & verify NFC Unit (`0x50`) / RFID 2 Unit (`0x28`) |
| `dump` | Dump registers (`0x00`..`0x3F`) of the active unit |
| `read <reg_hex>` | Read a single register (`0x00`..`0x3F`) |
| `write <reg_hex> <val_hex>` | Write a register and print readback |
| `cmd <cmd_hex>` | Send ST25R3916 direct command (`0x50` unit only) |
| `vdd` | Measure ST25R3916 supply voltage (`0x50` unit only) |
| `emu [on\|off\|status]` | Enter/exit passive NTAG213 card emulation mode (`ST25R3916 0x50` only; Reader Mode is default) |
| `emu uid <8\|14_hex>` | Set emulated 4-byte or 7-byte UID (default `04:E5:32:C6:01:02:03`) |
| `emu text <message>` | Encode an NDEF Text (`en`) record into the emulated tag |
| `emu url <url>` | Encode an NDEF URL record into the emulated tag (e.g. `emu url https://example.com`) |
| `bl <0..100>` | Set LCD backlight brightness % *(ESP32-C6-LCD-1.3 only)* |
| `rot <0..3>` | Rotate LCD `0°/90°/180°/270°` *(ESP32-C6-LCD-1.3 only)* |
| `reboot` | Software reset |
