//! Universal bare-metal Rust (`no_std`, `esp-hal` 1.0) NFC / RFID 2 test firmware
//! with automatic board detection supporting BOTH:
//!   - **M5Stack NanoC6** (WS2812 on GPIO20 + power-enable GPIO19, Grove HY2.0-4P)
//!   - **Waveshare ESP32-C6-LCD-1.3** (WS2812 on GPIO8, 240x240 ST7789V2 IPS LCD,
//!     LEDC PWM backlight on GPIO22, Grove jumper wires on BOOT-side header)
//!
//! Supported I2C NFC/RFID Readers (Grove I2C: SDA=GPIO2 Yellow, SCL=GPIO1 White):
//!   1. M5Stack NFC Universal Unit (SKU: U216 / ST25R3916 @ I2C 0x50)
//!   2. M5Stack RFID 2 Unit        (SKU: U031-B / WS1850S MFRC522-compatible @ I2C 0x28)
//!
//! Hardware Auto-Detection:
//!   Probes external 10 kΩ pull-up resistors on GPIO5, GPIO6, GPIO7, GPIO21
//!   (present on ESP32-C6-LCD-1.3; unconnected / LED-to-GND on NanoC6).

#![no_std]
#![no_main]

mod font5x7;
mod lcd_ui;
mod nfca;
mod st25r3916;
mod st7789;
mod tag_emu;
mod ws1850s;

use core::fmt::Write as _;

use esp_hal::{
    Blocking,
    delay::Delay,
    gpio::{DriveMode, Flex, Input, InputConfig, Level, Output, OutputConfig, Pin, Pull},
    i2c::master::{AcknowledgeCheckFailedReason, Config as I2cConfig, Error as I2cError, I2c},
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, Channel as LedcChannel, ChannelIFace},
        timer::{self, Timer as LedcTimer, TimerIFace},
    },
    main,
    rmt::{Channel as RmtChannel, PulseCode, Rmt, Tx, TxChannelConfig, TxChannelCreator},
    spi::{
        Mode as SpiMode,
        master::{Config as SpiConfig, Spi},
    },
    system::software_reset,
    time::{Duration, Instant, Rate},
    usb_serial_jtag::UsbSerialJtag,
};

use crate::{
    nfca::{NfcaTagInfo, print_tag_info},
    st25r3916::St25r3916,
    st7789::{Rotation, St7789},
    tag_emu::EmulatedTag,
    ws1850s::Rfid2Ws1850s,
};

/* --------------------------------------------------------------------------
 * ESP-IDF Application Descriptor (.rodata_desc)
 * Allows flashing directly via `esptool elf2image` into the standard 0x10000
 * factory partition booted by the ESP-IDF 2nd-stage bootloader.
 * -------------------------------------------------------------------------- */

#[repr(C)]
pub struct EspAppDesc {
    pub magic_word: u32,
    pub secure_version: u32,
    pub reserv1: [u32; 2],
    pub version: [u8; 32],
    pub project_name: [u8; 32],
    pub time: [u8; 16],
    pub date: [u8; 16],
    pub idf_ver: [u8; 32],
    pub app_elf_sha256: [u8; 32],
    pub min_efuse_blk_rev_full: u16,
    pub max_efuse_blk_rev_full: u16,
    pub mmu_page_size: u8,
    pub reserv3: [u8; 3],
    pub reserv2: [u32; 18],
}

const fn pad_bytes<const N: usize>(s: &[u8]) -> [u8; N] {
    let mut out = [0u8; N];
    let mut i = 0;
    while i < s.len() && i + 1 < N {
        out[i] = s[i];
        i += 1;
    }
    out
}

#[unsafe(link_section = ".rodata_desc")]
#[unsafe(no_mangle)]
#[used]
pub static ESP_APP_DESC: EspAppDesc = EspAppDesc {
    magic_word: 0xABCD_5432,
    secure_version: 0,
    reserv1: [0; 2],
    version: pad_bytes(b"0.2.0-rust"),
    project_name: pad_bytes(b"nfc-unit-test-rs"),
    time: pad_bytes(b"00:00:00"),
    date: pad_bytes(b"2026-12-05"),
    idf_ver: pad_bytes(b"esp-hal-1.0.0"),
    app_elf_sha256: [0; 32],
    min_efuse_blk_rev_full: 0,
    max_efuse_blk_rev_full: u16::MAX,
    mmu_page_size: 15, // 32 KB (1 << 15)
    reserv3: [0; 3],
    reserv2: [0; 18],
};

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}

/* --------------------------------------------------------------------------
 * Hardware Auto-Detection (NanoC6 vs Waveshare ESP32-C6-LCD-1.3)
 * -------------------------------------------------------------------------- */

#[derive(Clone, Copy, PartialEq, Eq)]
enum BoardKind {
    NanoC6,
    Esp32C6Lcd13,
}

impl BoardKind {
    fn name(self) -> &'static str {
        match self {
            Self::NanoC6 => "M5Stack NanoC6",
            Self::Esp32C6Lcd13 => "Waveshare ESP32-C6-LCD-1.3",
        }
    }
}

/// Briefly discharges a pin LOW, releases to floating Hi-Z input, and checks
/// whether an external pull-up resistor pulls it back HIGH.
fn probe_ext_pullup<'d>(pin: impl Pin + 'd, delay: &Delay) -> bool {
    let mut flex = Flex::new(pin);
    flex.apply_output_config(&OutputConfig::default());
    flex.set_low();
    flex.set_output_enable(true);
    delay.delay_micros(10);

    flex.set_output_enable(false);
    flex.apply_input_config(&InputConfig::default().with_pull(Pull::None));
    flex.set_input_enable(true);
    delay.delay_millis(3);

    flex.is_high()
}

/* --------------------------------------------------------------------------
 * Charger-Safe Non-Blocking USB-Serial/JTAG Console Wrapper
 * -------------------------------------------------------------------------- */

struct Console<'d> {
    usb: UsbSerialJtag<'d, Blocking>,
}

impl<'d> Console<'d> {
    fn new(usb: UsbSerialJtag<'d, Blocking>) -> Self {
        Self { usb }
    }

    fn read_byte(&mut self) -> nb::Result<u8, core::convert::Infallible> {
        self.usb.read_byte()
    }

    fn write(&mut self, data: &[u8]) {
        for &b in data {
            if self.usb.write_byte_nb(b).is_err() {
                let _ = self.usb.flush_tx_nb();
                let start = Instant::now();
                while self.usb.write_byte_nb(b).is_err() {
                    if (Instant::now() - start) >= Duration::from_millis(2) {
                        return;
                    }
                }
            }
        }
        let _ = self.usb.flush_tx_nb();
    }
}

impl core::fmt::Write for Console<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.write(s.as_bytes());
        Ok(())
    }
}

/* --------------------------------------------------------------------------
 * Active NFC / RFID Unit Abstraction
 * -------------------------------------------------------------------------- */

#[derive(Clone, Copy, PartialEq, Eq)]
enum TestStatus {
    Ok,
    Fail,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ActiveUnit {
    None,
    St25r3916,    // M5Stack NFC Universal Unit (0x50)
    Rfid2Ws1850s, // M5Stack RFID 2 Unit (0x28)
}

impl ActiveUnit {
    fn label(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::St25r3916 => "NFC Unit (ST25R3916 @ 0x50)",
            Self::Rfid2Ws1850s => "RFID 2 Unit (WS1850S @ 0x28)",
        }
    }

    fn short_label(self) -> &'static str {
        match self {
            Self::None => "NO READER ON I2C (0x28/0x50)",
            Self::St25r3916 => "NFC UNIT (ST25R3916 @ 0x50)",
            Self::Rfid2Ws1850s => "RFID 2 (WS1850S @ 0x28)",
        }
    }

    fn is_present(self, i2c: &mut I2c<'_, Blocking>, delay: &Delay) -> bool {
        match self {
            Self::St25r3916 => St25r3916::new(i2c, delay).probe(),
            Self::Rfid2Ws1850s => Rfid2Ws1850s::new(i2c, delay).probe(),
            Self::None => false,
        }
    }

    fn poll_tag(
        self,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
        keep_field_on: bool,
    ) -> Option<NfcaTagInfo> {
        match self {
            Self::St25r3916 => St25r3916::new(i2c, delay).poll_nfca_tag(keep_field_on),
            Self::Rfid2Ws1850s => Rfid2Ws1850s::new(i2c, delay).poll_nfca_tag(keep_field_on),
            Self::None => None,
        }
    }

    fn read_reg(self, i2c: &mut I2c<'_, Blocking>, delay: &Delay, reg: u8) -> Result<u8, I2cError> {
        match self {
            Self::St25r3916 => St25r3916::new(i2c, delay).read_reg(reg),
            Self::Rfid2Ws1850s => Rfid2Ws1850s::new(i2c, delay).read_reg(reg),
            Self::None => Err(I2cError::AcknowledgeCheckFailed(
                AcknowledgeCheckFailedReason::Address,
            )),
        }
    }

    fn write_reg_and_readback(
        self,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
        reg: u8,
        val: u8,
    ) -> Result<u8, I2cError> {
        match self {
            Self::St25r3916 => {
                let mut nfc = St25r3916::new(i2c, delay);
                nfc.write_reg(reg, val).and_then(|_| nfc.read_reg(reg))
            }
            Self::Rfid2Ws1850s => {
                let mut rfid = Rfid2Ws1850s::new(i2c, delay);
                rfid.write_reg(reg, val).and_then(|_| rfid.read_reg(reg))
            }
            Self::None => Err(I2cError::AcknowledgeCheckFailed(
                AcknowledgeCheckFailedReason::Address,
            )),
        }
    }

    fn dump_registers(
        self,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
    ) {
        match self {
            Self::St25r3916 => St25r3916::new(i2c, delay).dump_registers(serial),
            Self::Rfid2Ws1850s => Rfid2Ws1850s::new(i2c, delay).dump_registers(serial),
            Self::None => {
                let _ = writeln!(serial, "No active NFC/RFID unit detected. Run 'probe'.\r");
            }
        }
    }

    fn write_page4(
        self,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
        bytes: [u8; 4],
    ) -> Option<NfcaTagInfo> {
        let [b0, b1, b2, b3] = bytes;
        match self {
            Self::St25r3916 => {
                let mut nfc = St25r3916::new(i2c, delay);
                let Some(info) = nfc.poll_nfca_tag(true) else {
                    nfc.field_off();
                    let _ = writeln!(
                        serial,
                        "No tag in field! Place tag on the reader and try again.\r"
                    );
                    return None;
                };
                let _ = writeln!(
                    serial,
                    "Tag selected (UID len={}, SAK=0x{:02X}). Writing Page 4 <= {:02X} {:02X} {:02X} {:02X}...\r",
                    info.uid_len, info.sak, b0, b1, b2, b3
                );
                let mut ack = [0u8; 4];
                let _ = nfc.transceive_nfca(&[0xA2, 0x04, b0, b1, b2, b3], true, &mut ack, 1, 25);
                delay.delay_millis(10);
                nfc.field_off();
                delay.delay_millis(10);
                nfc.poll_nfca_tag(false)
            }
            Self::Rfid2Ws1850s => {
                let mut rfid = Rfid2Ws1850s::new(i2c, delay);
                let Some(info) = rfid.poll_nfca_tag(true) else {
                    rfid.antenna_off();
                    let _ = writeln!(
                        serial,
                        "No tag in field! Place tag on the RFID 2 reader and try again.\r"
                    );
                    return None;
                };
                let _ = writeln!(
                    serial,
                    "Tag selected (UID len={}, SAK=0x{:02X}). Writing Page 4 <= {:02X} {:02X} {:02X} {:02X}...\r",
                    info.uid_len, info.sak, b0, b1, b2, b3
                );
                let mut ack = [0u8; 4];
                let _ = rfid.transceive_crc(&[0xA2, 0x04, b0, b1, b2, b3], &mut ack);
                delay.delay_millis(10);
                rfid.antenna_off();
                delay.delay_millis(10);
                rfid.poll_nfca_tag(false)
            }
            Self::None => {
                let _ = writeln!(serial, "No active NFC/RFID unit detected. Run 'probe'.\r");
                None
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * WS2812 RGB LED Helper via ESP32-C6 RMT (80 MHz, clk_divider = 1 -> 12.5 ns/tick)
 * -------------------------------------------------------------------------- */

fn ws2812_set_rgb<'d>(
    channel: RmtChannel<'d, Blocking, Tx>,
    r: u8,
    g: u8,
    b: u8,
) -> RmtChannel<'d, Blocking, Tx> {
    let grb: u32 = ((g as u32) << 16) | ((r as u32) << 8) | (b as u32);
    let mut pulses = [PulseCode::end_marker(); 25];
    for i in 0..24 {
        let bit_is_one = ((grb >> (23 - i)) & 1) != 0;
        pulses[i] = if bit_is_one {
            PulseCode::new(Level::High, 64, Level::Low, 36)
        } else {
            PulseCode::new(Level::High, 32, Level::Low, 68)
        };
    }
    pulses[24] = PulseCode::end_marker();

    match channel.transmit(&pulses) {
        Ok(tx) => match tx.wait() {
            Ok(ch) => ch,
            Err((_, ch)) => ch,
        },
        Err(_) => unreachable!(),
    }
}

/* --------------------------------------------------------------------------
 * Bus Scan & Unit Auto-Detection Helpers
 * -------------------------------------------------------------------------- */

fn i2c_scan_bus(serial: &mut Console<'_>, i2c: &mut I2c<'_, Blocking>, delay: &Delay) -> usize {
    let mut found_count = 0usize;
    let _ = writeln!(
        serial,
        "\r\n=== [Rust esp-hal] I2C Bus Scan (SDA=GPIO2, SCL=GPIO1 @ 400000 Hz) ==="
    );
    let _ = writeln!(serial, "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f");

    for row in 0..8u8 {
        let _ = write!(serial, "{:02x}: ", row * 16);
        for col in 0..16u8 {
            let addr = row * 16 + col;
            if !(0x08..=0x77).contains(&addr) {
                let _ = write!(serial, "   ");
                continue;
            }
            delay.delay_micros(100);
            let ok = i2c.write(addr, &[]).is_ok() || {
                delay.delay_micros(100);
                i2c.write(addr, &[]).is_ok()
            };
            if ok {
                let _ = write!(serial, "{:02x} ", addr);
                found_count += 1;
            } else {
                let _ = write!(serial, "-- ");
            }
        }
        let _ = writeln!(serial, "\r");
    }
    let _ = writeln!(serial, "Found {} device(s) on I2C bus.\r\n", found_count);
    found_count
}

fn detect_and_verify_units(
    serial: &mut Console<'_>,
    i2c: &mut I2c<'_, Blocking>,
    delay: &Delay,
) -> (TestStatus, ActiveUnit) {
    let has_0x50 = St25r3916::new(i2c, delay).probe();
    let has_0x28 = Rfid2Ws1850s::new(i2c, delay).probe();

    let mut active = ActiveUnit::None;
    let mut ok = false;

    if has_0x50 && St25r3916::new(i2c, delay).verify_unit(serial) {
        active = ActiveUnit::St25r3916;
        ok = true;
    }

    if has_0x28 && Rfid2Ws1850s::new(i2c, delay).verify_unit(serial) {
        active = ActiveUnit::Rfid2Ws1850s;
        ok = true;
    }

    if !has_0x50 && !has_0x28 {
        let _ = writeln!(
            serial,
            "[RUST_NFC] [FAIL] Neither NFC Unit (0x50) nor RFID 2 Unit (0x28) ACKed on Grove I2C.\r"
        );
    }

    (if ok { TestStatus::Ok } else { TestStatus::Fail }, active)
}

fn parse_hex_byte(s: &[u8]) -> Option<u8> {
    if s.is_empty() || s.len() > 2 {
        return None;
    }
    let mut val = 0u8;
    for &c in s {
        let d = match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            b'A'..=b'F' => c - b'A' + 10,
            _ => return None,
        };
        val = (val << 4) | d;
    }
    Some(val)
}

fn parse_u8(s: &str) -> Option<u8> {
    if s.is_empty() {
        return None;
    }
    let mut val: u32 = 0;
    for &b in s.as_bytes() {
        if !b.is_ascii_digit() {
            return None;
        }
        val = val * 10 + (b - b'0') as u32;
        if val > 255 {
            return None;
        }
    }
    Some(val as u8)
}

fn print_help(
    serial: &mut Console<'_>,
    board: BoardKind,
    active: ActiveUnit,
    auto_poll: bool,
    has_lcd: bool,
) {
    let _ = writeln!(
        serial,
        "\r\n--- {} Rust NFC / RFID 2 CLI (Active: {}) ---\r",
        board.name(),
        active.label()
    );
    let _ = writeln!(serial, "  help                   : Show this command list\r");
    let _ = writeln!(
        serial,
        "  status                 : Show detected board, reader, and tag count\r"
    );
    let _ = writeln!(
        serial,
        "  tag                    : Poll once for an ISO14443A NFC/RFID tag (ATQA, UID, SAK, Pages 4-7)\r"
    );
    let _ = writeln!(
        serial,
        "  tagwrite <8_hex_chars> : Write 4 bytes to Page 4 of NTAG/Ultralight (e.g. 'tagwrite 4E464321')\r"
    );
    let _ = writeln!(
        serial,
        "  poll                   : Toggle continuous background tag polling (currently {})\r",
        if auto_poll { "ON" } else { "OFF" }
    );
    let _ = writeln!(serial, "  scan                   : Scan I2C bus (0x08..0x77)\r");
    let _ = writeln!(
        serial,
        "  probe                  : Auto-detect & verify NFC Unit (0x50) / RFID 2 Unit (0x28)\r"
    );
    let _ = writeln!(
        serial,
        "  dump                   : Dump registers (0x00..0x3F) of the active unit\r"
    );
    let _ = writeln!(
        serial,
        "  read <reg_hex>         : Read register (0x00..0x3F) of the active unit\r"
    );
    let _ = writeln!(
        serial,
        "  write <reg_hex> <val>  : Write register (0x00..0x3F) of the active unit\r"
    );
    let _ = writeln!(
        serial,
        "  cmd <cmd_hex>          : Send ST25R3916 direct command (0x50 unit only)\r"
    );
    let _ = writeln!(
        serial,
        "  vdd                    : Measure ST25R3916 supply voltage (0x50 unit only)\r"
    );
    let _ = writeln!(
        serial,
        "  emu [on|off|status]    : Card emulation mode — NTAG213 Type 2 Tag (ST25R3916 0x50 only)\r"
    );
    let _ = writeln!(
        serial,
        "  emu uid <8|14_hex>     : Set emulated 4-byte or 7-byte UID (e.g. 'emu uid 04E532C6010203')\r"
    );
    let _ = writeln!(
        serial,
        "  emu text <message>     : Set emulated NDEF Text payload\r"
    );
    let _ = writeln!(
        serial,
        "  emu url <url>          : Set emulated NDEF URL payload (e.g. 'emu url https://example.com')\r"
    );
    if has_lcd {
        let _ = writeln!(
            serial,
            "  bl <0..100>            : Set LCD backlight brightness (%)\r"
        );
        let _ = writeln!(
            serial,
            "  rot <0..3>             : Rotate LCD display (0/90/180/270 deg)\r"
        );
    }
    let _ = writeln!(serial, "  reboot                 : Restart the board\r\n");
}

/* --------------------------------------------------------------------------
 * Application Runtime State (CLI, Button, Background Polling, LED, LCD)
 * -------------------------------------------------------------------------- */

#[derive(Clone, Copy, PartialEq, Eq)]
enum OpMode {
    Reader,  // Default mode: active NFC/RFID tag reader
    Emulate, // Passive ISO14443A Type 2 Tag emulation (ST25R3916 only)
}

impl OpMode {
    fn name(self) -> &'static str {
        match self {
            Self::Reader => "reader",
            Self::Emulate => "emulate",
        }
    }
}

struct AppState {
    board: BoardKind,
    op_mode: OpMode,
    status: TestStatus,
    active_unit: ActiveUnit,
    auto_poll: bool,
    cli_buf: [u8; 128],
    cli_pos: usize,
    last_uid: [u8; 10],
    last_uid_len: usize,
    last_tag: Option<NfcaTagInfo>,
    tag_in_field: bool,
    tap_count: u32,
    emu_tag: EmulatedTag,
    emu_in_active: bool,
    emu_selects: u32,
    emu_field_on: bool,
    // Compact RX trace: (handled, irq_err, fifo_len, rx0, rx1)
    emu_cmd_log: [(bool, u8, u8, u8, u8); 12],
    emu_cmd_log_len: usize,
    emu_session_dirty: bool,
    emu_lcd_defer_until: Instant,
    bl_pct: u8,
    lcd_dirty: bool,
    last_poll_time: Instant,
    last_retry_time: Instant,
    last_led_time: Instant,
    tag_flash_until: Instant,
    led_tick: u32,
    button_was_low: bool,
}

impl AppState {
    fn new(board: BoardKind, status: TestStatus, active_unit: ActiveUnit) -> Self {
        let now = Instant::now();
        Self {
            board,
            op_mode: OpMode::Reader,
            status,
            active_unit,
            auto_poll: true,
            cli_buf: [0u8; 128],
            cli_pos: 0,
            last_uid: [0u8; 10],
            last_uid_len: 0,
            last_tag: None,
            tag_in_field: false,
            tap_count: 0,
            emu_tag: EmulatedTag::new(),
            emu_in_active: false,
            emu_selects: 0,
            emu_field_on: false,
            emu_cmd_log: [(false, 0, 0, 0, 0); 12],
            emu_cmd_log_len: 0,
            emu_session_dirty: false,
            emu_lcd_defer_until: now,
            bl_pct: 80,
            lcd_dirty: true,
            last_poll_time: now,
            last_retry_time: now,
            last_led_time: now,
            tag_flash_until: now,
            led_tick: 0,
            button_was_low: false,
        }
    }

    fn print_emu_status(&self, serial: &mut Console<'_>) {
        let _ = write!(
            serial,
            "[EMU] active={} | type=NTAG213 (T2T) | UID({}B)=",
            if self.op_mode == OpMode::Emulate { "YES" } else { "NO" },
            self.emu_tag.uid_len,
        );
        for (i, &b) in self.emu_tag.uid_slice().iter().enumerate() {
            if i > 0 {
                let _ = write!(serial, ":");
            }
            let _ = write!(serial, "{:02X}", b);
        }
        let _ = writeln!(
            serial,
            " | sel={} rd={} wr={} | {}\r",
            self.emu_selects,
            self.emu_tag.read_count,
            self.emu_tag.write_count,
            self.emu_tag.preview_str(),
        );
    }

    fn enter_emulation(
        &mut self,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
    ) {
        if self.active_unit != ActiveUnit::St25r3916 {
            let _ = writeln!(
                serial,
                "[EMU] Card emulation requires the ST25R3916 NFC Unit (0x50). Active unit: {}.\r",
                self.active_unit.label()
            );
            if self.active_unit == ActiveUnit::Rfid2Ws1850s {
                let _ = writeln!(
                    serial,
                    "[EMU] Note: WS1850S (RFID 2 Unit) is reader-only hardware and cannot emulate cards.\r"
                );
            }
            return;
        }
        let mut nfc = St25r3916::new(i2c, delay);
        if nfc.start_card_emulation(&self.emu_tag).is_ok() {
            let mut ptm_rb = [0u8; 15];
            let ptm_ok = nfc.read_pt_mem_a(&mut ptm_rb).is_ok();
            self.op_mode = OpMode::Emulate;
            self.emu_in_active = false;
            self.emu_field_on = false;
            self.emu_cmd_log_len = 0;
            self.emu_session_dirty = false;
            self.lcd_dirty = true;
            self.emu_lcd_defer_until = Instant::now();
            let _ = writeln!(serial, "[EMU] Card Emulation STARTED (hold a phone or reader near antenna).\r");
            if ptm_ok {
                let _ = write!(serial, "[EMU] PTM_A readback:");
                for b in ptm_rb {
                    let _ = write!(serial, " {:02X}", b);
                }
                let _ = writeln!(serial, "\r");
            }
            self.print_emu_status(serial);
        } else {
            let _ = writeln!(serial, "[EMU] Failed to configure ST25R3916 for card emulation.\r");
        }
    }

    fn exit_emulation(
        &mut self,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
    ) {
        if self.op_mode == OpMode::Emulate {
            if self.active_unit == ActiveUnit::St25r3916 {
                St25r3916::new(i2c, delay).stop_card_emulation();
            }
            self.op_mode = OpMode::Reader;
            self.emu_in_active = false;
            self.emu_field_on = false;
            self.lcd_dirty = true;
            let _ = writeln!(serial, "[EMU] Card Emulation STOPPED -> returned to Reader Mode.\r");
        }
    }

    fn record_tag(&mut self, info: NfcaTagInfo, count_as_new_tap: bool) {
        self.last_uid[..info.uid_len].copy_from_slice(&info.uid[..info.uid_len]);
        self.last_uid_len = info.uid_len;
        self.last_tag = Some(info);
        self.tag_in_field = true;
        if count_as_new_tap {
            self.tap_count = self.tap_count.saturating_add(1);
        }
        self.lcd_dirty = true;
    }

    fn execute_command(
        &mut self,
        line: &str,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
        lcd: &mut Option<St7789<'_>>,
        bl_ch: &mut Option<LedcChannel<'_, LowSpeed>>,
    ) {
        if line == "help" || line == "?" {
            print_help(serial, self.board, self.active_unit, self.auto_poll, lcd.is_some());
        } else if line == "status" {
            let _ = writeln!(
                serial,
                "board=\"{}\" mode={} reader=\"{}\" poll={} taps={} in_field={} lcd={} bl={}%",
                self.board.name(),
                self.op_mode.name(),
                self.active_unit.label(),
                if self.auto_poll { "on" } else { "off" },
                self.tap_count,
                if self.tag_in_field { "yes" } else { "no" },
                if lcd.is_some() { "yes" } else { "no" },
                self.bl_pct,
            );
            if self.op_mode == OpMode::Emulate {
                self.print_emu_status(serial);
            }
        } else if line == "emu" || line == "emu status" {
            self.print_emu_status(serial);
        } else if line == "emu on" {
            self.enter_emulation(serial, i2c, delay);
        } else if line == "emu off" {
            if self.op_mode == OpMode::Emulate {
                self.exit_emulation(serial, i2c, delay);
            } else {
                let _ = writeln!(serial, "[EMU] Already in Reader Mode.\r");
            }
        } else if let Some(arg) = line.strip_prefix("emu uid ") {
            let hex = arg.trim().as_bytes();
            let mut uid_buf = [0u8; 7];
            let mut ok = false;
            if hex.len() == 8 || hex.len() == 14 {
                let n = hex.len() / 2;
                ok = true;
                for i in 0..n {
                    if let Some(b) = parse_hex_byte(&hex[i * 2..i * 2 + 2]) {
                        uid_buf[i] = b;
                    } else {
                        ok = false;
                        break;
                    }
                }
                if ok {
                    self.emu_tag.set_uid(&uid_buf[..n]);
                }
            }
            if ok {
                if self.op_mode == OpMode::Emulate && self.active_unit == ActiveUnit::St25r3916 {
                    let _ = St25r3916::new(i2c, delay).start_card_emulation(&self.emu_tag);
                }
                self.lcd_dirty = true;
                self.print_emu_status(serial);
            } else {
                let _ = writeln!(
                    serial,
                    "Usage: emu uid <8_or_14_hex_chars> (4B or 7B UID, e.g. 'emu uid 04E532C6010203')\r"
                );
            }
        } else if let Some(arg) = line.strip_prefix("emu text ") {
            let txt = arg.trim();
            if txt.is_empty() {
                let _ = writeln!(serial, "Usage: emu text <message>\r");
            } else {
                self.emu_tag.set_ndef_text(txt);
                self.lcd_dirty = true;
                self.print_emu_status(serial);
            }
        } else if let Some(arg) = line.strip_prefix("emu url ") {
            let url = arg.trim();
            if url.is_empty() {
                let _ = writeln!(serial, "Usage: emu url <url> (e.g. 'emu url https://example.com')\r");
            } else {
                self.emu_tag.set_ndef_url(url);
                self.lcd_dirty = true;
                self.print_emu_status(serial);
            }
        } else if line == "scan" {
            self.exit_emulation(serial, i2c, delay);
            i2c_scan_bus(serial, i2c, delay);
        } else if line == "probe" {
            self.exit_emulation(serial, i2c, delay);
            i2c_scan_bus(serial, i2c, delay);
            let (s, u) = detect_and_verify_units(serial, i2c, delay);
            self.status = s;
            self.active_unit = u;
            self.lcd_dirty = true;
        } else if line == "dump" {
            self.active_unit.dump_registers(serial, i2c, delay);
        } else if line == "vdd" {
            if self.active_unit == ActiveUnit::St25r3916 {
                St25r3916::new(i2c, delay).measure_vdd(serial);
            } else {
                let _ = writeln!(
                    serial,
                    "'vdd' is only supported on ST25R3916 (0x50). Active unit: {}\r",
                    self.active_unit.label()
                );
            }
        } else if line == "tag" {
            self.exit_emulation(serial, i2c, delay);
            if let Some(info) = self.active_unit.poll_tag(i2c, delay, false) {
                self.tag_flash_until = Instant::now() + Duration::from_millis(400);
                self.record_tag(info, true);
                print_tag_info(serial, self.active_unit.label(), &info);
            } else {
                if self.tag_in_field {
                    self.tag_in_field = false;
                    self.lcd_dirty = true;
                }
                let _ = writeln!(
                    serial,
                    "No ISO14443A tag detected in field ({}). Hold tag flat against the reader.\r",
                    self.active_unit.label()
                );
            }
        } else if let Some(arg) = line.strip_prefix("tagwrite ") {
            let arg = arg.trim().as_bytes();
            let parsed = if arg.len() == 8 {
                match (
                    parse_hex_byte(&arg[0..2]),
                    parse_hex_byte(&arg[2..4]),
                    parse_hex_byte(&arg[4..6]),
                    parse_hex_byte(&arg[6..8]),
                ) {
                    (Some(b0), Some(b1), Some(b2), Some(b3)) => Some([b0, b1, b2, b3]),
                    _ => None,
                }
            } else {
                None
            };
            if let Some(bytes) = parsed {
                if let Some(verify_info) = self.active_unit.write_page4(serial, i2c, delay, bytes) {
                    self.tag_flash_until = Instant::now() + Duration::from_millis(400);
                    self.record_tag(verify_info, false);
                    print_tag_info(serial, self.active_unit.label(), &verify_info);
                }
            } else {
                let _ = writeln!(
                    serial,
                    "Usage: tagwrite <8_hex_chars> (e.g. 'tagwrite 4E464321')\r"
                );
            }
        } else if line == "poll" {
            self.auto_poll = !self.auto_poll;
            self.lcd_dirty = true;
            let _ = writeln!(
                serial,
                "Continuous background tag polling: {}\r",
                if self.auto_poll { "ON" } else { "OFF" }
            );
        } else if let Some(arg) = line.strip_prefix("read ") {
            if let Some(reg) = parse_hex_byte(arg.trim().as_bytes()).filter(|&r| r <= 0x3F) {
                match self.active_unit.read_reg(i2c, delay, reg) {
                    Ok(v) => {
                        let _ = writeln!(
                            serial,
                            "[{}] Reg 0x{:02X} = 0x{:02X}\r",
                            self.active_unit.label(),
                            reg,
                            v
                        );
                    }
                    Err(_) => {
                        let _ = writeln!(serial, "Read Reg 0x{:02X} failed\r", reg);
                    }
                }
            } else {
                let _ = writeln!(serial, "Usage: read <reg_hex 00..3f>\r");
            }
        } else if let Some(arg) = line.strip_prefix("write ") {
            let mut parts = arg.split_whitespace();
            let parsed = match (parts.next(), parts.next()) {
                (Some(r), Some(v)) => match (parse_hex_byte(r.as_bytes()), parse_hex_byte(v.as_bytes())) {
                    (Some(reg), Some(val)) if reg <= 0x3F => Some((reg, val)),
                    _ => None,
                },
                _ => None,
            };
            if let Some((reg, val)) = parsed {
                match self.active_unit.write_reg_and_readback(i2c, delay, reg, val) {
                    Ok(rb) => {
                        let _ = writeln!(
                            serial,
                            "[{}] Wrote Reg 0x{:02X} <= 0x{:02X} (readback: 0x{:02X})\r",
                            self.active_unit.label(),
                            reg,
                            val,
                            rb
                        );
                    }
                    Err(_) => {
                        let _ = writeln!(serial, "Write Reg 0x{:02X} failed\r", reg);
                    }
                }
            } else {
                let _ = writeln!(serial, "Usage: write <reg_hex 00..3f> <val_hex 00..ff>\r");
            }
        } else if let Some(arg) = line.strip_prefix("cmd ") {
            if let Some(cmd) = parse_hex_byte(arg.trim().as_bytes()) {
                let ok = St25r3916::new(i2c, delay).send_cmd(cmd).is_ok();
                let _ = writeln!(
                    serial,
                    "Direct command 0x{:02X} -> {}\r",
                    cmd,
                    if ok { "OK" } else { "ERR" }
                );
            } else {
                let _ = writeln!(serial, "Usage: cmd <cmd_hex c0..ff>\r");
            }
        } else if let Some(arg) = line.strip_prefix("bl ") {
            if let Some(ch) = bl_ch.as_mut() {
                match parse_u8(arg.trim()) {
                    Some(v) if v <= 100 => {
                        self.bl_pct = v;
                        let _ = ch.set_duty(v);
                        let _ = writeln!(serial, "Backlight -> {}%\r", v);
                    }
                    _ => {
                        let _ = writeln!(serial, "Usage: bl <0..100>\r");
                    }
                }
            } else {
                let _ = writeln!(serial, "No LCD present on {}.\r", self.board.name());
            }
        } else if let Some(arg) = line.strip_prefix("rot ") {
            if let Some(panel) = lcd.as_mut() {
                match parse_u8(arg.trim()) {
                    Some(v) => {
                        let r = Rotation::from_u8(v);
                        panel.set_rotation(r);
                        self.lcd_dirty = true;
                        let _ = writeln!(serial, "LCD rotation -> {} deg\r", r.degrees());
                    }
                    None => {
                        let _ = writeln!(serial, "Usage: rot <0..3>\r");
                    }
                }
            } else {
                let _ = writeln!(serial, "No LCD present on {}.\r", self.board.name());
            }
        } else if line == "reboot" {
            let _ = writeln!(serial, "Rebooting...\r");
            delay.delay_millis(100);
            software_reset();
        } else {
            let _ = writeln!(serial, "Unknown command: '{}' (type 'help')\r", line);
        }
    }

    fn poll_cli(
        &mut self,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
        lcd: &mut Option<St7789<'_>>,
        bl_ch: &mut Option<LedcChannel<'_, LowSpeed>>,
    ) {
        while let Ok(c) = serial.read_byte() {
            if c == b'\r' || c == b'\n' {
                serial.write(b"\r\n");
                let mut cmd_copy = [0u8; 128];
                let n = self.cli_pos;
                cmd_copy[..n].copy_from_slice(&self.cli_buf[..n]);
                self.cli_pos = 0;

                let line = core::str::from_utf8(&cmd_copy[..n]).unwrap_or("").trim();
                if !line.is_empty() {
                    self.execute_command(line, serial, i2c, delay, lcd, bl_ch);
                }
                let _ = write!(serial, "nfc-rs> ");
            } else if c == 0x08 || c == 0x7F {
                if self.cli_pos > 0 {
                    self.cli_pos -= 1;
                    serial.write(b"\x08 \x08");
                }
            } else if self.cli_pos < self.cli_buf.len() && (0x20..=0x7E).contains(&c) {
                self.cli_buf[self.cli_pos] = c;
                self.cli_pos += 1;
                serial.write(&[c]);
            }
        }
    }

    fn poll_button(
        &mut self,
        is_low: bool,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
    ) {
        if is_low && !self.button_was_low {
            if self.op_mode == OpMode::Emulate {
                let _ = writeln!(serial, "\r\n[RUST_NFC] Button (GPIO9) pressed -> exiting Card Emulation...\r");
                self.exit_emulation(serial, i2c, delay);
                let _ = write!(serial, "nfc-rs> ");
                self.button_was_low = is_low;
                return;
            }
            let _ = writeln!(
                serial,
                "\r\n[RUST_NFC] Button (GPIO9) pressed -> polling Reader & Tag...\r"
            );
            if self.status != TestStatus::Ok {
                let (s, u) = detect_and_verify_units(serial, i2c, delay);
                self.status = s;
                self.active_unit = u;
                self.lcd_dirty = true;
            } else if let Some(info) = self.active_unit.poll_tag(i2c, delay, false) {
                self.tag_flash_until = Instant::now() + Duration::from_millis(400);
                self.record_tag(info, true);
                print_tag_info(serial, self.active_unit.label(), &info);
            } else {
                if self.tag_in_field {
                    self.tag_in_field = false;
                    self.lcd_dirty = true;
                }
                let _ = writeln!(
                    serial,
                    "[RUST_NFC] No tag currently on reader ({}).\r",
                    self.active_unit.label()
                );
            }
            let _ = write!(serial, "nfc-rs> ");
        }
        self.button_was_low = is_low;
    }

    fn poll_background(
        &mut self,
        now: Instant,
        serial: &mut Console<'_>,
        i2c: &mut I2c<'_, Blocking>,
        delay: &Delay,
    ) {
        // Card Emulation Mode (ST25R3916 passive target)
        if self.op_mode == OpMode::Emulate {
            let res = St25r3916::new(i2c, delay)
                .poll_card_emulation(&mut self.emu_tag, &mut self.emu_in_active);

            let prev_field = self.emu_field_on;
            self.emu_field_on = res.ext_field_on;

            if res.selected {
                self.emu_selects = self.emu_selects.saturating_add(1);
                self.tag_flash_until = now + Duration::from_millis(350);
                self.emu_session_dirty = true;
                self.lcd_dirty = true;
            }
            if res.rxe_event {
                if self.emu_cmd_log_len < self.emu_cmd_log.len() {
                    self.emu_cmd_log[self.emu_cmd_log_len] = (
                        res.cmd_handled,
                        res.irq_err,
                        res.fifo_len,
                        res.rx0,
                        res.rx1,
                    );
                    self.emu_cmd_log_len += 1;
                }
                self.emu_session_dirty = true;
            }
            if res.cmd_handled {
                self.tag_flash_until = now + Duration::from_millis(250);
                self.lcd_dirty = true;
            }

            // Defer LCD redraws whenever an external RF field is active so a 25 ms SPI
            // refresh never breaks an in-flight Type 2 tag transaction!
            if self.emu_field_on {
                self.emu_lcd_defer_until = now + Duration::from_millis(200);
            } else if (prev_field || res.field_off_event) && self.emu_session_dirty {
                // Phone lifted -> log a concise session summary now that RF is idle
                self.emu_session_dirty = false;
                self.lcd_dirty = true;
                let _ = write!(
                    serial,
                    "\r\n[EMU] Tap complete: sel={} rd={} wr={} rx=[",
                    self.emu_selects, self.emu_tag.read_count, self.emu_tag.write_count
                );
                for i in 0..self.emu_cmd_log_len {
                    let (ok, err, flen, r0, r1) = self.emu_cmd_log[i];
                    if i > 0 {
                        let _ = write!(serial, ", ");
                    }
                    if ok {
                        let _ = write!(serial, "{:02X}:{:02X}", r0, r1);
                    } else {
                        let _ = write!(serial, "!{:02X}:{:02X}(e={:02X},n={})", r0, r1, err, flen);
                    }
                }
                let _ = writeln!(serial, "]\r");
                let _ = write!(serial, "nfc-rs> ");
                self.emu_cmd_log_len = 0;
            }
            return;
        }

        if self.status == TestStatus::Fail
            && (now - self.last_retry_time) >= Duration::from_millis(3000)
        {
            self.last_retry_time = now;
            let (s, u) = detect_and_verify_units(serial, i2c, delay);
            if s == TestStatus::Ok {
                self.status = s;
                self.active_unit = u;
                self.lcd_dirty = true;
                let _ = write!(serial, "nfc-rs> ");
            }
        } else if self.status == TestStatus::Ok
            && self.auto_poll
            && (now - self.last_poll_time) >= Duration::from_millis(250)
        {
            self.last_poll_time = now;
            if !self.active_unit.is_present(i2c, delay) {
                let _ = writeln!(
                    serial,
                    "\r\n[RUST_NFC] {} disconnected or swapped -> re-probing Grove I2C...\r",
                    self.active_unit.label()
                );
                let (s, u) = detect_and_verify_units(serial, i2c, delay);
                self.status = s;
                self.active_unit = u;
                self.last_uid_len = 0;
                self.tag_in_field = false;
                self.lcd_dirty = true;
                let _ = write!(serial, "nfc-rs> ");
            } else if let Some(info) = self.active_unit.poll_tag(i2c, delay, false) {
                self.tag_flash_until = Instant::now() + Duration::from_millis(300);
                let is_new = info.uid_len != self.last_uid_len
                    || info.uid[..info.uid_len] != self.last_uid[..info.uid_len];
                if is_new || !self.tag_in_field {
                    self.record_tag(info, is_new);
                    if is_new {
                        print_tag_info(serial, self.active_unit.label(), &info);
                        let _ = write!(serial, "nfc-rs> ");
                    }
                }
            } else {
                self.last_uid_len = 0;
                if self.tag_in_field {
                    self.tag_in_field = false;
                    self.lcd_dirty = true;
                }
            }
        }
    }

    fn refresh_lcd_if_dirty(&mut self, now: Instant, lcd: &mut Option<St7789<'_>>) {
        if !self.lcd_dirty {
            return;
        }
        // In card emulation mode, never run a blocking SPI redraw while an external
        // reader's RF field is active (or within 200 ms after).
        if self.op_mode == OpMode::Emulate
            && (self.emu_field_on || now < self.emu_lcd_defer_until)
        {
            return;
        }
        self.lcd_dirty = false;
        if let Some(panel) = lcd.as_mut() {
            match self.op_mode {
                OpMode::Reader => lcd_ui::render_screen(
                    panel,
                    self.active_unit.short_label(),
                    self.status == TestStatus::Ok,
                    self.auto_poll,
                    self.tap_count,
                    self.tag_in_field,
                    self.last_tag.as_ref(),
                ),
                OpMode::Emulate => lcd_ui::render_emu_screen(
                    panel,
                    &self.emu_tag,
                    self.emu_field_on,
                    self.emu_selects,
                ),
            }
        }
    }

    fn next_led_rgb(&mut self, now: Instant) -> Option<(u8, u8, u8)> {
        if (now - self.last_led_time) < Duration::from_millis(100) {
            return None;
        }
        self.last_led_time = now;
        let rgb = if self.op_mode == OpMode::Emulate {
            if Instant::now() < self.tag_flash_until {
                (255, 200, 40) // Warm amber/white flash on reader activity
            } else {
                (48, 0, 64) // Steady purple idle in Card Emulation mode
            }
        } else if Instant::now() < self.tag_flash_until {
            (64, 220, 255) // Bright cyan/white on tag read
        } else {
            match self.status {
                TestStatus::Ok => (0, 48, 0),
                TestStatus::Fail => (if (self.led_tick % 5) < 2 { 96 } else { 0 }, 0, 0),
            }
        };
        self.led_tick = self.led_tick.wrapping_add(1);
        Some(rgb)
    }
}

/* --------------------------------------------------------------------------
 * Bare-Metal Entry Point (#[esp_hal::main])
 * -------------------------------------------------------------------------- */

#[main]
fn main() -> ! {
    let mut peripherals = esp_hal::init(esp_hal::Config::default());
    let delay = Delay::new();

    // 1. Hardware auto-detect: probe external 10 kΩ pull-ups on GPIO5/6/7/21
    //    (all 4 present on ESP32-C6-LCD-1.3; NC / LED-to-GND on NanoC6).
    let mut pullup_hits = 0u8;
    if probe_ext_pullup(peripherals.GPIO5.reborrow(), &delay) {
        pullup_hits += 1;
    }
    if probe_ext_pullup(peripherals.GPIO6.reborrow(), &delay) {
        pullup_hits += 1;
    }
    if probe_ext_pullup(peripherals.GPIO7.reborrow(), &delay) {
        pullup_hits += 1;
    }
    if probe_ext_pullup(peripherals.GPIO21.reborrow(), &delay) {
        pullup_hits += 1;
    }
    let board = if pullup_hits >= 3 {
        BoardKind::Esp32C6Lcd13
    } else {
        BoardKind::NanoC6
    };

    // 2. Charger-safe USB-Serial/JTAG console & BOOT button (GPIO9 on both boards)
    let mut serial = Console::new(UsbSerialJtag::new(peripherals.USB_DEVICE));
    let button = Input::new(
        peripherals.GPIO9,
        InputConfig::default().with_pull(Pull::Up),
    );

    // 3. Per-board WS2812 RGB LED via RMT
    let rmt = Rmt::new(peripherals.RMT, Rate::from_mhz(80)).unwrap();
    let rmt_cfg = TxChannelConfig::default()
        .with_clk_divider(1)
        .with_idle_output(true)
        .with_idle_output_level(Level::Low);

    let (_led_pwr, mut rmt_ch) = match board {
        BoardKind::NanoC6 => {
            let pwr = Output::new(peripherals.GPIO19, Level::High, OutputConfig::default());
            delay.delay_millis(5);
            let ch = rmt.channel0.configure_tx(peripherals.GPIO20, rmt_cfg).unwrap();
            (Some(pwr), ch)
        }
        BoardKind::Esp32C6Lcd13 => {
            let ch = rmt.channel0.configure_tx(peripherals.GPIO8, rmt_cfg).unwrap();
            (None, ch)
        }
    };
    rmt_ch = ws2812_set_rgb(rmt_ch, 0, 0, 64);

    // 4. Optional ST7789V2 240x240 IPS LCD + LEDC PWM backlight (ESP32-C6-LCD-1.3 only)
    let mut ledc = Ledc::new(peripherals.LEDC);
    let lstimer0: Option<LedcTimer<'_, LowSpeed>> = if board == BoardKind::Esp32C6Lcd13 {
        ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
        let mut t0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
        t0.configure(timer::config::Config {
            duty: timer::config::Duty::Duty8Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_khz(5),
        })
        .unwrap();
        Some(t0)
    } else {
        None
    };

    let (_sd_cs_guard, mut bl_ch, mut lcd) = if let Some(t0) = lstimer0.as_ref() {
        // Keep Micro-SD CS high on shared SPI2 bus
        let sd_cs = Output::new(peripherals.GPIO4, Level::High, OutputConfig::default());

        let mut ch0 = ledc.channel(channel::Number::Channel0, peripherals.GPIO22);
        ch0.configure(channel::config::Config {
            timer: t0,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .unwrap();

        let lcd_cs = Output::new(peripherals.GPIO14, Level::High, OutputConfig::default());
        let lcd_dc = Output::new(peripherals.GPIO15, Level::High, OutputConfig::default());
        let lcd_rst = Output::new(peripherals.GPIO21, Level::High, OutputConfig::default());

        let spi = Spi::new(
            peripherals.SPI2,
            SpiConfig::default()
                .with_frequency(Rate::from_mhz(40))
                .with_mode(SpiMode::_0),
        )
        .unwrap()
        .with_sck(peripherals.GPIO7)
        .with_mosi(peripherals.GPIO6)
        .with_miso(peripherals.GPIO5);

        let mut panel = St7789::new(spi, lcd_cs, lcd_dc, lcd_rst);
        panel.init(&delay);
        (Some(sd_cs), Some(ch0), Some(panel))
    } else {
        (None, None, None)
    };

    // 5. Grove I2C bus (strict NanoC6 pinout on both boards: SDA=GPIO2, SCL=GPIO1 @ 400 kHz)
    let mut i2c = I2c::new(
        peripherals.I2C0,
        I2cConfig::default().with_frequency(Rate::from_khz(400)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO2)
    .with_scl(peripherals.GPIO1);

    // Initial bus scan & auto-detection of NFC Unit (0x50) or RFID 2 Unit (0x28)
    let (status, active_unit) = detect_and_verify_units(&mut serial, &mut i2c, &delay);
    let mut app = AppState::new(board, status, active_unit);

    // Bring up LCD immediately (before USB re-enumeration delay!) so standalone
    // power-bank boot shows the UI instantaneously.
    app.refresh_lcd_if_dirty(Instant::now(), &mut lcd);
    if let Some(ch) = bl_ch.as_mut() {
        let _ = ch.set_duty(app.bl_pct);
    }

    // Brief wait so host OS can attach to USB-Serial/JTAG after reset
    delay.delay_millis(800);

    let _ = writeln!(
        serial,
        "\r\n================================================================\r\n\
         \x20Universal ESP32-C6 NFC (0x50) / RFID 2 (0x28) Tester (Rust)\r\n\
         \x20Board     : {} (pull-up probes: {}/4)\r\n\
         \x20Display   : {}\r\n\
         \x20Framework : esp-hal 1.0.0 (#![no_std], riscv32imac)\r\n\
         \x20Grove I2C : SCL=GPIO1, SDA=GPIO2 @ 400 kHz\r\n\
         ================================================================\r",
        board.name(),
        pullup_hits,
        if lcd.is_some() {
            "ST7789V2 240x240 IPS @ 40 MHz SPI"
        } else {
            "None (headless)"
        },
    );

    i2c_scan_bus(&mut serial, &mut i2c, &delay);
    print_help(
        &mut serial,
        app.board,
        app.active_unit,
        app.auto_poll,
        lcd.is_some(),
    );
    let _ = write!(serial, "nfc-rs> ");

    // 6. Main event loop
    loop {
        let now = Instant::now();
        app.poll_background(now, &mut serial, &mut i2c, &delay);
        // When an external reader's RF field is active during card emulation, spin
        // tightly with zero delay / zero SPI / zero CLI overhead to meet FWT (< 5 ms).
        if app.op_mode == OpMode::Emulate && app.emu_field_on {
            continue;
        }
        app.poll_cli(&mut serial, &mut i2c, &delay, &mut lcd, &mut bl_ch);
        app.poll_button(button.is_low(), &mut serial, &mut i2c, &delay);
        app.refresh_lcd_if_dirty(now, &mut lcd);
        if let Some((r, g, b)) = app.next_led_rgb(now) {
            rmt_ch = ws2812_set_rgb(rmt_ch, r, g, b);
        }
        if app.op_mode == OpMode::Emulate {
            delay.delay_micros(250);
        } else {
            delay.delay_millis(10);
        }
    }
}
