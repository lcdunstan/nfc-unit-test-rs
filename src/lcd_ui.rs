//! LCD UI rendering for Waveshare ESP32-C6-LCD-1.3 (240x240 ST7789V2 IPS).

use core::fmt::Write as _;

use crate::{
    nfca::NfcaTagInfo,
    st7789::{St7789, WIDTH, rgb565},
    tag_emu::EmulatedTag,
};

struct StackStr<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> StackStr<N> {
    const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const N: usize> core::fmt::Write for StackStr<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &b in s.as_bytes() {
            if self.len < N {
                self.buf[self.len] = b;
                self.len += 1;
            }
        }
        Ok(())
    }
}

// Palette
const C_BG: u16 = rgb565(12, 16, 26);
const C_CARD: u16 = rgb565(22, 30, 46);
const C_BORDER: u16 = rgb565(56, 130, 210);
const C_ACCENT: u16 = rgb565(72, 202, 228);
const C_GREEN: u16 = rgb565(74, 222, 128);
const C_AMBER: u16 = rgb565(250, 204, 21);
const C_RED: u16 = rgb565(248, 113, 113);
const C_PURPLE: u16 = rgb565(192, 132, 252);
const C_TEXT: u16 = rgb565(235, 242, 252);
const C_MUTED: u16 = rgb565(138, 155, 180);

fn short_sak_name(sak: u8) -> &'static str {
    match sak {
        0x00 => "NTAG / Ultralight",
        0x08 => "MIFARE Classic 1K",
        0x09 => "MIFARE Mini",
        0x18 => "MIFARE Classic 4K",
        0x20 => "ISO14443-4 / DESFire",
        _ => "ISO14443A Tag",
    }
}

pub fn render_screen(
    lcd: &mut St7789<'_>,
    reader_short: &str,
    reader_ok: bool,
    auto_poll: bool,
    tap_count: u32,
    tag_in_field: bool,
    last_tag: Option<&NfcaTagInfo>,
) {
    lcd.fill_screen(C_BG);

    // 1. Header bar
    let accent = if !reader_ok {
        C_RED
    } else if tag_in_field {
        C_ACCENT
    } else {
        C_GREEN
    };
    lcd.fill_rect(0, 0, WIDTH, 32, C_CARD);
    lcd.fill_rect(0, 31, WIDTH, 2, accent);
    lcd.draw_text_centered(9, "NFC / RFID TEST", 2, C_TEXT, C_CARD);

    // 2. Reader status card
    lcd.fill_rect(8, 40, 224, 44, C_CARD);
    lcd.draw_rect(8, 40, 224, 44, 1, accent);

    let rdr_col = if reader_ok { C_GREEN } else { C_RED };
    lcd.draw_text(16, 48, reader_short, 1, rdr_col, C_CARD);

    let mut s = StackStr::<40>::new();
    let _ = write!(
        s,
        "POLL:{}  TAPS:{}",
        if auto_poll { "ON " } else { "OFF" },
        tap_count
    );
    lcd.draw_text(16, 66, s.as_str(), 1, C_MUTED, C_CARD);

    // 3. Main tag area
    lcd.fill_rect(8, 92, 224, 124, C_CARD);
    let tag_border = if tag_in_field { C_ACCENT } else { C_BORDER };
    lcd.draw_rect(8, 92, 224, 124, 1, tag_border);

    if !reader_ok {
        lcd.draw_text_centered(112, "NO READER FOUND", 2, C_RED, C_CARD);
        lcd.draw_text_centered(142, "Grove I2C Wiring:", 1, C_TEXT, C_CARD);
        lcd.draw_text_centered(158, "5V=Red   GND=Blk", 1, C_AMBER, C_CARD);
        lcd.draw_text_centered(174, "GP1=SCL  GP2=SDA", 1, C_ACCENT, C_CARD);
        lcd.draw_text_centered(194, "Retrying every 3s...", 1, C_MUTED, C_CARD);
    } else if let Some(info) = last_tag {
        // Presence badge
        let (badge_txt, badge_col) = if tag_in_field {
            ("TAG IN FIELD", C_GREEN)
        } else {
            ("LAST TAG READ", C_MUTED)
        };
        lcd.draw_text_centered(100, badge_txt, 1, badge_col, C_CARD);

        // Big UID readout
        s.clear();
        if info.uid_len <= 4 {
            for i in 0..info.uid_len {
                if i > 0 {
                    let _ = write!(s, ":");
                }
                let _ = write!(s, "{:02X}", info.uid[i]);
            }
            lcd.draw_text_centered(114, s.as_str(), 2, C_ACCENT, C_CARD);
        } else if info.uid_len <= 7 {
            for i in 0..info.uid_len {
                let _ = write!(s, "{:02X}", info.uid[i]);
            }
            lcd.draw_text_centered(114, s.as_str(), 2, C_ACCENT, C_CARD);
        } else {
            for i in 0..info.uid_len {
                if i > 0 {
                    let _ = write!(s, ":");
                }
                let _ = write!(s, "{:02X}", info.uid[i]);
            }
            lcd.draw_text_centered(118, s.as_str(), 1, C_ACCENT, C_CARD);
        }

        // Tag type
        lcd.draw_text_centered(138, short_sak_name(info.sak), 1, C_TEXT, C_CARD);

        // ATQA & SAK
        s.clear();
        let _ = write!(
            s,
            "UID:{}B ATQA:{:02X}{:02X} SAK:{:02X}",
            info.uid_len, info.atqa[0], info.atqa[1], info.sak
        );
        lcd.draw_text_centered(154, s.as_str(), 1, C_MUTED, C_CARD);

        // Pages 4-7 preview if available
        if info.has_pages {
            lcd.fill_rect(16, 168, 208, 1, rgb565(42, 54, 78));
            s.clear();
            let _ = write!(
                s,
                "P4:{:02X}{:02X}{:02X}{:02X} {:02X}{:02X}{:02X}{:02X}",
                info.pages_4_7[0],
                info.pages_4_7[1],
                info.pages_4_7[2],
                info.pages_4_7[3],
                info.pages_4_7[4],
                info.pages_4_7[5],
                info.pages_4_7[6],
                info.pages_4_7[7],
            );
            lcd.draw_text_centered(176, s.as_str(), 1, C_AMBER, C_CARD);

            s.clear();
            let _ = write!(s, "|");
            for &b in &info.pages_4_7 {
                let ch = if (32..=126).contains(&b) {
                    b as char
                } else {
                    '.'
                };
                let _ = write!(s, "{}", ch);
            }
            let _ = write!(s, "|");
            lcd.draw_text_centered(194, s.as_str(), 1, C_TEXT, C_CARD);
        } else {
            lcd.draw_text_centered(182, "(No Type-2 pages)", 1, C_MUTED, C_CARD);
        }
    } else {
        lcd.draw_text_centered(126, "TAP TAG", 3, C_ACCENT, C_CARD);
        lcd.draw_text_centered(164, "ISO14443A 13.56 MHz", 1, C_MUTED, C_CARD);
        lcd.draw_text_centered(184, "Hold card near antenna", 1, C_TEXT, C_CARD);
    }

    // 4. Footer
    lcd.draw_text_centered(224, "BOOT: scan | CLI: 115200", 1, C_MUTED, C_BG);
}

pub fn render_emu_screen(
    lcd: &mut St7789<'_>,
    tag: &EmulatedTag,
    ext_field_on: bool,
    select_count: u32,
) {
    lcd.fill_screen(C_BG);

    // 1. Header bar
    let accent = if ext_field_on { C_AMBER } else { C_PURPLE };
    lcd.fill_rect(0, 0, WIDTH, 32, C_CARD);
    lcd.fill_rect(0, 31, WIDTH, 2, accent);
    lcd.draw_text_centered(9, "CARD EMULATION", 2, C_TEXT, C_CARD);

    // 2. Emulator status card
    lcd.fill_rect(8, 40, 224, 44, C_CARD);
    lcd.draw_rect(8, 40, 224, 44, 1, accent);

    lcd.draw_text(16, 48, "ST25R3916 (NTAG213 / T2T)", 1, C_PURPLE, C_CARD);

    let mut s = StackStr::<40>::new();
    let _ = write!(
        s,
        "SEL:{}  RD:{}  WR:{}",
        select_count, tag.read_count, tag.write_count
    );
    lcd.draw_text(16, 66, s.as_str(), 1, C_MUTED, C_CARD);

    // 3. Emulated tag info card
    lcd.fill_rect(8, 92, 224, 124, C_CARD);
    lcd.draw_rect(8, 92, 224, 124, 1, accent);

    let (field_txt, field_col) = if ext_field_on {
        ("READER FIELD DETECTED", C_AMBER)
    } else {
        ("WAITING FOR READER", C_GREEN)
    };
    lcd.draw_text_centered(100, field_txt, 1, field_col, C_CARD);

    // Emulated UID (big)
    s.clear();
    if tag.uid_len <= 4 {
        for i in 0..tag.uid_len {
            if i > 0 {
                let _ = write!(s, ":");
            }
            let _ = write!(s, "{:02X}", tag.uid[i]);
        }
    } else {
        for i in 0..tag.uid_len {
            let _ = write!(s, "{:02X}", tag.uid[i]);
        }
    }
    lcd.draw_text_centered(116, s.as_str(), 2, C_ACCENT, C_CARD);

    s.clear();
    let _ = write!(
        s,
        "UID:{}B  ATQA:{}  SAK:00",
        tag.uid_len,
        if tag.uid_len == 7 { "4400" } else { "0400" }
    );
    lcd.draw_text_centered(140, s.as_str(), 1, C_MUTED, C_CARD);

    // NDEF payload preview (up to 2 lines @ scale 1)
    lcd.fill_rect(16, 156, 208, 1, rgb565(42, 54, 78));
    let preview = tag.preview_str();
    let max_line = 32usize;
    let pbytes = preview.as_bytes();
    let l1_end = pbytes.len().min(max_line);
    if let Ok(l1) = core::str::from_utf8(&pbytes[..l1_end]) {
        lcd.draw_text_centered(166, l1, 1, C_TEXT, C_CARD);
    }
    if pbytes.len() > max_line {
        let l2_end = pbytes.len().min(max_line * 2);
        if let Ok(l2) = core::str::from_utf8(&pbytes[max_line..l2_end]) {
            lcd.draw_text_centered(182, l2, 1, C_TEXT, C_CARD);
        }
    }
    lcd.draw_text_centered(200, "CLI: emu text|url|uid|off", 1, C_MUTED, C_CARD);

    // 4. Footer
    lcd.draw_text_centered(224, "BOOT: reader mode", 1, C_MUTED, C_BG);
}
