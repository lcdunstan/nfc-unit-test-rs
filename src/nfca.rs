//! Shared ISO14443A (NFC-A) tag types and formatting helpers.

use core::fmt::Write;

#[derive(Clone, Copy)]
pub struct NfcaTagInfo {
    pub atqa: [u8; 2],
    pub uid: [u8; 10],
    pub uid_len: usize,
    pub sak: u8,
    pub has_pages: bool,
    pub pages_4_7: [u8; 16],
}

impl NfcaTagInfo {
    pub const fn new() -> Self {
        Self {
            atqa: [0; 2],
            uid: [0; 10],
            uid_len: 0,
            sak: 0,
            has_pages: false,
            pages_4_7: [0; 16],
        }
    }
}

pub fn sak_type_name(sak: u8) -> &'static str {
    match sak {
        0x00 => "NTAG21x / MIFARE Ultralight (Type 2 Tag)",
        0x08 => "MIFARE Classic 1K",
        0x09 => "MIFARE Mini",
        0x18 => "MIFARE Classic 4K",
        0x20 => "ISO14443-4 Compliant (NTAG424 / DESFire / EMV)",
        _ => "ISO14443A Tag",
    }
}

pub fn print_tag_info<W: Write>(out: &mut W, unit_label: &str, info: &NfcaTagInfo) {
    let _ = writeln!(
        out,
        "\r\n============================================================\r"
    );
    let _ = writeln!(out, " [NFC/RFID TAG DETECTED via {}]\r", unit_label);
    let _ = write!(out, "   UID  ({}B) : ", info.uid_len);
    for i in 0..info.uid_len {
        if i > 0 {
            let _ = write!(out, ":");
        }
        let _ = write!(out, "{:02X}", info.uid[i]);
    }
    let _ = writeln!(out, "\r");
    let _ = writeln!(
        out,
        "   ATQA      : {:02X} {:02X}\r",
        info.atqa[0], info.atqa[1]
    );
    let _ = writeln!(
        out,
        "   SAK       : 0x{:02X} ({})\r",
        info.sak,
        sak_type_name(info.sak)
    );
    if info.has_pages {
        let _ = write!(out, "   Pages 4-7 : ");
        for b in &info.pages_4_7 {
            let _ = write!(out, "{:02X} ", b);
        }
        let _ = write!(out, "|");
        for &b in &info.pages_4_7 {
            let ch = if (32..=126).contains(&b) {
                b as char
            } else {
                '.'
            };
            let _ = write!(out, "{}", ch);
        }
        let _ = writeln!(out, "|\r");
    }
    let _ = writeln!(
        out,
        "============================================================\r"
    );
}
