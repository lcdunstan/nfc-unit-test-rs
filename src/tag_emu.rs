//! ISO14443A Type 2 Tag (NTAG213-compatible) memory map, NDEF encoder,
//! and command handler for ST25R3916 Passive Card Emulation mode.

pub const NUM_PAGES: usize = 45;
pub const MEM_SIZE: usize = NUM_PAGES * 4; // 180 bytes (NTAG213)

/// Standard 8-byte NTAG213 GET_VERSION (0x60) response.
const NTAG213_VERSION: [u8; 8] = [0x00, 0x04, 0x04, 0x02, 0x01, 0x00, 0x0F, 0x03];

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum EmuReply {
    /// No RF reply needed (e.g. ignored frame).
    None,
    /// Transmit full byte slice with hardware CRC (`CMD_TRANSMIT_WITH_CRC`).
    BytesWithCrc(usize),
    /// Transmit 4-bit ACK (0x0A) or NAK (0x00) without CRC.
    Nibble(u8),
    /// Reader issued HLTA (0x50 0x00) -> transition ST25R3916 to SLEEP state.
    GoSleep,
}

pub struct EmulatedTag {
    pub uid: [u8; 7],
    pub uid_len: usize, // 4 or 7
    pub mem: [u8; MEM_SIZE],
    pub preview: [u8; 48],
    pub preview_len: usize,
    pub read_count: u32,
    pub write_count: u32,
}

impl EmulatedTag {
    pub fn new() -> Self {
        let mut tag = Self {
            // Default 7-byte NTAG UID (0x04 = NXP manufacturer ID)
            uid: [0x04, 0xE5, 0x32, 0xC6, 0x01, 0x02, 0x03],
            uid_len: 7,
            mem: [0u8; MEM_SIZE],
            preview: [0u8; 48],
            preview_len: 0,
            read_count: 0,
            write_count: 0,
        };
        tag.rebuild_header_pages();
        tag.set_ndef_text("Hello from ESP32-C6 Rust!");
        tag
    }

    pub fn uid_slice(&self) -> &[u8] {
        &self.uid[..self.uid_len]
    }

    pub fn preview_str(&self) -> &str {
        core::str::from_utf8(&self.preview[..self.preview_len]).unwrap_or("")
    }

    /// Update UID (must be 4 or 7 bytes) and refresh Pages 0–3.
    pub fn set_uid(&mut self, uid: &[u8]) -> bool {
        if uid.len() != 4 && uid.len() != 7 {
            return false;
        }
        self.uid = [0u8; 7];
        self.uid[..uid.len()].copy_from_slice(uid);
        self.uid_len = uid.len();
        self.rebuild_header_pages();
        true
    }

    /// Populate Pages 0..=3 (UID, BCC, Capability Container) and Pages 40..=44 (config).
    fn rebuild_header_pages(&mut self) {
        if self.uid_len == 7 {
            let u = self.uid;
            // Page 0: UID0, UID1, UID2, BCC0 (0x88 ^ UID0 ^ UID1 ^ UID2)
            self.mem[0] = u[0];
            self.mem[1] = u[1];
            self.mem[2] = u[2];
            self.mem[3] = 0x88 ^ u[0] ^ u[1] ^ u[2];
            // Page 1: UID3..UID6
            self.mem[4] = u[3];
            self.mem[5] = u[4];
            self.mem[6] = u[5];
            self.mem[7] = u[6];
            // Page 2: BCC1, Internal, Lock0, Lock1
            self.mem[8] = u[3] ^ u[4] ^ u[5] ^ u[6];
            self.mem[9] = 0x48;
            self.mem[10] = 0x00;
            self.mem[11] = 0x00;
        } else {
            let u = self.uid;
            // 4-byte single-size UID
            self.mem[0] = u[0];
            self.mem[1] = u[1];
            self.mem[2] = u[2];
            self.mem[3] = u[3];
            self.mem[4] = u[0] ^ u[1] ^ u[2] ^ u[3];
            self.mem[5] = 0x00;
            self.mem[6] = 0x00;
            self.mem[7] = 0x00;
            self.mem[8] = 0x00;
            self.mem[9] = 0x00;
            self.mem[10] = 0x00;
            self.mem[11] = 0x00;
        }

        // Page 3: NDEF Capability Container (E1 10 12 00 = NDEF v1.0, 144B R/W)
        self.mem[12] = 0xE1;
        self.mem[13] = 0x10;
        self.mem[14] = 0x12;
        self.mem[15] = 0x00;

        // Pages 40..=44: NTAG213 dynamic lock & default config (unprotected)
        self.mem[160..180].fill(0x00);
        self.mem[164] = 0x04; // CFG0 MIRROR
        self.mem[167] = 0xFF; // CFG0 AUTH0 = 0xFF (no password protection)
    }

    fn set_preview(&mut self, prefix: &str, text: &str) {
        self.preview_len = 0;
        for &b in prefix.as_bytes().iter().chain(text.as_bytes().iter()) {
            if self.preview_len < self.preview.len() {
                self.preview[self.preview_len] = b;
                self.preview_len += 1;
            }
        }
    }

    /// Encode a standard NDEF Text ('T', lang="en") record into Pages 4..=39.
    pub fn set_ndef_text(&mut self, text: &str) {
        // Clear user memory (Pages 4..=39 = bytes 16..160)
        self.mem[16..160].fill(0x00);

        // Max text length so TLV (2) + NDEF header (4) + lang (3) + text + terminator (1) <= 144
        let raw = text.as_bytes();
        let tlen = raw.len().min(130);
        let payload_len = 3 + tlen; // status(1) + "en"(2) + text
        let ndef_len = 4 + payload_len; // D1 01 payload_len 'T' + payload

        let mut p = 16usize;
        // NDEF Message TLV
        self.mem[p] = 0x03;
        p += 1;
        self.mem[p] = ndef_len as u8;
        p += 1;
        // NDEF Record Header: MB=1, ME=1, SR=1, TNF=1 (Well-Known) -> 0xD1
        self.mem[p] = 0xD1;
        p += 1;
        self.mem[p] = 0x01; // Type length = 1
        p += 1;
        self.mem[p] = payload_len as u8;
        p += 1;
        self.mem[p] = b'T'; // Well-known Text
        p += 1;
        self.mem[p] = 0x02; // UTF-8, lang len = 2
        p += 1;
        self.mem[p] = b'e';
        p += 1;
        self.mem[p] = b'n';
        p += 1;
        self.mem[p..p + tlen].copy_from_slice(&raw[..tlen]);
        p += tlen;
        // Terminator TLV
        self.mem[p] = 0xFE;

        self.set_preview("TXT: ", text);
    }

    /// Encode a standard NDEF URI ('U') record into Pages 4..=39.
    pub fn set_ndef_url(&mut self, url: &str) {
        self.mem[16..160].fill(0x00);

        let (prefix_code, rest) = if let Some(r) = url.strip_prefix("https://www.") {
            (0x02u8, r)
        } else if let Some(r) = url.strip_prefix("http://www.") {
            (0x01u8, r)
        } else if let Some(r) = url.strip_prefix("https://") {
            (0x04u8, r)
        } else if let Some(r) = url.strip_prefix("http://") {
            (0x03u8, r)
        } else {
            (0x00u8, url)
        };

        let raw = rest.as_bytes();
        let ulen = raw.len().min(132);
        let payload_len = 1 + ulen;
        let ndef_len = 4 + payload_len;

        let mut p = 16usize;
        self.mem[p] = 0x03;
        p += 1;
        self.mem[p] = ndef_len as u8;
        p += 1;
        self.mem[p] = 0xD1;
        p += 1;
        self.mem[p] = 0x01;
        p += 1;
        self.mem[p] = payload_len as u8;
        p += 1;
        self.mem[p] = b'U'; // Well-known URI
        p += 1;
        self.mem[p] = prefix_code;
        p += 1;
        self.mem[p..p + ulen].copy_from_slice(&raw[..ulen]);
        p += ulen;
        self.mem[p] = 0xFE;

        self.set_preview("URL: ", url);
    }

    /// Build the 15-byte ST25R3916 Passive Target Memory A (`PTM_A`, cmd `0xA0`) block.
    ///
    /// Layout (verified against ST RFAL `rfalListenStart`):
    ///   - `[0..10]`  : NFCID1 (4 or 7 bytes, zero-padded to 10)
    ///   - `[10..12]` : SENS_RES / ATQA (`04 00` for 4B UID, `44 00` for 7B UID)
    ///   - `[12..15]` : SEL_RES / SAK for CL1, CL2, CL3 (`00 00 00` for 4B; `04 00 00` for 7B)
    pub fn build_pt_mem_a(&self) -> [u8; 15] {
        let mut ptm = [0u8; 15];
        ptm[..self.uid_len].copy_from_slice(&self.uid[..self.uid_len]);
        if self.uid_len == 7 {
            ptm[10] = 0x44; // ATQA byte 0: double-size (7B) UID
            ptm[11] = 0x00;
            ptm[12] = 0x04; // CL1 SAK: bit 2 set = UID incomplete (cascade to CL2)
            ptm[13] = 0x00; // CL2 SAK: 0x00 = Type 2 Tag (NTAG/Ultralight)
            ptm[14] = 0x00;
        } else {
            ptm[10] = 0x04; // ATQA byte 0: single-size (4B) UID
            ptm[11] = 0x00;
            ptm[12] = 0x00; // CL1 SAK: 0x00 = Type 2 Tag
            ptm[13] = 0x00;
            ptm[14] = 0x00;
        }
        ptm
    }

    /// Process a received Type 2 Tag command frame (CRC already stripped or present in trailing 2B)
    /// and populate `tx_buf` with the response.
    pub fn handle_command(&mut self, rx: &[u8], tx_buf: &mut [u8]) -> EmuReply {
        if rx.is_empty() {
            return EmuReply::None;
        }

        match rx[0] {
            // READ (0x30 <page>) -> 16 bytes (4 consecutive pages, wraps at NUM_PAGES)
            0x30 if rx.len() >= 2 => {
                let start_page = rx[1] as usize;
                if start_page >= NUM_PAGES || tx_buf.len() < 16 {
                    return EmuReply::Nibble(0x00); // NAK
                }
                for i in 0..4 {
                    let page = (start_page + i) % NUM_PAGES;
                    let off = page * 4;
                    tx_buf[i * 4..i * 4 + 4].copy_from_slice(&self.mem[off..off + 4]);
                }
                self.read_count = self.read_count.saturating_add(1);
                EmuReply::BytesWithCrc(16)
            }

            // FAST_READ (0x3A <start_page> <end_page>)
            0x3A if rx.len() >= 3 => {
                let start = rx[1] as usize;
                let end = rx[2] as usize;
                if start > end || end >= NUM_PAGES {
                    return EmuReply::Nibble(0x00);
                }
                let n_pages = end - start + 1;
                let n_bytes = n_pages * 4;
                if n_bytes > tx_buf.len() {
                    return EmuReply::Nibble(0x00);
                }
                tx_buf[..n_bytes].copy_from_slice(&self.mem[start * 4..(end + 1) * 4]);
                self.read_count = self.read_count.saturating_add(1);
                EmuReply::BytesWithCrc(n_bytes)
            }

            // GET_VERSION (single-byte 0x60 ONLY — do NOT match 2-byte MIFARE Classic AUTH 0x60 <blk>!)
            0x60 if rx.len() == 1 => {
                if tx_buf.len() < 8 {
                    return EmuReply::Nibble(0x00);
                }
                tx_buf[..8].copy_from_slice(&NTAG213_VERSION);
                EmuReply::BytesWithCrc(8)
            }

            // WRITE (0xA2 <page> <b0> <b1> <b2> <b3>) -> allow writes to user Pages 4..=39
            0xA2 if rx.len() >= 6 => {
                let page = rx[1] as usize;
                if (4..=39).contains(&page) {
                    let off = page * 4;
                    self.mem[off..off + 4].copy_from_slice(&rx[2..6]);
                    self.write_count = self.write_count.saturating_add(1);
                    EmuReply::Nibble(0x0A) // 4-bit ACK
                } else {
                    EmuReply::Nibble(0x00) // NAK read-only page
                }
            }

            // HLTA (0x50 0x00) -> silent transition to SLEEP/HALT
            0x50 if rx.len() >= 2 && rx[1] == 0x00 => EmuReply::GoSleep,

            // Unknown command -> 4-bit NAK
            _ => EmuReply::Nibble(0x00),
        }
    }
}
