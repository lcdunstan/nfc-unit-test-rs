//! WS1850S (MFRC522-compatible) driver & diagnostics for M5Stack RFID 2 Unit (SKU: U031-B @ I2C 0x28).

use core::fmt::Write;
use esp_hal::{Blocking, delay::Delay, i2c::master::I2c};

use crate::nfca::NfcaTagInfo;

pub const I2C_ADDR: u8 = 0x28;

pub const REG_COMMAND: u8 = 0x01;
pub const REG_COM_IRQ: u8 = 0x04;
pub const REG_DIV_IRQ: u8 = 0x05;
pub const REG_ERROR: u8 = 0x06;
pub const REG_STATUS2: u8 = 0x08;
pub const REG_FIFO_DATA: u8 = 0x09;
pub const REG_FIFO_LEVEL: u8 = 0x0A;
pub const REG_CONTROL: u8 = 0x0C;
pub const REG_BIT_FRAMING: u8 = 0x0D;
pub const REG_COLL: u8 = 0x0E;
pub const REG_MODE: u8 = 0x11;
pub const REG_TX_MODE: u8 = 0x12;
pub const REG_RX_MODE: u8 = 0x13;
pub const REG_TX_CONTROL: u8 = 0x14;
pub const REG_TX_ASK: u8 = 0x15;
pub const REG_CRC_RESULT_H: u8 = 0x21;
pub const REG_CRC_RESULT_L: u8 = 0x22;
pub const REG_MOD_WIDTH: u8 = 0x24;
pub const REG_RF_CFG: u8 = 0x26;
pub const REG_T_MODE: u8 = 0x2A;
pub const REG_T_PRESCALER: u8 = 0x2B;
pub const REG_T_RELOAD_H: u8 = 0x2C;
pub const REG_T_RELOAD_L: u8 = 0x2D;
pub const REG_VERSION: u8 = 0x37;

const PCD_IDLE: u8 = 0x00;
const PCD_CALC_CRC: u8 = 0x03;
const PCD_TRANSCEIVE: u8 = 0x0C;
const PCD_SOFT_RESET: u8 = 0x0F;

pub fn version_name(ver: u8) -> &'static str {
    match ver {
        0x15 | 0xB2 => "WS1850S",
        0x91 => "MFRC522 v1.0",
        0x92 => "MFRC522 v2.0 / WS1850S",
        0x88 => "FM17522",
        0x12 => "MFRC522 Counterfeit/Clone",
        _ => "WS1850S / MFRC522-compatible",
    }
}

pub struct Rfid2Ws1850s<'a, 'd> {
    i2c: &'a mut I2c<'d, Blocking>,
    delay: &'a Delay,
}

impl<'a, 'd> Rfid2Ws1850s<'a, 'd> {
    pub fn new(i2c: &'a mut I2c<'d, Blocking>, delay: &'a Delay) -> Self {
        Self { i2c, delay }
    }

    pub fn probe(&mut self) -> bool {
        self.delay.delay_micros(100);
        self.i2c.write(I2C_ADDR, &[]).is_ok() || {
            self.delay.delay_micros(100);
            self.i2c.write(I2C_ADDR, &[]).is_ok()
        }
    }

    pub fn read_reg(&mut self, reg: u8) -> Result<u8, esp_hal::i2c::master::Error> {
        let cmd = [reg & 0x3F];
        let mut out = [0u8; 1];
        self.i2c.write_read(I2C_ADDR, &cmd, &mut out)?;
        Ok(out[0])
    }

    pub fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), esp_hal::i2c::master::Error> {
        let buf = [reg & 0x3F, val];
        self.i2c.write(I2C_ADDR, &buf)
    }

    fn set_bit_mask(&mut self, reg: u8, mask: u8) -> Result<(), esp_hal::i2c::master::Error> {
        let cur = self.read_reg(reg)?;
        self.write_reg(reg, cur | mask)
    }

    fn clear_bit_mask(&mut self, reg: u8, mask: u8) -> Result<(), esp_hal::i2c::master::Error> {
        let cur = self.read_reg(reg)?;
        self.write_reg(reg, cur & !mask)
    }

    fn fifo_write(&mut self, data: &[u8]) -> Result<(), esp_hal::i2c::master::Error> {
        let mut buf = [0u8; 65];
        let n = data.len().min(64);
        buf[0] = REG_FIFO_DATA;
        buf[1..=n].copy_from_slice(&data[..n]);
        self.i2c.write(I2C_ADDR, &buf[..=n])
    }

    fn fifo_read(&mut self, out: &mut [u8]) -> Result<(), esp_hal::i2c::master::Error> {
        if out.is_empty() {
            return Ok(());
        }
        let cmd = [REG_FIFO_DATA];
        self.i2c.write_read(I2C_ADDR, &cmd, out)
    }

    pub fn soft_reset(&mut self) -> Result<(), esp_hal::i2c::master::Error> {
        self.write_reg(REG_COMMAND, PCD_SOFT_RESET)?;
        for _ in 0..20 {
            self.delay.delay_millis(2);
            if let Ok(cmd) = self.read_reg(REG_COMMAND) {
                if (cmd & 0x10) == 0 {
                    break;
                }
            }
        }
        Ok(())
    }

    pub fn init_rf(&mut self) -> Result<(), esp_hal::i2c::master::Error> {
        self.soft_reset()?;
        self.write_reg(REG_TX_MODE, 0x00)?;
        self.write_reg(REG_RX_MODE, 0x00)?;
        self.write_reg(REG_MOD_WIDTH, 0x26)?;
        self.write_reg(REG_T_MODE, 0x80)?;
        self.write_reg(REG_T_PRESCALER, 0xA9)?;
        self.write_reg(REG_T_RELOAD_H, 0x03)?;
        self.write_reg(REG_T_RELOAD_L, 0xE8)?;
        self.write_reg(REG_TX_ASK, 0x40)?; // 100% ASK required for ISO14443A
        self.write_reg(REG_MODE, 0x3D)?;   // CRC preset 0x6363
        self.write_reg(REG_RF_CFG, 0x68)?; // 43 dB RX gain
        let _ = self.clear_bit_mask(REG_STATUS2, 0x08);
        self.antenna_on()
    }

    pub fn antenna_on(&mut self) -> Result<(), esp_hal::i2c::master::Error> {
        let tx_ctrl = self.read_reg(REG_TX_CONTROL)?;
        if (tx_ctrl & 0x03) != 0x03 {
            self.write_reg(REG_TX_CONTROL, tx_ctrl | 0x03)?;
        }
        Ok(())
    }

    pub fn antenna_off(&mut self) {
        let _ = self.clear_bit_mask(REG_TX_CONTROL, 0x03);
    }

    pub fn calculate_crc(&mut self, data: &[u8]) -> Option<[u8; 2]> {
        self.write_reg(REG_COMMAND, PCD_IDLE).ok()?;
        self.write_reg(REG_DIV_IRQ, 0x04).ok()?;
        self.write_reg(REG_FIFO_LEVEL, 0x80).ok()?;
        self.fifo_write(data).ok()?;
        self.write_reg(REG_COMMAND, PCD_CALC_CRC).ok()?;

        for _ in 0..25 {
            if let Ok(irq) = self.read_reg(REG_DIV_IRQ) {
                if (irq & 0x04) != 0 {
                    let _ = self.write_reg(REG_COMMAND, PCD_IDLE);
                    let crc_l = self.read_reg(REG_CRC_RESULT_L).ok()?;
                    let crc_h = self.read_reg(REG_CRC_RESULT_H).ok()?;
                    return Some([crc_l, crc_h]);
                }
            }
            self.delay.delay_millis(1);
        }
        None
    }

    pub fn transceive(
        &mut self,
        tx_buf: &[u8],
        tx_last_bits: u8,
        rx_buf: &mut [u8],
    ) -> Option<(usize, u8)> {
        self.write_reg(REG_COMMAND, PCD_IDLE).ok()?;
        self.write_reg(REG_COM_IRQ, 0x7F).ok()?;
        self.write_reg(REG_FIFO_LEVEL, 0x80).ok()?;
        self.fifo_write(tx_buf).ok()?;
        self.write_reg(REG_BIT_FRAMING, tx_last_bits & 0x07)
            .ok()?;
        self.write_reg(REG_COMMAND, PCD_TRANSCEIVE).ok()?;
        self.set_bit_mask(REG_BIT_FRAMING, 0x80).ok()?;

        let mut completed = false;
        for _ in 0..35 {
            if let Ok(irq) = self.read_reg(REG_COM_IRQ) {
                if (irq & 0x30) != 0 {
                    completed = true;
                    break;
                }
                if (irq & 0x01) != 0 {
                    break;
                }
            }
            self.delay.delay_millis(1);
        }
        let _ = self.clear_bit_mask(REG_BIT_FRAMING, 0x80);
        if !completed {
            return None;
        }

        let err = self.read_reg(REG_ERROR).ok()?;
        if (err & 0x13) != 0 {
            return None;
        }

        let n = (self.read_reg(REG_FIFO_LEVEL).ok()? as usize).min(rx_buf.len());
        if n > 0 {
            self.fifo_read(&mut rx_buf[..n]).ok()?;
        }
        let valid_bits = self.read_reg(REG_CONTROL).unwrap_or(0) & 0x07;
        Some((n, valid_bits))
    }

    pub fn transceive_crc(&mut self, payload: &[u8], rx_buf: &mut [u8]) -> Option<usize> {
        let crc = self.calculate_crc(payload)?;
        let mut frame = [0u8; 32];
        let n = payload.len();
        if n + 2 > frame.len() {
            return None;
        }
        frame[..n].copy_from_slice(payload);
        frame[n] = crc[0];
        frame[n + 1] = crc[1];
        let (rx_len, _) = self.transceive(&frame[..n + 2], 0, rx_buf)?;
        Some(rx_len)
    }

    pub fn poll_nfca_tag(&mut self, keep_field_on: bool) -> Option<NfcaTagInfo> {
        let mut info = NfcaTagInfo::new();

        self.init_rf().ok()?;
        self.delay.delay_millis(5);
        let _ = self.clear_bit_mask(REG_COLL, 0x80);

        // 1. Send WUPA (0x52, 7-bit short frame)
        let Some((atqa_len, _)) = self.transceive(&[0x52], 7, &mut info.atqa) else {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        };
        if atqa_len < 2 {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        }

        // 2. Cascade Level 1 Anticollision (93 20)
        let mut cl1_rsp = [0u8; 5];
        let Some((cl1_len, _)) = self.transceive(&[0x93, 0x20], 0, &mut cl1_rsp) else {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        };
        if cl1_len < 5
            || (cl1_rsp[0] ^ cl1_rsp[1] ^ cl1_rsp[2] ^ cl1_rsp[3]) != cl1_rsp[4]
        {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        }

        // 3. Cascade Level 1 SELECT (93 70 <5 bytes> + CRC_A)
        let sel1_req = [
            0x93,
            0x70,
            cl1_rsp[0],
            cl1_rsp[1],
            cl1_rsp[2],
            cl1_rsp[3],
            cl1_rsp[4],
        ];
        let mut sak_buf = [0u8; 4];
        let Some(sak_len) = self.transceive_crc(&sel1_req, &mut sak_buf) else {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        };
        if sak_len < 1 {
            if !keep_field_on {
                self.antenna_off();
            }
            return None;
        }
        info.sak = sak_buf[0];

        if cl1_rsp[0] == 0x88 {
            // Cascade Tag (0x88) -> 7-byte UID, run Cascade Level 2 (95 20)
            info.uid[0] = cl1_rsp[1];
            info.uid[1] = cl1_rsp[2];
            info.uid[2] = cl1_rsp[3];

            let mut cl2_rsp = [0u8; 5];
            if let Some((cl2_len, _)) = self.transceive(&[0x95, 0x20], 0, &mut cl2_rsp) {
                if cl2_len >= 5 {
                    info.uid[3] = cl2_rsp[0];
                    info.uid[4] = cl2_rsp[1];
                    info.uid[5] = cl2_rsp[2];
                    info.uid[6] = cl2_rsp[3];
                    info.uid_len = 7;

                    let sel2_req = [
                        0x95,
                        0x70,
                        cl2_rsp[0],
                        cl2_rsp[1],
                        cl2_rsp[2],
                        cl2_rsp[3],
                        cl2_rsp[4],
                    ];
                    if let Some(s2_len) = self.transceive_crc(&sel2_req, &mut sak_buf) {
                        if s2_len >= 1 {
                            info.sak = sak_buf[0];
                        }
                    }
                } else {
                    info.uid_len = 3;
                }
            } else {
                info.uid_len = 3;
            }
        } else {
            info.uid[..4].copy_from_slice(&cl1_rsp[..4]);
            info.uid_len = 4;
        }

        // 4. Read user memory Pages 4..7 (Type 2 READ command 0x30, page 0x04)
        let mut read_rsp = [0u8; 18];
        if let Some(n) = self.transceive_crc(&[0x30, 0x04], &mut read_rsp) {
            if n >= 16 {
                info.pages_4_7.copy_from_slice(&read_rsp[..16]);
                info.has_pages = true;
            }
        }

        if !keep_field_on {
            self.antenna_off();
        }
        Some(info)
    }

    pub fn verify_unit<W: Write>(&mut self, out: &mut W) -> bool {
        let _ = writeln!(
            out,
            "[RUST_NFC] Probing M5Stack RFID 2 Unit (WS1850S) at I2C 0x{:02X}...\r",
            I2C_ADDR
        );

        if !self.probe() {
            let _ = writeln!(
                out,
                "[RUST_NFC] [FAIL] No I2C ACK at 0x{:02X}.\r",
                I2C_ADDR
            );
            return false;
        }
        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] Device ACKed at I2C address 0x{:02X}\r",
            I2C_ADDR
        );

        if self.soft_reset().is_err() {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] SoftReset (0x0F) failed\r");
            return false;
        }

        let Ok(ver) = self.read_reg(REG_VERSION) else {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] Failed to read VersionReg (0x37)\r");
            return false;
        };
        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] VersionReg (reg 0x37) = 0x{:02X} -> Chip: {}\r",
            ver,
            version_name(ver)
        );

        let cmd_reg = self.read_reg(REG_COMMAND).unwrap_or(0);
        let mode_orig = self.read_reg(REG_MODE).unwrap_or(0);
        let tx_ctrl = self.read_reg(REG_TX_CONTROL).unwrap_or(0);
        let rf_cfg = self.read_reg(REG_RF_CFG).unwrap_or(0);

        let _ = writeln!(
            out,
            "[RUST_NFC] Register snapshot: CommandReg=0x{:02X} ModeReg=0x{:02X} TxControlReg=0x{:02X} RFCfgReg=0x{:02X}\r",
            cmd_reg, mode_orig, tx_ctrl, rf_cfg
        );

        let test_pattern: u8 = 0x3D;
        if self.write_reg(REG_T_RELOAD_L, test_pattern).is_err() {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] Write to TReloadRegL (0x2D) failed\r");
            return false;
        }
        let rb = self.read_reg(REG_T_RELOAD_L).unwrap_or(0);
        let _ = self.soft_reset();

        if rb != test_pattern {
            let _ = writeln!(
                out,
                "[RUST_NFC] [FAIL] Register write/readback mismatch on TReloadRegL (0x2D): wrote 0x{:02X}, read 0x{:02X}\r",
                test_pattern, rb
            );
            return false;
        }

        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] Register write/readback test passed (TReloadRegL 0x2D -> 0x{:02X})\r",
            rb
        );
        let _ = writeln!(
            out,
            "====================================================================\r"
        );
        let _ = writeln!(
            out,
            " [PASS] Bare-Metal Rust + M5Stack RFID 2 Unit ({} @ 0x{:02X}) Verified!\r",
            version_name(ver),
            I2C_ADDR
        );
        let _ = writeln!(
            out,
            " -> Tap an NFC/RFID tag on the unit (or type 'tag') to test RF I/O\r"
        );
        let _ = writeln!(
            out,
            "====================================================================\r"
        );
        true
    }

    pub fn dump_registers<W: Write>(&mut self, out: &mut W) {
        let _ = writeln!(
            out,
            "\r\n=== WS1850S / MFRC522 Register Dump (0x00 .. 0x3F @ I2C 0x{:02X}) ===\r",
            I2C_ADDR
        );
        let _ = writeln!(out, "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\r");
        for row in 0..4u8 {
            let _ = write!(out, "{:02x}: ", row * 16);
            for col in 0..16u8 {
                let reg = row * 16 + col;
                match self.read_reg(reg) {
                    Ok(v) => {
                        let _ = write!(out, "{:02x} ", v);
                    }
                    Err(_) => {
                        let _ = write!(out, "?? ");
                    }
                }
            }
            let _ = writeln!(out, "\r");
        }
        let _ = writeln!(out, "\r");
    }
}
