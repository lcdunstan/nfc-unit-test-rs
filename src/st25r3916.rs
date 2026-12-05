//! STMicroelectronics ST25R3916 driver & diagnostics for M5Stack NFC Universal Unit (SKU: U216 @ I2C 0x50).

use core::fmt::Write;
use esp_hal::{Blocking, delay::Delay, i2c::master::I2c};

use crate::nfca::NfcaTagInfo;

pub const I2C_ADDR: u8 = 0x50;

const WRITE_MODE: u8 = 0 << 6; // 0x00: Write Space-A register
const READ_MODE: u8 = 1 << 6;  // 0x40: Read Space-A register
const FIFO_LOAD: u8 = 0x80;    // Load TX FIFO
const FIFO_READ: u8 = 0x9F;    // Read RX FIFO
const CMD_MODE: u8 = 3 << 6;   // 0xC0: Direct command

pub const REG_IO_CONF1: u8 = 0x00;
pub const REG_IO_CONF2: u8 = 0x01;
pub const REG_OP_CONTROL: u8 = 0x02;
pub const REG_MODE: u8 = 0x03;
pub const REG_BIT_RATE: u8 = 0x04;
pub const REG_ISO14443A_NFC: u8 = 0x05;
pub const REG_IRQ_MAIN: u8 = 0x1A;
pub const REG_IRQ_TIMER_NFC: u8 = 0x1B;
pub const REG_IRQ_ERROR_WUP: u8 = 0x1C;
pub const REG_FIFO_STATUS1: u8 = 0x1E;
pub const REG_NUM_TX_BYTES1: u8 = 0x22;
pub const REG_NUM_TX_BYTES2: u8 = 0x23;
pub const REG_AD_RESULT: u8 = 0x25;
pub const REG_REGULATOR_RESULT: u8 = 0x36;
pub const REG_IC_IDENTITY: u8 = 0x3F;

pub const CMD_SET_DEFAULT: u8 = 0xC1;
pub const CMD_STOP: u8 = 0xC2;
pub const CMD_TRANSMIT_WITH_CRC: u8 = 0xC4;
pub const CMD_TRANSMIT_WITHOUT_CRC: u8 = 0xC5;
pub const CMD_TRANSMIT_WUPA: u8 = 0xC7;
pub const CMD_CLEAR_FIFO: u8 = 0xDB;
pub const CMD_MEASURE_VDD: u8 = 0xDF;

pub fn ic_type_name(ic_type: u8) -> &'static str {
    match ic_type {
        0x05 => "ST25R3916",
        0x06 => "ST25R3916B",
        _ => "Unknown ST25R variant",
    }
}

pub struct St25r3916<'a, 'd> {
    i2c: &'a mut I2c<'d, Blocking>,
    delay: &'a Delay,
}

impl<'a, 'd> St25r3916<'a, 'd> {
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
        let cmd = [((reg & 0x3F) | READ_MODE)];
        let mut out = [0u8; 1];
        self.i2c.write_read(I2C_ADDR, &cmd, &mut out)?;
        Ok(out[0])
    }

    pub fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), esp_hal::i2c::master::Error> {
        let buf = [((reg & 0x3F) | WRITE_MODE), val];
        self.i2c.write(I2C_ADDR, &buf)
    }

    pub fn send_cmd(&mut self, cmd: u8) -> Result<(), esp_hal::i2c::master::Error> {
        let buf = [cmd | CMD_MODE];
        self.i2c.write(I2C_ADDR, &buf)
    }

    fn fifo_load(&mut self, data: &[u8]) -> Result<(), esp_hal::i2c::master::Error> {
        let mut buf = [0u8; 65];
        let n = data.len().min(64);
        buf[0] = FIFO_LOAD;
        buf[1..=n].copy_from_slice(&data[..n]);
        self.i2c.write(I2C_ADDR, &buf[..=n])
    }

    fn fifo_read(&mut self, out: &mut [u8]) -> Result<(), esp_hal::i2c::master::Error> {
        if out.is_empty() {
            return Ok(());
        }
        let cmd = [FIFO_READ];
        self.i2c.write_read(I2C_ADDR, &cmd, out)
    }

    fn clear_irqs(&mut self) {
        let _ = self.read_reg(REG_IRQ_MAIN);
        let _ = self.read_reg(REG_IRQ_TIMER_NFC);
        let _ = self.read_reg(REG_IRQ_ERROR_WUP);
    }

    fn set_tx_bytes(&mut self, n_bytes: u16, n_bits: u8) {
        let _ = self.write_reg(REG_NUM_TX_BYTES1, ((n_bytes >> 5) & 0xFF) as u8);
        let _ = self.write_reg(
            REG_NUM_TX_BYTES2,
            (((n_bytes & 0x1F) as u8) << 3) | (n_bits & 0x07),
        );
    }

    fn wait_rx_bytes(&mut self, min_bytes: usize, timeout_ms: u32) -> Option<usize> {
        for _ in 0..timeout_ms {
            if let Ok(f1) = self.read_reg(REG_FIFO_STATUS1) {
                if (f1 as usize) >= min_bytes {
                    self.delay.delay_millis(1);
                    let f1_final = self.read_reg(REG_FIFO_STATUS1).unwrap_or(f1);
                    return Some(f1_final as usize);
                }
            }
            self.delay.delay_millis(1);
        }
        None
    }

    pub fn transceive_nfca(
        &mut self,
        tx_buf: &[u8],
        with_crc: bool,
        rx_buf: &mut [u8],
        min_expected: usize,
        timeout_ms: u32,
    ) -> Option<usize> {
        let _ = self.send_cmd(CMD_STOP);
        let _ = self.send_cmd(CMD_CLEAR_FIFO);
        self.clear_irqs();

        self.set_tx_bytes(tx_buf.len() as u16, 0);
        self.fifo_load(tx_buf).ok()?;
        let cmd = if with_crc {
            CMD_TRANSMIT_WITH_CRC
        } else {
            CMD_TRANSMIT_WITHOUT_CRC
        };
        self.send_cmd(cmd).ok()?;

        let count = self.wait_rx_bytes(min_expected, timeout_ms)?;
        let to_read = count.min(rx_buf.len());
        self.fifo_read(&mut rx_buf[..to_read]).ok()?;
        Some(to_read)
    }

    pub fn field_off(&mut self) {
        let _ = self.write_reg(REG_OP_CONTROL, 0x00);
    }

    pub fn poll_nfca_tag(&mut self, keep_field_on: bool) -> Option<NfcaTagInfo> {
        let mut info = NfcaTagInfo::new();

        self.send_cmd(CMD_SET_DEFAULT).ok()?;
        let _ = self.write_reg(REG_MODE, 0x08);          // Initiator, ISO14443A
        let _ = self.write_reg(REG_BIT_RATE, 0x00);      // 106 kbps TX/RX
        let _ = self.write_reg(REG_ISO14443A_NFC, 0x00); // Standard framing

        // Enable oscillator + RX + TX (13.56 MHz RF field ON)
        let _ = self.write_reg(REG_OP_CONTROL, 0xC8);
        self.delay.delay_millis(6);

        // 1. Send WUPA (0x52) via hardware direct command
        let _ = self.send_cmd(CMD_STOP);
        let _ = self.send_cmd(CMD_CLEAR_FIFO);
        self.clear_irqs();
        let _ = self.send_cmd(CMD_TRANSMIT_WUPA);

        let Some(rx_len) = self.wait_rx_bytes(2, 15) else {
            if !keep_field_on {
                self.field_off();
            }
            return None;
        };
        if rx_len < 2 || self.fifo_read(&mut info.atqa).is_err() {
            if !keep_field_on {
                self.field_off();
            }
            return None;
        }

        // 2. Cascade Level 1 Anticollision (93 20)
        let mut cl1_rsp = [0u8; 5];
        if self
            .transceive_nfca(&[0x93, 0x20], false, &mut cl1_rsp, 5, 15)
            .is_none()
        {
            if !keep_field_on {
                self.field_off();
            }
            return None;
        }

        // 3. Cascade Level 1 SELECT (93 70 <5 bytes>) with CRC
        let sel1_req = [
            0x93,
            0x70,
            cl1_rsp[0],
            cl1_rsp[1],
            cl1_rsp[2],
            cl1_rsp[3],
            cl1_rsp[4],
        ];
        let mut sak_buf = [0u8; 3];
        if self
            .transceive_nfca(&sel1_req, true, &mut sak_buf, 1, 15)
            .is_none()
        {
            if !keep_field_on {
                self.field_off();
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
            if self
                .transceive_nfca(&[0x95, 0x20], false, &mut cl2_rsp, 5, 15)
                .is_some()
            {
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
                if self
                    .transceive_nfca(&sel2_req, true, &mut sak_buf, 1, 15)
                    .is_some()
                {
                    info.sak = sak_buf[0];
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
        if let Some(n) = self.transceive_nfca(&[0x30, 0x04], true, &mut read_rsp, 16, 20) {
            if n >= 16 {
                info.pages_4_7.copy_from_slice(&read_rsp[..16]);
                info.has_pages = true;
            }
        }

        if !keep_field_on {
            self.field_off();
        }
        Some(info)
    }

    pub fn verify_unit<W: Write>(&mut self, out: &mut W) -> bool {
        let _ = writeln!(
            out,
            "[RUST_NFC] Probing M5Stack NFC Universal Unit (ST25R3916) at I2C 0x{:02X}...\r",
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

        let Ok(id_val) = self.read_reg(REG_IC_IDENTITY) else {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] Failed to read IC_IDENTITY (0x3F)\r");
            return false;
        };
        let ic_type = (id_val >> 3) & 0x1F;
        let ic_rev = id_val & 0x07;
        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] IC_IDENTITY (reg 0x3F) = 0x{:02X} -> Chip: {} (type=0x{:02X}, rev=0x{:02X})\r",
            id_val,
            ic_type_name(ic_type),
            ic_type,
            ic_rev
        );

        if self.send_cmd(CMD_SET_DEFAULT).is_err() {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] SET_DEFAULT (0xC1) failed\r");
            return false;
        }
        self.delay.delay_millis(5);

        let io_conf1 = self.read_reg(REG_IO_CONF1).unwrap_or(0);
        let io_conf2 = self.read_reg(REG_IO_CONF2).unwrap_or(0);
        let op_ctrl = self.read_reg(REG_OP_CONTROL).unwrap_or(0);
        let mode_orig = self.read_reg(REG_MODE).unwrap_or(0);
        let reg_res = self.read_reg(REG_REGULATOR_RESULT).unwrap_or(0);

        let _ = writeln!(
            out,
            "[RUST_NFC] Register snapshot: IO_CONF1=0x{:02X} IO_CONF2=0x{:02X} OP_CONTROL=0x{:02X} MODE=0x{:02X} REG_DISPLAY=0x{:02X}\r",
            io_conf1, io_conf2, op_ctrl, mode_orig, reg_res
        );

        let test_pattern: u8 = 0x18;
        if self.write_reg(REG_MODE, test_pattern).is_err() {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] Write to MODE (0x03) failed\r");
            return false;
        }
        let mode_rb = self.read_reg(REG_MODE).unwrap_or(0);
        let _ = self.send_cmd(CMD_SET_DEFAULT);

        if mode_rb != test_pattern {
            let _ = writeln!(
                out,
                "[RUST_NFC] [FAIL] Register write/readback mismatch on MODE (0x03): wrote 0x{:02X}, read 0x{:02X}\r",
                test_pattern, mode_rb
            );
            return false;
        }

        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] Register write/readback test passed (MODE 0x03: 0x{:02X} -> 0x{:02X} -> restored 0x{:02X})\r",
            mode_orig, mode_rb, mode_orig
        );
        let _ = writeln!(
            out,
            "====================================================================\r"
        );
        let _ = writeln!(
            out,
            " [PASS] Bare-Metal Rust + M5Stack NFC Unit ({} @ 0x{:02X}) Verified!\r",
            ic_type_name(ic_type),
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
            "\r\n=== ST25R3916 Space-A Register Dump (0x00 .. 0x3F @ I2C 0x{:02X}) ===\r",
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

    pub fn measure_vdd<W: Write>(&mut self, out: &mut W) {
        let Ok(orig_op) = self.read_reg(REG_OP_CONTROL) else {
            let _ = writeln!(out, "Failed to read OP_CONTROL\r");
            return;
        };
        let _ = self.write_reg(REG_OP_CONTROL, orig_op | 0x80);
        self.delay.delay_millis(10);

        if self.send_cmd(CMD_MEASURE_VDD).is_err() {
            let _ = self.write_reg(REG_OP_CONTROL, orig_op);
            let _ = writeln!(out, "Failed to send MEASURE_VDD (0xDF)\r");
            return;
        }
        self.delay.delay_millis(10);

        let res = self.read_reg(REG_AD_RESULT);
        let _ = self.write_reg(REG_OP_CONTROL, orig_op);

        match res {
            Ok(ad_res) => {
                let mv = (ad_res as u32) * 234 / 10;
                let _ = writeln!(
                    out,
                    "ST25R3916 AD_RESULT (0x25) = 0x{:02X} ({}) -> ~{} mV\r",
                    ad_res, ad_res, mv
                );
            }
            Err(_) => {
                let _ = writeln!(out, "Failed to read AD_RESULT (0x25)\r");
            }
        }
    }
}
