//! STMicroelectronics ST25R3916 driver & diagnostics for M5Stack NFC Universal Unit (SKU: U216 @ I2C 0x50).

use core::fmt::Write;
use esp_hal::{Blocking, delay::Delay, i2c::master::I2c};

use crate::{
    nfca::NfcaTagInfo,
    tag_emu::{EmuReply, EmulatedTag},
};

pub const I2C_ADDR: u8 = 0x50;

const WRITE_MODE: u8 = 0 << 6; // 0x00: Write Space-A register
const READ_MODE: u8 = 1 << 6;  // 0x40: Read Space-A register
const FIFO_LOAD: u8 = 0x80;    // Load TX FIFO
const FIFO_READ: u8 = 0x9F;    // Read RX FIFO
const PT_A_CONFIG_LOAD: u8 = 0xA0; // Load 15-byte Passive Target Memory A
const PT_MEM_READ: u8 = 0xBF;      // Read Passive Target Memory (1 dummy byte + data)
const CMD_MODE: u8 = 3 << 6;       // 0xC0: Direct command

pub const REG_IO_CONF1: u8 = 0x00;
pub const REG_IO_CONF2: u8 = 0x01;
pub const REG_OP_CONTROL: u8 = 0x02;
pub const REG_MODE: u8 = 0x03;
pub const REG_BIT_RATE: u8 = 0x04;
pub const REG_ISO14443A_NFC: u8 = 0x05;
pub const REG_PASSIVE_TARGET: u8 = 0x08;
pub const REG_AUX: u8 = 0x0A;
pub const REG_IRQ_MAIN: u8 = 0x1A;
pub const REG_IRQ_TIMER_NFC: u8 = 0x1B;
pub const REG_IRQ_ERROR_WUP: u8 = 0x1C;
pub const REG_IRQ_TARGET: u8 = 0x1D;
pub const REG_FIFO_STATUS1: u8 = 0x1E;
pub const REG_PASSIVE_TARGET_STATUS: u8 = 0x21;
pub const REG_NUM_TX_BYTES1: u8 = 0x22;
pub const REG_NUM_TX_BYTES2: u8 = 0x23;
pub const REG_AD_RESULT: u8 = 0x25;
pub const REG_AUX_DISPLAY: u8 = 0x31;
pub const REG_REGULATOR_RESULT: u8 = 0x36;
pub const REG_IC_IDENTITY: u8 = 0x3F;

pub const CMD_SET_DEFAULT: u8 = 0xC1;
pub const CMD_STOP: u8 = 0xC2;
pub const CMD_TRANSMIT_WITH_CRC: u8 = 0xC4;
pub const CMD_TRANSMIT_WITHOUT_CRC: u8 = 0xC5;
pub const CMD_TRANSMIT_WUPA: u8 = 0xC7;
pub const CMD_GOTO_SENSE: u8 = 0xCD;
pub const CMD_GOTO_SLEEP: u8 = 0xCE;
pub const CMD_UNMASK_RECEIVE_DATA: u8 = 0xD1;
pub const CMD_CLEAR_FIFO: u8 = 0xDB;
pub const CMD_MEASURE_VDD: u8 = 0xDF;

/// Result of one non-blocking card-emulation poll tick.
#[derive(Clone, Copy, Default)]
pub struct EmuTickResult {
    pub ext_field_on: bool,
    pub field_off_event: bool,
    pub selected: bool,
    pub rxe_event: bool,
    pub cmd_handled: bool,
    pub irq_err: u8,
    pub fifo_len: u8,
    pub rx0: u8,
    pub rx1: u8,
}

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

    pub fn read_regs(&mut self, start_reg: u8, out: &mut [u8]) -> Result<(), esp_hal::i2c::master::Error> {
        let cmd = [((start_reg & 0x3F) | READ_MODE)];
        self.i2c.write_read(I2C_ADDR, &cmd, out)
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
        let mut buf = [0u8; 193];
        let n = data.len().min(192);
        buf[0] = FIFO_LOAD;
        buf[1..=n].copy_from_slice(&data[..n]);
        self.i2c.write(I2C_ADDR, &buf[..=n])
    }

    fn write_pt_mem_a(&mut self, ptm: &[u8; 15]) -> Result<(), esp_hal::i2c::master::Error> {
        let mut buf = [0u8; 16];
        buf[0] = PT_A_CONFIG_LOAD;
        buf[1..16].copy_from_slice(ptm);
        self.i2c.write(I2C_ADDR, &buf)
    }

    pub fn read_pt_mem_a(&mut self, out: &mut [u8; 15]) -> Result<(), esp_hal::i2c::master::Error> {
        // ST25R3916 PT_MEM_READ returns 1 prepended dummy byte before PT_MEM[0..15]
        let mut raw = [0u8; 16];
        self.i2c.write_read(I2C_ADDR, &[PT_MEM_READ], &mut raw)?;
        out.copy_from_slice(&raw[1..16]);
        Ok(())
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
        let _ = self.read_reg(REG_IRQ_TARGET);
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

        // Match ST's official RFAL selftest: write/readback on BIT_RATE (0x04) with 0x33
        // (unlike MODE 0x03, BIT_RATE is reliably writable even immediately after POR/Power-Down).
        let br_pat: u8 = 0x33;
        if self.write_reg(REG_BIT_RATE, br_pat).is_err() {
            let _ = writeln!(out, "[RUST_NFC] [FAIL] Write to BIT_RATE (0x04) failed\r");
            return false;
        }
        self.delay.delay_micros(200);
        let br_rb = self.read_reg(REG_BIT_RATE).unwrap_or(0xFF);
        let _ = self.write_reg(REG_BIT_RATE, 0x00);

        if br_rb != br_pat {
            let _ = writeln!(
                out,
                "[RUST_NFC] [FAIL] Register write/readback mismatch on BIT_RATE (0x04): wrote 0x{:02X}, read 0x{:02X}\r",
                br_pat, br_rb
            );
            return false;
        }

        let _ = writeln!(
            out,
            "[RUST_NFC] [OK] Register write/readback test passed (BIT_RATE 0x04: 0x00 -> 0x{:02X} -> restored 0x00)\r",
            br_rb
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

    /* ----------------------------------------------------------------------
     * Passive ISO14443A Card Emulation (Type 2 Tag / NTAG213)
     * ---------------------------------------------------------------------- */

    /// Configure ST25R3916 into passive NFC-A 106 kbps target mode using
    /// hardware Passive Target Memory A (`0xA0`) for automatic anticollision.
    pub fn start_card_emulation(&mut self, tag: &EmulatedTag) -> Result<(), esp_hal::i2c::master::Error> {
        self.send_cmd(CMD_SET_DEFAULT)?;
        self.delay.delay_millis(2);
        // Wake oscillator before loading PT memory & mode registers
        self.write_reg(REG_OP_CONTROL, 0x80)?;
        self.delay.delay_millis(3);
        self.send_cmd(CMD_STOP)?;
        self.send_cmd(CMD_CLEAR_FIFO)?;

        // Configure UID length in REG_AUX (0x0A): bits [5:4] = 00 (4B) or 01 (7B)
        let aux_nfc_id = if tag.uid_len == 7 { 0x10 } else { 0x00 };
        self.write_reg(REG_AUX, aux_nfc_id)?;

        // Load 15-byte Passive Target Memory A (NFCID1, SENS_RES/ATQA, SEL_RES/SAK)
        let ptm = tag.build_pt_mem_a();
        self.write_pt_mem_a(&ptm)?;

        // Enable 106 kbps NFC-A automatic anticollision (d_106_ac_a = 0),
        // disable NFC-F (d_212_424_1r = 1) and Active P2P (d_ac_ap2p = 1).
        self.write_reg(REG_PASSIVE_TARGET, 0x0C)?;

        // Target mode (bit 7) + NFC-A passive target (om = 0001 -> 0x08) = 0x88
        self.write_reg(REG_MODE, 0x88)?;
        self.write_reg(REG_BIT_RATE, 0x00)?; // 106 kbps TX/RX
        self.write_reg(REG_ISO14443A_NFC, 0x00)?; // Standard framing + parity

        // Enable oscillator + receiver + automatic external field detector (TX OFF!)
        self.write_reg(REG_OP_CONTROL, 0xC3)?;
        self.delay.delay_millis(2);

        self.clear_irqs();
        // Arm passive target state machine in SENSE / IDLE state and unmask RX
        self.send_cmd(CMD_GOTO_SENSE)?;
        self.send_cmd(CMD_UNMASK_RECEIVE_DATA)?;
        Ok(())
    }

    /// Exit passive card emulation and return chip to idle default state.
    pub fn stop_card_emulation(&mut self) {
        let _ = self.send_cmd(CMD_STOP);
        let _ = self.send_cmd(CMD_CLEAR_FIFO);
        let _ = self.send_cmd(CMD_SET_DEFAULT);
        let _ = self.write_reg(REG_OP_CONTROL, 0x00);
    }

    /// Fast, non-blocking service tick for passive Type 2 card emulation.
    /// Follows ST RFAL `RFAL_LM_STATE_ACTIVE_A` transitions:
    ///   - Burst-reads all 4 IRQ registers (`0x1A..0x1D`) in a single I2C transfer.
    ///   - On `WU_A` / `WU_A_X` (selected): disables auto-anticollision (`d_106_ac_a = 1`)
    ///     so subsequent Type 2 frames (`READ`, `GET_VERSION`, `WRITE`, `HLTA`) land in FIFO.
    ///   - On `RXE`: reads FIFO, immediately transmits response, waits for `TXE`, and unmasks RX.
    ///   - On `EOF` (field off): re-enables auto-anticollision (`d_106_ac_a = 0`) & `CMD_GOTO_SENSE`.
    pub fn poll_card_emulation(
        &mut self,
        tag: &mut EmulatedTag,
        in_active: &mut bool,
    ) -> EmuTickResult {
        let mut res = EmuTickResult::default();

        // Single 4-byte burst read for IRQ_MAIN (0x1A), IRQ_TIMER_NFC (0x1B),
        // IRQ_ERROR_WUP (0x1C), IRQ_TARGET (0x1D).
        let mut irqs = [0u8; 4];
        if self.read_regs(REG_IRQ_MAIN, &mut irqs).is_err() {
            return res;
        }
        let irq_main = irqs[0];
        let irq_tnfc = irqs[1];
        let irq_err = irqs[2];
        let irq_tgt = irqs[3];

        // External field status
        let aux_disp = self.read_reg(REG_AUX_DISPLAY).unwrap_or(0);
        res.ext_field_on = (aux_disp & 0x40) != 0; // efd_o

        // External field turned off (EOF = 0x08 in IRQ_TIMER_NFC) -> re-arm anticollision
        if (irq_tnfc & 0x08) != 0 {
            *in_active = false;
            res.field_off_event = true;
            let _ = self.write_reg(REG_PASSIVE_TARGET, 0x0C); // d_106_ac_a = 0 (enable auto A)
            let _ = self.send_cmd(CMD_CLEAR_FIFO);
            let _ = self.send_cmd(CMD_GOTO_SENSE);
            let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
            return res;
        }

        // Hardware completed anticollision & SELECT (WU_A = 0x01 or WU_A_X = 0x02)
        if (irq_tgt & 0x03) != 0 {
            *in_active = true;
            res.selected = true;
            // Disable automatic anticollision while in ACTIVE_A (matches RFAL line 3541)
            let _ = self.write_reg(REG_PASSIVE_TARGET, 0x0D); // d_106_ac_a = 1
            let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
        }

        // TX completed (TXE = 0x08 in IRQ_MAIN) -> unmask receiver for next command
        // without clearing any concurrent RXE in the same burst read!
        if (irq_main & 0x08) != 0 {
            let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
        }

        // Check for received reader command in FIFO (RXE = 0x10 in IRQ_MAIN)
        let rxe = (irq_main & 0x10) != 0;
        if rxe {
            res.rxe_event = true;
            res.irq_err = irq_err;
            // Match ST RFAL line 3081: reject only CRC (0x80), PAR (0x40), ERR1 (0x10);
            // DO NOT reject ERR2 (0x20, soft framing jitter) on valid CRC-passing frames!
            let fatal_rx_err = (irq_err & 0xD0) != 0;
            let mut fstat = [0u8; 2];
            let _ = self.read_regs(REG_FIFO_STATUS1, &mut fstat);
            let fifo_len = (fstat[0] as usize) | (((fstat[1] as usize) & 0xC0) << 2);
            res.fifo_len = fifo_len.min(255) as u8;

            if !*in_active {
                let pta = self.read_reg(REG_PASSIVE_TARGET_STATUS).unwrap_or(0) & 0x0F;
                if pta == 5 || pta == 13 {
                    *in_active = true;
                }
            }

            if !fatal_rx_err && *in_active && fifo_len >= 3 {
                let mut rx_buf = [0u8; 32];
                let to_read = fifo_len.min(rx_buf.len());
                if self.fifo_read(&mut rx_buf[..to_read]).is_ok() {
                    // Strip trailing 2-byte ISO14443A CRC from payload length
                    let payload_len = to_read.saturating_sub(2);
                    let cmd_slice = &rx_buf[..payload_len];
                    res.rx0 = cmd_slice.first().copied().unwrap_or(0);
                    res.rx1 = cmd_slice.get(1).copied().unwrap_or(0);

                    let mut tx_buf = [0u8; 192];
                    match tag.handle_command(cmd_slice, &mut tx_buf) {
                        EmuReply::BytesWithCrc(n) => {
                            let _ = self.send_cmd(CMD_CLEAR_FIFO);
                            self.set_tx_bytes(n as u16, 0);
                            if self.fifo_load(&tx_buf[..n]).is_ok() {
                                let _ = self.send_cmd(CMD_TRANSMIT_WITH_CRC);
                            }
                            res.cmd_handled = true;
                        }
                        EmuReply::Nibble(nib) => {
                            let _ = self.send_cmd(CMD_CLEAR_FIFO);
                            self.set_tx_bytes(0, 4);
                            if self.fifo_load(&[nib & 0x0F]).is_ok() {
                                let _ = self.send_cmd(CMD_TRANSMIT_WITHOUT_CRC);
                            }
                            // Per Type 2 Tag spec, after NAK (0x00) tag returns to IDLE/HALT
                            if (nib & 0x0F) == 0x00 {
                                *in_active = false;
                                let _ = self.write_reg(REG_PASSIVE_TARGET, 0x0C);
                                let _ = self.send_cmd(CMD_GOTO_SENSE);
                            }
                            res.cmd_handled = true;
                        }
                        EmuReply::GoSleep => {
                            *in_active = false;
                            let _ = self.write_reg(REG_PASSIVE_TARGET, 0x0C); // re-enable auto A for WUPA
                            let _ = self.send_cmd(CMD_CLEAR_FIFO);
                            let _ = self.send_cmd(CMD_GOTO_SLEEP);
                            let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
                            res.cmd_handled = true;
                        }
                        EmuReply::None => {
                            let _ = self.send_cmd(CMD_CLEAR_FIFO);
                            let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
                        }
                    }
                }
            } else {
                // Bad frame or stray FIFO bytes -> peek first 2 bytes for diagnostics, then clear & unmask
                if fifo_len > 0 {
                    let mut peek = [0u8; 4];
                    let n = fifo_len.min(peek.len());
                    if self.fifo_read(&mut peek[..n]).is_ok() {
                        res.rx0 = peek[0];
                        res.rx1 = if n > 1 { peek[1] } else { 0 };
                    }
                }
                let _ = self.send_cmd(CMD_CLEAR_FIFO);
                let _ = self.send_cmd(CMD_UNMASK_RECEIVE_DATA);
            }
        }

        res
    }
}
