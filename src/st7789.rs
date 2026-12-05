//! Bare-metal ST7789V2 240x240 IPS LCD driver for Waveshare ESP32-C6-LCD-1.3.
#![allow(dead_code)]
//!
//! Hardware pinout (from ESP32C6-1.3_Schematic.pdf):
//!   - SCLK : GPIO7  (shared with Micro-SD)
//!   - MOSI : GPIO6  (shared with Micro-SD)
//!   - MISO : GPIO5  (Micro-SD only)
//!   - CS   : GPIO14
//!   - DC   : GPIO15
//!   - RST  : GPIO21
//!   - BL   : GPIO22 (controlled via LEDC PWM in main.rs)

use esp_hal::{
    Blocking,
    delay::Delay,
    gpio::Output,
    spi::{
        Mode,
        master::{Config as SpiConfig, Spi},
    },
    time::Rate,
};

use crate::font5x7::{GLYPH_H, GLYPH_W, glyph};

pub const WIDTH: u16 = 240;
pub const HEIGHT: u16 = 240;

const LCD_SPI_MHZ: u32 = 40;
const CHUNK_PIXELS: usize = 240 * 8; // 3840 bytes per SPI burst

/// Pack 8-bit RGB into RGB565.
#[inline]
pub const fn rgb565(r: u8, g: u8, b: u8) -> u16 {
    (((r as u16) & 0xF8) << 8) | (((g as u16) & 0xFC) << 3) | ((b as u16) >> 3)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Rotation {
    Deg0 = 0,
    Deg90 = 1,
    Deg180 = 2,
    Deg270 = 3,
}

impl Rotation {
    pub fn from_u8(v: u8) -> Self {
        match v % 4 {
            0 => Self::Deg0,
            1 => Self::Deg90,
            2 => Self::Deg180,
            _ => Self::Deg270,
        }
    }

    pub fn degrees(self) -> u16 {
        (self as u16) * 90
    }

    fn madctl_and_offsets(self) -> (u8, u16, u16) {
        // ST7789V2 GRAM is 240x320; 180° and 270° shift by 320 - 240 = 80.
        match self {
            Self::Deg0 => (0x00, 0, 0),
            Self::Deg90 => (0x60, 0, 0),
            Self::Deg180 => (0xC0, 0, 80),
            Self::Deg270 => (0xA0, 80, 0),
        }
    }
}

pub struct St7789<'d> {
    spi: Spi<'d, Blocking>,
    cs: Output<'d>,
    dc: Output<'d>,
    rst: Output<'d>,
    rotation: Rotation,
    x_offset: u16,
    y_offset: u16,
    buf: [u8; CHUNK_PIXELS * 2],
}

impl<'d> St7789<'d> {
    pub fn new(
        spi: Spi<'d, Blocking>,
        mut cs: Output<'d>,
        mut dc: Output<'d>,
        mut rst: Output<'d>,
    ) -> Self {
        cs.set_high();
        dc.set_high();
        rst.set_high();
        Self {
            spi,
            cs,
            dc,
            rst,
            rotation: Rotation::Deg0,
            x_offset: 0,
            y_offset: 0,
            buf: [0u8; CHUNK_PIXELS * 2],
        }
    }

    pub fn rotation(&self) -> Rotation {
        self.rotation
    }

    fn write_cmd(&mut self, cmd: u8) {
        self.dc.set_low();
        self.cs.set_low();
        let _ = self.spi.write(&[cmd]);
        self.cs.set_high();
    }

    fn write_data(&mut self, data: &[u8]) {
        if data.is_empty() {
            return;
        }
        self.dc.set_high();
        self.cs.set_low();
        let _ = self.spi.write(data);
        self.cs.set_high();
    }

    fn cmd_with_data(&mut self, cmd: u8, data: &[u8]) {
        self.write_cmd(cmd);
        self.write_data(data);
    }

    /// Hardware reset + Waveshare ST7789V2 240x240 IPS init sequence.
    pub fn init(&mut self, delay: &Delay) {
        self.cs.set_high();
        self.rst.set_high();
        delay.delay_millis(20);
        self.rst.set_low();
        delay.delay_millis(50);
        self.rst.set_high();
        delay.delay_millis(120);

        self.write_cmd(0x11); // SLPOUT
        delay.delay_millis(120);

        self.set_rotation(Rotation::Deg0);

        self.cmd_with_data(0x3A, &[0x05]); // COLMOD: 16-bit RGB565
        self.cmd_with_data(0xB0, &[0x00, 0xE8]); // RAMCTRL: little-endian 16-bit words
        self.cmd_with_data(0xB2, &[0x0C, 0x0C, 0x00, 0x33, 0x33]); // Porch
        self.cmd_with_data(0xB7, &[0x35]); // Gate control
        self.cmd_with_data(0xBB, &[0x35]); // VCOM
        self.cmd_with_data(0xC0, &[0x2C]); // LCM control
        self.cmd_with_data(0xC2, &[0x01]); // VDV/VRH enable
        self.cmd_with_data(0xC3, &[0x13]); // VRH
        self.cmd_with_data(0xC4, &[0x20]); // VDV
        self.cmd_with_data(0xC6, &[0x0F]); // 60 Hz frame rate
        self.cmd_with_data(0xD0, &[0xA4, 0xA1]); // Power control 1
        self.cmd_with_data(0xD6, &[0xA1]);
        self.cmd_with_data(
            0xE0,
            &[
                0xF0, 0x00, 0x04, 0x04, 0x04, 0x05, 0x29, 0x33, 0x3E, 0x38, 0x12, 0x12, 0x28, 0x30,
            ],
        );
        self.cmd_with_data(
            0xE1,
            &[
                0xF0, 0x07, 0x0A, 0x0D, 0x0B, 0x07, 0x28, 0x33, 0x3E, 0x36, 0x14, 0x14, 0x29, 0x32,
            ],
        );

        self.write_cmd(0x21); // INVON (required for IPS panel colors)
        self.write_cmd(0x11); // SLPOUT
        delay.delay_millis(20);
        self.write_cmd(0x29); // DISPON
        delay.delay_millis(20);
    }

    pub fn set_rotation(&mut self, rot: Rotation) {
        self.rotation = rot;
        let (madctl, xo, yo) = rot.madctl_and_offsets();
        self.x_offset = xo;
        self.y_offset = yo;
        self.cmd_with_data(0x36, &[madctl]);
    }

    /// Lightweight SPI CMD0 probe for Micro-SD card presence on shared SPI2 bus.
    /// Keeps LCD CS high, temporarily drops SPI2 to 400 kHz, and restores 40 MHz.
    pub fn probe_sd_card(&mut self, sd_cs: &mut Output<'_>) -> bool {
        self.cs.set_high();
        sd_cs.set_high();

        let slow_cfg = SpiConfig::default()
            .with_frequency(Rate::from_khz(400))
            .with_mode(Mode::_0);
        let _ = self.spi.apply_config(&slow_cfg);

        // Send >= 74 dummy clock pulses with CS high
        let mut dummy = [0xFFu8; 10];
        let _ = self.spi.transfer(&mut dummy);

        // Select SD and send CMD0 (GO_IDLE_STATE)
        sd_cs.set_low();
        let mut cmd0 = [0x40u8, 0x00, 0x00, 0x00, 0x00, 0x95];
        let _ = self.spi.transfer(&mut cmd0);

        let mut detected = false;
        for _ in 0..16 {
            let mut resp = [0xFFu8];
            let _ = self.spi.transfer(&mut resp);
            if resp[0] == 0x01 {
                detected = true;
                break;
            }
        }

        sd_cs.set_high();
        let mut trail = [0xFFu8; 2];
        let _ = self.spi.transfer(&mut trail);

        let fast_cfg = SpiConfig::default()
            .with_frequency(Rate::from_mhz(LCD_SPI_MHZ))
            .with_mode(Mode::_0);
        let _ = self.spi.apply_config(&fast_cfg);

        detected
    }

    fn set_window(&mut self, x0: u16, y0: u16, x1: u16, y1: u16) {
        let xs = x0 + self.x_offset;
        let xe = x1 + self.x_offset;
        let ys = y0 + self.y_offset;
        let ye = y1 + self.y_offset;

        self.cmd_with_data(
            0x2A,
            &[(xs >> 8) as u8, xs as u8, (xe >> 8) as u8, xe as u8],
        );
        self.cmd_with_data(
            0x2B,
            &[(ys >> 8) as u8, ys as u8, (ye >> 8) as u8, ye as u8],
        );
        self.write_cmd(0x2C); // RAMWR
    }

    /// Stream raw pre-encoded little-endian RGB565 bytes into a window.
    #[allow(dead_code)]
    pub fn blit_raw(&mut self, x: u16, y: u16, w: u16, h: u16, bytes: &[u8]) {
        if w == 0 || h == 0 || x >= WIDTH || y >= HEIGHT {
            return;
        }
        self.set_window(x, y, x + w - 1, y + h - 1);
        self.write_data(bytes);
    }

    pub fn fill_rect(&mut self, x: u16, y: u16, w: u16, h: u16, color: u16) {
        if w == 0 || h == 0 || x >= WIDTH || y >= HEIGHT {
            return;
        }
        let w = w.min(WIDTH - x);
        let h = h.min(HEIGHT - y);
        let total_pixels = (w as usize) * (h as usize);
        let [lo, hi] = color.to_le_bytes();

        let fill_count = total_pixels.min(CHUNK_PIXELS);
        for i in 0..fill_count {
            self.buf[i * 2] = lo;
            self.buf[i * 2 + 1] = hi;
        }

        self.set_window(x, y, x + w - 1, y + h - 1);
        self.dc.set_high();
        self.cs.set_low();

        let mut remaining = total_pixels;
        while remaining > 0 {
            let n = remaining.min(CHUNK_PIXELS);
            let _ = self.spi.write(&self.buf[..n * 2]);
            remaining -= n;
        }
        self.cs.set_high();
    }

    pub fn fill_screen(&mut self, color: u16) {
        self.fill_rect(0, 0, WIDTH, HEIGHT, color);
    }

    pub fn draw_rect(&mut self, x: u16, y: u16, w: u16, h: u16, thickness: u16, color: u16) {
        if w == 0 || h == 0 || thickness == 0 {
            return;
        }
        let t = thickness.min(w).min(h);
        self.fill_rect(x, y, w, t, color);
        self.fill_rect(x, y + h - t, w, t, color);
        self.fill_rect(x, y, t, h, color);
        self.fill_rect(x + w - t, y, t, h, color);
    }

    #[allow(dead_code)]
    pub fn fill_circle(&mut self, cx: i16, cy: i16, r: i16, color: u16) {
        if r <= 0 {
            return;
        }
        let r2 = (r as i32) * (r as i32);
        for dy in -r..=r {
            let py = cy + dy;
            if py < 0 || py >= HEIGHT as i16 {
                continue;
            }
            let dy2 = (dy as i32) * (dy as i32);
            // Integer half-width via simple scan
            let mut dx = r;
            while dx > 0 && (dx as i32) * (dx as i32) + dy2 > r2 {
                dx -= 1;
            }
            let x0 = (cx - dx).max(0) as u16;
            let x1 = (cx + dx).min(WIDTH as i16 - 1);
            if x1 >= x0 as i16 {
                self.fill_rect(x0, py as u16, (x1 as u16) - x0 + 1, 1, color);
            }
        }
    }

    /// Draw a single ASCII character with solid background (flicker-free updates).
    pub fn draw_char(&mut self, x: u16, y: u16, ch: u8, scale: u16, fg: u16, bg: u16) {
        let scale = scale.max(1);
        let cw = (GLYPH_W as u16 + 1) * scale;
        let ch_px = (GLYPH_H as u16) * scale;
        if x >= WIDTH || y >= HEIGHT || x + cw > WIDTH || y + ch_px > HEIGHT {
            return;
        }

        let bitmap = glyph(ch);
        let [fg_lo, fg_hi] = fg.to_le_bytes();
        let [bg_lo, bg_hi] = bg.to_le_bytes();

        let total_pixels = (cw as usize) * (ch_px as usize);
        if total_pixels <= CHUNK_PIXELS {
            let mut idx = 0usize;
            for row in 0..GLYPH_H {
                for _sy in 0..scale {
                    for col in 0..(GLYPH_W + 1) {
                        let on = col < GLYPH_W && ((bitmap[col] >> row) & 1) != 0;
                        let (lo, hi) = if on { (fg_lo, fg_hi) } else { (bg_lo, bg_hi) };
                        for _sx in 0..scale {
                            self.buf[idx] = lo;
                            self.buf[idx + 1] = hi;
                            idx += 2;
                        }
                    }
                }
            }
            self.set_window(x, y, x + cw - 1, y + ch_px - 1);
            self.dc.set_high();
            self.cs.set_low();
            let _ = self.spi.write(&self.buf[..idx]);
            self.cs.set_high();
        } else {
            // Fallback for very large scale
            self.fill_rect(x, y, cw, ch_px, bg);
            for col in 0..GLYPH_W {
                let bits = bitmap[col];
                for row in 0..GLYPH_H {
                    if ((bits >> row) & 1) != 0 {
                        self.fill_rect(
                            x + (col as u16) * scale,
                            y + (row as u16) * scale,
                            scale,
                            scale,
                            fg,
                        );
                    }
                }
            }
        }
    }

    pub fn draw_text(&mut self, mut x: u16, y: u16, text: &str, scale: u16, fg: u16, bg: u16) {
        let step = (GLYPH_W as u16 + 1) * scale.max(1);
        for b in text.bytes() {
            if x + step > WIDTH {
                break;
            }
            self.draw_char(x, y, b, scale, fg, bg);
            x += step;
        }
    }

    pub fn draw_text_centered(&mut self, y: u16, text: &str, scale: u16, fg: u16, bg: u16) {
        let step = (GLYPH_W as u16 + 1) * scale.max(1);
        let text_w = (text.len() as u16).saturating_mul(step);
        let x = WIDTH.saturating_sub(text_w) / 2;
        self.draw_text(x, y, text, scale, fg, bg);
    }

    /// Render a horizontal band of the animated demo directly into `self.buf` and blit in 8-row strips.
    pub fn render_anim_frame(&mut self, phase: u16, ball_x: i16, ball_y: i16, ball_r: i16) {
        let r2 = (ball_r as i32) * (ball_r as i32);
        let core_r2 = ((ball_r - 5).max(2) as i32) * ((ball_r - 5).max(2) as i32);

        // Render full 240x240 in 30 strips of 8 rows (3840 bytes each -> very fast at 40 MHz SPI)
        self.set_window(0, 0, WIDTH - 1, HEIGHT - 1);
        self.dc.set_high();
        self.cs.set_low();

        for strip in 0..(HEIGHT / 8) {
            let y_base = strip * 8;
            let mut idx = 0usize;
            for dy_s in 0..8u16 {
                let y = y_base + dy_s;
                let dy = (y as i32) - (ball_y as i32);
                let dy2 = dy * dy;

                // Dark background band with subtle animated rainbow waves
                let hue_row = ((y as u32 * 2 + phase as u32 * 3) % 360) as u16;
                let (rr, gg, bb) = hsv_to_rgb(hue_row, 200, 38);

                for x in 0..WIDTH {
                    let dx = (x as i32) - (ball_x as i32);
                    let d2 = dx * dx + dy2;

                    let color = if d2 <= core_r2 {
                        rgb565(255, 255, 255)
                    } else if d2 <= r2 {
                        let orb_hue = ((phase as u32 * 5 + 180) % 360) as u16;
                        let (or, og, ob) = hsv_to_rgb(orb_hue, 255, 255);
                        rgb565(or, og, ob)
                    } else if y < 24 || y >= HEIGHT - 24 {
                        // Top & bottom rainbow bars
                        let bar_hue = ((x as u32 * 3 + phase as u32 * 4) % 360) as u16;
                        let (br, bg, b_b) = hsv_to_rgb(bar_hue, 255, 220);
                        rgb565(br, bg, b_b)
                    } else if (x % 24 == 0) || (y % 24 == 0) {
                        // Subtle grid lines
                        rgb565(rr.saturating_add(28), gg.saturating_add(28), bb.saturating_add(36))
                    } else {
                        rgb565(rr, gg, bb)
                    };

                    let [lo, hi] = color.to_le_bytes();
                    self.buf[idx] = lo;
                    self.buf[idx + 1] = hi;
                    idx += 2;
                }
            }
            let _ = self.spi.write(&self.buf[..idx]);
        }
        self.cs.set_high();
    }
}

/// Fast integer HSV (h: 0..360, s: 0..255, v: 0..255) -> (r, g, b).
pub fn hsv_to_rgb(h: u16, s: u8, v: u8) -> (u8, u8, u8) {
    if s == 0 {
        return (v, v, v);
    }
    let h = h % 360;
    let region = h / 60;
    let rem = ((h % 60) as u32 * 255) / 60;

    let v32 = v as u32;
    let s32 = s as u32;
    let p = (v32 * (255 - s32)) / 255;
    let q = (v32 * (255 - (s32 * rem) / 255)) / 255;
    let t = (v32 * (255 - (s32 * (255 - rem)) / 255)) / 255;

    match region {
        0 => (v, t as u8, p as u8),
        1 => (q as u8, v, p as u8),
        2 => (p as u8, v, t as u8),
        3 => (p as u8, q as u8, v),
        4 => (t as u8, p as u8, v),
        _ => (v, p as u8, q as u8),
    }
}
