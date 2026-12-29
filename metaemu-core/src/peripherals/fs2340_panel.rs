//! RGB565 serial panel commands observed in the Kenwood FS2340 image.

use super::Peripheral;
use std::any::Any;
use std::sync::atomic::{AtomicU16, Ordering};
use std::sync::Arc;

pub(crate) const GPIO_BASE: u32 = 0x0201_3078;
pub(crate) const PANEL_SELECT: u16 = 1 << 5;
pub(crate) const PANEL_DATA: u16 = 1 << 1;
const WIDTH: usize = 240;
const HEIGHT: usize = 320;

pub(crate) struct Fs2340PanelGpio(pub Arc<AtomicU16>);

impl Peripheral for Fs2340PanelGpio {
    fn read32(&mut self, _: u32) -> Result<u32, String> {
        Ok(u32::from(self.0.load(Ordering::Relaxed)))
    }

    fn write32(&mut self, _: u32, value: u32) -> Result<(), String> {
        // Each high-half bit enables writing its corresponding low-half bit.
        let mask = (value >> 16) as u16;
        let old = self.0.load(Ordering::Relaxed);
        self.0
            .store((old & !mask) | (value as u16 & mask), Ordering::Relaxed);
        Ok(())
    }

    fn name(&self) -> &str {
        "fs2340-panel-gpio"
    }
    fn base_addr(&self) -> u32 {
        GPIO_BASE
    }
    fn size(&self) -> u32 {
        4
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

pub(crate) struct Fs2340Panel {
    command: u8,
    parameters: Vec<u8>,
    x: [u16; 2],
    y: [u16; 2],
    cursor: [u16; 2],
    access_mode: u8,
    pixel_high: Option<u8>,
    pixels: Vec<u16>,
    pub(crate) enabled: bool,
    pub(crate) pixel_count: usize,
}

impl Default for Fs2340Panel {
    fn default() -> Self {
        Self {
            command: 0,
            parameters: Vec::new(),
            x: [0, (WIDTH - 1) as u16],
            y: [0, (HEIGHT - 1) as u16],
            cursor: [0, 0],
            access_mode: 0,
            pixel_high: None,
            pixels: vec![0; WIDTH * HEIGHT],
            enabled: false,
            pixel_count: 0,
        }
    }
}

impl Fs2340Panel {
    pub(crate) fn transfer(&mut self, is_data: bool, bytes: &[u8]) {
        if !is_data {
            for &command in bytes {
                self.command = command;
                self.parameters.clear();
                self.pixel_high = None;
                match command {
                    0x28 => self.enabled = false,
                    0x29 => self.enabled = true,
                    0x2c => self.cursor = [self.x[0], self.y[0]],
                    _ => {}
                }
                if super::trace_mmio() {
                    eprintln!("[FS2340 panel] command {command:02x}");
                }
            }
            return;
        }

        match self.command {
            0x2a | 0x2b => {
                for &byte in bytes {
                    self.parameters.push(byte);
                    if let [a, b, c, d] = self.parameters.as_slice() {
                        let range = [u16::from_be_bytes([*a, *b]), u16::from_be_bytes([*c, *d])];
                        if self.command == 0x2a {
                            self.x = range;
                        } else {
                            self.y = range;
                        }
                        self.parameters.clear();
                    }
                }
            }
            0x36 => {
                if let Some(&mode) = bytes.first() {
                    self.access_mode = mode;
                }
            }
            0x2c | 0x3c => {
                for &byte in bytes {
                    if let Some(high) = self.pixel_high.take() {
                        self.write_pixel(u16::from_be_bytes([high, byte]));
                    } else {
                        self.pixel_high = Some(byte);
                    }
                }
            }
            _ => {}
        }
    }

    fn write_pixel(&mut self, mut rgb: u16) {
        let [mut x, mut y] = self.cursor.map(usize::from);
        if self.access_mode & 0x20 != 0 {
            std::mem::swap(&mut x, &mut y);
        }
        if x < WIDTH && y < HEIGHT {
            if self.access_mode & 0x40 != 0 {
                x = WIDTH - 1 - x;
            }
            if self.access_mode & 0x80 != 0 {
                y = HEIGHT - 1 - y;
            }
            if self.access_mode & 0x08 != 0 {
                rgb = (rgb & 0x07e0) | (rgb >> 11) | ((rgb & 0x1f) << 11);
            }
            self.pixels[y * WIDTH + x] = rgb;
            self.pixel_count += 1;
        }
        if self.cursor[0] < self.x[1] {
            self.cursor[0] += 1;
        } else {
            self.cursor[0] = self.x[0];
            self.cursor[1] = if self.cursor[1] < self.y[1] {
                self.cursor[1] + 1
            } else {
                self.y[0]
            };
        }
    }

    /// RGB888 picture as the radio shows it: the 240x320 panel is mounted a
    /// quarter turn, so this is 320x240. `None` until pixels have arrived.
    pub(crate) fn rgb(&self) -> Option<Vec<u8>> {
        if self.pixel_count == 0 {
            return None;
        }
        let mut rgb = Vec::with_capacity(WIDTH * HEIGHT * 3);
        for column in (0..WIDTH).rev() {
            for row in 0..HEIGHT {
                let pixel = self.pixels[row * WIDTH + column];
                let r = ((pixel >> 11) & 31) as u8;
                let g = ((pixel >> 5) & 63) as u8;
                let b = (pixel & 31) as u8;
                rgb.extend_from_slice(&[
                    (r << 3) | (r >> 2),
                    (g << 2) | (g >> 4),
                    (b << 3) | (b >> 2),
                ]);
            }
        }
        Some(rgb)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn address_window_and_split_rgb565_writes_reach_panel_pixels() {
        let mut panel = Fs2340Panel::default();
        panel.transfer(false, &[0x29, 0x2a]);
        panel.transfer(true, &[0, 3]);
        panel.transfer(true, &[0, 4]);
        panel.transfer(false, &[0x2b]);
        panel.transfer(true, &[0, 2, 0, 2]);
        panel.transfer(false, &[0x2c]);
        assert!(panel.enabled);
        assert!(panel.rgb().is_none());

        panel.transfer(true, &[0xf8]);
        panel.transfer(true, &[0x00, 0x07, 0xe0]);
        assert_eq!(panel.pixel_count, 2);
        // Panel row 2, columns 3 and 4: picture column 2, counted from the bottom.
        let rgb = panel.rgb().unwrap();
        let at = |x: usize, y: usize| &rgb[(y * HEIGHT + x) * 3..][..3];
        assert_eq!(at(2, WIDTH - 1 - 3), [255, 0, 0]);
        assert_eq!(at(2, WIDTH - 1 - 4), [0, 255, 0]);
    }
}
