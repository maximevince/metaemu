//! FS2340 serial controller bring-up based on the firmware's MMIO accesses.

use super::fs2340_panel::{Fs2340Panel, PANEL_DATA, PANEL_SELECT};
use super::{Peripheral, SystemIrqController};
use std::any::Any;
use std::ops::Range;
use std::sync::atomic::{AtomicU16, Ordering};
use std::sync::{Arc, Mutex};

const IRQ_MASK: usize = 0x14 / 4;
const START: usize = 0x18 / 4;
const TX: usize = 0x24 / 4;
const RX_WORD: usize = 0x28 / 4;
const RX_BYTE: usize = 0x2c / 4;
const STATUS: usize = 0x30 / 4;
const ACK: usize = 0x38 / 4;
const TRANSFER_COMPLETE: u32 = 0x601;

pub(crate) struct FlashWindow {
    pub(crate) base: usize,
    pub(crate) bytes: Vec<u8>,
}

const ADDRESS_SPACE: usize = 0x0100_0000;
const SECTOR_SIZE: usize = 4096;
const PAGE_SIZE: usize = 256;

/// The boot loader area is not part of an update. The application needs one word
/// of it: the overlay loader (b20009b8) takes the flash address of the block
/// index ("enco") from offset 8. Supply it when the area is blank.
fn write_boot_header(flash: &mut [u8], update: &Range<usize>) {
    // The index follows the 128-byte image name.
    let index = update.start + 0x80;
    if flash[..16].iter().all(|&b| b == 0xff) && flash.get(index..index + 4) == Some(b"enco") {
        flash[8..12].copy_from_slice(&(index as u32).to_le_bytes());
    }
}

enum FlashRead {
    OpenBus,
    Status,
    Data(usize),
}

pub(crate) struct Fs2340Serial {
    base: u32,
    irq_line: u32,
    irq: Arc<Mutex<SystemIrqController>>,
    registers: [u32; 0x3c / 4],
    tx: Vec<u8>,
    flash: Vec<u8>,
    supplied: Range<usize>,
    /// Erase and program operations so far.
    pub(crate) flash_writes: u64,
    write_enabled: bool,
    /// Ignore erase/program commands (simulates a write-protected flash chip).
    flash_readonly: bool,
    program_address: Option<usize>,
    flash_read: FlashRead,
    pub(crate) transfer_count: u64,
    pub(crate) panel: Option<Fs2340Panel>,
    panel_gpio: Option<Arc<AtomicU16>>,
}

impl Fs2340Serial {
    pub(crate) fn new(
        base: u32,
        irq_line: u32,
        irq: Arc<Mutex<SystemIrqController>>,
        flash: Option<FlashWindow>,
    ) -> Self {
        let mut contents = vec![0xff; ADDRESS_SPACE];
        let supplied = flash.map_or(0..0, |window| {
            let range = window.base..window.base + window.bytes.len();
            contents[range.clone()].copy_from_slice(&window.bytes);
            range
        });
        write_boot_header(&mut contents, &supplied);
        Self {
            base,
            irq_line,
            irq,
            registers: [0; 0x3c / 4],
            tx: Vec::new(),
            flash: contents,
            supplied,
            flash_writes: 0,
            write_enabled: false,
            flash_readonly: false,
            program_address: None,
            flash_read: FlashRead::OpenBus,
            transfer_count: 0,
            panel: None,
            panel_gpio: None,
        }
    }

    pub(crate) fn flash(&self) -> &[u8] {
        &self.flash
    }

    pub(crate) fn set_flash_readonly(&mut self, readonly: bool) {
        self.flash_readonly = readonly;
    }

    /// Replace the whole contents. Returns whether the range supplied at the
    /// start (the firmware update) stayed the same.
    pub(crate) fn replace_flash(&mut self, bytes: &[u8]) -> anyhow::Result<bool> {
        anyhow::ensure!(
            bytes.len() == ADDRESS_SPACE,
            "a flash state file must hold {ADDRESS_SPACE} bytes, not {}",
            bytes.len()
        );
        let same = self.flash[self.supplied.clone()] == bytes[self.supplied.clone()];
        self.flash.copy_from_slice(bytes);
        write_boot_header(&mut self.flash, &self.supplied);
        Ok(same)
    }

    /// Take over the flash chip of the machine that is being reset.
    pub(crate) fn move_flash(&mut self, old: &mut Self) {
        std::mem::swap(&mut self.flash, &mut old.flash);
        self.flash_writes = old.flash_writes;
        self.flash_readonly = old.flash_readonly;
    }

    pub(crate) fn attach_panel(&mut self, gpio: Arc<AtomicU16>) {
        self.panel = Some(Fs2340Panel::default());
        self.panel_gpio = Some(gpio);
    }

    fn panel_selected(&self) -> bool {
        self.panel_gpio.as_ref().is_some_and(|gpio| {
            gpio.load(Ordering::Relaxed) & PANEL_SELECT == 0
                && self.registers[0x1c / 4] & (1 << 20) != 0
        })
    }

    fn start_transfer(&mut self, length: usize) {
        if self.panel_selected() {
            let tx = std::mem::take(&mut self.tx);
            if !tx.is_empty() {
                self.transmit_dma(&tx);
            }
        } else if self.tx.is_empty() {
            if let FlashRead::Data(address) = self.flash_read {
                if super::trace_mmio() {
                    let mapped =
                        self.supplied.start <= address && address + length <= self.supplied.end;
                    eprintln!("[FS2340 flash] read {address:#08x} bytes={length} mapped={mapped}");
                }
            }
        } else {
            let tx = std::mem::take(&mut self.tx);
            if self.program_address.is_some() {
                self.write_program_data(&tx);
            } else {
                self.flash_read = self.flash_command(&tx);
            }
        }
        self.transfer_count += 1;
        self.registers[STATUS] |= TRANSFER_COMPLETE;
        self.update_irq();
    }

    fn flash_command(&mut self, command: &[u8]) -> FlashRead {
        match command {
            [0x05] => FlashRead::Status,
            [0x06] => {
                self.write_enabled = true;
                FlashRead::OpenBus
            }
            [0x04] => {
                self.write_enabled = false;
                FlashRead::OpenBus
            }
            [opcode @ (0x03 | 0x0b | 0x02 | 0x20), high, mid, low, rest @ ..] => {
                let address = u32::from_be_bytes([0, *high, *mid, *low]) as usize;
                match opcode {
                    0x03 | 0x0b => return FlashRead::Data(address),
                    0x02 if self.write_enabled => {
                        if !self.flash_readonly {
                            self.program_address = Some(address);
                            if !rest.is_empty() {
                                self.write_program_data(rest);
                            }
                        }
                    }
                    0x20 if self.write_enabled => {
                        if !self.flash_readonly {
                            let sector = address & !(SECTOR_SIZE - 1);
                            self.flash[sector..sector + SECTOR_SIZE].fill(0xff);
                            self.flash_writes += 1;
                        }
                        self.write_enabled = false;
                    }
                    _ => {}
                }
                FlashRead::OpenBus
            }
            _ => FlashRead::OpenBus,
        }
    }

    pub(crate) fn transmit_dma(&mut self, data: &[u8]) {
        if self.panel_selected() {
            let gpio = self.panel_gpio.as_ref().unwrap().load(Ordering::Relaxed);
            if let Some(panel) = &mut self.panel {
                panel.transfer(gpio & PANEL_DATA != 0, data);
            }
        } else {
            self.write_program_data(data);
        }
    }

    fn write_program_data(&mut self, data: &[u8]) {
        if let Some(address) = self.program_address.take() {
            let page = address & !(PAGE_SIZE - 1);
            for (offset, &value) in data.iter().enumerate() {
                self.flash[page | ((address + offset) & (PAGE_SIZE - 1))] &= value;
            }
            self.flash_writes += 1;
            self.write_enabled = false;
        }
    }

    fn read_flash_byte(&mut self) -> u8 {
        match &mut self.flash_read {
            FlashRead::OpenBus => 0xff,
            FlashRead::Status => u8::from(self.write_enabled) << 1,
            FlashRead::Data(address) => {
                let byte = self.flash[*address];
                *address = (*address + 1) & (ADDRESS_SPACE - 1);
                byte
            }
        }
    }

    fn index(&self, address: u32) -> Result<usize, String> {
        let offset = address.wrapping_sub(self.base);
        if offset < self.size() && offset % 4 == 0 {
            Ok((offset / 4) as usize)
        } else {
            Err(format!("invalid FS2340 serial address {address:#010x}"))
        }
    }

    fn update_irq(&self) {
        let active = self.registers[STATUS] & self.registers[IRQ_MASK] != 0;
        self.irq.lock().unwrap().set_level(self.irq_line, active);
    }
}

impl Peripheral for Fs2340Serial {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let index = self.index(address)?;
        let val = match index {
            RX_BYTE => u32::from(self.read_flash_byte()),
            RX_WORD => u32::from_le_bytes(std::array::from_fn(|_| self.read_flash_byte())),
            _ => self.registers[index],
        };
        if std::env::var_os("METAEMU_TRACE_SERIAL").is_some() {
            static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
            let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if n < 200000 && ((self.registers[0x1c/4] & (1<<20)) != 0 || (address & 0xff) == 0x1c) { eprintln!("SER R {:03x} -> {:08x}", address & 0xff, val); }
        }
        Ok(val)
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let index = self.index(address)?;
        if std::env::var_os("METAEMU_TRACE_SERIAL").is_some() {
            static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
            let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if n < 200000 && ((self.registers[0x1c/4] & (1<<20)) != 0 || (address & 0xff) == 0x1c) { eprintln!("SER W {:03x} <- {:08x}", address & 0xff, value); }
        }
        match index {
            ACK => {
                self.registers[STATUS] &= !value;
                self.update_irq();
            }
            IRQ_MASK => {
                self.registers[IRQ_MASK] = value;
                self.update_irq();
            }
            TX => self.tx.push(value as u8),
            START => self.start_transfer((value >> 16) as usize),
            _ => self.registers[index] = value,
        }
        Ok(())
    }

    fn name(&self) -> &str {
        "fs2340-serial"
    }
    fn base_addr(&self) -> u32 {
        self.base
    }
    fn size(&self) -> u32 {
        4 * self.registers.len() as u32
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_read_and_page_program_preserve_nor_bit_behavior() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let mut serial = Fs2340Serial::new(
            0x0201_6500,
            92,
            irq,
            Some(FlashWindow {
                base: 0x3d0000,
                bytes: vec![0xf7, 0x7f],
            }),
        );
        let send = |serial: &mut Fs2340Serial, bytes: &[u8]| {
            for &byte in bytes {
                serial.write32(serial.base + 0x24, u32::from(byte)).unwrap();
            }
            serial
                .write32(serial.base + 0x18, (bytes.len() as u32) << 16)
                .unwrap();
        };
        let rx = serial.base + 0x28;
        send(&mut serial, &[0x0b, 0x3d, 0, 0, 0]);
        assert_eq!(serial.read32(rx).unwrap(), 0xffff_7ff7);

        send(&mut serial, &[0x02, 0x3d, 0, 0, 0]);
        send(&mut serial, &[0x03, 0x3d, 0, 0]);
        assert_eq!(serial.read32(rx).unwrap(), 0xffff_7ff7);

        send(&mut serial, &[0x06]);
        send(&mut serial, &[0x02, 0x3d, 0, 0]);
        serial.write_program_data(&[0x0f, 0xf0]);
        send(&mut serial, &[0x03, 0x3d, 0, 0]);
        assert_eq!(serial.read32(rx).unwrap(), 0xffff_7007);

        send(&mut serial, &[0x06]);
        send(&mut serial, &[0x20, 0x3d, 0, 0]);
        send(&mut serial, &[0x03, 0x3d, 0, 0]);
        assert_eq!(serial.read32(rx).unwrap(), u32::MAX);
    }

    #[test]
    fn flash_can_be_replaced_and_writes_are_counted() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let firmware = FlashWindow { base: 0x1000, bytes: vec![1, 2] };
        let mut serial = Fs2340Serial::new(0x0201_6500, 92, irq, Some(firmware));
        let mut state = serial.flash().to_vec();
        state[0x3d0000] = 0x12;
        assert!(serial.replace_flash(&state).unwrap());
        assert_eq!(serial.flash()[0x3d0000], 0x12);
        state[0x1000] = 0;
        assert!(!serial.replace_flash(&state).unwrap());
        assert!(serial.replace_flash(&state[1..]).is_err());

        assert_eq!(serial.flash_writes, 0);
        // Without the write enable command nothing is erased.
        serial.flash_command(&[0x20, 0x3d, 0, 0]);
        assert_eq!(serial.flash_writes, 0);
        serial.flash_command(&[0x06]);
        serial.flash_command(&[0x20, 0x3d, 0, 0]);
        assert_eq!((serial.flash_writes, serial.flash()[0x3d0000]), (1, 0xff));
    }
    #[test]
    fn supplies_the_block_index_address() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let mut bytes = vec![0; 0x90];
        bytes[0x80..0x84].copy_from_slice(b"enco");
        let mut serial = Fs2340Serial::new(0x0201_6500, 92, irq, Some(FlashWindow { base: 0x12000, bytes }));
        assert_eq!(serial.flash()[8..12], 0x12080u32.to_le_bytes());
        // A saved flash without the word gets it, a dump keeps its own header.
        let mut state = serial.flash().to_vec();
        state[..16].fill(0xff);
        serial.replace_flash(&state).unwrap();
        assert_eq!(serial.flash()[8..12], 0x12080u32.to_le_bytes());
        state[..16].fill(0x55);
        serial.replace_flash(&state).unwrap();
        assert_eq!(serial.flash()[..16], [0x55; 16]);
    }
}
