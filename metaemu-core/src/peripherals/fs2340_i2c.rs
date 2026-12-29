//! I2C master of FS2340 at `0x02013200`, with the amplifier on its bus.
//!
//! The register use follows the driver at b21ad668-b21ae658. The layout is that
//! of the public Linux driver i2c-img-scb. Transfers complete at once: the time
//! on the bus is not modelled.

use super::{Peripheral, SystemIrqController};
use std::any::Any;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const STATUS: u32 = 0x00;
const READ_ADDRESS: u32 = 0x08;
const READ_COUNT: u32 = 0x0c;
const WRITE_ADDRESS: u32 = 0x10;
const READ_DATA: u32 = 0x14;
const FIFO_STATUS: u32 = 0x1c;
const IRQ_STATUS: u32 = 0x40;
const IRQ_CLEAR: u32 = 0x44;
const IRQ_MASK: u32 = 0x48;
const CONTROL: u32 = 0x4c;
const WRITE_COUNT: u32 = 0x7c;
const WRITE_ADVANCE: u32 = 0x80;
const READ_ADVANCE: u32 = 0x94;
const WRITE_DATA: u32 = 0x18;

/// STATUS: both lines are high, so the bus is free.
const LINES_HIGH: u32 = 1 | 1 << 2;
const READ_FIFO_EMPTY: u32 = 1 << 1;
const WRITE_FIFO_EMPTY: u32 = 1 << 3;
/// CONTROL: hold the bus after the current transfer, for a repeated start.
const HALT: u32 = 1 << 9;
const IRQ_ADDRESS_NACK: u32 = 1 << 5;
const IRQ_HALTED: u32 = 1 << 17;
const IRQ_STOP: u32 = 1 << 19;
/// Firmware interrupt 29.
const IRQ_LINE: u32 = 93;

/// 7-bit address of the only device the firmware uses. The registers it sets at
/// boot fit an ST STA33x/STA35x class D amplifier (inferred): configuration from
/// 0, mute at 6, volume at 7, coefficient access at 0x16.
const AMPLIFIER: u32 = 0x1c;

/// The amplifier as a plain register file: its sound settings have no effect.
struct Amplifier {
    regs: [u8; 256],
    index: u8,
}

impl Amplifier {
    fn write(&mut self, bytes: impl IntoIterator<Item = u8>) {
        let mut bytes = bytes.into_iter();
        let Some(index) = bytes.next() else { return };
        self.index = index;
        for byte in bytes {
            self.regs[self.index as usize] = byte;
            self.index = self.index.wrapping_add(1);
        }
    }

    fn read(&mut self) -> u8 {
        let value = self.regs[self.index as usize];
        self.index = self.index.wrapping_add(1);
        value
    }
}

pub(crate) struct Fs2340I2c {
    irq: Arc<Mutex<SystemIrqController>>,
    regs: [u32; Self::SIZE as usize / 4],
    /// Byte written to WRITE_DATA that the next advance puts in the FIFO. The
    /// driver writes the advance register twice for each byte.
    staged: Option<u8>,
    written: Vec<u8>,
    received: VecDeque<u8>,
    writing: bool,
    /// The bus is held; a stop follows once HALT is cleared.
    halted: bool,
    amplifier: Amplifier,
}

impl Fs2340I2c {
    pub(crate) const BASE: u32 = 0x0201_3200;
    const SIZE: u32 = 0x98;

    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        Self {
            irq, regs: [0; Self::SIZE as usize / 4], staged: None, written: Vec::new(),
            received: VecDeque::new(), writing: false, halted: false,
            amplifier: Amplifier { regs: [0; 256], index: 0 },
        }
    }

    fn reg(&mut self, offset: u32) -> &mut u32 {
        &mut self.regs[offset as usize / 4]
    }

    fn raise(&mut self, bits: u32) {
        *self.reg(IRQ_STATUS) |= bits;
        self.update_irq();
    }

    fn update_irq(&mut self) {
        let active = *self.reg(IRQ_STATUS) & *self.reg(IRQ_MASK) != 0;
        self.irq.lock().unwrap().set_level(IRQ_LINE, active);
    }

    /// End a transfer with a stop, or hold the bus if the driver asked for it.
    fn finish(&mut self, status: u32) {
        self.halted = *self.reg(CONTROL) & HALT != 0;
        self.raise(status | if self.halted { IRQ_HALTED } else { IRQ_STOP });
    }

    fn advance_write(&mut self) {
        if !self.writing {
            return;
        }
        if *self.reg(WRITE_ADDRESS) != AMPLIFIER {
            self.writing = false;
            self.written.clear();
            self.finish(IRQ_ADDRESS_NACK);
        } else if self.written.len() >= *self.reg(WRITE_COUNT) as usize {
            self.writing = false;
            let bytes = std::mem::take(&mut self.written);
            self.amplifier.write(bytes);
            self.finish(0);
        }
    }

    fn start_read(&mut self) {
        self.halted = false;
        if *self.reg(READ_ADDRESS) != AMPLIFIER {
            return self.finish(IRQ_ADDRESS_NACK);
        }
        for _ in 0..*self.reg(READ_COUNT) & 0xffff {
            let byte = self.amplifier.read();
            self.received.push_back(byte);
        }
        // The driver clears HALT only after it has set the count.
        self.raise(IRQ_STOP);
    }
}

impl Peripheral for Fs2340I2c {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = (address - Self::BASE) & !3;
        Ok(match offset {
            STATUS => LINES_HIGH,
            READ_DATA => self.received.front().copied().unwrap_or(0) as u32,
            FIFO_STATUS => {
                let mut value = 0;
                if self.received.is_empty() { value |= READ_FIFO_EMPTY; }
                if self.written.is_empty() { value |= WRITE_FIFO_EMPTY; }
                value
            }
            _ => *self.reg(offset),
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = (address - Self::BASE) & !3;
        match offset {
            IRQ_STATUS | STATUS => {}
            IRQ_CLEAR => {
                *self.reg(IRQ_STATUS) &= !value;
                self.update_irq();
            }
            IRQ_MASK => {
                *self.reg(IRQ_MASK) = value;
                self.update_irq();
            }
            WRITE_DATA => self.staged = Some(value as u8),
            WRITE_ADVANCE => {
                // Bytes for a transfer that was not acknowledged are dropped.
                if let Some(byte) = self.staged.take().filter(|_| self.writing) {
                    self.written.push(byte);
                    self.advance_write();
                }
            }
            READ_ADVANCE => { self.received.pop_front(); }
            WRITE_COUNT => {
                *self.reg(offset) = value;
                self.writing = true;
                self.advance_write();
            }
            READ_COUNT => {
                *self.reg(offset) = value;
                self.start_read();
            }
            CONTROL => {
                *self.reg(offset) = value;
                if self.halted && value & HALT == 0 {
                    self.halted = false;
                    self.raise(IRQ_STOP);
                }
            }
            _ => *self.reg(offset) = value,
        }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-i2c" }
    fn base_addr(&self) -> u32 { Self::BASE }
    fn size(&self) -> u32 { Self::SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(i2c: &mut Fs2340I2c, offset: u32, value: u32) {
        i2c.write32(Fs2340I2c::BASE + offset, value).unwrap();
    }

    fn read(i2c: &mut Fs2340I2c, offset: u32) -> u32 {
        i2c.read32(Fs2340I2c::BASE + offset).unwrap()
    }

    fn send(i2c: &mut Fs2340I2c, address: u32, bytes: &[u8]) {
        write(i2c, IRQ_CLEAR, !0);
        write(i2c, READ_ADDRESS, address);
        write(i2c, WRITE_ADDRESS, address);
        write(i2c, WRITE_COUNT, bytes.len() as u32);
        for &byte in bytes {
            write(i2c, WRITE_DATA, byte as u32);
            write(i2c, WRITE_ADVANCE, 0);
            write(i2c, WRITE_ADVANCE, 0);
        }
    }

    #[test]
    fn transfers_end_as_the_driver_expects() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let mut i2c = Fs2340I2c::new(irq);
        assert_eq!(read(&mut i2c, STATUS) & 5, 5);

        send(&mut i2c, AMPLIFIER, &[7, 0x35]);
        assert_eq!(read(&mut i2c, IRQ_STATUS), IRQ_STOP);
        assert_eq!(read(&mut i2c, FIFO_STATUS), READ_FIFO_EMPTY | WRITE_FIFO_EMPTY);
        assert_eq!(i2c.amplifier.regs[7], 0x35);

        send(&mut i2c, 0x50, &[0]);
        assert_eq!(read(&mut i2c, IRQ_STATUS), IRQ_STOP | IRQ_ADDRESS_NACK);
        assert_eq!(read(&mut i2c, FIFO_STATUS) & WRITE_FIFO_EMPTY, WRITE_FIFO_EMPTY);

        // Register read: a write that holds the bus, then the read.
        write(&mut i2c, CONTROL, 0x17f | HALT);
        send(&mut i2c, AMPLIFIER, &[7]);
        assert_eq!(read(&mut i2c, IRQ_STATUS), IRQ_HALTED);
        write(&mut i2c, IRQ_CLEAR, IRQ_HALTED);
        write(&mut i2c, READ_COUNT, 1);
        write(&mut i2c, CONTROL, 0x17f);
        assert_eq!(read(&mut i2c, IRQ_STATUS), IRQ_STOP);
        assert_eq!(read(&mut i2c, READ_DATA), 0x35);
        write(&mut i2c, READ_ADVANCE, 0xff);
        assert_eq!(read(&mut i2c, FIFO_STATUS) & READ_FIFO_EMPTY, READ_FIFO_EMPTY);
    }
}
