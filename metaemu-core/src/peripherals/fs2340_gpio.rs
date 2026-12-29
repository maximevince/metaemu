//! FS2340 GPIO bank with pin interrupts.
//!
//! Banks are 0x20 bytes apart from 0x02013050. This models bank 2 at
//! 0x02013090, whose pin 8 carries the WLAN card interrupt (SDIO DAT1). The
//! register roles come from the firmware's pin-interrupt routines at
//! 0x809146e8, 0x809144dc and 0x8091491c.

use super::{Peripheral, SystemIrqController};
use std::any::Any;
use std::sync::{Arc, Mutex};

const BANK2: u32 = 0x0201_3090;
/// Installed by the firmware as interrupt 62 of the group at line 64.
const IRQ_LINE: u32 = 64 + 62;
/// Bank 2 pin wired to the card's active-low interrupt output.
pub(crate) const WLAN_IRQ_PIN: u32 = 8;

const INPUT: u32 = 0x0c;
const IRQ_POLARITY: u32 = 0x10; // 1 = active high
const IRQ_TYPE: u32 = 0x14; // 0 = level
const IRQ_ENABLE: u32 = 0x18;
const IRQ_STATUS: u32 = 0x1c; // write 0 to clear

pub(crate) struct Fs2340Gpio {
    registers: [u32; 8],
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Fs2340Gpio {
    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        let mut registers = [0; 8];
        registers[INPUT as usize / 4] = 1 << WLAN_IRQ_PIN; // pulled up
        Self { registers, irq }
    }

    /// Drive an input pin from the outside.
    pub(crate) fn set_input(&mut self, pin: u32, high: bool) {
        let before = self.reg(INPUT);
        let after = before & !(1 << pin) | u32::from(high) << pin;
        if before != after {
            self.registers[INPUT as usize / 4] = after;
            let active = !(after ^ self.reg(IRQ_POLARITY));
            // Edge pins latch once when they become active.
            self.registers[IRQ_STATUS as usize / 4] |= (before ^ after) & active & 0xffff;
            self.update_irq();
        }
    }

    fn reg(&self, offset: u32) -> u32 {
        self.registers[offset as usize / 4]
    }

    fn update_irq(&mut self) {
        // Level pins stay pending for as long as the input is active.
        let active = !(self.reg(INPUT) ^ self.reg(IRQ_POLARITY)) & !self.reg(IRQ_TYPE) & 0xffff;
        self.registers[IRQ_STATUS as usize / 4] |= active;
        let pending = self.reg(IRQ_STATUS) & self.reg(IRQ_ENABLE) != 0;
        self.irq.lock().unwrap().set_level(IRQ_LINE, pending);
    }
}

impl Peripheral for Fs2340Gpio {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address.wrapping_sub(BANK2) & 0x1c;
        Ok(if offset == INPUT { with_knob(2, self.reg(INPUT)) } else { self.reg(offset) })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = address.wrapping_sub(BANK2) & 0x1c;
        let register = &mut self.registers[offset as usize / 4];
        match offset {
            INPUT => {}
            IRQ_STATUS => *register &= value,
            // Bits 31..16 select which of bits 15..0 are written.
            IRQ_POLARITY | IRQ_TYPE | IRQ_ENABLE => {
                let mask = value >> 16;
                *register = *register & !mask | value & mask;
            }
            _ => *register = value,
        }
        self.update_irq();
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-gpio2" }
    fn base_addr(&self) -> u32 { BANK2 }
    fn size(&self) -> u32 { 0x20 }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

/// The two contacts of the tuning knob as (bank, pin). The key scanner's
/// configuration names them GPIO 0x34 and 0x36; the firmware numbers bank 0
/// pin 0 as GPIO 5. They are active low and polled, without a pin interrupt.
pub(crate) const KNOB_PINS: [(usize, u32); 2] = [(2, 15), (3, 1)];

/// `value` of a bank's input register with the knob contacts filled in.
fn with_knob(bank: usize, value: u32) -> u32 {
    let (mask, closed) = super::panel_gpio(bank);
    value & !mask | mask & !closed
}

/// Bank 3. Only the tuning knob contact is modelled.
pub(crate) struct Fs2340KnobGpio {
    registers: [u32; 8],
}

const BANK3: u32 = 0x0201_30b0;

impl Fs2340KnobGpio {
    pub(crate) fn new() -> Self { Self { registers: [0; 8] } }
}

impl Peripheral for Fs2340KnobGpio {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address.wrapping_sub(BANK3) & 0x1c;
        let value = self.registers[offset as usize / 4];
        Ok(if offset == INPUT { with_knob(3, value) } else { value })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = address.wrapping_sub(BANK3) & 0x1c;
        if offset != INPUT { self.registers[offset as usize / 4] = value; }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-gpio3" }
    fn base_addr(&self) -> u32 { BANK3 }
    fn size(&self) -> u32 { 0x20 }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn low_level_pin_interrupts_until_released_and_follows_the_enable_mask() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let mut gpio = Fs2340Gpio::new(irq);
        // The firmware's sequence for the card interrupt.
        gpio.write32(BANK2 + IRQ_ENABLE, 0x0100_0000).unwrap();
        gpio.write32(BANK2 + IRQ_TYPE, 0x0100_0000).unwrap();
        gpio.write32(BANK2 + IRQ_POLARITY, 0x0100_0000).unwrap();
        gpio.write32(BANK2 + IRQ_STATUS, 0xffff_feff).unwrap();
        assert_eq!(gpio.read32(BANK2 + IRQ_STATUS).unwrap() & 0x100, 0);

        gpio.write32(BANK2 + IRQ_ENABLE, 0x0100_0100).unwrap();
        gpio.set_input(WLAN_IRQ_PIN, false);
        gpio.write32(BANK2 + IRQ_STATUS, 0xffff_feff).unwrap();
        assert_eq!(gpio.read32(BANK2 + IRQ_STATUS).unwrap() & 0x100, 0x100);

        gpio.set_input(WLAN_IRQ_PIN, true);
        gpio.write32(BANK2 + IRQ_STATUS, 0xffff_feff).unwrap();
        assert_eq!(gpio.read32(BANK2 + IRQ_STATUS).unwrap() & 0x100, 0);
    }
}
