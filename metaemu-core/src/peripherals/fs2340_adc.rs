//! FS2340 ADC as used by the Kenwood application.
//!
//! Register roles come from the T0 startup routine and from the T1 driver at
//! 0xb21af4c8..0xb21afcc4:
//!   0x02017314 bits 22:20 = channel, bit 16 = powered down, bit 23 = enabled
//!   0x02017338 bits 29:20 = 10-bit sample, bit 1 = startup conversion ready
//!   0x02013148 bit 0 = start a conversion; the interrupt handler writes 0
//!
//! A finished conversion raises interrupt 95. Conversions complete at once.

use super::{Peripheral, SystemIrqController};
use std::any::Any;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x0201_7300;
const CONTROL: usize = 0;
const CHANNEL: usize = 0x14 / 4;
const STATUS: usize = 0x38 / 4;
const START: u32 = 1 << 2;
const READY: u32 = 1 << 1;
const SAMPLE_SHIFT: u32 = 20;
const SAMPLE_MASK: u32 = 0x3ff << SAMPLE_SHIFT;

const TRIGGER: u32 = 0x0201_3148;
const TRIGGER_START: u32 = 1;
const IRQ_LINE: u32 = 95;

/// Reading of an input nobody drives: a key ladder with no key pressed.
const IDLE_SAMPLE: u16 = 0x3ff;

pub(crate) struct Fs2340Adc {
    registers: [u32; 16],
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Fs2340Adc {
    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        Self { registers: [0; 16], irq }
    }

    fn index(&self, address: u32) -> Result<usize, String> {
        let offset = address.wrapping_sub(BASE);
        if offset < self.size() && offset % 4 == 0 {
            Ok((offset / 4) as usize)
        } else {
            Err(format!("invalid FS2340 ADC address {address:#010x}"))
        }
    }

    /// Convert the selected channel. ADC channels 0 and 1 are the two key
    /// ladders, which the panel code numbers 1 and 2.
    fn convert(&mut self) {
        let channel = (self.registers[CHANNEL] >> 20 & 7) as usize;
        // A forced raw level (METAEMU_KEYS[_US] ch 1/2 = set_adc_key) wins over
        // the discrete panel ladder, so the loader's raw key-window check (the
        // DFU recovery combo) can be driven with exact ADC counts.
        let sample = super::adc_key(channel + 1)
            .or_else(|| super::panel_adc(channel + 1))
            .unwrap_or(IDLE_SAMPLE);
        let status = &mut self.registers[STATUS];
        *status = *status & !SAMPLE_MASK | (u32::from(sample) << SAMPLE_SHIFT) & SAMPLE_MASK;
    }
}

impl Peripheral for Fs2340Adc {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        Ok(self.registers[self.index(address)?])
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let register = self.index(address)?;
        if register == STATUS {
            return Ok(());
        }
        self.registers[register] = value;
        if register == CONTROL {
            // The T0 startup routine sets bit 2 and polls bit 1 at +0x38.
            // Complete that conversion synchronously.
            if value & START != 0 {
                self.registers[STATUS] |= READY;
            } else {
                self.registers[STATUS] &= !READY;
            }
        }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-adc" }
    fn base_addr(&self) -> u32 { BASE }
    fn size(&self) -> u32 { (self.registers.len() * 4) as u32 }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

/// Conversion trigger, which sits in the system controller block.
pub(crate) struct Fs2340AdcTrigger {
    value: u32,
    adc: Arc<Mutex<Fs2340Adc>>,
}

impl Fs2340AdcTrigger {
    pub(crate) fn new(adc: Arc<Mutex<Fs2340Adc>>) -> Self {
        Self { value: 0, adc }
    }
}

impl Peripheral for Fs2340AdcTrigger {
    fn read32(&mut self, _address: u32) -> Result<u32, String> {
        Ok(self.value)
    }

    fn write32(&mut self, _address: u32, value: u32) -> Result<(), String> {
        self.value = value;
        let mut adc = self.adc.lock().unwrap();
        let start = value & TRIGGER_START != 0;
        if start { adc.convert(); }
        adc.irq.lock().unwrap().set_level(IRQ_LINE, start);
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-adc-trigger" }
    fn base_addr(&self) -> u32 { TRIGGER }
    fn size(&self) -> u32 { 4 }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn adc() -> Arc<Mutex<Fs2340Adc>> {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        Arc::new(Mutex::new(Fs2340Adc::new(irq)))
    }

    #[test]
    fn conversion_ready_follows_start() {
        let adc = adc();
        let mut adc = adc.lock().unwrap();
        let status_address = BASE + 4 * STATUS as u32;
        assert_eq!(adc.read32(status_address).unwrap(), 0);
        adc.write32(BASE, START).unwrap();
        assert_eq!(adc.read32(status_address).unwrap(), READY);
        adc.write32(BASE, 0).unwrap();
        assert_eq!(adc.read32(status_address).unwrap(), 0);
    }

    #[test]
    fn trigger_samples_the_channel_and_interrupts_until_cleared() {
        let adc = adc();
        let irq = adc.lock().unwrap().irq.clone();
        let mut trigger = Fs2340AdcTrigger::new(adc.clone());
        // An undriven input reads full scale.
        adc.lock().unwrap().write32(BASE + 0x14, 7 << 20).unwrap();
        trigger.write32(TRIGGER, 1).unwrap();
        assert_eq!(adc.lock().unwrap().read32(BASE + 0x38).unwrap(), SAMPLE_MASK);
        assert!(irq.lock().unwrap().is_asserted(IRQ_LINE));
        trigger.write32(TRIGGER, 0).unwrap();
        assert!(!irq.lock().unwrap().is_asserted(IRQ_LINE));
    }
}
