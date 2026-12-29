//! FS2340 ADC startup interface observed in the Kenwood application.

use super::Peripheral;
use std::any::Any;

const BASE: u32 = 0x0201_7300;
const CONTROL: usize = 0;
const STATUS: usize = 0x38 / 4;
const START: u32 = 1 << 2;
const READY: u32 = 1 << 1;

#[derive(Default)]
pub(crate) struct Fs2340Adc {
    registers: [u32; 16],
}

impl Fs2340Adc {
    fn index(&self, address: u32) -> Result<usize, String> {
        let offset = address.wrapping_sub(BASE);
        if offset < self.size() && offset % 4 == 0 {
            Ok((offset / 4) as usize)
        } else {
            Err(format!("invalid FS2340 ADC address {address:#010x}"))
        }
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
            // Complete that conversion synchronously at the sample reset value.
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversion_ready_follows_start() {
        let mut adc = Fs2340Adc::default();
        let status_address = BASE + 4 * STATUS as u32;
        assert_eq!(adc.read32(status_address).unwrap(), 0);
        adc.write32(BASE, START).unwrap();
        assert_eq!(adc.read32(status_address).unwrap(), READY);
        adc.write32(BASE, 0).unwrap();
        assert_eq!(adc.read32(status_address).unwrap(), 0);
    }
}
