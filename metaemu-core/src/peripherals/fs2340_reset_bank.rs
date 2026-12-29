//! Self-clearing reset commands in FS2340 peripheral register banks.

use super::Peripheral;
use std::any::Any;

const BASE: u32 = 0x0201_4800;
const WORDS: usize = 0x94 / 4;
const PANEL_BASE: u32 = 0x0201_5200;

pub(crate) struct Fs2340ResetBank {
    base: u32,
    registers: [u32; WORDS],
}

impl Default for Fs2340ResetBank {
    fn default() -> Self {
        Self {
            base: BASE,
            registers: [0; WORDS],
        }
    }
}

impl Fs2340ResetBank {
    pub(crate) fn panel_control() -> Self {
        Self {
            base: PANEL_BASE,
            ..Self::default()
        }
    }

    fn index(&self, address: u32) -> Result<usize, String> {
        let offset = address.wrapping_sub(self.base);
        if offset < self.size() && offset % 4 == 0 {
            Ok((offset / 4) as usize)
        } else {
            Err(format!("invalid FS2340 controller address {address:#010x}"))
        }
    }
}

impl Peripheral for Fs2340ResetBank {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        Ok(self.registers[self.index(address)?])
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let index = self.index(address)?;
        // The driver polls these command bits until they clear. Complete
        // the initial register handshakes synchronously.
        let commands = match address {
            BASE => 0x7,
            0x0201_4880 => 0x1,
            PANEL_BASE => 0x8,
            _ => 0,
        };
        self.registers[index] = value & !commands;
        Ok(())
    }

    fn name(&self) -> &str {
        "fs2340-reset-bank"
    }
    fn base_addr(&self) -> u32 {
        self.base
    }
    fn size(&self) -> u32 {
        (4 * WORDS) as u32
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
    fn both_command_registers_clear_without_losing_configuration() {
        let mut bank = Fs2340ResetBank::default();
        bank.write32(BASE, 0x0200_0007).unwrap();
        bank.write32(BASE + 0x80, 0x401).unwrap();
        assert_eq!(bank.read32(BASE).unwrap(), 0x0200_0000);
        assert_eq!(bank.read32(BASE + 0x80).unwrap(), 0x400);
        bank.write32(BASE + 0x04, 3).unwrap();
        assert_eq!(bank.read32(BASE + 0x04).unwrap(), 3);

        let mut panel = Fs2340ResetBank::panel_control();
        panel.write32(PANEL_BASE, 0x28).unwrap();
        assert_eq!(panel.read32(PANEL_BASE).unwrap(), 0x20);
    }
}
