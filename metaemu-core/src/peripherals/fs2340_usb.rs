//! USB host controller of FS2340: a Synopsys DesignWare OTG core (DWC2) at
//! `0x02020000`, with nothing plugged in.
//!
//! Identified from the driver's accesses: it forces host mode (GUSBCFG bit 29),
//! sizes the three FIFOs, sets HCFG and then flushes the FIFOs, waiting for each
//! GRSTCTL bit to clear without a timeout. Register names and bit meanings are
//! those of the public Linux dwc2 driver. The configuration registers
//! (GHWCFGn) read 0: their values on the real chip are not known.

use super::Peripheral;
use std::any::Any;

const GRSTCTL: u32 = 0x010;
const GINTSTS: u32 = 0x014;
const HPRT: u32 = 0x440;

/// GRSTCTL: core, host and frame counter reset, FIFO and token queue flush.
const RESET_BITS: u32 = 0x3f;
const AHB_IDLE: u32 = 1 << 31;
/// GINTSTS: the core is in host mode.
const HOST_MODE: u32 = 1;
/// HPRT: connect, enable and overcurrent change bits, cleared by writing 1;
/// the enable bit is also cleared by writing 1.
const HPRT_W1C: u32 = 0x2e;
const HPRT_POWER_RESET: u32 = 0x1100;

pub struct Fs2340Usb {
    regs: Vec<u32>,
}

impl Default for Fs2340Usb {
    fn default() -> Self { Self { regs: vec![0; Self::SIZE as usize / 4] } }
}

impl Fs2340Usb {
    pub const BASE: u32 = 0x0202_0000;
    pub const SIZE: u32 = 0x1000;
}

impl Peripheral for Fs2340Usb {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address & (Self::SIZE - 1) & !3;
        let value = self.regs[offset as usize / 4];
        Ok(match offset {
            GRSTCTL => value & !RESET_BITS | AHB_IDLE,
            GINTSTS => HOST_MODE,
            _ => value,
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = address & (Self::SIZE - 1) & !3;
        let reg = &mut self.regs[offset as usize / 4];
        *reg = match offset {
            // No device: no change, enable or connect bit ever gets set.
            HPRT => value & HPRT_POWER_RESET & !HPRT_W1C,
            _ => value,
        };
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-usb" }
    fn base_addr(&self) -> u32 { Self::BASE }
    fn size(&self) -> u32 { Self::SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fifo_flush_completes_and_the_port_stays_empty() {
        let mut usb = Fs2340Usb::default();
        usb.write32(Fs2340Usb::BASE + GRSTCTL, 0x10).unwrap();
        assert_eq!(usb.read32(Fs2340Usb::BASE + GRSTCTL).unwrap(), AHB_IDLE);
        usb.write32(Fs2340Usb::BASE + HPRT, 0x102f).unwrap();
        assert_eq!(usb.read32(Fs2340Usb::BASE + HPRT).unwrap(), 0x1000);
    }
}
