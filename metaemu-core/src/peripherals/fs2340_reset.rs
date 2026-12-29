//! Soft reset, watchdog and boot status of FS2340, at the start of the
//! powerdown controller (`0x02015000`).
//!
//! The driver is at 80915980-80915b94. The period of the watchdog follows the
//! public driver of the same block in other chips (Linux `imgpdc_wdt`):
//! 2^(n+1) cycles of a 32.768 kHz clock.

use super::{emu_strap::request_soft_reset, Peripheral};
use std::any::Any;

const SOFT_RESET: u32 = 0x00;
const WATCHDOG: u32 = 0x04;
const TICKLE_1: u32 = 0x08;
const TICKLE_2: u32 = 0x0c;
/// This register and the ones after it keep their value over a reset.
const FIRST_KEPT: usize = 0x18 / 4;
/// Why the radio restarts: the firmware sets bits here before a reset.
const BOOT_STATUS: usize = 0x3c / 4;

const WATCHDOG_ENABLE: u32 = 1 << 31;
const TICKLES: (u32, u32) = (0xabcd_1234, 0x4321_dcba);
const CLOCK_HZ: u64 = 32_768;

/// Cause of the last reset, read from TICKLE_1: the values are those of the
/// public driver. 80915b28 uses them only while bit 4 is set (inferred: a
/// reset by this block, not by power-on).
const CAUSE_VALID: u32 = 1 << 4;
const CAUSE_TIMEOUT: u32 = 1;
const CAUSE_SOFT: u32 = 3;

#[derive(Default)]
pub(crate) struct Fs2340Reset {
    regs: [u32; Self::SIZE as usize / 4],
    /// The first tickle word was written.
    half_tickled: bool,
    /// Emulated time since the watchdog was last satisfied; None = start now.
    since: Option<u64>,
    cause: u32,
}

impl Fs2340Reset {
    pub(crate) const BASE: u32 = 0x0201_5000;
    const SIZE: u32 = 0x40;

    /// The state after a reset of the machine that had `old`.
    pub(crate) fn after_reset(old: &Self) -> Self {
        let mut new = Self { cause: old.cause, ..Self::default() };
        new.regs[FIRST_KEPT..].copy_from_slice(&old.regs[FIRST_KEPT..]);
        new
    }

    pub(crate) fn boot_status(&self) -> u32 {
        self.regs[BOOT_STATUS]
    }

    fn reset(&mut self, cause: u32) {
        self.cause = CAUSE_VALID | cause;
        request_soft_reset(self.boot_status());
    }

    fn watch(&mut self, now: u64) {
        let control = self.regs[WATCHDOG as usize / 4];
        if control & WATCHDOG_ENABLE == 0 {
            return;
        }
        let period = (2_000_000u64 << (control & 0x1f)) / CLOCK_HZ;
        if now.saturating_sub(*self.since.get_or_insert(now)) >= period {
            eprintln!("[RESET] the watchdog was not served for {} ms", period / 1000);
            self.since = None;
            self.reset(CAUSE_TIMEOUT);
        }
    }
}

impl Peripheral for Fs2340Reset {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        Ok(match (address - Self::BASE) & !3 {
            TICKLE_1 => self.cause,
            offset => self.regs[offset as usize / 4],
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        match (address - Self::BASE) & !3 {
            SOFT_RESET => if value & 1 != 0 { self.reset(CAUSE_SOFT) },
            TICKLE_1 => self.half_tickled = value == TICKLES.0,
            TICKLE_2 => {
                if self.half_tickled && value == TICKLES.1 {
                    self.since = None;
                }
                self.half_tickled = false;
            }
            offset => {
                if offset == WATCHDOG {
                    self.since = None;
                }
                self.regs[offset as usize / 4] = value;
            }
        }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-reset" }
    fn base_addr(&self) -> u32 { Self::BASE }
    fn size(&self) -> u32 { Self::SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
    fn is_bus_master(&self) -> bool { true }
    fn bus_poll(&mut self, memory: &mut crate::memory::Memory) {
        self.watch(memory.now_us);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::peripherals::take_soft_reset;

    // One test: the reset request is global.
    #[test]
    fn resets_on_command_and_when_the_watchdog_starves() {
        let mut block = Fs2340Reset::default();
        let base = Fs2340Reset::BASE;
        take_soft_reset();
        assert_eq!(block.read32(base + TICKLE_1).unwrap(), 0);
        block.write32(base + 0x3c, 0x40).unwrap();
        block.write32(base + WATCHDOG, 0x8000_000f).unwrap();
        block.watch(1_000);
        block.watch(2_000_999);
        assert_eq!(take_soft_reset(), None);
        // Both words, in this order, satisfy it.
        block.write32(base + TICKLE_1, TICKLES.0).unwrap();
        block.write32(base + TICKLE_2, TICKLES.1).unwrap();
        block.watch(2_001_000);
        block.write32(base + TICKLE_2, TICKLES.1).unwrap();
        block.watch(4_000_999);
        assert_eq!(take_soft_reset(), None);
        block.watch(4_001_000);
        assert_eq!(take_soft_reset(), Some(0x40));
        assert_eq!(block.read32(base + TICKLE_1).unwrap(), 0x11);

        block.write32(base, 1).unwrap();
        assert_eq!(take_soft_reset(), Some(0x40));
        let mut block = Fs2340Reset::after_reset(&block);
        assert_eq!(block.read32(base + 0x3c).unwrap(), 0x40);
        assert_eq!(block.read32(base + WATCHDOG).unwrap(), 0);
        assert_eq!(block.read32(base + TICKLE_1).unwrap(), 0x13);
    }
}
