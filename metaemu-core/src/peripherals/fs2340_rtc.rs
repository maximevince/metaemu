//! Real-time clock of FS2340, in the powerdown controller at `0x02015100`.
//!
//! Registers and their use follow the driver at 80915f28 and its interrupt
//! handler 8091616c. The firmware sets the date and time at a second interrupt
//! with the update bit, and afterwards reads only the seconds: `clockTask`
//! (b208a360) polls them and adds the difference to its own clock.

use super::{Peripheral, SystemIrqController};
use std::any::Any;
use std::sync::{Arc, Mutex};

const CONTROL: u32 = 0x00;
/// Second, minute, hour, day, month and year follow each other.
const SECOND: usize = 0x04 / 4;
const IRQ_STATUS: u32 = 0x34;
const IRQ_CLEAR: u32 = 0x38;
const IRQ_ENABLE: u32 = 0x3c;

/// CONTROL: the time registers take effect while this is set.
const UPDATE: u32 = 2;
const IRQ_SECOND: u32 = 1;
/// Firmware interrupt 45.
const IRQ_LINE: u32 = 109;
const SECOND_US: u64 = 1_000_000;

pub(crate) struct Fs2340Rtc {
    irq: Arc<Mutex<SystemIrqController>>,
    regs: [u32; Self::SIZE as usize / 4],
    /// Emulated time at which the current second began.
    since: Option<u64>,
}

impl Fs2340Rtc {
    pub(crate) const BASE: u32 = 0x0201_5100;
    const SIZE: u32 = 0x44;

    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        let mut regs = [0; Self::SIZE as usize / 4];
        // The date after power-on is not known; the firmware does not read it.
        regs[SECOND..SECOND + 6].copy_from_slice(&[0, 0, 0, 1, 1, 2000]);
        Self { irq, regs, since: None }
    }

    /// The clock runs on through a reset; its interrupts are off afterwards.
    pub(crate) fn keep_time(&mut self, old: &Self) {
        self.regs[SECOND..SECOND + 6].copy_from_slice(&old.regs[SECOND..SECOND + 6]);
        self.since = old.since;
    }

    fn reg(&mut self, offset: u32) -> &mut u32 {
        &mut self.regs[offset as usize / 4]
    }

    fn update_irq(&mut self) {
        let active = *self.reg(IRQ_STATUS) & *self.reg(IRQ_ENABLE) != 0;
        self.irq.lock().unwrap().set_level(IRQ_LINE, active);
    }

    fn advance(&mut self, now: u64) {
        let since = *self.since.get_or_insert(now);
        let elapsed = now.saturating_sub(since) / SECOND_US;
        if elapsed == 0 {
            return;
        }
        self.since = Some(since + elapsed * SECOND_US);
        if *self.reg(CONTROL) & UPDATE == 0 {
            for _ in 0..elapsed {
                self.tick();
            }
        }
        *self.reg(IRQ_STATUS) |= IRQ_SECOND;
        self.update_irq();
    }

    fn tick(&mut self) {
        let [second, minute, hour, day, month, year] = std::array::from_fn(|i| self.regs[SECOND + i]);
        let days = match month {
            4 | 6 | 9 | 11 => 30,
            2 if year % 4 == 0 && (year % 100 != 0 || year % 400 == 0) => 29,
            2 => 28,
            _ => 31,
        };
        // Each field that passes its last value restarts and carries over.
        let limits = [(59, 0), (59, 0), (23, 0), (days, 1), (12, 1), (u32::MAX, 0)];
        let mut fields = [second, minute, hour, day, month, year];
        for (field, (last, first)) in fields.iter_mut().zip(limits) {
            if *field < last {
                *field += 1;
                break;
            }
            *field = first;
        }
        self.regs[SECOND..SECOND + 6].copy_from_slice(&fields);
    }
}

impl Peripheral for Fs2340Rtc {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        Ok(*self.reg((address - Self::BASE) & !3))
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = (address - Self::BASE) & !3;
        match offset {
            IRQ_CLEAR => *self.reg(IRQ_STATUS) &= !value,
            _ => *self.reg(offset) = value,
        }
        if matches!(offset, IRQ_CLEAR | IRQ_ENABLE) {
            self.update_irq();
        }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-rtc" }
    fn base_addr(&self) -> u32 { Self::BASE }
    fn size(&self) -> u32 { Self::SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
    fn is_bus_master(&self) -> bool { true }
    fn bus_poll(&mut self, memory: &mut crate::memory::Memory) {
        self.advance(memory.now_us);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seconds_carry_into_the_date_and_raise_the_interrupt() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let mut rtc = Fs2340Rtc::new(irq);
        let base = Fs2340Rtc::BASE;
        rtc.advance(500);
        // As the interrupt handler does: set the time, then release it.
        rtc.write32(base, 3).unwrap();
        for (i, value) in [58, 59, 23, 28, 2, 2028].into_iter().enumerate() {
            rtc.write32(base + 4 + 4 * i as u32, value).unwrap();
        }
        rtc.advance(1_000_500);
        assert_eq!(rtc.read32(base + 4).unwrap(), 58);
        rtc.write32(base, 1).unwrap();
        rtc.write32(base + IRQ_CLEAR, IRQ_SECOND).unwrap();
        assert_eq!(rtc.read32(base + IRQ_STATUS).unwrap(), 0);

        rtc.advance(3_000_499);
        assert_eq!(rtc.read32(base + 4).unwrap(), 59);
        rtc.advance(3_000_500);
        assert_eq!(rtc.regs[SECOND..SECOND + 6], [0, 0, 0, 29, 2, 2028]);
        assert_eq!(rtc.read32(base + IRQ_STATUS).unwrap(), IRQ_SECOND);
    }
}
