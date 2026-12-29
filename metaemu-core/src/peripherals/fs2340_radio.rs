//! FS2340 broadcast receiver: the host side of the signal conditioning
//! processor (SCP) and the modulation coprocessor (MCP).
//!
//! Register use and addresses: docs/FS2340_HARDWARE.md, "DAB and FM".
//!
//! The MCP is a programmable processor. The firmware loads its code, writes the
//! code address of a command into the mailbox and gets events back through a
//! ring in the radio memory. The instruction set is not documented, so the code
//! does not run here. In its place this model answers the commands the DAB
//! code sends as if the antenna received nothing: the scan completes and finds
//! no station. There is no sample path.
//!
//! Inferred: the order of the events of one command, and the time they take.

use super::{Peripheral, SystemIrqController};
use crate::memory::Memory;
use std::any::Any;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const MCP: u32 = 0x0200_1000;
const SCP: u32 = 0x0204_1000;
/// Where the MCP's data memory lies in the radio memory.
const MCP_MAP: u32 = 0x0204_e800;
const MCP_IRQ: u32 = 8;
const SCP_IRQ: u32 = 9;

// MCP registers (word index).
const CONTROL: usize = 0x004 / 4;
const MCP_ENABLE: usize = 0x010 / 4;
const MCP_STATUS: usize = 0x014 / 4;
const MCP_CLEAR: usize = 0x018 / 4;
const CODE_ADDRESS: usize = 0x200 / 4;
const RESET: u32 = 1 << 31;
const RUN: u32 = 1 << 30;
const CODE_READY: u32 = 1 << 31;
/// Raised for every event.
const EVENT: u32 = 1 << 29;

// MCP data items of the DAB code.
const MAILBOX: u32 = 0x1_8020;
const RING_CODE: u32 = 0x1_9004;
const RING_VALUE: u32 = 0x1_9014;
const RING_WRITE: u32 = 0x1_9024;
const RING_SIZE: u32 = 16;
/// Items from here on are 16 bits wide and have their own base.
const NARROW: u32 = 0x1_8000;
/// 32-bit view of the radio memory with the item in bits 23:0.
const ITEM_VIEW: u32 = 0x3500_0000;

// Commands: code addresses of the DAB image.
const PREPARE: u32 = 0xaa;
const FIND_NULL_SYMBOL: u32 = 0xd0;
const MEASURE_SPECTRUM: u32 = 0xd7;
/// All commands. The others only need an acknowledgement here. Any other value
/// is left alone: the FM code may use the item for something else.
const COMMANDS: [u32; 10] = [PREPARE, 0xb9, 0xc2, 0xc9, FIND_NULL_SYMBOL, MEASURE_SPECTRUM, 0xe4, 0xf7, 0x101, 0x108];

// Events.
const NULL_SYMBOL: u32 = 3;
const ACKNOWLEDGE: u32 = 4;
const PREPARED: u32 = 9;
const SPECTRUM: u32 = 10;

/// Null symbol correlation; the firmware wants more than 1000.
const NO_CORRELATION: u32 = 0;
/// From 0x2800 on the firmware sees no interferer to filter out.
const FLAT_SPECTRUM: u32 = 0x7fff;

const HANDSHAKE_US: u64 = 20;
/// One transmission frame of mode I, the longest.
const FRAME_US: u64 = 96_000;
const SPECTRUM_US: u64 = 10_000;

// SCP registers (word index); values are in bits 31:8.
const SCP_STATUS: usize = 0x008 / 4;
const SCP_ENABLE: usize = 0x00c / 4;
const SCP_CLEAR: usize = 0x010 / 4;
/// Gain control window in samples, minus one, from bit 14 on.
const GAIN_WINDOW: usize = 0x0c8 / 4;
const GAIN_MEASURED: u32 = 1 << 31;
/// Input clock of the SCP, nominal. The real one follows the tuner PLL.
const SCP_CLOCK_HZ: u64 = 9_741_000;

struct Radio {
    mcp: [u32; 0x100],
    scp: [u32; 0x100],
    map: [u32; 0x10],
    /// Events under way: due time, code, value.
    events: VecDeque<(u64, u32, u32)>,
    gain_due: Option<u64>,
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Radio {
    fn update_irq(&self) {
        let mut irq = self.irq.lock().unwrap();
        irq.set_level(MCP_IRQ, self.mcp[MCP_STATUS] & self.mcp[MCP_ENABLE] != 0);
        irq.set_level(SCP_IRQ, self.scp[SCP_STATUS] & self.scp[SCP_ENABLE] != 0);
    }

    fn write_mcp(&mut self, register: usize, value: u32) {
        match register {
            CONTROL => {
                // The driver polls bits 30:28 until they clear after a reset.
                self.mcp[CONTROL] = if value & RESET != 0 { 0 } else { value };
                if value & RUN == 0 { self.events.clear(); }
            }
            MCP_STATUS => {}
            MCP_CLEAR => self.mcp[MCP_STATUS] &= !value,
            _ => self.mcp[register] = value,
        }
        self.update_irq();
    }

    fn write_scp(&mut self, register: usize, value: u32) {
        match register {
            SCP_STATUS => {}
            SCP_CLEAR => self.scp[SCP_STATUS] &= !value,
            _ => self.scp[register] = value,
        }
        self.update_irq();
    }

    /// Address of an MCP data item.
    fn item(&self, item: u32) -> u32 {
        let index = if item < NARROW {
            item + (self.map[0x24 / 4] >> 8)
        } else {
            item - NARROW + (self.map[0x28 / 4] >> 8)
        };
        ITEM_VIEW + 4 * index
    }

    fn command(&mut self, now: u64, command: u32) {
        let last = self.events.back().map_or(now, |e| e.0.max(now));
        let mut event = |delay: u64, code: u32, value: u32| {
            self.events.push_back((last + delay, code, value));
        };
        match command {
            PREPARE => event(HANDSHAKE_US, PREPARED, 0),
            FIND_NULL_SYMBOL => {
                event(HANDSHAKE_US, ACKNOWLEDGE, 0);
                event(FRAME_US, NULL_SYMBOL, NO_CORRELATION);
            }
            MEASURE_SPECTRUM => {
                event(HANDSHAKE_US, ACKNOWLEDGE, 0);
                event(SPECTRUM_US, SPECTRUM, FLAT_SPECTRUM);
            }
            _ => event(HANDSHAKE_US, ACKNOWLEDGE, 0),
        }
    }

    fn post(&mut self, memory: &mut Memory, code: u32, value: u32) -> anyhow::Result<()> {
        let write = self.item(RING_WRITE);
        let index = memory.read32(write)? % RING_SIZE;
        memory.write32(self.item(RING_CODE + index), code)?;
        memory.write32(self.item(RING_VALUE + index), value)?;
        memory.write32(write, (index + 1) % RING_SIZE)?;
        self.mcp[MCP_STATUS] |= EVENT;
        Ok(())
    }

    fn poll(&mut self, memory: &mut Memory) -> anyhow::Result<()> {
        let now = memory.now_us;
        if self.mcp[CONTROL] & RUN != 0 {
            let mailbox = self.item(MAILBOX);
            let command = memory.read32(mailbox)?;
            if COMMANDS.contains(&command) {
                memory.write32(mailbox, 0)?;
                // A new command replaces the one in progress.
                self.events.retain(|e| e.1 == ACKNOWLEDGE);
                self.command(now, command);
            }
            while let Some(&(due, code, value)) = self.events.front() {
                if due > now { break; }
                self.events.pop_front();
                self.post(memory, code, value)?;
            }
        }
        if self.scp[SCP_ENABLE] & GAIN_MEASURED == 0 {
            self.gain_due = None;
        } else if self.gain_due.is_none_or(|due| due <= now) {
            if self.gain_due.is_some() { self.scp[SCP_STATUS] |= GAIN_MEASURED; }
            let samples = u64::from(self.scp[GAIN_WINDOW] >> 14) + 1;
            self.gain_due = Some(now + (samples * 1_000_000 / SCP_CLOCK_HZ).max(100));
        }
        memory.next_radio_us = self.events.front().map(|e| e.0).into_iter().chain(self.gain_due).min();
        self.update_irq();
        Ok(())
    }
}

/// Register window of one part of the receiver.
pub(crate) struct Fs2340RadioPort {
    base: u32,
    radio: Arc<Mutex<Radio>>,
}

impl Fs2340RadioPort {
    pub(crate) fn all(irq: Arc<Mutex<SystemIrqController>>) -> [Arc<Mutex<dyn Peripheral>>; 3] {
        let radio = Arc::new(Mutex::new(Radio {
            mcp: [0; 0x100],
            scp: [0; 0x100],
            map: [0; 0x10],
            events: VecDeque::new(),
            gain_due: None,
            irq,
        }));
        [MCP, SCP, MCP_MAP].map(|base| {
            Arc::new(Mutex::new(Self { base, radio: radio.clone() })) as Arc<Mutex<dyn Peripheral>>
        })
    }
}

impl Peripheral for Fs2340RadioPort {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let radio = self.radio.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        Ok(match (self.base, register) {
            (MCP, CODE_ADDRESS) => radio.mcp[register] | CODE_READY,
            (MCP, _) => radio.mcp[register],
            (SCP, _) => radio.scp[register],
            _ => radio.map[register],
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let mut radio = self.radio.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        match self.base {
            MCP => radio.write_mcp(register, value),
            SCP => radio.write_scp(register, value),
            _ => radio.map[register] = value,
        }
        Ok(())
    }

    fn is_bus_master(&self) -> bool { self.base == MCP }

    fn bus_poll(&mut self, memory: &mut Memory) {
        if let Err(e) = self.radio.lock().unwrap().poll(memory) {
            log::warn!("FS2340 radio: {e}");
        }
    }

    fn name(&self) -> &str {
        match self.base {
            MCP => "fs2340-radio-mcp",
            SCP => "fs2340-radio-scp",
            _ => "fs2340-radio-map",
        }
    }
    fn base_addr(&self) -> u32 { self.base }
    fn size(&self) -> u32 { if self.base == MCP_MAP { 0x40 } else { 0x400 } }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::{MemRegion, GRAM_BASE, GRAM_SIZE};

    struct Rig { memory: Memory, ports: [Arc<Mutex<dyn Peripheral>>; 3], irq: Arc<Mutex<SystemIrqController>> }

    impl Rig {
        /// A running MCP with the memory map of the DAB code.
        fn new() -> Self {
            let mut memory = Memory::new();
            memory.fs2340 = true;
            memory.add_region(MemRegion::ram(GRAM_BASE, GRAM_SIZE, "gram".into()));
            let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
            let mut rig = Self { memory, ports: Fs2340RadioPort::all(irq.clone()), irq };
            rig.write(MCP_MAP + 0x24, 0x40800);
            rig.write(MCP_MAP + 0x28, 0x480800);
            rig.write(MCP + 0x10, EVENT);
            rig.write(MCP + 0x04, RUN);
            rig
        }

        fn port(&self, address: u32) -> &Arc<Mutex<dyn Peripheral>> {
            self.ports.iter().find(|p| p.lock().unwrap().base_addr() == address & !0x3ff || address >= MCP_MAP && p.lock().unwrap().base_addr() == MCP_MAP).unwrap()
        }
        fn write(&mut self, address: u32, value: u32) { self.port(address).lock().unwrap().write32(address, value).unwrap(); }
        fn read(&mut self, address: u32) -> u32 { self.port(address).lock().unwrap().read32(address).unwrap() }
        fn poll_at(&mut self, us: u64) {
            self.memory.now_us = us;
            self.ports[0].lock().unwrap().bus_poll(&mut self.memory);
        }
        /// Word of a narrow MCP item.
        fn narrow(item: u32) -> u32 { ITEM_VIEW + 4 * (item - NARROW + 0x4808) }
        fn send(&mut self, command: u32) { self.memory.write32(Self::narrow(MAILBOX), command).unwrap(); }
        fn event(&mut self, index: u32) -> (u32, u32) {
            (self.memory.read32(Self::narrow(RING_CODE + index)).unwrap(), self.memory.read32(Self::narrow(RING_VALUE + index)).unwrap())
        }
        fn written(&mut self) -> u32 { self.memory.read32(Self::narrow(RING_WRITE)).unwrap() }
        fn line(&self, irq: u32) -> bool { self.irq.lock().unwrap().is_asserted(irq) }
    }

    #[test]
    fn code_address_reads_ready_and_reset_completes() {
        let mut rig = Rig::new();
        assert_eq!(rig.read(MCP + 0x200), CODE_READY);
        rig.write(MCP + 0x04, RESET);
        assert_eq!(rig.read(MCP + 0x04), 0);
    }

    #[test]
    fn null_symbol_search_finds_nothing_after_a_frame() {
        let mut rig = Rig::new();
        rig.send(PREPARE);
        rig.poll_at(0);
        assert_eq!((rig.memory.read32(Rig::narrow(MAILBOX)).unwrap(), rig.written()), (0, 0));
        rig.poll_at(HANDSHAKE_US);
        assert_eq!((rig.written(), rig.event(0)), (1, (PREPARED, 0)));
        assert!(rig.line(MCP_IRQ));
        rig.write(MCP + 0x18, EVENT);
        assert!(!rig.line(MCP_IRQ));

        rig.send(FIND_NULL_SYMBOL);
        rig.poll_at(100);
        rig.poll_at(200);
        assert_eq!((rig.written(), rig.event(1)), (2, (ACKNOWLEDGE, 0)));
        rig.poll_at(200 + FRAME_US);
        assert_eq!((rig.written(), rig.event(2)), (3, (NULL_SYMBOL, NO_CORRELATION)));
    }

    #[test]
    fn a_new_command_drops_the_pending_result_but_not_the_acknowledgement() {
        let mut rig = Rig::new();
        rig.send(FIND_NULL_SYMBOL);
        rig.poll_at(0);
        rig.send(0xc2);
        rig.poll_at(1);
        rig.poll_at(2 * FRAME_US);
        assert_eq!(rig.written(), 2);
        assert_eq!((rig.event(0).0, rig.event(1).0), (ACKNOWLEDGE, ACKNOWLEDGE));
    }

    #[test]
    fn a_stopped_coprocessor_ignores_the_mailbox() {
        let mut rig = Rig::new();
        rig.write(MCP + 0x04, RESET);
        rig.send(PREPARE);
        rig.poll_at(0);
        rig.poll_at(1000);
        assert_eq!(rig.written(), 0);
    }

    #[test]
    fn gain_control_interrupts_every_window_while_enabled() {
        let mut rig = Rig::new();
        rig.write(SCP + 0xc8, 4870 << 14); // half a millisecond
        rig.poll_at(0);
        rig.poll_at(1000);
        assert!(!rig.line(SCP_IRQ));
        rig.write(SCP + 0x0c, GAIN_MEASURED);
        rig.poll_at(1000);
        assert_eq!(rig.memory.next_radio_us, Some(1500));
        rig.poll_at(1499);
        assert!(!rig.line(SCP_IRQ));
        rig.poll_at(1500);
        assert!(rig.line(SCP_IRQ));
        rig.write(SCP + 0x10, GAIN_MEASURED);
        assert!(!rig.line(SCP_IRQ));
    }
}
