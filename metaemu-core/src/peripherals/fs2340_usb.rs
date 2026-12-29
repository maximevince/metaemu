//! USB host controller of FS2340: a Synopsys DesignWare OTG core (DWC2) at
//! `0x02020000`, with an optional mass storage device on its port.
//!
//! Identified from the driver's accesses (b2035400-b203ab00): it forces host
//! mode (GUSBCFG bit 29), sizes the three FIFOs, sets HCFG and then flushes the
//! FIFOs, waiting for each GRSTCTL bit to clear without a timeout. Register
//! names and bit meanings are those of the public Linux dwc2 driver.
//!
//! The driver uses buffer DMA: one host channel moves one transfer between RAM
//! and an endpoint, and halts when it is complete. HCFG limits the port to full
//! speed. Transfers finish at the next poll, which is faster than a real bus.

use super::usb_host_fat32::{MscDevice, UsbResult};
use super::{Peripheral, SystemIrqController};
use crate::memory::Memory;
use std::any::Any;
use std::sync::{Arc, Mutex};

const GAHBCFG: u32 = 0x008;
const GRSTCTL: u32 = 0x010;
const GINTSTS: u32 = 0x014;
const GINTMSK: u32 = 0x018;
const GHWCFG2: u32 = 0x048;
const GHWCFG3: u32 = 0x04c;
const HFNUM: u32 = 0x408;
const HAINT: u32 = 0x414;
const HAINTMSK: u32 = 0x418;
const HPRT: u32 = 0x440;
/// Host channel registers, 0x20 apart.
const CHANNEL0: u32 = 0x500;
const HCCHAR: u32 = 0x00;
const HCINT: u32 = 0x08;
const HCINTMSK: u32 = 0x0c;
const HCTSIZ: u32 = 0x10;
const HCDMA: u32 = 0x14;

/// The number of channels on the real chip is not known. The firmware reads it
/// from GHWCFG2, as it does the size limits below, so any value works.
const CHANNELS: u32 = 8;
/// GHWCFG2: channels - 1 in bits 17:14, internal DMA in bits 4:3.
const HWCFG2: u32 = (CHANNELS - 1) << 14 | 2 << 3;
/// GHWCFG3: 19-bit transfer size (bits 3:0) and 10-bit packet count (6:4), the
/// widths of the HCTSIZ fields.
const HWCFG3: u32 = 6 << 4 | 8;

const GLOBAL_IRQ: u32 = 1;
/// GRSTCTL: core, host and frame counter reset, FIFO and token queue flush.
const RESET_BITS: u32 = 0x3f;
const AHB_IDLE: u32 = 1 << 31;

const HOST_MODE: u32 = 1;
const START_OF_FRAME: u32 = 1 << 3;
const PORT_IRQ: u32 = 1 << 24;
const CHANNEL_IRQ: u32 = 1 << 25;

const PORT_CONNECTED: u32 = 1;
const PORT_CONNECT_CHANGE: u32 = 1 << 1;
const PORT_ENABLED: u32 = 1 << 2;
const PORT_ENABLE_CHANGE: u32 = 1 << 3;
const PORT_OVERCURRENT_CHANGE: u32 = 1 << 5;
const PORT_SUSPEND: u32 = 1 << 7;
const PORT_RESET: u32 = 1 << 8;
const PORT_POWER: u32 = 1 << 12;
const PORT_FULL_SPEED: u32 = 1 << 17;
const PORT_CHANGES: u32 = PORT_CONNECT_CHANGE | PORT_ENABLE_CHANGE | PORT_OVERCURRENT_CHANGE;

const CHANNEL_ENABLE: u32 = 1 << 31;
const CHANNEL_DISABLE: u32 = 1 << 30;

const COMPLETE: u32 = 1;
const HALTED: u32 = 1 << 1;
const AHB_ERROR: u32 = 1 << 2;
const STALL: u32 = 1 << 3;
const ACK: u32 = 1 << 5;
const TRANSACTION_ERROR: u32 = 1 << 7;

const SIZE_MASK: u32 = 0x7_ffff;
const PACKETS: u32 = 1 << 19;
const PACKETS_MASK: u32 = 0x3ff << 19;
/// Data PID in HCTSIZ bits 30:29: 0 = DATA0, 2 = DATA1, 3 = SETUP.
const PID_TOGGLE: u32 = 1 << 30;
const PID_SETUP: u32 = 3 << 29;

/// RAM as the CPU sees it; bus addresses start at 0.
const RAM_BASE: u32 = 0x3000_0000;

/// Firmware interrupt 32.
const IRQ_LINE: u32 = 96;

pub struct Fs2340Usb {
    irq: Arc<Mutex<SystemIrqController>>,
    regs: Vec<u32>,
    device: Option<MscDevice>,
    frame: u64,
}

impl Fs2340Usb {
    pub const BASE: u32 = 0x0202_0000;
    pub const SIZE: u32 = 0x1000;

    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        let mut usb = Self { irq, regs: vec![0; Self::SIZE as usize / 4], device: None, frame: 0 };
        *usb.reg(GHWCFG2) = HWCFG2;
        *usb.reg(GHWCFG3) = HWCFG3;
        usb
    }

    /// The plugged device, for the machine after a reset.
    pub(crate) fn unplug(&mut self) -> Option<MscDevice> {
        self.device.take()
    }

    /// Plug in a device.
    pub fn attach(&mut self, device: MscDevice) {
        self.device = Some(device);
        if *self.reg(HPRT) & PORT_POWER != 0 {
            *self.reg(HPRT) |= PORT_CONNECTED | PORT_CONNECT_CHANGE;
        }
        self.update_irq();
    }

    fn reg(&mut self, offset: u32) -> &mut u32 {
        &mut self.regs[offset as usize / 4]
    }

    fn update_irq(&mut self) {
        let mut channels = 0;
        for n in 0..CHANNELS {
            let base = CHANNEL0 + 0x20 * n;
            if *self.reg(base + HCINT) & *self.reg(base + HCINTMSK) != 0 {
                channels |= 1 << n;
            }
        }
        *self.reg(HAINT) = channels;
        let port = *self.reg(HPRT) & PORT_CHANGES != 0;
        let channel = channels & *self.reg(HAINTMSK) != 0;
        let status = self.reg(GINTSTS);
        *status &= !(PORT_IRQ | CHANNEL_IRQ);
        *status |= HOST_MODE | if port { PORT_IRQ } else { 0 } | if channel { CHANNEL_IRQ } else { 0 };
        let active = *status & *self.reg(GINTMSK) & !HOST_MODE != 0 && *self.reg(GAHBCFG) & GLOBAL_IRQ != 0;
        self.irq.lock().unwrap().set_level(IRQ_LINE, active);
    }

    fn write_port(&mut self, value: u32) {
        let old = *self.reg(HPRT);
        let writable = PORT_SUSPEND | PORT_RESET | PORT_POWER;
        // Change bits and the enable bit are cleared by writing 1.
        let mut port = old & !writable & !(value & (PORT_CHANGES | PORT_ENABLED)) | value & writable;
        if port & PORT_POWER == 0 {
            port = 0;
        } else if self.device.is_some() {
            if old & PORT_POWER == 0 {
                port |= PORT_CONNECTED | PORT_CONNECT_CHANGE;
            }
            if port & PORT_RESET != 0 {
                port &= !PORT_ENABLED;
            } else if old & PORT_RESET != 0 {
                port |= PORT_ENABLED | PORT_ENABLE_CHANGE | PORT_FULL_SPEED;
                self.device.as_mut().unwrap().bus_reset(false);
            }
        }
        *self.reg(HPRT) = port;
    }

    fn halt_channel(&mut self, base: u32, reason: u32) {
        *self.reg(base + HCCHAR) &= !(CHANNEL_ENABLE | CHANNEL_DISABLE);
        *self.reg(base + HCINT) |= reason | HALTED;
    }

    /// Move packets of an enabled channel until its transfer ends or the
    /// device has nothing to say. Returns why the channel halts.
    fn run_channel(&mut self, base: u32, memory: &mut Memory) -> Option<u32> {
        let characteristics = *self.reg(base + HCCHAR);
        let max_packet = (characteristics & 0x7ff) as usize;
        let endpoint = (characteristics >> 11 & 0xf) as u8;
        let dir_in = characteristics & 1 << 15 != 0;
        let address = (characteristics >> 22 & 0x7f) as u8;
        let enabled = *self.reg(HPRT) & PORT_ENABLED != 0;
        if !enabled || max_packet == 0 || self.device.as_ref().map(|d| d.address) != Some(address) {
            return Some(TRANSACTION_ERROR);
        }
        loop {
            let size = *self.reg(base + HCTSIZ);
            let left = (size & SIZE_MASK) as usize;
            let length = left.min(max_packet);
            let target = *self.reg(base + HCDMA);
            let buffer = RAM_BASE | target & 0x0fff_ffff;
            let device = self.device.as_mut()?;
            let (result, moved) = if dir_in {
                let result = device.transfer(endpoint, true, &[], length);
                let moved = match &result {
                    UsbResult::Ok(data) => {
                        if !data.is_empty() {
                            match memory.get_slice_mut(buffer, data.len()) {
                                Ok(ram) => ram.copy_from_slice(data),
                                Err(_) => return Some(AHB_ERROR),
                            }
                        }
                        data.len()
                    }
                    _ => 0,
                };
                (result, moved)
            } else {
                let data = match length {
                    0 => Vec::new(),
                    _ => match memory.get_slice(buffer, length) {
                        Ok(data) => data.to_vec(),
                        Err(_) => return Some(AHB_ERROR),
                    },
                };
                let result = if size & PID_SETUP == PID_SETUP {
                    device.setup(&data)
                } else {
                    device.transfer(endpoint, false, &data, 0)
                };
                (result, length)
            };
            match result {
                // The core repeats the packet by itself.
                UsbResult::Nak => return None,
                UsbResult::Stall => return Some(STALL),
                UsbResult::Ok(_) => {}
            }
            let packets = (size & PACKETS_MASK).saturating_sub(PACKETS);
            let pid = if size & PID_SETUP == PID_SETUP { PID_TOGGLE } else { size & PID_SETUP ^ PID_TOGGLE };
            *self.reg(base + HCTSIZ) = pid | packets | (left - moved) as u32;
            *self.reg(base + HCDMA) = target.wrapping_add(moved as u32);
            if packets == 0 || left == moved || moved < max_packet {
                return Some(COMPLETE | ACK);
            }
        }
    }

    fn poll(&mut self, memory: &mut Memory) {
        let mut changed = false;
        if *self.reg(HPRT) & PORT_ENABLED != 0 {
            let frame = memory.now_us / 1000;
            if frame != self.frame {
                self.frame = frame;
                *self.reg(HFNUM) = frame as u32 & 0x3fff;
                *self.reg(GINTSTS) |= START_OF_FRAME;
                changed = true;
            }
        }
        for n in 0..CHANNELS {
            let base = CHANNEL0 + 0x20 * n;
            if *self.reg(base + HCCHAR) & CHANNEL_ENABLE != 0 {
                if let Some(reason) = self.run_channel(base, memory) {
                    self.halt_channel(base, reason);
                    changed = true;
                }
            }
        }
        if changed {
            self.update_irq();
        }
    }
}

impl Peripheral for Fs2340Usb {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address & (Self::SIZE - 1) & !3;
        let value = *self.reg(offset);
        Ok(match offset {
            GRSTCTL => value & !RESET_BITS | AHB_IDLE,
            GINTSTS => value | HOST_MODE,
            _ => value,
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = address & (Self::SIZE - 1) & !3;
        let channel = (CHANNEL0..CHANNEL0 + 0x20 * CHANNELS).contains(&offset);
        match offset {
            GHWCFG2 | GHWCFG3 | HFNUM | HAINT => {}
            GINTSTS => *self.reg(GINTSTS) &= !value,
            HPRT => self.write_port(value),
            _ if channel && offset & 0x1f == HCINT => *self.reg(offset) &= !value,
            _ if channel && offset & 0x1f == HCCHAR => {
                *self.reg(offset) = value;
                if value & CHANNEL_DISABLE != 0 {
                    self.halt_channel(offset, 0);
                }
            }
            _ => *self.reg(offset) = value,
        }
        self.update_irq();
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-usb" }
    fn base_addr(&self) -> u32 { Self::BASE }
    fn size(&self) -> u32 { Self::SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
    fn is_bus_master(&self) -> bool { true }
    fn bus_poll(&mut self, memory: &mut Memory) {
        if self.device.is_some() {
            self.poll(memory);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::MemRegion;

    const BASE: u32 = Fs2340Usb::BASE;
    const RAM: u32 = 0x3200_0000;

    fn usb() -> Fs2340Usb {
        Fs2340Usb::new(Arc::new(Mutex::new(SystemIrqController::new_fs2340())))
    }

    #[test]
    fn fifo_flush_completes_and_the_port_stays_empty() {
        let mut usb = usb();
        usb.write32(BASE + GRSTCTL, 0x10).unwrap();
        assert_eq!(usb.read32(BASE + GRSTCTL).unwrap(), AHB_IDLE);
        usb.write32(BASE + HPRT, 0x102f).unwrap();
        assert_eq!(usb.read32(BASE + HPRT).unwrap(), 0x1000);
    }

    /// Run one channel 0 transfer; returns (HCINT, bytes left).
    fn transfer(usb: &mut Fs2340Usb, memory: &mut Memory, ep: u32, dir_in: bool, pid: u32, len: u32) -> (u32, u32) {
        let packets = len.div_ceil(64).max(1);
        usb.write32(BASE + CHANNEL0 + HCINT, u32::MAX).unwrap();
        usb.write32(BASE + CHANNEL0 + HCTSIZ, pid << 29 | packets << 19 | len).unwrap();
        usb.write32(BASE + CHANNEL0 + HCDMA, RAM - RAM_BASE).unwrap();
        usb.write32(BASE + CHANNEL0, CHANNEL_ENABLE | ep << 11 | u32::from(dir_in) << 15 | 64).unwrap();
        usb.bus_poll(memory);
        let left = usb.read32(BASE + CHANNEL0 + HCTSIZ).unwrap() & SIZE_MASK;
        (usb.read32(BASE + CHANNEL0 + HCINT).unwrap(), left)
    }

    #[test]
    fn device_connects_and_answers_a_control_request() {
        let folder = std::env::temp_dir().join(format!("metaemu-fs2340-usb-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let mut memory = Memory::with_audio_path(crate::audio::AudioPath::Off);
        memory.add_region(MemRegion::ram(RAM, 0x1000, "ram".into()));
        let mut usb = usb();
        usb.attach(MscDevice::new(folder.clone()));
        usb.write32(BASE + HPRT, PORT_POWER).unwrap();
        assert_eq!(usb.read32(BASE + HPRT).unwrap(), PORT_POWER | PORT_CONNECTED | PORT_CONNECT_CHANGE);
        assert_ne!(usb.read32(BASE + GINTSTS).unwrap() & PORT_IRQ, 0);
        usb.write32(BASE + HPRT, PORT_POWER | PORT_CONNECT_CHANGE | PORT_RESET).unwrap();
        usb.write32(BASE + HPRT, PORT_POWER).unwrap();
        assert_ne!(usb.read32(BASE + HPRT).unwrap() & PORT_ENABLED, 0);

        // GET_DESCRIPTOR(device), 64 bytes wanted, 18 available.
        memory.get_slice_mut(RAM, 8).unwrap().copy_from_slice(&[0x80, 6, 0, 1, 0, 0, 64, 0]);
        assert_eq!(transfer(&mut usb, &mut memory, 0, false, 3, 8), (COMPLETE | HALTED | ACK, 0));
        assert_eq!(transfer(&mut usb, &mut memory, 0, true, 2, 64), (COMPLETE | HALTED | ACK, 64 - 18));
        assert_eq!(memory.get_slice(RAM, 2).unwrap(), [18, 1]);
        assert_eq!(transfer(&mut usb, &mut memory, 0, false, 2, 0), (COMPLETE | HALTED | ACK, 0));
        // Not configured yet: the bulk endpoint stalls.
        assert_eq!(transfer(&mut usb, &mut memory, 1, true, 0, 64).0, STALL | HALTED);
        std::fs::remove_dir_all(folder).ok();
    }
}
