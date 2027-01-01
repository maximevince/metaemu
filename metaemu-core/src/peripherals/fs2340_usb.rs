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

// ---- Device-mode (DWC2 peripheral) register map -------------------------
// Offsets from the same base, used only when a virtual host is attached. See
// work/flash-dump/dualboot/USB_CONTROLLER.md sections 2-3.
// FIFO sizing: bookkeeping only in buffer-DMA mode, kept for the register map
// and used by the scripted-firmware test.
#[allow(dead_code)]
const GRXFSIZ: u32 = 0x024;
#[allow(dead_code)]
const GNPTXFSIZ: u32 = 0x028;
/// Device configuration (DevAddr in bits [10:4]).
#[allow(dead_code)]
const DCFG: u32 = 0x800;
const DCTL: u32 = 0x804;
/// DCTL.SftDiscon (bit 1): 1 = soft-disconnect (D+ pull-up off), 0 = connected.
const DCTL_SFT_DISCON: u32 = 1 << 1;
const DSTS: u32 = 0x808;
const DIEPMSK: u32 = 0x810;
const DOEPMSK: u32 = 0x814;
const DAINT: u32 = 0x818;
const DAINTMSK: u32 = 0x81C;
/// First IN/OUT endpoint control register; per-endpoint banks are 0x20 apart.
const DIEPCTL0: u32 = 0x900;
const DOEPCTL0: u32 = 0xB00;
const EP_STRIDE: u32 = 0x20;
/// Offsets inside an endpoint bank.
const EP_INT: u32 = 0x08;
const EP_TSIZ: u32 = 0x10;
const EP_DMA: u32 = 0x14;
const DEV_ENDPOINTS: u32 = 16;

/// GINTSTS device-mode bits.
#[allow(dead_code)]
const USB_SUSP: u32 = 0x800;
const USB_RESET: u32 = 0x1000;
const ENUM_DONE: u32 = 0x2000;
const NPTX_FEMP: u32 = 0x8000;
const IEPINT: u32 = 0x4_0000;
const OEPINT: u32 = 0x8_0000;

/// Endpoint control bits.
const EP_ENABLE: u32 = 1 << 31;
/// Endpoint interrupt bits: bit0 transfer complete, bit3 SETUP received (OUT).
const XFER_COMPL: u32 = 1 << 0;
const SETUP_DONE: u32 = 1 << 3;
/// DxEPTSIZ transfer-size field [18:0].
const XFER_SIZE_MASK: u32 = 0x7_ffff;

/// EP0 SETUP prime written by the loader (`FUN_code_b012d48c`): SUPCnt=1,
/// PktCnt=1, XferSize=8. Used by the scripted-firmware test.
#[allow(dead_code)]
const EP0_SETUP_PRIME: u32 = 0x2008_0008;

/// The loader's core-init (GUSBCFG force-device, GAHBCFG DMAEn + global IRQ
/// unmask, initial GINTMSK) was not isolated in the RE (USB_CONTROLLER.md
/// section 3a / EMU_DEVICE_MODE_PLAN.md note). When a virtual host is attached
/// we default the core to device + buffer-DMA with these interrupts unmasked
/// so bring-up proceeds without observing those writes.
const DEV_DEFAULT_MASK: u32 = USB_RESET | ENUM_DONE | IEPINT | OEPINT | NPTX_FEMP;

/// DSTS enumerated speed = full speed (EnumSpd in bits [2:1]).
const DSTS_FULL_SPEED: u32 = 1 << 1;

/// True for a DIEPINTn / DOEPINTn register offset (write-1-clear).
fn is_ep_int(offset: u32) -> bool {
    let in_ep = (DIEPCTL0..DIEPCTL0 + EP_STRIDE * DEV_ENDPOINTS).contains(&offset);
    let out_ep = (DOEPCTL0..DOEPCTL0 + EP_STRIDE * DEV_ENDPOINTS).contains(&offset);
    (in_ep || out_ep) && offset & 0x1f == EP_INT
}

/// A standard control request the virtual host issues during enumeration.
#[derive(Clone)]
struct Control {
    setup: [u8; 8],
    /// How to record the IN data once read.
    kind: ControlKind,
}

#[derive(Clone, Copy, PartialEq)]
enum ControlKind {
    DeviceDescriptor,
    ProductString,
    /// A DFU UPLOAD block; its bytes are appended to `dfu_data` in order.
    DfuBlock,
}

/// Enumeration phase of the virtual host.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Phase {
    Reset,
    WaitReset,
    EnumDone,
    NextControl,
    Setup,
    AwaitIn,
    StatusOut,
    Done,
}

/// A minimal virtual USB host that drives a bus reset and a short sequence of
/// control transfers against the device-mode engine, enough to read the
/// device descriptor and the product string. Pure state: the register work is
/// done by the engine methods on [`Fs2340Usb`].
struct VirtualHost {
    phase: Phase,
    pending: std::collections::VecDeque<Control>,
    current: Option<Control>,
    built_string: bool,
    device_desc: Vec<u8>,
    product: Option<String>,
    /// Concatenated payload of the DFU UPLOAD blocks, in order.
    dfu_data: Vec<u8>,
    ticks: u32,
    trace: bool,
    /// When set, hold off the bus reset until the guest soft-connects (the real
    /// loader path). Left false for the scripted-firmware tests, which expect
    /// the reset on the first poll.
    await_connect: bool,
    /// The guest has soft-disconnected at least once (armed the connect edge).
    connect_armed: bool,
    /// The guest has soft-connected (DCTL.SftDiscon cleared after being set).
    connected: bool,
}

impl VirtualHost {
    fn new(trace: bool) -> Self {
        let mut pending = std::collections::VecDeque::new();
        // GET_DESCRIPTOR(DEVICE), 18 bytes (the product-string request is built
        // once the device descriptor reveals the iProduct index).
        pending.push_back(Control {
            setup: [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00],
            kind: ControlKind::DeviceDescriptor,
        });
        Self {
            phase: Phase::Reset,
            pending,
            current: None,
            built_string: false,
            device_desc: Vec::new(),
            product: None,
            dfu_data: Vec::new(),
            ticks: 0,
            trace,
            await_connect: false,
            connect_armed: false,
            connected: false,
        }
    }

    fn vid_pid(&self) -> Option<(u16, u16)> {
        let d = &self.device_desc;
        (d.len() >= 12).then(|| {
            (u16::from_le_bytes([d[8], d[9]]), u16::from_le_bytes([d[10], d[11]]))
        })
    }
}

/// Device-mode state attached alongside the host model. Present only when a
/// virtual host is requested; host mode (`device`) is untouched.
struct Dwc2Device {
    host: VirtualHost,
    /// Bytes the guest queued on each IN endpoint, waiting to be read.
    ep_in: Vec<Vec<u8>>,
    /// The guest completed an IN transfer on this endpoint since last read.
    ep_in_done: Vec<bool>,
    trace: bool,
}

impl Dwc2Device {
    fn new(trace: bool) -> Self {
        Self {
            host: VirtualHost::new(trace),
            ep_in: vec![Vec::new(); DEV_ENDPOINTS as usize],
            ep_in_done: vec![false; DEV_ENDPOINTS as usize],
            trace,
        }
    }
}

pub struct Fs2340Usb {
    irq: Arc<Mutex<SystemIrqController>>,
    regs: Vec<u32>,
    device: Option<MscDevice>,
    frame: u64,
    /// Device-mode engine + virtual host (None = host mode, the default).
    dev: Option<Dwc2Device>,
}

impl Fs2340Usb {
    pub const BASE: u32 = 0x0202_0000;
    pub const SIZE: u32 = 0x1000;

    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        let mut usb =
            Self { irq, regs: vec![0; Self::SIZE as usize / 4], device: None, frame: 0, dev: None };
        *usb.reg(GHWCFG2) = HWCFG2;
        *usb.reg(GHWCFG3) = HWCFG3;
        usb
    }

    /// The plugged device, for the machine after a reset.
    pub(crate) fn unplug(&mut self) -> Option<MscDevice> {
        self.device.take()
    }

    /// Attach a virtual USB host that enumerates the firmware running in
    /// device mode. This forces the modeled core into device + buffer-DMA
    /// mode (see [`DEV_DEFAULT_MASK`]) and starts enumeration from the next
    /// bus poll. Host mode (USB-stick playback) is disabled while attached.
    pub fn attach_device_host(&mut self) {
        let trace = crate::env_flag!("METAEMU_TRACE_USBDEV");
        self.dev = Some(Dwc2Device::new(trace));
        // Default the core so bring-up proceeds without the unobserved
        // core-init writes: global IRQ on (GAHBCFG), device IRQs unmasked.
        *self.reg(GAHBCFG) |= GLOBAL_IRQ;
        *self.reg(GINTMSK) |= DEV_DEFAULT_MASK;
        if trace {
            eprintln!("[USBDEV] device-mode virtual host attached");
        }
    }

    /// Hold the virtual host's bus reset until the guest soft-connects (clears
    /// DCTL.SftDiscon after setting it). Used on the real-loader boot path so
    /// enumeration starts only once the secondary loader's USB stack is up; the
    /// scripted-firmware tests leave this off and reset on the first poll.
    pub fn wait_for_device_connect(&mut self) {
        if let Some(d) = self.dev.as_mut() {
            d.host.await_connect = true;
        }
    }

    /// True once the virtual host has read a device descriptor.
    pub fn device_descriptor(&self) -> Option<&[u8]> {
        self.dev.as_ref().map(|d| d.host.device_desc.as_slice()).filter(|d| !d.is_empty())
    }

    /// Vendor/product id read during enumeration.
    pub fn enumerated_vid_pid(&self) -> Option<(u16, u16)> {
        self.dev.as_ref().and_then(|d| d.host.vid_pid())
    }

    /// Product string read during enumeration.
    pub fn enumerated_product(&self) -> Option<&str> {
        self.dev.as_ref().and_then(|d| d.host.product.as_deref())
    }

    /// True once enumeration reached its final state.
    pub fn enumeration_done(&self) -> bool {
        self.dev.as_ref().map(|d| d.host.phase == Phase::Done).unwrap_or(false)
    }

    /// After enumeration, have the virtual host issue `blocks` DFU UPLOAD
    /// control reads (`bmRequestType 0xA1`, `bRequest 2 = UPLOAD`), each of
    /// `transfer_size` bytes, block numbers 0.. . The returned bytes are
    /// concatenated into [`Self::dfu_uploaded`].
    pub fn queue_dfu_upload(&mut self, blocks: u16, transfer_size: u16) {
        if let Some(d) = self.dev.as_mut() {
            let [lo, hi] = transfer_size.to_le_bytes();
            for block in 0..blocks {
                let [bl, bh] = block.to_le_bytes();
                // DFU UPLOAD: class, interface recipient, device-to-host.
                d.host.pending.push_back(Control {
                    setup: [0xA1, 2, bl, bh, 0, 0, lo, hi],
                    kind: ControlKind::DfuBlock,
                });
            }
            // More work to do: leave the final state for the new transfers.
            if d.host.phase == Phase::Done {
                d.host.phase = Phase::NextControl;
            }
        }
    }

    /// Bytes gathered by the queued DFU UPLOAD transfers.
    pub fn dfu_uploaded(&self) -> &[u8] {
        self.dev.as_ref().map(|d| d.host.dfu_data.as_slice()).unwrap_or(&[])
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

    // ---- Device mode ----------------------------------------------------

    /// CPU address of a device DMA buffer. The guest programs a bus address;
    /// map it the same way host-mode channels do (identity for RAM at
    /// `0x3xxx_xxxx`).
    fn dma_buf(target: u32) -> u32 {
        RAM_BASE | target & 0x0fff_ffff
    }

    fn ep_reg(ctl0: u32, ep: u32, field: u32) -> u32 {
        ctl0 + EP_STRIDE * ep + field
    }

    /// Recompute DAINT, the GINTSTS endpoint-interrupt summary bits, and the
    /// interrupt line from the per-endpoint interrupt and mask registers.
    fn dev_update_irq(&mut self) {
        let mut daint = 0u32;
        for n in 0..DEV_ENDPOINTS {
            if *self.reg(Self::ep_reg(DIEPCTL0, n, EP_INT)) & *self.reg(DIEPMSK) != 0 {
                daint |= 1 << n;
            }
            if *self.reg(Self::ep_reg(DOEPCTL0, n, EP_INT)) & *self.reg(DOEPMSK) != 0 {
                daint |= 1 << (n + 16);
            }
        }
        *self.reg(DAINT) = daint;
        let gated = daint & *self.reg(DAINTMSK);
        let mut sts = *self.reg(GINTSTS) & !(IEPINT | OEPINT | HOST_MODE);
        if gated & 0xffff != 0 {
            sts |= IEPINT;
        }
        if gated & 0xffff_0000 != 0 {
            sts |= OEPINT;
        }
        *self.reg(GINTSTS) = sts;
        let mask = *self.reg(GINTMSK) | DEV_DEFAULT_MASK;
        let active = sts & mask != 0 && *self.reg(GAHBCFG) & GLOBAL_IRQ != 0;
        self.irq.lock().unwrap().set_level(IRQ_LINE, active);
    }

    fn dev_read(&mut self, offset: u32) -> u32 {
        let value = *self.reg(offset);
        match offset {
            // Flush self-clears; GRSTCTL AHB idle always set. CurMod = 0 (device).
            GRSTCTL => value & !RESET_BITS | AHB_IDLE,
            _ => value,
        }
    }

    fn dev_write(&mut self, offset: u32, value: u32) {
        if self.dev.as_ref().map(|d| d.trace).unwrap_or(false) {
            eprintln!("[USBDEV] guest write off={offset:#06x} val={value:#010x}");
        }
        // DCTL soft-connect tracking. A DWC2 device stack signals "ready to be
        // enumerated" by first soft-disconnecting (DCTL.SftDiscon, bit 1, set)
        // while it programs the core, then clearing it (bit 1 = 0) to turn on
        // the D+ pull-up. The secondary loader does exactly this during its USB
        // bring-up (DCTL=2, ..., DCTL=0). The virtual host waits for that
        // connect edge before driving bus reset (see `dev_host_step`).
        if offset == DCTL {
            if let Some(d) = self.dev.as_mut() {
                if value & DCTL_SFT_DISCON != 0 {
                    d.host.connect_armed = true;
                } else if d.host.connect_armed {
                    d.host.connected = true;
                }
            }
        }
        match offset {
            // IEPINT/OEPINT are read-only summaries of DAINT; only the other
            // bits (USBRst, EnumDone, ...) are write-1-clear.
            GINTSTS => *self.reg(GINTSTS) &= !(value & !(IEPINT | OEPINT)),
            GHWCFG2 | GHWCFG3 | DAINT => {}
            o if is_ep_int(o) => *self.reg(o) &= !value,
            _ => *self.reg(offset) = value,
        }
        self.dev_update_irq();
    }

    /// True while endpoint `ep`'s OUT control register is primed to receive.
    fn out_primed(&mut self, ep: u32) -> bool {
        *self.reg(Self::ep_reg(DOEPCTL0, ep, 0)) & EP_ENABLE != 0
    }

    /// Collect anything the guest queued on the IN endpoints and mark the
    /// OUT primes. Called once per poll before the host advances.
    fn dev_reap(&mut self, memory: &mut Memory) {
        for n in 0..DEV_ENDPOINTS {
            let ctl = Self::ep_reg(DIEPCTL0, n, 0);
            if *self.reg(ctl) & EP_ENABLE == 0 {
                continue;
            }
            let size = (*self.reg(Self::ep_reg(DIEPCTL0, n, EP_TSIZ)) & XFER_SIZE_MASK) as usize;
            let buf = Self::dma_buf(*self.reg(Self::ep_reg(DIEPCTL0, n, EP_DMA)));
            let bytes = match size {
                0 => Vec::new(),
                _ => memory.get_slice(buf, size).map(|s| s.to_vec()).unwrap_or_default(),
            };
            // The transfer completes: clear enable, flag complete.
            *self.reg(ctl) &= !EP_ENABLE;
            *self.reg(Self::ep_reg(DIEPCTL0, n, EP_INT)) |= XFER_COMPL;
            if let Some(d) = self.dev.as_mut() {
                if d.trace {
                    eprintln!("[USBDEV] guest IN ep{} {} bytes", n, bytes.len());
                }
                d.ep_in[n as usize] = bytes;
                d.ep_in_done[n as usize] = true;
            }
        }
    }

    /// Deliver an 8-byte SETUP packet to EP0-OUT (the guest must have primed
    /// it). Mirrors a host SETUP token arriving at the device.
    fn dev_deliver_setup(&mut self, setup: [u8; 8], memory: &mut Memory) {
        let buf = Self::dma_buf(*self.reg(Self::ep_reg(DOEPCTL0, 0, EP_DMA)));
        if let Ok(s) = memory.get_slice_mut(buf, 8) {
            s.copy_from_slice(&setup);
        }
        *self.reg(Self::ep_reg(DOEPCTL0, 0, 0)) &= !EP_ENABLE;
        *self.reg(Self::ep_reg(DOEPCTL0, 0, EP_INT)) |= SETUP_DONE | XFER_COMPL;
    }

    /// Deliver a zero-length OUT to EP0 (the status stage of an IN control
    /// transfer).
    fn dev_deliver_status_out(&mut self) {
        *self.reg(Self::ep_reg(DOEPCTL0, 0, 0)) &= !EP_ENABLE;
        *self.reg(Self::ep_reg(DOEPCTL0, 0, EP_INT)) |= XFER_COMPL;
    }

    /// Advance the virtual host by at most one step, letting the guest run
    /// between polls. Returns with the interrupt state recomputed by the
    /// caller.
    fn dev_host_step(&mut self, memory: &mut Memory) {
        let Some(phase) = self.dev.as_ref().map(|d| d.host.phase) else { return };
        let trace = self.dev.as_ref().map(|d| d.trace).unwrap_or(false);
        match phase {
            Phase::Reset => {
                // Real-loader path: wait for the guest to soft-connect (finish
                // its DWC2 device bring-up) before driving the bus reset, so the
                // reset lands when the loader's ISR can answer it by priming
                // EP0-OUT. Without this gate the host would reset during the
                // primary loader (before any device code runs) and give up.
                if self.dev.as_ref().map(|d| d.host.await_connect && !d.host.connected).unwrap_or(false) {
                    return;
                }
                *self.reg(GINTSTS) |= USB_RESET;
                if trace {
                    eprintln!("[USBDEV] bus reset");
                }
                self.dev_mut().host.phase = Phase::WaitReset;
            }
            Phase::WaitReset => {
                // Wait for the guest's reset bring-up to prime EP0-OUT.
                if self.out_primed(0) {
                    *self.reg(GINTSTS) |= ENUM_DONE;
                    *self.reg(DSTS) = DSTS_FULL_SPEED;
                    if trace {
                        eprintln!("[USBDEV] enumeration done (full speed)");
                    }
                    self.dev_mut().host.phase = Phase::EnumDone;
                } else {
                    self.dev_tick_timeout("no EP0-OUT prime after bus reset");
                }
            }
            Phase::EnumDone | Phase::NextControl => {
                let next = self.dev_mut().host.pending.pop_front();
                match next {
                    Some(c) => {
                        self.dev_mut().host.current = Some(c);
                        self.dev_mut().host.ticks = 0;
                        self.dev_mut().host.phase = Phase::Setup;
                    }
                    None => self.dev_mut().host.phase = Phase::Done,
                }
            }
            Phase::Setup => {
                if self.out_primed(0) {
                    let setup = self.dev.as_ref().unwrap().host.current.as_ref().unwrap().setup;
                    if trace {
                        eprintln!("[USBDEV] SETUP {:02x?}", setup);
                    }
                    self.dev_mut().ep_in_done[0] = false;
                    self.dev_deliver_setup(setup, memory);
                    self.dev_mut().host.phase = Phase::AwaitIn;
                } else {
                    self.dev_tick_timeout("no EP0-OUT prime before SETUP");
                }
            }
            Phase::AwaitIn => {
                if self.dev.as_ref().unwrap().ep_in_done[0] {
                    let data = std::mem::take(&mut self.dev_mut().ep_in[0]);
                    self.dev_record(data);
                    self.dev_mut().host.phase = Phase::StatusOut;
                } else {
                    self.dev_tick_timeout("no IN data after SETUP");
                }
            }
            Phase::StatusOut => {
                if self.out_primed(0) {
                    self.dev_deliver_status_out();
                    self.dev_mut().host.phase = Phase::NextControl;
                } else {
                    self.dev_tick_timeout("no EP0-OUT prime for status");
                }
            }
            Phase::Done => {}
        }
    }

    fn dev_mut(&mut self) -> &mut Dwc2Device {
        self.dev.as_mut().unwrap()
    }

    /// A phase waited too long for the guest: log once per spell and give up
    /// so a stalled firmware does not spin the host forever.
    fn dev_tick_timeout(&mut self, why: &str) {
        let d = self.dev_mut();
        d.host.ticks += 1;
        if d.host.ticks == 2000 {
            if d.trace {
                eprintln!("[USBDEV] giving up: {why}");
            }
            d.host.phase = Phase::Done;
        }
    }

    /// Store the IN data the host just read according to the current request.
    fn dev_record(&mut self, data: Vec<u8>) {
        let d = self.dev_mut();
        let Some(cur) = d.host.current.clone() else { return };
        match cur.kind {
            ControlKind::DeviceDescriptor => {
                d.host.device_desc = data;
                // Build the product-string request from iProduct (byte 15).
                if !d.host.built_string {
                    d.host.built_string = true;
                    if let Some(&iproduct) = d.host.device_desc.get(15).filter(|i| **i != 0) {
                        d.host.pending.push_back(Control {
                            setup: [0x80, 0x06, iproduct, 0x03, 0x09, 0x04, 0xff, 0x00],
                            kind: ControlKind::ProductString,
                        });
                    }
                }
            }
            ControlKind::ProductString => {
                // String descriptor: [len, 0x03, UTF-16LE...].
                if data.len() >= 2 && data[1] == 0x03 {
                    let units: Vec<u16> = data[2..]
                        .chunks_exact(2)
                        .map(|c| u16::from_le_bytes([c[0], c[1]]))
                        .collect();
                    d.host.product = Some(String::from_utf16_lossy(&units));
                }
            }
            ControlKind::DfuBlock => d.host.dfu_data.extend_from_slice(&data),
        }
    }

    fn dev_poll(&mut self, memory: &mut Memory) {
        self.dev_reap(memory);
        self.dev_host_step(memory);
        self.dev_update_irq();
    }
}

impl Peripheral for Fs2340Usb {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address & (Self::SIZE - 1) & !3;
        if self.dev.is_some() {
            return Ok(self.dev_read(offset));
        }
        let value = *self.reg(offset);
        Ok(match offset {
            GRSTCTL => value & !RESET_BITS | AHB_IDLE,
            GINTSTS => value | HOST_MODE,
            _ => value,
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let offset = address & (Self::SIZE - 1) & !3;
        if self.dev.is_some() {
            self.dev_write(offset, value);
            return Ok(());
        }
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
        if self.dev.is_some() {
            self.dev_poll(memory);
        } else if self.device.is_some() {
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

    // ---- Device-mode enumeration ---------------------------------------
    //
    // A scripted stand-in for the DFU loader's device-mode firmware
    // (USB_CONTROLLER.md section 3): it answers the USB-reset and the EP0
    // SETUP/IN/status flow the virtual host drives, so the engine + host can
    // be exercised without booting the firmware. Mirrors `usb_ci.rs`'s
    // `async_setup_then_in_transfers_descriptor`, but for the DWC2 device side.

    const DEV_RAM: u32 = 0x3200_0000;
    const DEV_RAM_SIZE: u32 = 0x4000;
    /// Bus addresses the firmware programs into the DMA pointers; the engine
    /// maps them back to CPU RAM the same way host-mode channels do. The IN
    /// buffer is large enough for a 4096-byte DFU transfer block.
    const SETUP_BUS: u32 = 0x0200_0000;
    const IN_BUS: u32 = 0x0200_1000;

    fn bus_to_cpu(bus: u32) -> u32 {
        RAM_BASE | bus & 0x0fff_ffff
    }

    /// The loader's VID/PID and product (DFU_ANALYSIS.md section 2).
    fn device_descriptor() -> [u8; 18] {
        [
            18, 1, // bLength, DEVICE
            0x00, 0x02, // bcdUSB 0x0200
            0, 0, 0, // class/subclass/protocol
            64, // bMaxPacketSize0
            0xa4, 0x10, // idVendor 0x10a4
            0x52, 0xc2, // idProduct 0xc252
            0x01, 0x01, // bcdDevice
            1, 2, 3, // iManufacturer, iProduct, iSerialNumber
            1,  // bNumConfigurations
        ]
    }

    fn product_string() -> Vec<u8> {
        let text = "Test DFU device";
        let mut d = vec![(2 + text.len() * 2) as u8, 0x03];
        for u in text.encode_utf16() {
            d.extend_from_slice(&u.to_le_bytes());
        }
        d
    }

    fn rd(usb: &mut Fs2340Usb, off: u32) -> u32 {
        usb.read32(BASE + off).unwrap()
    }
    fn wr(usb: &mut Fs2340Usb, off: u32, v: u32) {
        usb.write32(BASE + off, v).unwrap();
    }

    /// Prime EP0-OUT for the next SETUP (`FUN_code_b012d48c`).
    fn prime_ep0_out(usb: &mut Fs2340Usb) {
        wr(usb, 0xB10, EP0_SETUP_PRIME); // DOEPTSIZ0
        wr(usb, 0xB14, SETUP_BUS); // DOEPDMA0
        wr(usb, 0xB00, 0x8400_0000); // DOEPCTL0 EPENA|CNAK
    }

    /// Queue `data` on EP0-IN (`FUN_code_b012ced8`).
    fn queue_ep0_in(usb: &mut Fs2340Usb, memory: &mut Memory, data: &[u8]) {
        memory.get_slice_mut(bus_to_cpu(IN_BUS), data.len()).unwrap().copy_from_slice(data);
        wr(usb, 0x914, IN_BUS); // DIEPDMA0
        wr(usb, 0x910, (1 << 19) | 0x2000_0000 | data.len() as u32); // DIEPTSIZ0
        wr(usb, 0x900, 0x8400_0000); // DIEPCTL0 EPENA|CNAK
    }

    /// One pass of the scripted firmware: service whatever the controller is
    /// signalling.
    fn scripted_firmware(usb: &mut Fs2340Usb, memory: &mut Memory, flash: &[u8]) {
        let sts = rd(usb, GINTSTS);
        // USB reset: re-init the device side and prime EP0-OUT.
        if sts & USB_RESET != 0 {
            wr(usb, DAINTMSK, 0xFFFF_FFFF);
            wr(usb, DOEPMSK, 0xB);
            wr(usb, DIEPMSK, 0x3);
            let dcfg = rd(usb, DCFG) & 0xFFFF_F80F;
            wr(usb, DCFG, dcfg);
            wr(usb, GRXFSIZ, 0x200);
            wr(usb, GNPTXFSIZ, 0x0100_0200);
            prime_ep0_out(usb);
            wr(usb, GINTSTS, USB_RESET);
        }
        // SETUP received on EP0-OUT: dispatch the control request.
        if rd(usb, 0xB08) & SETUP_DONE != 0 {
            let setup = memory.get_slice(bus_to_cpu(SETUP_BUS), 8).unwrap().to_vec();
            let want = u16::from_le_bytes([setup[6], setup[7]]) as usize;
            if setup[0] == 0x80 && setup[1] == 0x06 {
                // GET_DESCRIPTOR: high byte = type.
                let data: Vec<u8> = match setup[3] {
                    1 => device_descriptor().to_vec(),
                    3 => product_string(),
                    _ => Vec::new(),
                };
                let n = data.len().min(want);
                queue_ep0_in(usb, memory, &data[..n]);
            } else if setup[0] == 0xA1 && setup[1] == 2 {
                // DFU UPLOAD: serve flash[block*0x1000 ..][..want] (the loader's
                // FUN_code_b0125638 reads the app window sequentially).
                let block = u16::from_le_bytes([setup[2], setup[3]]) as usize;
                let off = block * 0x1000;
                let end = (off + want).min(flash.len());
                let data = flash.get(off..end).unwrap_or(&[]);
                queue_ep0_in(usb, memory, data);
            }
            // Re-prime EP0-OUT for the status-stage OUT.
            prime_ep0_out(usb);
            wr(usb, 0xB08, SETUP_DONE | XFER_COMPL); // clear DOEPINT0
        } else if rd(usb, 0xB08) & XFER_COMPL != 0 {
            // Status OUT complete: prime EP0-OUT for the next SETUP.
            prime_ep0_out(usb);
            wr(usb, 0xB08, XFER_COMPL);
        }
        if rd(usb, 0x908) & XFER_COMPL != 0 {
            wr(usb, 0x908, XFER_COMPL); // clear DIEPINT0 (IN data sent)
        }
    }

    fn dev_usb() -> (Fs2340Usb, Memory) {
        let mut memory = Memory::with_audio_path(crate::audio::AudioPath::Off);
        memory.add_region(MemRegion::ram(DEV_RAM, DEV_RAM_SIZE, "ram".into()));
        let mut usb = usb();
        usb.attach_device_host();
        (usb, memory)
    }

    /// Run the scripted firmware against the virtual host until it settles
    /// (`limit` polls); returns the number of polls it took.
    fn run(usb: &mut Fs2340Usb, memory: &mut Memory, flash: &[u8], limit: u32) -> u32 {
        for i in 0..limit {
            usb.bus_poll(memory);
            scripted_firmware(usb, memory, flash);
            if usb.enumeration_done() {
                return i;
            }
        }
        limit
    }

    /// The virtual host enumerates a scripted device and reads the device
    /// descriptor (VID/PID) and the product string end to end.
    #[test]
    fn device_mode_enumerates_dfu_descriptor() {
        let (mut usb, mut memory) = dev_usb();
        run(&mut usb, &mut memory, &[], 200);
        assert!(usb.enumeration_done(), "enumeration must reach its final state");
        let desc = usb.device_descriptor().expect("device descriptor read");
        assert_eq!(desc[0], 18, "bLength");
        assert_eq!(desc[1], 1, "bDescriptorType = DEVICE");
        assert_eq!(u16::from_le_bytes([desc[2], desc[3]]), 0x0200, "bcdUSB");
        assert_eq!(usb.enumerated_vid_pid(), Some((0x10a4, 0xc252)), "VID/PID");
        assert_eq!(usb.enumerated_product(), Some("Test DFU device"), "iProduct string");
    }

    /// The USB-reset interrupt reaches the interrupt line (GINTSTS & mask,
    /// with the defaulted global-IRQ enable), so a real firmware ISR runs.
    #[test]
    fn device_mode_reset_raises_the_interrupt() {
        let (mut usb, mut memory) = dev_usb();
        usb.bus_poll(&mut memory); // Phase::Reset raises USBRst
        assert_ne!(rd(&mut usb, GINTSTS) & USB_RESET, 0, "USBRst must be set");
        let irq = usb.irq.lock().unwrap().is_asserted(IRQ_LINE);
        assert!(irq, "the USB interrupt line must be asserted");
    }

    /// DFU UPLOAD data path: after enumeration the host reads two 4096-byte
    /// blocks through the EP0 IN path and recovers them byte-for-byte. This
    /// exercises the same multi-packet buffer-DMA path a real
    /// `dfu-util -U` would drive against `FUN_code_b0125638`.
    #[test]
    fn device_mode_dfu_upload_reads_flash_window() {
        let (mut usb, mut memory) = dev_usb();
        // Synthetic two-block "flash window" with a non-trivial pattern.
        let flash: Vec<u8> = (0..0x2000u32).map(|i| (i.wrapping_mul(7) >> 3) as u8).collect();
        run(&mut usb, &mut memory, &[], 200);
        assert!(usb.enumeration_done(), "enumerate before uploading");

        usb.queue_dfu_upload(2, 0x1000);
        for _ in 0..200 {
            usb.bus_poll(&mut memory);
            scripted_firmware(&mut usb, &mut memory, &flash);
            if usb.enumeration_done() {
                break;
            }
        }
        assert!(usb.enumeration_done(), "uploads must finish");
        assert_eq!(usb.dfu_uploaded(), flash.as_slice(), "UPLOAD must return the window verbatim");
    }
}
