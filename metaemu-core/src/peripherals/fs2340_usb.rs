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
/// Synopsys ID register: top 16 bits identify a DWC2/OTG core (0x4F54 = "OT"),
/// low 16 bits the release. A device stack (TinyUSB's `check_dwc2`) asserts this
/// before it touches any other register; the DFU loader never read it, so it
/// was previously unmodeled (read as 0). The exact release on the real FS2340
/// core is unknown (readable on hardware once we have code exec -- see the
/// mask-ROM dump TODO); 3.10a is a plausible stand-in and only the "OT" half is
/// checked.
const GSNPSID: u32 = 0x040;
const DWC2_OTG_ID: u32 = 0x4f54_310a;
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
/// Device endpoints excluding EP0, advertised in GHWCFG2 bits 13:10
/// (`num_dev_ep`). A DWC2 device stack derives its endpoint count from this
/// field: TinyUSB's interrupt dispatcher only services endpoints `0..=num_dev_ep`,
/// so it must cover the CDC notification EP (1) and data EP (2). Six device
/// endpoints (EP0 + 5) matches the controller description used by the image-B
/// TinyUSB port and leaves headroom. Host mode ignores this field (it reads the
/// channel count from bits 17:14), so advertising device endpoints is harmless
/// to the host/loader path.
const DEV_EPS_EXCL_EP0: u32 = 5;
/// GHWCFG2: channels - 1 in bits 17:14, device endpoints in bits 13:10,
/// internal DMA in bits 4:3.
const HWCFG2: u32 = (CHANNELS - 1) << 14 | DEV_EPS_EXCL_EP0 << 10 | 2 << 3;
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
    /// Payload for a host-to-device control transfer with a data stage (e.g.
    /// CDC SET_LINE_CODING). Empty for IN requests and no-data writes.
    out_data: Vec<u8>,
}

impl Control {
    fn new(setup: [u8; 8], kind: ControlKind) -> Self {
        Self { setup, kind, out_data: Vec::new() }
    }
    /// A device-to-host (IN) request has bit 7 set in bmRequestType.
    fn is_in(&self) -> bool {
        self.setup[0] & 0x80 != 0
    }
    /// wLength from the setup packet.
    fn length(&self) -> usize {
        u16::from_le_bytes([self.setup[6], self.setup[7]]) as usize
    }
}

#[derive(Clone, Copy, PartialEq)]
enum ControlKind {
    DeviceDescriptor,
    ConfigDescriptor,
    ProductString,
    /// A DFU UPLOAD block; its bytes are appended to `dfu_data` in order.
    DfuBlock,
    /// A control transfer whose result is not recorded (SET_CONFIGURATION,
    /// CDC class requests, ...).
    NoRecord,
}

/// A bulk data-stage transaction the virtual host runs after configuration, to
/// exercise the CDC-ACM data endpoints (EP2).
#[derive(Clone)]
enum BulkOp {
    /// Push `data` to the device on the OUT endpoint (host -> device).
    Out { ep: u32, data: Vec<u8> },
    /// Read up to `expect` bytes from the device on the IN endpoint.
    In { ep: u32, expect: usize },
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
    DataOut,
    StatusIn,
    BulkNext,
    BulkOutWait,
    BulkInWait,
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
    config_desc: Vec<u8>,
    product: Option<String>,
    /// Concatenated payload of the DFU UPLOAD blocks, in order.
    dfu_data: Vec<u8>,
    /// Bulk transactions queued after configuration (CDC-ACM data path).
    bulk: std::collections::VecDeque<BulkOp>,
    current_bulk: Option<BulkOp>,
    /// Bytes read back from the device on bulk IN endpoints, in order.
    bulk_in: Vec<u8>,
    /// How many bytes the current bulk IN op still wants.
    bulk_want: usize,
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
        pending.push_back(Control::new(
            [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00],
            ControlKind::DeviceDescriptor,
        ));
        Self {
            phase: Phase::Reset,
            pending,
            current: None,
            built_string: false,
            device_desc: Vec::new(),
            config_desc: Vec::new(),
            product: None,
            dfu_data: Vec::new(),
            bulk: std::collections::VecDeque::new(),
            current_bulk: None,
            bulk_in: Vec::new(),
            bulk_want: 0,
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
        *usb.reg(GSNPSID) = DWC2_OTG_ID;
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
                d.host.pending.push_back(Control::new(
                    [0xA1, 2, bl, bh, 0, 0, lo, hi],
                    ControlKind::DfuBlock,
                ));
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

    // ---- CDC-ACM rig ----------------------------------------------------
    //
    // Extends the virtual host past EP0: read the configuration descriptor,
    // SET_CONFIGURATION, bring the CDC line up, and exercise the bulk data
    // endpoints (EP2). This mirrors what a host CDC-ACM driver does so a
    // scripted device -- or image B -- can be validated end to end.

    /// Queue CDC-ACM configuration: GET_DESCRIPTOR(CONFIG), then
    /// SET_CONFIGURATION(1), CDC SET_CONTROL_LINE_STATE (DTR|RTS) and
    /// SET_LINE_CODING (115200 8N1). The follow-up controls are appended once
    /// the configuration descriptor has been read (see [`Self::dev_record`]).
    pub fn cdc_configure(&mut self) {
        if let Some(d) = self.dev.as_mut() {
            // GET_DESCRIPTOR(CONFIG): ask for up to 255 bytes in one transfer;
            // the device returns min(wTotalLength, 255).
            d.host.pending.push_back(Control::new(
                [0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0xff, 0x00],
                ControlKind::ConfigDescriptor,
            ));
            if d.host.phase == Phase::Done {
                d.host.phase = Phase::NextControl;
            }
        }
    }

    /// Queue a bulk OUT transfer (host -> device) of `data` on endpoint `ep`.
    pub fn cdc_bulk_out(&mut self, ep: u32, data: &[u8]) {
        if let Some(d) = self.dev.as_mut() {
            d.host.bulk.push_back(BulkOp::Out { ep, data: data.to_vec() });
            if d.host.phase == Phase::Done {
                d.host.phase = Phase::BulkNext;
            }
        }
    }

    /// Queue a bulk IN read (device -> host) of up to `expect` bytes on `ep`.
    pub fn cdc_bulk_in(&mut self, ep: u32, expect: usize) {
        if let Some(d) = self.dev.as_mut() {
            d.host.bulk.push_back(BulkOp::In { ep, expect });
            if d.host.phase == Phase::Done {
                d.host.phase = Phase::BulkNext;
            }
        }
    }

    /// The configuration descriptor read during enumeration.
    pub fn config_descriptor(&self) -> Option<&[u8]> {
        self.dev.as_ref().map(|d| d.host.config_desc.as_slice()).filter(|d| !d.is_empty())
    }

    /// Bytes read back from the device on the bulk IN endpoint, in order.
    pub fn cdc_received(&self) -> &[u8] {
        self.dev.as_ref().map(|d| d.host.bulk_in.as_slice()).unwrap_or(&[])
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
    ///
    /// In buffer-DMA mode the real DWC2 core writes each received SETUP to the
    /// DOEPDMA0 buffer and then **advances DOEPDMA0 by 8**, so that after the
    /// setup the register points one packet past the data just written. A DMA
    /// device stack reads the setup at `DOEPDMA0 - 8` (DWC2 Programming Guide
    /// v4.20a 9.1.2.1: "DOEPDMAn-8 provides the pointer to the last valid SETUP
    /// data"; this is exactly what TinyUSB's `dcd_dwc2` does). We reproduce that
    /// advance; without it a DMA stack reads 8 bytes below the payload and sees
    /// a zero `wLength`. The hand-rolled loader read the setup from a buffer it
    /// re-primes each time, so it is unaffected by the advanced register value.
    fn dev_deliver_setup(&mut self, setup: [u8; 8], memory: &mut Memory) {
        let dma_reg = Self::ep_reg(DOEPCTL0, 0, EP_DMA);
        let ptr = *self.reg(dma_reg);
        let buf = Self::dma_buf(ptr);
        if let Ok(s) = memory.get_slice_mut(buf, 8) {
            s.copy_from_slice(&setup);
        }
        *self.reg(dma_reg) = ptr.wrapping_add(8);
        *self.reg(Self::ep_reg(DOEPCTL0, 0, 0)) &= !EP_ENABLE;
        *self.reg(Self::ep_reg(DOEPCTL0, 0, EP_INT)) |= SETUP_DONE | XFER_COMPL;
    }

    /// Deliver a zero-length OUT to EP0 (the status stage of an IN control
    /// transfer).
    fn dev_deliver_status_out(&mut self) {
        *self.reg(Self::ep_reg(DOEPCTL0, 0, 0)) &= !EP_ENABLE;
        *self.reg(Self::ep_reg(DOEPCTL0, 0, EP_INT)) |= XFER_COMPL;
    }

    /// Deliver OUT data to endpoint `ep` (host -> device), up to the transfer
    /// size the guest primed in DOEPTSIZ. The guest must have primed the
    /// endpoint (DOEPCTL EPENA). DOEPTSIZ's size field is left holding the
    /// residual (programmed - received), matching DWC2, so the guest can
    /// compute how many bytes arrived. Returns the number of bytes delivered.
    fn dev_deliver_out(&mut self, ep: u32, data: &[u8], memory: &mut Memory) -> usize {
        let tsiz = Self::ep_reg(DOEPCTL0, ep, EP_TSIZ);
        let programmed = (*self.reg(tsiz) & XFER_SIZE_MASK) as usize;
        let n = data.len().min(programmed);
        let buf = Self::dma_buf(*self.reg(Self::ep_reg(DOEPCTL0, ep, EP_DMA)));
        if n > 0 {
            if let Ok(s) = memory.get_slice_mut(buf, n) {
                s.copy_from_slice(&data[..n]);
            }
        }
        // Residual size = programmed - received (upper TSIZ fields cleared).
        *self.reg(tsiz) = (programmed - n) as u32;
        *self.reg(Self::ep_reg(DOEPCTL0, ep, 0)) &= !EP_ENABLE;
        *self.reg(Self::ep_reg(DOEPCTL0, ep, EP_INT)) |= XFER_COMPL;
        if self.dev.as_ref().map(|d| d.trace).unwrap_or(false) {
            eprintln!("[USBDEV] host OUT ep{} {} bytes", ep, n);
        }
        n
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
                    // Controls exhausted: run queued bulk transfers, else done.
                    None if !self.dev.as_ref().unwrap().host.bulk.is_empty() => {
                        self.dev_mut().host.phase = Phase::BulkNext;
                    }
                    None => self.dev_mut().host.phase = Phase::Done,
                }
            }
            Phase::Setup => {
                if self.out_primed(0) {
                    let cur = self.dev.as_ref().unwrap().host.current.clone().unwrap();
                    if trace {
                        eprintln!("[USBDEV] SETUP {:02x?}", cur.setup);
                    }
                    self.dev_mut().ep_in_done[0] = false;
                    self.dev_deliver_setup(cur.setup, memory);
                    // Device-to-host: data IN stage then status OUT. Host-to-
                    // device: optional data OUT stage then status IN.
                    self.dev_mut().host.phase = if cur.is_in() {
                        Phase::AwaitIn
                    } else if cur.length() > 0 {
                        Phase::DataOut
                    } else {
                        Phase::StatusIn
                    };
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
            Phase::DataOut => {
                // Host sends the control data stage to EP0-OUT (the guest must
                // have re-primed it to receive after the SETUP).
                if self.out_primed(0) {
                    let data = self.dev.as_ref().unwrap().host.current.as_ref().unwrap().out_data.clone();
                    self.dev_deliver_out(0, &data, memory);
                    self.dev_mut().ep_in_done[0] = false;
                    self.dev_mut().host.phase = Phase::StatusIn;
                } else {
                    self.dev_tick_timeout("no EP0-OUT prime for control data");
                }
            }
            Phase::StatusIn => {
                // Status stage of a host-to-device control: the device returns
                // a zero-length IN. Consume and move on.
                if self.dev.as_ref().unwrap().ep_in_done[0] {
                    let _ = std::mem::take(&mut self.dev_mut().ep_in[0]);
                    self.dev_mut().ep_in_done[0] = false;
                    self.dev_mut().host.phase = Phase::NextControl;
                } else {
                    self.dev_tick_timeout("no status IN after control write");
                }
            }
            Phase::BulkNext => {
                let next = self.dev_mut().host.bulk.pop_front();
                match next {
                    Some(op) => {
                        self.dev_mut().host.ticks = 0;
                        if let BulkOp::In { expect, .. } = op {
                            self.dev_mut().host.bulk_want = expect;
                        }
                        self.dev_mut().host.current_bulk = Some(op.clone());
                        self.dev_mut().host.phase = match op {
                            BulkOp::Out { .. } => Phase::BulkOutWait,
                            BulkOp::In { .. } => Phase::BulkInWait,
                        };
                    }
                    None => self.dev_mut().host.phase = Phase::Done,
                }
            }
            Phase::BulkOutWait => {
                let BulkOp::Out { ep, data } =
                    self.dev.as_ref().unwrap().host.current_bulk.clone().unwrap()
                else {
                    unreachable!("BulkOutWait without an OUT op");
                };
                if self.out_primed(ep) {
                    self.dev_deliver_out(ep, &data, memory);
                    self.dev_mut().host.current_bulk = None;
                    self.dev_mut().host.phase = Phase::BulkNext;
                } else {
                    self.dev_bulk_timeout("no OUT prime for bulk write");
                }
            }
            Phase::BulkInWait => {
                let BulkOp::In { ep, .. } =
                    self.dev.as_ref().unwrap().host.current_bulk.clone().unwrap()
                else {
                    unreachable!("BulkInWait without an IN op");
                };
                if self.dev.as_ref().unwrap().ep_in_done[ep as usize] {
                    let data = std::mem::take(&mut self.dev_mut().ep_in[ep as usize]);
                    self.dev_mut().ep_in_done[ep as usize] = false;
                    self.dev_mut().host.ticks = 0;
                    if trace && !data.is_empty() {
                        // stdout data sink for interactive bring-up.
                        eprintln!("[USBDEV] host IN ep{} {} bytes: {:?}", ep, data.len(),
                            String::from_utf8_lossy(&data));
                    }
                    let got = data.len();
                    self.dev_mut().host.bulk_in.extend_from_slice(&data);
                    let want = self.dev.as_ref().unwrap().host.bulk_want.saturating_sub(got);
                    self.dev_mut().host.bulk_want = want;
                    if want == 0 || got == 0 {
                        self.dev_mut().host.current_bulk = None;
                        self.dev_mut().host.phase = Phase::BulkNext;
                    }
                    // else stay in BulkInWait to read the rest.
                } else {
                    self.dev_bulk_timeout("no bulk IN data");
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

    /// A bulk transaction waited too long (e.g. a drain read with nothing more
    /// to read): drop it and move to the next bulk op rather than ending the
    /// whole session, so a multi-step bulk sequence (drain, then echo) survives.
    fn dev_bulk_timeout(&mut self, why: &str) {
        let d = self.dev_mut();
        d.host.ticks += 1;
        if d.host.ticks == 2000 {
            if d.trace {
                eprintln!("[USBDEV] bulk op done ({why}); next");
            }
            d.host.ticks = 0;
            d.host.current_bulk = None;
            d.host.bulk_want = 0;
            d.host.phase = Phase::BulkNext;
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
                        d.host.pending.push_back(Control::new(
                            [0x80, 0x06, iproduct, 0x03, 0x09, 0x04, 0xff, 0x00],
                            ControlKind::ProductString,
                        ));
                    }
                }
            }
            ControlKind::ConfigDescriptor => {
                d.host.config_desc = data;
                // Configuration read: bring the device up and open the CDC
                // line. SET_CONFIGURATION(1), then the CDC class requests.
                d.host.pending.push_back(Control::new(
                    [0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00],
                    ControlKind::NoRecord,
                ));
                // CDC SET_CONTROL_LINE_STATE: DTR | RTS (interface 0).
                d.host.pending.push_back(Control::new(
                    [0x21, 0x22, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00],
                    ControlKind::NoRecord,
                ));
                // CDC SET_LINE_CODING: 115200 baud, 1 stop bit, no parity, 8
                // data bits (7-byte data stage).
                let mut lc = Control::new(
                    [0x21, 0x20, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00],
                    ControlKind::NoRecord,
                );
                lc.out_data = vec![0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08];
                d.host.pending.push_back(lc);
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
            ControlKind::NoRecord => {}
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

    // ---- CDC-ACM rig ----------------------------------------------------
    //
    // A scripted stand-in for an image-B CDC-ACM device: it answers the full
    // enumeration the virtual host drives (device + configuration + product
    // string), SET_CONFIGURATION, the CDC class requests (SET_CONTROL_LINE_
    // STATE, SET_LINE_CODING with its data stage), activates the bulk data
    // endpoints (EP2), and echoes whatever it receives on EP2-OUT back on
    // EP2-IN. This validates the host rig + engine bulk path independent of
    // image B -- the must-hit milestone (a CDC-ACM echo inside the emulator).

    // EP2 (bulk) register banks (0x20 stride from EP0).
    const DIEPCTL2: u32 = DIEPCTL0 + EP_STRIDE * 2; // 0x940
    const DOEPCTL2: u32 = DOEPCTL0 + EP_STRIDE * 2; // 0xB40
    /// Bus addresses for the bulk DMA buffers (see `bus_to_cpu`).
    const EP2_OUT_BUS: u32 = 0x0200_2000;
    const EP2_IN_BUS: u32 = 0x0200_2800;
    /// The bulk OUT buffer the device primes; also the max it accepts per
    /// transfer (one full-speed bulk packet).
    const BULK_MPS: u32 = 64;

    /// Image-B test identity: the pid.codes TEST pair (VID 0x1209 / PID
    /// 0x0001), an IAD CDC-ACM device. Not a real vendor; test-only.
    fn cdc_device_descriptor() -> [u8; 18] {
        [
            18, 1, // bLength, DEVICE
            0x00, 0x02, // bcdUSB 0x0200
            0xEF, 0x02, 0x01, // IAD: Misc / common / IAD
            64, // bMaxPacketSize0
            0x09, 0x12, // idVendor 0x1209
            0x01, 0x00, // idProduct 0x0001
            0x00, 0x01, // bcdDevice 1.00
            1, 2, 3, // iManufacturer, iProduct, iSerialNumber
            1,  // bNumConfigurations
        ]
    }

    /// A full CDC-ACM configuration descriptor (IAD + comm + data interfaces,
    /// EP1-IN interrupt notify, EP2-IN/OUT bulk).
    fn cdc_config_descriptor() -> Vec<u8> {
        let parts: &[&[u8]] = &[
            // Configuration: 2 interfaces, wTotalLength filled in below.
            &[9, 2, 0, 0, 2, 1, 0, 0x80, 50],
            // Interface Association: interfaces 0..2, CDC-ACM function.
            &[8, 0x0B, 0, 2, 0x02, 0x02, 0x01, 0],
            // Interface 0: Communications / ACM.
            &[9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0],
            // CDC Header (bcdCDC 1.10).
            &[5, 0x24, 0x00, 0x10, 0x01],
            // CDC Call Management: no call-mgmt over data, data interface 1.
            &[5, 0x24, 0x01, 0x00, 0x01],
            // CDC ACM: supports line coding + serial state.
            &[4, 0x24, 0x02, 0x02],
            // CDC Union: control interface 0, subordinate data interface 1.
            &[5, 0x24, 0x06, 0x00, 0x01],
            // EP1-IN interrupt (notification), 8-byte, bInterval 16.
            &[7, 5, 0x81, 0x03, 0x08, 0x00, 0x10],
            // Interface 1: Data.
            &[9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0],
            // EP2-OUT bulk, 64-byte.
            &[7, 5, 0x02, 0x02, 0x40, 0x00, 0x00],
            // EP2-IN bulk, 64-byte.
            &[7, 5, 0x82, 0x02, 0x40, 0x00, 0x00],
        ];
        let mut d: Vec<u8> = parts.concat();
        let total = d.len() as u16;
        d[2..4].copy_from_slice(&total.to_le_bytes());
        d
    }

    fn cdc_string(text: &str) -> Vec<u8> {
        let mut d = vec![(2 + text.len() * 2) as u8, 0x03];
        for u in text.encode_utf16() {
            d.extend_from_slice(&u.to_le_bytes());
        }
        d
    }

    /// Prime a bulk OUT endpoint to receive up to BULK_MPS bytes.
    fn prime_bulk_out(usb: &mut Fs2340Usb) {
        wr(usb, DOEPCTL2 + EP_TSIZ, (1 << 19) | BULK_MPS); // DOEPTSIZ2
        wr(usb, DOEPCTL2 + EP_DMA, EP2_OUT_BUS); // DOEPDMA2
        // EPENA | CNAK | USBActEP | EPType=Bulk | MPS.
        wr(usb, DOEPCTL2, 0x8400_0000 | (1 << 15) | (2 << 18) | BULK_MPS);
    }

    /// Queue `data` on the bulk IN endpoint (device -> host).
    fn queue_bulk_in(usb: &mut Fs2340Usb, memory: &mut Memory, data: &[u8]) {
        memory.get_slice_mut(bus_to_cpu(EP2_IN_BUS), data.len()).unwrap().copy_from_slice(data);
        wr(usb, DIEPCTL2 + EP_DMA, EP2_IN_BUS); // DIEPDMA2
        wr(usb, DIEPCTL2 + EP_TSIZ, (1 << 19) | 0x2000_0000 | data.len() as u32); // DIEPTSIZ2
        wr(usb, DIEPCTL2, 0x8400_0000 | (1 << 15) | (2 << 18) | BULK_MPS); // DIEPCTL2
    }

    #[derive(Default)]
    struct CdcScript {
        configured: bool,
        /// Awaiting the SET_LINE_CODING data stage on EP0-OUT.
        expect_line_coding: bool,
        line_coding: Vec<u8>,
        /// Bytes received on EP2-OUT waiting to be echoed on EP2-IN.
        echo: Vec<u8>,
    }

    /// One pass of the scripted CDC-ACM firmware.
    fn cdc_firmware(usb: &mut Fs2340Usb, memory: &mut Memory, s: &mut CdcScript) {
        let sts = rd(usb, GINTSTS);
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
            *s = CdcScript::default();
        }

        let doep0 = rd(usb, 0xB08);
        if doep0 & SETUP_DONE != 0 {
            let setup = memory.get_slice(bus_to_cpu(SETUP_BUS), 8).unwrap().to_vec();
            let want = u16::from_le_bytes([setup[6], setup[7]]) as usize;
            match (setup[0], setup[1]) {
                (0x80, 0x06) => {
                    // GET_DESCRIPTOR: high byte of wValue = type.
                    let data: Vec<u8> = match setup[3] {
                        1 => cdc_device_descriptor().to_vec(),
                        2 => cdc_config_descriptor(),
                        3 => match setup[2] {
                            1 => cdc_string("kenwood-st100s dev"),
                            _ => cdc_string("FS2340 image-B test CDC"),
                        },
                        _ => Vec::new(),
                    };
                    let n = data.len().min(want);
                    queue_ep0_in(usb, memory, &data[..n]);
                    prime_ep0_out(usb); // status OUT
                }
                (0x00, 0x09) => {
                    // SET_CONFIGURATION: activate the bulk endpoints, status IN.
                    // The status stage is an IN (ZLP), so EP0-OUT must be
                    // re-primed explicitly for the next SETUP.
                    s.configured = true;
                    prime_bulk_out(usb);
                    queue_ep0_in(usb, memory, &[]); // zero-length status IN
                    prime_ep0_out(usb); // arm for the next SETUP
                }
                (0x21, 0x22) => {
                    // CDC SET_CONTROL_LINE_STATE: no data, status IN.
                    queue_ep0_in(usb, memory, &[]);
                    prime_ep0_out(usb);
                }
                (0x21, 0x20) => {
                    // CDC SET_LINE_CODING: a 7-byte OUT data stage follows.
                    s.expect_line_coding = true;
                    prime_ep0_out(usb); // receive the data stage on EP0-OUT
                }
                _ => {
                    queue_ep0_in(usb, memory, &[]);
                    prime_ep0_out(usb);
                }
            }
            wr(usb, 0xB08, SETUP_DONE | XFER_COMPL);
        } else if doep0 & XFER_COMPL != 0 {
            if s.expect_line_coding {
                // The data stage of SET_LINE_CODING completed on EP0-OUT: the
                // received length is (primed - residual) from DOEPTSIZ0.
                let primed = EP0_SETUP_PRIME & XFER_SIZE_MASK; // = 8
                let residual = rd(usb, 0xB10) & XFER_SIZE_MASK;
                let len = primed.saturating_sub(residual) as usize;
                s.line_coding = memory.get_slice(bus_to_cpu(SETUP_BUS), len).unwrap().to_vec();
                s.expect_line_coding = false;
                prime_ep0_out(usb); // ready for the next SETUP
                queue_ep0_in(usb, memory, &[]); // status IN
            } else {
                // Status OUT of a prior IN control completed.
                prime_ep0_out(usb);
            }
            wr(usb, 0xB08, XFER_COMPL);
        }

        if rd(usb, 0x908) & XFER_COMPL != 0 {
            wr(usb, 0x908, XFER_COMPL); // EP0-IN sent
        }

        if s.configured {
            // Bulk OUT complete: read what the host sent and re-arm.
            if rd(usb, DOEPCTL2 + EP_INT) & XFER_COMPL != 0 {
                let residual = rd(usb, DOEPCTL2 + EP_TSIZ) & XFER_SIZE_MASK;
                let got = (BULK_MPS - residual.min(BULK_MPS)) as usize;
                if got > 0 {
                    let rx = memory.get_slice(bus_to_cpu(EP2_OUT_BUS), got).unwrap().to_vec();
                    s.echo.extend_from_slice(&rx);
                }
                wr(usb, DOEPCTL2 + EP_INT, XFER_COMPL);
                prime_bulk_out(usb);
            }
            // Echo pending bytes on EP2-IN when the endpoint is free.
            if !s.echo.is_empty() && rd(usb, DIEPCTL2) & EP_ENABLE == 0 {
                let echo = std::mem::take(&mut s.echo);
                queue_bulk_in(usb, memory, &echo);
            }
            if rd(usb, DIEPCTL2 + EP_INT) & XFER_COMPL != 0 {
                wr(usb, DIEPCTL2 + EP_INT, XFER_COMPL); // EP2-IN sent
            }
        }
    }

    /// The virtual host enumerates a scripted CDC-ACM device, reads its
    /// configuration descriptor, SET_CONFIGURATIONs it, opens the line, and
    /// round-trips bytes through the bulk endpoints: a CDC-ACM echo entirely
    /// inside the emulator.
    #[test]
    fn device_mode_cdc_acm_echo() {
        let (mut usb, mut memory) = dev_usb();
        let mut script = CdcScript::default();
        let msg = b"CDC echo!";

        // Enumerate, then configure as CDC and queue the echo round-trip.
        let mut configured_queued = false;
        let mut bulk_queued = false;
        for _ in 0..4000 {
            usb.bus_poll(&mut memory);
            cdc_firmware(&mut usb, &mut memory, &mut script);
            // Once the device descriptor + product string are in, kick off CDC
            // configuration; once configured controls are queued, add the echo.
            if !configured_queued && usb.enumerated_product().is_some() {
                usb.cdc_configure();
                configured_queued = true;
            }
            if configured_queued && !bulk_queued && script.configured {
                usb.cdc_bulk_out(2, msg);
                usb.cdc_bulk_in(2, msg.len());
                bulk_queued = true;
            }
            if bulk_queued && usb.cdc_received().len() >= msg.len() {
                break;
            }
        }

        // Enumeration identity (the pid.codes test pair).
        assert_eq!(usb.enumerated_vid_pid(), Some((0x1209, 0x0001)), "VID/PID");
        assert_eq!(usb.enumerated_product(), Some("FS2340 image-B test CDC"), "iProduct");

        // Configuration descriptor shape: an IAD CDC-ACM device with a
        // communications interface (class 0x02) and a data interface (0x0A).
        let cfg = usb.config_descriptor().expect("configuration descriptor read");
        assert_eq!(cfg[0], 9, "config bLength");
        assert_eq!(cfg[1], 2, "CONFIGURATION type");
        assert_eq!(u16::from_le_bytes([cfg[2], cfg[3]]) as usize, cfg.len(), "wTotalLength");
        assert_eq!(cfg[4], 2, "bNumInterfaces");
        // Walk the interface descriptors.
        let mut classes = vec![];
        let mut i = 0usize;
        while i + 1 < cfg.len() {
            let len = cfg[i] as usize;
            if len == 0 {
                break;
            }
            if cfg[i + 1] == 4 {
                classes.push(cfg[i + 5]); // bInterfaceClass
            }
            i += len;
        }
        assert!(classes.contains(&0x02), "CDC communications interface present");
        assert!(classes.contains(&0x0A), "CDC data interface present");

        // The line was opened (class requests completed).
        assert_eq!(script.line_coding, vec![0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08],
            "SET_LINE_CODING data stage delivered (115200 8N1)");

        // The bulk echo round-tripped the payload byte-for-byte.
        assert_eq!(usb.cdc_received(), msg, "CDC-ACM echo must return the payload");
    }
}
