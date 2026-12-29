//! Marvell 88W8782 SDIO WiFi chip (station-side model of the firmware).
//!
//! The 0286 radio talks to the chip through the DesignWare SDIO host
//! (`dw_mmc`). The host driver is Marvell's MLAN/mwifiex design, so this model
//! implements the *chip firmware* side of that protocol instead of running
//! `sd8782_uapsta.bin`:
//!
//! * SD87xx function-1 register map (`HOST_INT_*`, read/write port bitmaps,
//!   per-port read lengths, card status, firmware status `0xFEDC` = ready,
//!   I/O port base);
//! * SDIO packets `{u16 len, u16 type}` on the I/O port: type 1 = host command
//!   (port 0), 0 = data (ports 1..15), 3 = event;
//! * host commands answered like the real firmware: `GET_HW_SPEC`,
//!   `MAC_ADDRESS`, `SCAN` (one emulated open access point), `ASSOCIATE`,
//!   everything else acknowledged with result 0;
//! * data frames: TxPD + 802.3 frame -> network backend, backend frame ->
//!   RxPD + 802.3 frame on a read port.
//!
//! The access point: SSID `METAEMU_WIFI_SSID` (default `metaemu`), security
//! `METAEMU_WIFI_SECURITY` = `wpa2` (default; any passphrase is accepted, the
//! chip's embedded supplicant reports the port open) or `open`, channel 6,
//! BSSID 02:4D:45:4D:55:01. Behind it is the user-mode NAT
//! of `metaemu-netbridge` (DHCP 10.0.2.15, gateway 10.0.2.2).
//!
//! The FS2340's 88W8977 speaks the same protocol with another register map
//! (`SD8977`): 32 data ports, a separate command port, multi-port transfers and
//! the extended scan. Its firmware download is skipped as well: the card
//! reports its firmware as running.
//!
//! `METAEMU_TRACE_SD8782=1` logs registers, commands and frames.

/// Host side of the WiFi interface (same trait as Ethernet).
pub use crate::peripherals::ksz8851::EthBackend;

/// Function-1 register layout of one chip generation.
struct RegMap {
    name: &'static str,
    host_int_rsr: usize,
    host_int_mask: usize,
    host_int_status: usize,
    /// Read/write port bitmaps, one bit per port, `bitmap_len` bytes each.
    rd_bitmap: usize,
    wr_bitmap: usize,
    bitmap_len: usize,
    /// Read length of port n at `rd_len_p0 + 2 * n`, little endian.
    rd_len_p0: usize,
    card_status: usize,
    fw_status: usize,
    io_port: usize,
    /// Separate command port: CMD53 address bits and packet length register.
    /// `None`: commands and events use data port 0.
    cmd_port: Option<(u32, usize)>,
    up_ld_cmd: u8,
    /// I/O functions announced in the CMD5 response.
    functions: u8,
    dn_ld_cmd: u8,
    ports: usize,
    chip_id: u16,
    /// Capabilities reported by GET_HW_SPEC.
    fw_cap: u32,
}

const FW_CAP_BGN: u32 = 0x0B03;
/// The chip runs the WPA supplicant. The FS2340 driver (0xb2246a58) tests this
/// bit before it hands over the passphrase, and drops the passphrase without it.
const FW_CAP_SUPPLICANT: u32 = 1 << 21;

/// 88W8782 (mwifiex `mwifiex_reg_sd87xx`).
static SD87XX: RegMap = RegMap {
    name: "SD8782",
    host_int_rsr: 0x01, host_int_mask: 0x02, host_int_status: 0x03,
    rd_bitmap: 0x04, wr_bitmap: 0x06, bitmap_len: 2, rd_len_p0: 0x08,
    card_status: 0x30, fw_status: 0x60, io_port: 0x78,
    functions: 0, // what the older boards were brought up with
    cmd_port: None, up_ld_cmd: UP_LD, dn_ld_cmd: DN_LD,
    ports: 16, chip_id: 0x8782, fw_cap: FW_CAP_BGN,
};

/// 88W8977 (mwifiex `mwifiex_reg_sd8977`), used by the FS2340. The firmware's
/// driver was traced using 0x04/0x08/0x0c, 0x5c, 0xc4/0xc5, 0xd8/0xd9 and 0xe8/0xe9.
static SD8977: RegMap = RegMap {
    name: "SD8977",
    host_int_rsr: 0x04, host_int_mask: 0x08, host_int_status: 0x0C,
    rd_bitmap: 0x10, wr_bitmap: 0x14, bitmap_len: 4, rd_len_p0: 0x18,
    card_status: 0x5C, fw_status: 0xE8, io_port: 0xE4,
    functions: 2, // WLAN and Bluetooth
    cmd_port: Some((0x8000, 0xC0)), up_ld_cmd: 1 << 6, dn_ld_cmd: 1 << 7,
    ports: 32, chip_id: 0x8977, fw_cap: FW_CAP_BGN | FW_CAP_SUPPLICANT,
};

/// I/O port base published in 0x78..0x7A (CMD53 address of port 0).
const IO_PORT: u32 = 0x10000;

/// CMD53 address bit selecting several data ports at once (new mode).
const MULTI_PORT: u32 = 0x1000;
/// SDIO block size the driver uses; packets in a multi-port transfer are padded to it.
const BLOCK: usize = 256;

const UP_LD: u8 = 1 << 0; // card -> host data ready
const DN_LD: u8 = 1 << 1; // card ready for the next host write
const CARD_IO_READY: u8 = 0x08;
const DN_LD_CARD_RDY: u8 = 0x01;
const UP_LD_CARD_RDY: u8 = 0x02;
const FW_READY: u16 = 0xFEDC;

const BSS_TYPE_UAP: u8 = 1;

const TYPE_DATA: u16 = 0;
const TYPE_CMD: u16 = 1;
const TYPE_EVENT: u16 = 3;

/// Queue index of the control port: data port 0 on the 8782, a separate
/// command port behind the data ports on the 8977.
const CTRL_PORT: usize = 0;
const MAX_PORTS: usize = 32;
const CMD_PORT: usize = MAX_PORTS;

/// Emulated access point.
const AP_BSSID: [u8; 6] = [0x02, 0x4D, 0x45, 0x4D, 0x55, 0x01];
const AP_CHANNEL: u8 = 6;
/// MAC address of the radio's WiFi interface.
const STA_MAC: [u8; 6] = [0x00, 0x22, 0x61, 0x4D, 0x45, 0x01];

// Host command codes (MLAN / mwifiex).
const CMD_GET_HW_SPEC: u16 = 0x0003;
const CMD_802_11_SCAN: u16 = 0x0006;
const CMD_802_11_ASSOCIATE: u16 = 0x0012;
const CMD_802_11_DEAUTHENTICATE: u16 = 0x0024;
const CMD_MAC_ADDRESS: u16 = 0x004D;
const CMD_802_11_RSSI_INFO: u16 = 0x00A4;
const CMD_802_11_SCAN_EXT: u16 = 0x0107;
const CMD_SUPPLICANT_PMK: u16 = 0x00C4;
const CMD_TX_RATE_QUERY: u16 = 0x007F;
const CMD_RECONFIGURE_TX_BUFF: u16 = 0x00D9;

const TLV_CHAN_LIST: u16 = 0x0101;
const TLV_BSS_SCAN_RSP: u16 = 0x0156;
const TLV_BSS_SCAN_INFO: u16 = 0x0157;

// Events.
const EVENT_LINK_SENSED: u32 = 0x0004; // (0x0003 is LINK_LOST)
/// Embedded supplicant finished the 4-way handshake: data port open.
const EVENT_PORT_RELEASE: u32 = 0x002B;
const EVENT_EXT_SCAN_REPORT: u32 = 0x0058;

/// Card interrupt output to the host controller.
#[derive(Default)]
pub struct SdioIrq {
    /// True when the card is asserting an interrupt on the host.
    pub asserted: bool,
    callback: Option<Box<dyn Fn(bool) + Send + Sync>>,
}

impl SdioIrq {
    pub fn new() -> Self { Self::default() }
    /// Install a callback that is invoked whenever the IRQ level changes.
    pub fn set_callback(&mut self, cb: impl Fn(bool) + Send + Sync + 'static) {
        self.callback = Some(Box::new(cb));
    }
    fn set_level(&mut self, level: bool) {
        if self.asserted != level {
            self.asserted = level;
            if let Some(cb) = &self.callback { cb(level); }
        }
    }
}

/// State of an in-progress CMD53 transfer.
struct Cmd53Xfer {
    write: bool,
    func: u8,
    addr: u32,
    op_inc: bool,
    write_buf: Vec<u8>,
}

pub struct Sd8782 {
    f0_regs: Vec<u8>,
    f1_regs: Vec<u8>,
    /// Function 2, on cards that announce it.
    bt: Option<super::fs2340_bt::BtFunction>,
    /// Packets waiting on each read port (complete SDIO packets).
    ports: [std::collections::VecDeque<Vec<u8>>; MAX_PORTS + 1],
    map: &'static RegMap,
    /// Next data read port to use, in turn from [`Self::first_data_port`].
    next_rd_port: usize,
    /// The backend may hold frames that found their read port occupied.
    rx_backlog: bool,
    pub backend: Option<std::sync::Arc<dyn EthBackend>>,
    pub irq: SdioIrq,
    pub rca: u16,
    selected: bool,
    pub fw_ready: bool,
    xfer: Option<Cmd53Xfer>,
    /// Associated with the emulated AP.
    associated: bool,
    ssid: Vec<u8>,
    /// AP advertises WPA2-PSK (RSN IE + privacy) instead of an open network.
    wpa2: bool,
    /// TLVs of the last SUPPLICANT_PMK "set" (SSID, passphrase, ...).
    supp_profile: Vec<u8>,
    /// Emulated time (µs) at which a queued packet raises UP_LD (the chip's
    /// processing latency). Time-based: counting bus polls made every reply
    /// wait ~20M instructions, i.e. seconds once the firmware idles.
    upld_deadline: Option<u64>,
    /// Emulated time of the last host bus poll.
    now_us: u64,
    pub tx_frames: u64,
    pub rx_frames: u64,
}

impl Default for Sd8782 {
    fn default() -> Self { Self::new() }
}

impl Sd8782 {
    pub fn new() -> Self { Self::with_map(&SD87XX) }

    /// The 88W8977 fitted to the FS2340 radios.
    pub(crate) fn new_sd8977() -> Self { Self::with_map(&SD8977) }

    fn with_map(map: &'static RegMap) -> Self {
        let ssid = std::env::var("METAEMU_WIFI_SSID").unwrap_or_else(|_| "metaemu".into()).into_bytes();
        let mut w = Self {
            f0_regs: vec![0; 512],
            f1_regs: vec![0; 256],
            bt: (map.functions >= 2).then(super::fs2340_bt::BtFunction::new),
            ports: std::array::from_fn(|_| Default::default()),
            map,
            next_rd_port: 1,
            rx_backlog: false,
            backend: None,
            irq: SdioIrq::new(),
            rca: 0,
            selected: false,
            fw_ready: false,
            xfer: None,
            associated: false,
            ssid: ssid[..ssid.len().min(32)].to_vec(),
            wpa2: !std::env::var("METAEMU_WIFI_SECURITY").map(|v| v.eq_ignore_ascii_case("open")).unwrap_or(false),
            supp_profile: Vec::new(),
            upld_deadline: None,
            now_us: 0,
            tx_frames: 0,
            rx_frames: 0,
        };
        w.init();
        w
    }

    fn init(&mut self) {
        // Function 0: CCCR.
        self.f0_regs.iter_mut().for_each(|b| *b = 0);
        self.f0_regs[0x00] = 0x32; // CCCR 3.0 / SDIO 3.0
        self.f0_regs[0x01] = 0x03;
        self.f0_regs[0x03] = 0x02; // function 1 ready
        self.f0_regs[0x08] = 0x13; // SMB | S4MI | LSC... (multi-block)
        // Function 1: firmware already running (no download needed).
        self.f1_regs.iter_mut().for_each(|b| *b = 0);
        self.f1_regs[self.map.card_status] = CARD_IO_READY | DN_LD_CARD_RDY | UP_LD_CARD_RDY;
        self.f1_regs[self.map.fw_status] = FW_READY as u8;
        self.f1_regs[self.map.fw_status + 1] = (FW_READY >> 8) as u8;
        let io = IO_PORT.to_le_bytes();
        self.f1_regs[self.map.io_port..self.map.io_port + 3].copy_from_slice(&io[..3]);
        self.f1_regs[self.map.wr_bitmap..self.map.wr_bitmap + self.map.bitmap_len].fill(0xFF);
        if let Some(bt) = &mut self.bt { bt.reset(); }
        for q in self.ports.iter_mut() { q.clear(); }
        self.next_rd_port = self.first_data_port();
        self.rx_backlog = false;
        self.associated = false;
        self.update_rd_regs();
        if trace() { eprintln!("[{}] initialized (fw status 0xFEDC, io port {:#x})", self.map.name, IO_PORT); }
    }

    /// Reset the card to its power-on state (CMD0).
    pub fn reset(&mut self) {
        self.selected = false;
        self.rca = 0;
        self.xfer = None;
        self.init();
        self.update_irq();
        if trace() { eprintln!("[{}] card reset", self.map.name); }
    }

    /// Select or deselect the card (CMD7).
    pub fn select(&mut self, selected: bool) {
        self.selected = selected;
        if trace() { eprintln!("[{}] card {}", self.map.name, if selected { "selected" } else { "deselected" }); }
    }

    /// Connect the WiFi to `backend`.
    pub fn attach(&mut self, backend: std::sync::Arc<dyn EthBackend>) {
        self.backend = Some(backend);
    }

    // ---- interrupt / port bookkeeping --------------------------------------

    fn update_irq(&mut self) {
        let level = self.f1_regs[self.map.host_int_status] & self.f1_regs[self.map.host_int_mask] != 0;
        self.irq.set_level(level);
    }

    /// Recompute the read bitmap and per-port lengths from the port queues.
    fn update_rd_regs(&mut self) {
        let mut bm: u32 = 0;
        for p in 0..self.map.ports {
            let len = self.ports[p].front().map_or(0, |f| f.len()) as u16;
            if len != 0 { bm |= 1 << p; }
            self.f1_regs[self.map.rd_len_p0 + 2 * p] = len as u8;
            self.f1_regs[self.map.rd_len_p0 + 2 * p + 1] = (len >> 8) as u8;
        }
        let n = self.map.bitmap_len;
        self.f1_regs[self.map.rd_bitmap..self.map.rd_bitmap + n].copy_from_slice(&bm.to_le_bytes()[..n]);
        if let Some((_, len_reg)) = self.map.cmd_port {
            let len = self.ports[CMD_PORT].front().map_or(0, |f| f.len()) as u16;
            self.f1_regs[len_reg..len_reg + 2].copy_from_slice(&len.to_le_bytes());
        }
    }

    /// Data ports start behind the control port, if that is one of them.
    fn first_data_port(&self) -> usize { if self.map.cmd_port.is_some() { 0 } else { CTRL_PORT + 1 } }

    /// Queue carrying command responses and events.
    fn ctrl_queue(&self) -> usize {
        if self.map.cmd_port.is_some() { CMD_PORT } else { CTRL_PORT }
    }

    /// Interrupt status for the packets waiting on the card.
    fn up_ld_bits(&self) -> u8 {
        let cmd = self.map.cmd_port.is_some() && !self.ports[CMD_PORT].is_empty();
        let data = self.ports[..self.map.ports].iter().any(|q| !q.is_empty());
        (if cmd { self.map.up_ld_cmd } else { 0 }) | if data { UP_LD } else { 0 }
    }

    /// Queue an SDIO packet for the host on `port` and raise UP_LD.
    fn push_packet(&mut self, port: usize, ty: u16, body: &[u8]) {
        let len = (body.len() + 4) as u16;
        let mut pkt = Vec::with_capacity(len as usize);
        pkt.extend_from_slice(&len.to_le_bytes());
        pkt.extend_from_slice(&ty.to_le_bytes());
        pkt.extend_from_slice(body);
        self.ports[port].push_back(pkt);
        self.update_rd_regs();
        // The real chip answers after its own processing time; asserting the
        // card interrupt inside the host's transfer confuses the driver.
        if self.upld_deadline.is_none() { self.upld_deadline = Some(self.now_us + upld_latency_us()); }
    }

    /// Advance the card's clock by one host bus poll.
    pub fn tick(&mut self, now_us: u64) {
        self.now_us = now_us;
        if let Some(bt) = &mut self.bt { bt.tick(now_us); }
        if self.rx_backlog && self.ports[self.next_rd_port].is_empty() { self.poll_net(); }
        if self.upld_deadline.is_some_and(|d| now_us >= d) {
            self.upld_deadline = None;
            let up_ld = self.up_ld_bits();
            if up_ld != 0 {
                // All write ports are free in this model: report DN_LD with
                // every interrupt so MLAN's data_sent flag is released.
                self.f1_regs[self.map.host_int_status] |= up_ld | DN_LD;
                self.update_irq();
            }
        }
    }

    /// True once the radio has joined the emulated AP.
    pub fn is_associated(&self) -> bool { self.associated }

    /// Pull frames from the backend into the data read ports.
    pub fn poll_net(&mut self) {
        let Some(b) = self.backend.clone() else { return };
        if !self.associated { while b.recv().is_some() {} return; }
        // The 8977 holds one packet per port; what does not fit waits.
        let one_per_port = self.map.cmd_port.is_some();
        let queued: usize = self.ports[1..].iter().map(|q| q.len()).sum();
        let mut room = 32usize.saturating_sub(queued);
        self.rx_backlog = false;
        while room > 0 || one_per_port {
            if one_per_port && !self.ports[self.next_rd_port].is_empty() {
                self.rx_backlog = true;
                break;
            }
            let Some(f) = b.recv() else { break };
            if f.len() < 14 { continue; }
            // RxPD (20 bytes) + 802.3 frame.
            let mut body = vec![0u8; 20];
            body[2..4].copy_from_slice(&(f.len() as u16).to_le_bytes()); // rx_pkt_length
            body[4..6].copy_from_slice(&20u16.to_le_bytes());            // rx_pkt_offset
            body[10] = 22;                                               // rx_rate
            body[12] = 40;                                               // snr
            body[13] = (-90i8) as u8;                                    // nf
            body.extend_from_slice(&f);
            let port = self.next_rd_port;
            self.next_rd_port = if port >= self.map.ports - 1 { self.first_data_port() } else { port + 1 };
            if trace() { eprintln!("[{}] RX frame {}B -> port {}", self.map.name, f.len(), port); }
            self.push_packet(port, TYPE_DATA, &body);
            room = room.saturating_sub(1);
        }
    }

    // ---- CMD52 ---------------------------------------------------------------

    /// SDIO CMD52: read or write one byte. Returns the R5 data byte.
    pub fn cmd52(&mut self, rw: bool, fn_num: u8, addr: u32, data: u8) -> u8 {
        if rw { self.reg_write(fn_num, addr as usize, data); data } else { self.reg_read(fn_num, addr as usize) }
    }

    fn reg_read(&mut self, func: u8, addr: usize) -> u8 {
        let v = match func {
            // CCCR interrupt pending: bit n = function n.
            0 if addr == 0x05 => u8::from(self.interrupt_pending()) << 1 | u8::from(self.bt_interrupt()) << 2,
            // I/O ready follows I/O enable for every function present.
            0 if addr == 0x03 => self.f0_regs[3] | self.f0_regs[2] & ((2u8 << self.map.functions) - 2),
            0 => *self.f0_regs.get(addr).unwrap_or(&0),
            1 => {
                let v = *self.f1_regs.get(addr).unwrap_or(&0xFF);
                // Status is clear-on-read for the bits armed in HOST_INT_RSR.
                if addr == self.map.host_int_status {
                    let rsr = self.f1_regs[self.map.host_int_rsr];
                    if rsr != 0 { self.f1_regs[addr] &= !(v & rsr); self.update_irq(); }
                }
                v
            }
            2 => self.bt.as_mut().map_or(0xFF, |bt| bt.read(addr)),
            _ => 0xFF,
        };
        if trace() && func >= 1 && addr != self.map.card_status { eprintln!("[{}] F{} read @{:#04x} = {:#04x}", self.map.name, func, addr, v); }
        v
    }

    fn is_read_only(&self, addr: usize) -> bool {
        let m = self.map;
        (m.rd_bitmap..m.wr_bitmap + m.bitmap_len).contains(&addr)
            || (m.fw_status..m.fw_status + 2).contains(&addr)
            || addr == m.card_status
    }

    fn reg_write(&mut self, func: u8, addr: usize, val: u8) {
        if trace() { eprintln!("[{}] F{} write @{:#04x} = {:#04x}", self.map.name, func, addr, val); }
        match func {
            0 => if addr < self.f0_regs.len() { self.f0_regs[addr] = val },
            1 => {
                match addr {
                    // Write-0-to-clear (mwifiex writes ~bits to acknowledge).
                    _ if addr == self.map.host_int_status => self.f1_regs[addr] &= val,
                    _ if self.is_read_only(addr) => {}
                    _ if addr < self.f1_regs.len() => self.f1_regs[addr] = val,
                    _ => {}
                }
                self.update_irq();
            }
            2 => if let Some(bt) = &mut self.bt { bt.write(addr, val) },
            _ => {}
        }
    }

    // ---- CMD53 ---------------------------------------------------------------

    /// Begin a CMD53 transfer.
    pub fn cmd53_start(&mut self, rw: bool, func: u8, addr: u32, _count: usize, _block_mode: bool, op_inc: bool) {
        self.xfer = Some(Cmd53Xfer { write: rw, func, addr, op_inc, write_buf: Vec::new() });
    }

    /// Port addressed by a CMD53 to the I/O port window, if any.
    fn port_of(&self, addr: u32) -> Option<usize> {
        if let Some((select, _)) = self.map.cmd_port {
            if addr & 0x1_F000 == IO_PORT | select { return Some(CMD_PORT); }
        }
        (addr & 0x1_F000 == IO_PORT).then(|| addr as usize & (self.map.ports - 1))
    }

    /// Data ports of a multi-port CMD53 on chips with a command port: address
    /// bit 12 set, port count - 1 in bits 8.., first port in the low bits
    /// (mwifiex `SDIO_MPA_ADDR_BASE`, "new mode").
    fn port_group(&self, addr: u32) -> Option<impl Iterator<Item = usize>> {
        let ports = self.map.ports;
        let first = addr as usize & 0xFF;
        let count = (addr as usize >> 8 & 0xF) + 1;
        (self.map.cmd_port.is_some() && addr & 0x1_F000 == IO_PORT | MULTI_PORT)
            .then(|| (first..first + count).map(move |p| p % ports))
    }

    /// After a port read: drop the upload bits that are served, or interrupt
    /// again for the packets still waiting.
    fn ports_read(&mut self) {
        self.update_rd_regs();
        let up_ld = self.up_ld_bits();
        self.f1_regs[self.map.host_int_status] &= !(UP_LD | self.map.up_ld_cmd) | up_ld;
        if up_ld != 0 && self.upld_deadline.is_none() {
            self.upld_deadline = Some(self.now_us + upld_latency_us());
        }
        self.update_irq();
    }

    /// Data for a CMD53 read of `total` bytes.
    pub fn cmd53_read(&mut self, total: usize) -> Vec<u8> {
        let Some(x) = self.xfer.as_ref() else { return vec![0xFF; total] };
        if x.write { return vec![0xFF; total]; }
        let (func, addr, op_inc) = (x.func, x.addr, x.op_inc);
        if let (2, Some(bt)) = (func, &mut self.bt) { return bt.read_block(addr, total); }
        if func == 1 {
            if let Some(port) = self.port_of(addr) {
                let mut out = match self.ports[port].pop_front() {
                    Some(p) => {
                        if port != self.ctrl_queue() { self.rx_frames += 1; }
                        if trace() { eprintln!("[{}] host read port {} ({}B of {})", self.map.name, port, p.len(), total); }
                        p
                    }
                    None => {
                        if trace() { eprintln!("[{}] host read empty port {} ({}B)", self.map.name, port, total); }
                        Vec::new()
                    }
                };
                out.resize(total, 0);
                self.ports_read();
                return out;
            }
            if let Some(group) = self.port_group(addr) {
                // Each packet starts on a block boundary.
                let mut out = Vec::with_capacity(total);
                for port in group {
                    let Some(p) = self.ports[port].pop_front() else { continue };
                    if trace() { eprintln!("[{}] host read port {} ({}B, aggregated)", self.map.name, port, p.len()); }
                    self.rx_frames += 1;
                    out.extend_from_slice(&p);
                    out.resize(out.len().next_multiple_of(BLOCK), 0);
                }
                out.resize(total, 0);
                self.ports_read();
                return out;
            }
        }
        // Register-file block reads walk the registers even in fixed-address
        // mode (mwifiex reads the 64-byte MP register block that way).
        let op_inc = op_inc || func == 1;
        (0..total).map(|i| {
            let a = if op_inc { addr as usize + i } else { addr as usize };
            match func {
                0 => *self.f0_regs.get(a).unwrap_or(&0),
                1 => *self.f1_regs.get(a).unwrap_or(&0xFF),
                _ => 0xFF,
            }
        }).collect::<Vec<u8>>().tap(|_| {
            // A block read of the register file reads HOST_INT_STATUS too.
            if func == 1 && op_inc && (addr as usize) <= self.map.host_int_status && addr as usize + total > self.map.host_int_status {
                let rsr = self.f1_regs[self.map.host_int_rsr];
                if rsr != 0 { self.f1_regs[self.map.host_int_status] &= !rsr; self.update_irq(); }
            }
        })
    }

    /// Feed CMD53 write data.
    pub fn cmd53_feed(&mut self, buf: &[u8]) {
        if let Some(x) = self.xfer.as_mut() { x.write_buf.extend_from_slice(buf); }
    }

    /// Finish a CMD53 write: deliver the data to the port or register file.
    pub fn cmd53_finish(&mut self, write: bool, func: u8, addr: u32, op_inc: bool) {
        let Some(x) = self.xfer.take() else { return };
        if !write || !x.write { return; }
        let data = x.write_buf;
        if let (2, Some(bt)) = (func, &mut self.bt) { return bt.write_block(addr, &data); }
        if func == 1 {
            if let Some(port) = self.port_of(addr) {
                self.host_packet(port, &data);
                self.f1_regs[self.map.host_int_status] |= if port == CMD_PORT { self.map.dn_ld_cmd } else { DN_LD };
                self.update_irq();
                return;
            }
        }
        if let Some(group) = (func == 1).then(|| self.port_group(addr)).flatten() {
            let mut rest = &data[..];
            for port in group {
                let Some(len) = rest.first_chunk::<2>().map(|l| u16::from_le_bytes(*l) as usize) else { break };
                if trace() { eprintln!("[{}] host write port {} ({}B, aggregated)", self.map.name, port, len); }
                self.host_packet(port, rest);
                rest = rest.get(len.max(1).next_multiple_of(BLOCK)..).unwrap_or(&[]);
            }
            self.f1_regs[self.map.host_int_status] |= DN_LD;
            self.update_irq();
            return;
        }
        for (i, &b) in data.iter().enumerate() {
            let a = if op_inc { addr as usize + i } else { addr as usize };
            self.reg_write(func, a, b);
        }
    }

    /// Called by the host after a read transfer completes.
    pub fn rx_frame_consumed(&mut self) {}

    /// Interrupt pending (status & mask).
    pub fn interrupt_pending(&self) -> bool {
        self.f1_regs[self.map.host_int_status] & self.f1_regs[self.map.host_int_mask] != 0
    }

    pub fn chip_name(&self) -> &'static str { self.map.name }

    pub(crate) fn functions(&self) -> u8 { self.map.functions }

    /// Level of the card's interrupt output, gated by the CCCR master and
    /// per-function interrupt enables.
    pub(crate) fn interrupt_output(&self) -> bool {
        let pending = u8::from(self.interrupt_pending()) << 1 | u8::from(self.bt_interrupt()) << 2;
        self.f0_regs[0x04] & 1 != 0 && self.f0_regs[0x04] & pending != 0
    }

    fn bt_interrupt(&self) -> bool {
        self.bt.as_ref().is_some_and(|bt| bt.interrupt_pending())
    }

    // ---- packets from the host -------------------------------------------------

    fn host_packet(&mut self, port: usize, data: &[u8]) {
        if data.len() < 4 { return; }
        let len = (u16::from_le_bytes([data[0], data[1]]) as usize).min(data.len());
        let ty = u16::from_le_bytes([data[2], data[3]]);
        let body = &data[4..len.max(4)];
        match ty {
            TYPE_CMD => self.host_command(body),
            TYPE_DATA => self.host_data(body),
            _ => if trace() { eprintln!("[{}] host packet type {} on port {} ({}B)", self.map.name, ty, port, len); },
        }
    }

    fn host_data(&mut self, pd: &[u8]) {
        // TxPD: bss_type, bss_num, tx_pkt_length u16, tx_pkt_offset u16, ...
        if pd.len() < 8 { return; }
        let plen = u16::from_le_bytes([pd[2], pd[3]]) as usize;
        let poff = u16::from_le_bytes([pd[4], pd[5]]) as usize;
        if poff + plen > pd.len() || plen < 14 { return; }
        // The 8977 driver also runs a setup access point (bss_type 1); its
        // clients are not on the emulated network.
        if self.map.cmd_port.is_some() && pd[0] & 0xF == BSS_TYPE_UAP {
            if trace() { eprintln!("[{}] access point frame {}B dropped", self.map.name, plen); }
            return;
        }
        let frame = pd[poff..poff + plen].to_vec();
        if trace() { eprintln!("[{}] TX frame {}B (assoc={})", self.map.name, plen, self.associated); }
        if self.associated {
            if let Some(b) = &self.backend { b.send(frame); self.tx_frames += 1; }
        }
    }

    fn push_event(&mut self, ev: u32, data: &[u8]) {
        let mut e = ev.to_le_bytes().to_vec();
        e.extend_from_slice(data);
        if trace() { eprintln!("[{}] EVENT {:#06x}", self.map.name, ev); }
        self.push_packet(self.ctrl_queue(), TYPE_EVENT, &e);
    }

    fn host_command(&mut self, c: &[u8]) {
        if c.len() < 8 { return; }
        let cmd = u16::from_le_bytes([c[0], c[1]]);
        let seq = u16::from_le_bytes([c[4], c[5]]);
        let payload = &c[8..c.len().min(u16::from_le_bytes([c[2], c[3]]) as usize).max(8)];
        if trace() {
            eprintln!("[{}] {}us CMD {:#06x} seq {} ({}B)", self.map.name, self.now_us, cmd, seq, c.len());
            if crate::env_flag!("METAEMU_TRACE_SD8782_HEX") {
                let h: Vec<String> = c.iter().map(|b| format!("{:02x}", b)).collect();
                eprintln!("[{}]   {}", self.map.name, h.join(" "));
            }
        }
        let (resp, after): (Vec<u8>, Option<(u32, Vec<u8>)>) = match cmd {
            CMD_GET_HW_SPEC => (self.hw_spec(), None),
            CMD_MAC_ADDRESS => {
                let mut r = payload.to_vec();
                r.resize(8, 0);
                r[2..8].copy_from_slice(&STA_MAC);
                (r, None)
            }
            CMD_802_11_SCAN => (self.scan_response(), None),
            CMD_802_11_SCAN_EXT => {
                // Scan type 0: the report comes before the command response.
                let report = self.ext_scan_report(payload);
                self.push_event(EVENT_EXT_SCAN_REPORT, &report);
                (payload.get(..4).unwrap_or(&[0; 4]).to_vec(), None)
            }
            CMD_802_11_ASSOCIATE => {
                self.associated = true;
                // ieee_types_assoc_rsp: capability, status 0, AID, then IEs.
                let cap: u16 = 0x0401 | if self.wpa2 { 0x0010 } else { 0 };
                let mut r = cap.to_le_bytes().to_vec();
                r.extend_from_slice(&[0, 0, 0x01, 0xC0]);
                r.extend_from_slice(&[1, 8, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24]);
                eprintln!("[WIFI] associated with '{}'", String::from_utf8_lossy(&self.ssid));
                (r, Some((EVENT_LINK_SENSED, Vec::new())))
            }
            CMD_SUPPLICANT_PMK => {
                // action u16, cache_result u16, TLVs. Set (1) stores the
                // profile, get (0) returns it, clear (2) drops it.
                let action = payload.get(..2).map_or(0, |a| u16::from_le_bytes([a[0], a[1]]));
                match action {
                    1 => { self.supp_profile = payload.get(4..).unwrap_or(&[]).to_vec(); (payload.to_vec(), None) }
                    2 => { self.supp_profile.clear(); (payload.to_vec(), None) }
                    _ => {
                        let mut r = payload.get(..4).unwrap_or(&[0, 0, 0, 0]).to_vec();
                        r.extend_from_slice(&self.supp_profile);
                        (r, None)
                    }
                }
            }
            // HostCmd_DS_TXBUF_CFG {action, buff_size, mp_end_port, reserved}:
            // MLAN derives its SDIO data-port mask from mp_end_port; echoing
            // the request's 0 there leaves it with no data port at all.
            CMD_RECONFIGURE_TX_BUFF => {
                let mut r = payload.to_vec();
                r.resize(8, 0);
                if u16::from_le_bytes([r[2], r[3]]) == 0 { r[2..4].copy_from_slice(&2048u16.to_le_bytes()); }
                r[4..6].copy_from_slice(&self.mp_end_port().to_le_bytes());
                (r, None)
            }
            // tx_rate (rate index: 11 = 54 Mbit/s OFDM), ht_info.
            CMD_TX_RATE_QUERY => (if self.associated { vec![11, 0] } else { vec![0, 0] }, None),
            CMD_802_11_DEAUTHENTICATE => { self.associated = false; (payload.to_vec(), None) }
            CMD_802_11_RSSI_INFO => {
                let mut r = payload.to_vec();
                r.resize(26, 0);
                for i in (6..26).step_by(2) { r[i] = if (i / 2) % 2 == 1 { 0xD8 } else { 0xA6 }; r[i + 1] = 0xFF; }
                (r, None)
            }
            _ => (payload.to_vec(), None),
        };
        let mut body = Vec::with_capacity(8 + resp.len());
        body.extend_from_slice(&(cmd | 0x8000).to_le_bytes());
        body.extend_from_slice(&((8 + resp.len()) as u16).to_le_bytes());
        body.extend_from_slice(&seq.to_le_bytes());
        body.extend_from_slice(&0u16.to_le_bytes()); // result: OK
        body.extend_from_slice(&resp);
        self.push_packet(self.ctrl_queue(), TYPE_CMD, &body);
        if let Some((ev, data)) = after {
            self.push_event(ev, &data);
            // Any security (WPA/WPA2 via the firmware supplicant) or none:
            // the emulated AP accepts the key, so the port opens at once.
            if ev == EVENT_LINK_SENSED { self.push_event(EVENT_PORT_RELEASE, &[]); }
        }
    }

    /// Highest port the host may use: 15 of 16 on the 8782, 32 on the 8977.
    fn mp_end_port(&self) -> u16 {
        if self.map.cmd_port.is_some() { self.map.ports as u16 } else { self.map.ports as u16 - 1 }
    }

    fn hw_spec(&self) -> Vec<u8> {
        let mut r = Vec::new();
        r.extend_from_slice(&2u16.to_le_bytes());      // hw_if_version
        r.extend_from_slice(&self.map.chip_id.to_le_bytes()); // version
        r.extend_from_slice(&0u16.to_le_bytes());
        r.extend_from_slice(&32u16.to_le_bytes());     // num_of_mcast_adr
        r.extend_from_slice(&STA_MAC);                 // permanent_addr
        r.extend_from_slice(&0x30u16.to_le_bytes());   // region_code (ETSI)
        r.extend_from_slice(&1u16.to_le_bytes());      // number_of_antenna
        r.extend_from_slice(&0x0E0B_4B0Eu32.to_le_bytes()); // fw_release_number 14.75.11.14
        r.extend_from_slice(&[0u8; 12]);               // reserved_1..3
        r.extend_from_slice(&self.map.fw_cap.to_le_bytes()); // fw_cap_info
        r.extend_from_slice(&0x0042_0000u32.to_le_bytes()); // dot_11n_dev_cap
        r.push(0x11);                                  // dev_mcs_support 1x1
        r.extend_from_slice(&self.mp_end_port().to_le_bytes()); // mp_end_port
        r.extend_from_slice(&0u16.to_le_bytes());
        r.extend_from_slice(&[0u8; 8]);
        r
    }

    /// One BSS descriptor (legacy SCAN response format).
    fn bss_entry(&self) -> Vec<u8> {
        let mut ies = Vec::new();
        ies.push(0); ies.push(self.ssid.len() as u8); ies.extend_from_slice(&self.ssid);
        ies.extend_from_slice(&[1, 8, 0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24]);
        ies.extend_from_slice(&[3, 1, AP_CHANNEL]);
        ies.extend_from_slice(&[50, 4, 0x30, 0x48, 0x60, 0x6C]);
        if self.wpa2 {
            // RSN IE: version 1, group CCMP, 1 pairwise CCMP, 1 AKM PSK, caps 0.
            ies.extend_from_slice(&[48, 20, 1, 0, 0x00, 0x0F, 0xAC, 4, 1, 0, 0x00, 0x0F, 0xAC, 4,
                                    1, 0, 0x00, 0x0F, 0xAC, 2, 0, 0]);
        }
        let mut e = Vec::new();
        let fixed = 6 + 1 + 8 + 2 + 2;
        e.extend_from_slice(&((fixed + ies.len()) as u16).to_le_bytes());
        e.extend_from_slice(&AP_BSSID);
        e.push(40);                                    // rssi (-40 dBm)
        e.extend_from_slice(&0u64.to_le_bytes());      // timestamp
        e.extend_from_slice(&100u16.to_le_bytes());    // beacon interval
        // ESS | short slot (| privacy for WPA2).
        e.extend_from_slice(&(0x0401u16 | if self.wpa2 { 0x0010 } else { 0 }).to_le_bytes());
        e.extend_from_slice(&ies);
        e
    }

    fn scan_response(&self) -> Vec<u8> {
        let bss = self.bss_entry();
        let mut r = Vec::new();
        r.extend_from_slice(&(bss.len() as u16).to_le_bytes()); // bss_descript_size
        r.push(1);                                               // number_of_sets
        r.extend_from_slice(&bss);
        // TSF TLV (0x0113): 8 bytes per BSS.
        r.extend_from_slice(&0x0113u16.to_le_bytes());
        r.extend_from_slice(&8u16.to_le_bytes());
        r.extend_from_slice(&0u64.to_le_bytes());
        // ChanBand TLV (0x012A): radio_type, chan_num.
        r.extend_from_slice(&0x012Au16.to_le_bytes());
        r.extend_from_slice(&2u16.to_le_bytes());
        r.extend_from_slice(&[0, AP_CHANNEL]);
        r
    }

    /// Rest of the extended scan report event behind the event id: the access
    /// point, if the command's channel list covers it.
    fn ext_scan_report(&self, command: &[u8]) -> Vec<u8> {
        // mwifiex_event_scan_result: more_event u8, reserved[3], buf_size u16,
        // num_of_set u8, then per network the TLVs BSS_SCAN_RSP {bssid, beacon
        // body} and BSS_SCAN_INFO.
        let mut body = Vec::new();
        let channels = find_tlv(command.get(4..).unwrap_or(&[]), TLV_CHAN_LIST);
        let found = channels.is_none_or(|l| l.chunks_exact(7).any(|c| c[0] & 3 == 0 && c[1] == AP_CHANNEL));
        if found {
            let bss = self.bss_entry();
            // The legacy entry has its size in front and the RSSI behind the BSSID.
            let (bssid, beacon) = (&bss[2..8], &bss[9..]);
            body.extend_from_slice(&TLV_BSS_SCAN_RSP.to_le_bytes());
            body.extend_from_slice(&((bssid.len() + beacon.len()) as u16).to_le_bytes());
            body.extend_from_slice(bssid);
            body.extend_from_slice(beacon);
            body.extend_from_slice(&TLV_BSS_SCAN_INFO.to_le_bytes());
            body.extend_from_slice(&16u16.to_le_bytes());
            body.extend_from_slice(&(-40i16).to_le_bytes()); // rssi
            body.extend_from_slice(&(-90i16).to_le_bytes()); // anpi
            body.extend_from_slice(&[0, 0, AP_CHANNEL, 0]);  // channel load, 2.4 GHz, channel
            body.extend_from_slice(&0u64.to_le_bytes());     // tsf
        }
        let mut r = vec![0, 0, 0, 0];
        r.extend_from_slice(&(body.len() as u16).to_le_bytes());
        r.push(u8::from(found));
        r.extend_from_slice(&body);
        r
    }
}

/// Value of the first TLV of type `want`.
fn find_tlv(mut tlvs: &[u8], want: u16) -> Option<&[u8]> {
    while let [t0, t1, l0, l1, rest @ ..] = tlvs {
        let len = u16::from_le_bytes([*l0, *l1]) as usize;
        if u16::from_le_bytes([*t0, *t1]) == want { return rest.get(..len); }
        tlvs = rest.get(len..)?;
    }
    None
}

/// Tiny helper to run a closure on a value and return it.
trait Tap: Sized { fn tap(self, f: impl FnOnce(&Self)) -> Self { f(&self); self } }
impl<T> Tap for T {}

/// Card reply latency in emulated µs (METAEMU_SD8782_LATENCY_US, default 200).
fn upld_latency_us() -> u64 {
    static L: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
    *L.get_or_init(|| std::env::var("METAEMU_SD8782_LATENCY_US").ok().and_then(|v| v.parse().ok()).unwrap_or(200).max(1))
}

fn trace() -> bool {
    static T: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *T.get_or_init(|| crate::env_flag!("METAEMU_TRACE_SD8782"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Net { to_card: Mutex<VecDeque<Vec<u8>>>, sent: Mutex<Vec<Vec<u8>>> }
    impl EthBackend for Net {
        fn send(&self, frame: Vec<u8>) { self.sent.lock().unwrap().push(frame); }
        fn recv(&self) -> Option<Vec<u8>> { self.to_card.lock().unwrap().pop_front() }
    }

    fn card() -> (Sd8782, Arc<Net>) {
        let mut c = Sd8782::new_sd8977();
        let net = Arc::new(Net::default());
        c.attach(net.clone());
        // As the FS2340 driver leaves them: clear on read, all four sources.
        c.cmd52(true, 1, 0x04, 0xFF);
        c.cmd52(true, 1, 0x08, 0xC3);
        (c, net)
    }

    fn read(c: &mut Sd8782, addr: u32, len: usize) -> Vec<u8> {
        c.cmd53_start(false, 1, addr, len, true, false);
        c.cmd53_read(len)
    }

    fn write(c: &mut Sd8782, addr: u32, data: &[u8]) {
        c.cmd53_start(true, 1, addr, data.len(), true, false);
        c.cmd53_feed(data);
        c.cmd53_finish(true, 1, addr, false);
    }

    fn packet(ty: u16, body: &[u8]) -> Vec<u8> {
        let mut p = (body.len() as u16 + 4).to_le_bytes().to_vec();
        p.extend_from_slice(&ty.to_le_bytes());
        p.extend_from_slice(body);
        p.resize(p.len().next_multiple_of(BLOCK), 0);
        p
    }

    /// Send a host command and return the response's {command, result, body}.
    fn command(c: &mut Sd8782, cmd: u16, body: &[u8]) -> (u16, u16, Vec<u8>) {
        let mut b = cmd.to_le_bytes().to_vec();
        b.extend_from_slice(&(body.len() as u16 + 8).to_le_bytes());
        b.extend_from_slice(&[7, 0, 0, 0]);
        b.extend_from_slice(body);
        write(c, IO_PORT | 0x8000, &packet(TYPE_CMD, &b));
        c.tick(c.now_us + 1000);
        assert!(c.interrupt_pending());
        let (ty, r) = control(c);
        assert_eq!(ty, TYPE_CMD);
        assert_eq!(r[4..6], [7, 0]);
        (u16::from_le_bytes([r[0], r[1]]), u16::from_le_bytes([r[6], r[7]]), r[8..].to_vec())
    }

    /// Read the waiting packet from the command port.
    fn control(c: &mut Sd8782) -> (u16, Vec<u8>) {
        let len = u16::from_le_bytes([c.cmd52(false, 1, 0xC0, 0), c.cmd52(false, 1, 0xC1, 0)]) as usize;
        assert!(len > 4);
        let p = read(c, IO_PORT | 0x8000, len.next_multiple_of(BLOCK));
        assert_eq!(u16::from_le_bytes([p[0], p[1]]) as usize, len);
        (u16::from_le_bytes([p[2], p[3]]), p[4..len].to_vec())
    }

    fn bitmap(c: &mut Sd8782) -> u32 {
        u32::from_le_bytes(std::array::from_fn(|i| c.cmd52(false, 1, 0x10 + i as u32, 0)))
    }

    fn frame(tag: u8, len: usize) -> Vec<u8> { vec![tag; len] }

    fn tx(bss: u8, f: &[u8]) -> Vec<u8> {
        let mut b = vec![bss, 0];
        b.extend_from_slice(&(f.len() as u16).to_le_bytes());
        b.extend_from_slice(&24u16.to_le_bytes());
        b.resize(24, 0);
        b.extend_from_slice(f);
        packet(TYPE_DATA, &b)
    }

    #[test]
    fn sd8977_commands_use_the_command_port() {
        let (mut c, _) = card();
        let (cmd, result, spec) = command(&mut c, CMD_GET_HW_SPEC, &[0; 63]);
        assert_eq!((cmd, result), (0x8003, 0));
        assert_eq!(spec[2..4], [0x77, 0x89]);
        assert_eq!(spec[8..14], STA_MAC);
        assert_ne!(u32::from_le_bytes(spec[34..38].try_into().unwrap()) & FW_CAP_SUPPLICANT, 0);
        assert_eq!(bitmap(&mut c), 0); // nothing on the data ports
    }

    #[test]
    fn sd8977_extended_scan_reports_the_network_on_its_channel() {
        let (mut c, _) = card();
        c.ssid = b"net".to_vec();
        for (channel, sets) in [(AP_CHANNEL, 1), (AP_CHANNEL + 1, 0)] {
            let mut b = vec![0; 4];
            b.extend_from_slice(&[0x01, 0x01, 7, 0, 0, channel, 0, 0, 0, 0xC8, 0]);
            let mut cmd = CMD_802_11_SCAN_EXT.to_le_bytes().to_vec();
            cmd.extend_from_slice(&[8 + b.len() as u8, 0, 1, 0, 0, 0]);
            cmd.extend_from_slice(&b);
            write(&mut c, IO_PORT | 0x8000, &packet(TYPE_CMD, &cmd));
            let (ty, e) = control(&mut c);
            assert_eq!((ty, e[0], e[10]), (TYPE_EVENT, EVENT_EXT_SCAN_REPORT as u8, sets));
            assert_eq!(u16::from_le_bytes([e[8], e[9]]) as usize, e.len() - 11);
            if sets == 1 {
                let bss = find_tlv(&e[11..], TLV_BSS_SCAN_RSP).unwrap();
                assert_eq!(bss[..6], AP_BSSID);
                assert_eq!(bss[18..23], *b"\0\x03net"); // behind timestamp, interval, capability
                assert_eq!(find_tlv(&e[11..], TLV_BSS_SCAN_INFO).unwrap()[6], AP_CHANNEL);
            }
            assert_eq!(control(&mut c).0, TYPE_CMD);
        }
    }

    #[test]
    fn sd8977_receives_from_port_0_with_one_packet_per_port() {
        let (mut c, net) = card();
        c.associated = true;
        for i in 0..40 { net.to_card.lock().unwrap().push_back(frame(i, 60 + i as usize)); }
        c.poll_net();
        assert_eq!(bitmap(&mut c), u32::MAX);
        let p = read(&mut c, IO_PORT, 256);
        assert_eq!(p[4 + 20], 0);
        c.tick(1000); // the frames past the 32nd wait for a free port
        assert_eq!(bitmap(&mut c), u32::MAX);
        assert_eq!(read(&mut c, IO_PORT, 256)[4 + 20], 32);
    }

    #[test]
    fn sd8977_aggregated_transfers_carry_one_packet_per_block_group() {
        let (mut c, net) = card();
        c.associated = true;
        net.to_card.lock().unwrap().extend([frame(1, 60), frame(2, 600), frame(3, 60)]);
        c.poll_net();
        assert_eq!(bitmap(&mut c), 0b111);
        // Three ports from port 0: 256 + 768 + 256 bytes.
        let p = read(&mut c, IO_PORT | 0x1000 | 2 << 8, 1280);
        assert_eq!((p[24], p[256 + 24], p[1024 + 24]), (1, 2, 3));
        assert_eq!(bitmap(&mut c), 0);

        let data = [tx(0, &frame(4, 60)), tx(0, &frame(5, 600)), tx(0, &frame(6, 60))].concat();
        write(&mut c, IO_PORT | 0x1000 | 2 << 8 | 31, &data);
        assert_eq!(*net.sent.lock().unwrap(), [frame(4, 60), frame(5, 600), frame(6, 60)]);
    }

    #[test]
    fn sd8782_keeps_port_0_for_control_packets() {
        let mut c = Sd8782::new();
        let net = Arc::new(Net::default());
        c.attach(net.clone());
        c.associated = true;
        net.to_card.lock().unwrap().extend((0..16).map(|i| frame(i, 60)));
        c.poll_net();
        assert_eq!((c.cmd52(false, 1, 0x04, 0), c.cmd52(false, 1, 0x05, 0)), (0xFE, 0xFF));
        assert_eq!(read(&mut c, IO_PORT + 1, 256)[4 + 20], 0);
        assert_eq!(c.ports[1].len(), 1); // the 16th frame wrapped to port 1
    }

    #[test]
    fn sd8977_access_point_frames_stay_off_the_network() {
        let (mut c, net) = card();
        c.associated = true;
        write(&mut c, IO_PORT, &tx(BSS_TYPE_UAP, &frame(1, 60)));
        assert!(net.sent.lock().unwrap().is_empty());
        write(&mut c, IO_PORT + 1, &tx(0, &frame(2, 60)));
        assert_eq!(net.sent.lock().unwrap().len(), 1);
    }
}
