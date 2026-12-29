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
}

/// 88W8782 (mwifiex `mwifiex_reg_sd87xx`).
static SD87XX: RegMap = RegMap {
    name: "SD8782",
    host_int_rsr: 0x01, host_int_mask: 0x02, host_int_status: 0x03,
    rd_bitmap: 0x04, wr_bitmap: 0x06, bitmap_len: 2, rd_len_p0: 0x08,
    card_status: 0x30, fw_status: 0x60, io_port: 0x78,
    functions: 0, // what the older boards were brought up with
    cmd_port: None, up_ld_cmd: UP_LD, dn_ld_cmd: DN_LD,
    ports: 16, chip_id: 0x8782,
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
    ports: 32, chip_id: 0x8977,
};

/// I/O port base published in 0x78..0x7A (CMD53 address of port 0).
const IO_PORT: u32 = 0x10000;

const UP_LD: u8 = 1 << 0; // card -> host data ready
const DN_LD: u8 = 1 << 1; // card ready for the next host write
const CARD_IO_READY: u8 = 0x08;
const DN_LD_CARD_RDY: u8 = 0x01;
const UP_LD_CARD_RDY: u8 = 0x02;
const FW_READY: u16 = 0xFEDC;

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
    f2_regs: Vec<u8>,
    /// Packets waiting on each read port (complete SDIO packets).
    ports: [std::collections::VecDeque<Vec<u8>>; MAX_PORTS + 1],
    map: &'static RegMap,
    /// Next data read port to use (1..15).
    next_rd_port: usize,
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
            f2_regs: vec![0; 256],
            ports: std::array::from_fn(|_| Default::default()),
            map,
            next_rd_port: 1,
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
        // Function 2: Bluetooth, sharing the combo firmware that already runs.
        self.f2_regs.iter_mut().for_each(|b| *b = 0);
        self.f2_regs[self.map.fw_status] = FW_READY as u8;
        self.f2_regs[self.map.fw_status + 1] = (FW_READY >> 8) as u8;
        for q in self.ports.iter_mut() { q.clear(); }
        self.next_rd_port = 1;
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
        let queued: usize = self.ports[1..].iter().map(|q| q.len()).sum();
        let mut room = 32usize.saturating_sub(queued);
        while room > 0 {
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
            self.next_rd_port = if port >= self.map.ports - 1 { 1 } else { port + 1 };
            if trace() { eprintln!("[{}] RX frame {}B -> port {}", self.map.name, f.len(), port); }
            self.push_packet(port, TYPE_DATA, &body);
            room -= 1;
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
            0 if addr == 0x05 => u8::from(self.interrupt_pending()) << 1,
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
            2 if self.map.functions >= 2 => *self.f2_regs.get(addr).unwrap_or(&0xFF),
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
            2 if addr < self.f2_regs.len() && !(self.map.fw_status..self.map.fw_status + 2).contains(&addr) => self.f2_regs[addr] = val,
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

    /// Data for a CMD53 read of `total` bytes.
    pub fn cmd53_read(&mut self, total: usize) -> Vec<u8> {
        let Some(x) = self.xfer.as_ref() else { return vec![0xFF; total] };
        if x.write { return vec![0xFF; total]; }
        let (func, addr, op_inc) = (x.func, x.addr, x.op_inc);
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
                self.update_rd_regs();
                let up_ld = self.up_ld_bits();
                self.f1_regs[self.map.host_int_status] &= !(UP_LD | self.map.up_ld_cmd) | up_ld;
                if up_ld == 0 {
                } else if self.upld_deadline.is_none() {
                    // More packets queued: interrupt again for the next one.
                    self.upld_deadline = Some(self.now_us + upld_latency_us());
                }
                self.update_irq();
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
        if func == 1 {
            if let Some(port) = self.port_of(addr) {
                self.host_packet(port, &data);
                self.f1_regs[self.map.host_int_status] |= if port == CMD_PORT { self.map.dn_ld_cmd } else { DN_LD };
                self.update_irq();
                return;
            }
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

    pub(crate) fn functions(&self) -> u8 { self.map.functions }

    /// Level of the card's interrupt output, gated by the CCCR master and
    /// function-1 interrupt enables.
    pub(crate) fn interrupt_output(&self) -> bool {
        self.f0_regs[0x04] & 3 == 3 && self.interrupt_pending()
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
            eprintln!("[{}] CMD {:#06x} seq {} ({}B)", self.map.name, cmd, seq, c.len());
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
            CMD_802_11_SCAN_EXT => (payload.to_vec(), Some((EVENT_EXT_SCAN_REPORT, self.ext_scan_report()))),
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
        r.extend_from_slice(&0x0000_0B03u32.to_le_bytes()); // fw_cap_info: bg + n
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

    fn ext_scan_report(&self) -> Vec<u8> {
        // mwifiex_event_scan_result: event_id u16, bss_index u8, bss_type u8,
        // more_event u8, reserved[3], buf_size u16, num_of_set u8, then
        // {TLV 0x0101 BSS_SCAN_RSP(ies...)} + {TLV 0x0102 BSS_SCAN_INFO}.
        let bss = self.bss_entry();
        let mut body = Vec::new();
        body.extend_from_slice(&0x0101u16.to_le_bytes());
        body.extend_from_slice(&((bss.len() - 2) as u16).to_le_bytes());
        body.extend_from_slice(&bss[2..]);
        body.extend_from_slice(&0x0102u16.to_le_bytes());
        body.extend_from_slice(&14u16.to_le_bytes());
        body.extend_from_slice(&(-40i16).to_le_bytes()); // rssi
        body.extend_from_slice(&(-90i16).to_le_bytes()); // anpi
        body.push(AP_CHANNEL); body.push(0);             // cca busy fraction, radio type
        body.extend_from_slice(&[0, AP_CHANNEL]);        // band, channel
        body.extend_from_slice(&0u64.to_le_bytes()[..6]); // tsf (partial)
        let mut r = vec![0, 0, 0, 0, 0, 0];
        r.extend_from_slice(&(body.len() as u16).to_le_bytes());
        r.push(1);
        r.extend_from_slice(&body);
        r
    }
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
