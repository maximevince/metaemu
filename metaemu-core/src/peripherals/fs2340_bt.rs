//! Bluetooth half of the 88W8977 combo card in the FS2340 radios (SDIO
//! function 2).
//!
//! The transport follows the public Linux driver (btmrvl_sdio, the 8977
//! register map) and matches what the radio's own driver touches: 0x00
//! (writes only when the I/O port reads back as 0), 0x04, 0x08, 0x0c, 0xd8,
//! 0xe4..0xe6, 0xe8/0xe9 and 0xeb. HCI packets travel through the I/O port as
//! `{u24 length, u8 type, payload}`, where the length includes this header.
//!
//! The controller itself is in `fs2340_hci`. `METAEMU_TRACE_BT=1` logs the
//! packets in both directions, `METAEMU_TRACE_BT=2` the registers as well.

use super::fs2340_hci::{HciController, Packet};
use std::collections::VecDeque;

const HOST_INT_RSR: usize = 0x04;
const HOST_INT_MASK: usize = 0x08;
const HOST_INT_STATUS: usize = 0x0c;
const CARD_STATUS: usize = 0x5c;
const IO_PORT_REG: usize = 0xe4;
const FW_STATUS: usize = 0xe8;
const RX_LEN: usize = 0xea;
const RX_UNIT: usize = 0xeb;

const UP_LD: u8 = 1 << 0; // packet waiting for the host
const DN_LD: u8 = 1 << 1; // card can take the next packet

const FW_READY: [u8; 2] = [0xdc, 0xfe];
/// Address published in 0xe4..0xe6, as on function 1.
const IO_PORT: u32 = 0x1_0000;
/// Shift of the length register. The driver reads it from the card; the value
/// of a real card is not known. 3 covers the largest ACL packet.
const RX_UNIT_SHIFT: u8 = 3;
/// Time between a transfer and the card's interrupt.
const LATENCY_US: u64 = 200;

pub(crate) struct BtFunction {
    regs: [u8; 256],
    /// Framed packets for the host, the front one announced in `RX_LEN`.
    to_host: VecDeque<Vec<u8>>,
    up_ld_at: Option<u64>,
    dn_ld_at: Option<u64>,
    now_us: u64,
    pub(crate) hci: HciController,
}

impl BtFunction {
    pub(crate) fn new() -> Self {
        let mut card = Self {
            regs: [0; 256], to_host: VecDeque::new(), up_ld_at: None, dn_ld_at: None,
            now_us: 0, hci: HciController::new(),
        };
        card.reset();
        card
    }

    /// Card reset (CMD0). The combo firmware is modelled as already running.
    pub(crate) fn reset(&mut self) {
        self.regs = [0; 256];
        self.regs[CARD_STATUS] = 0x0b;
        self.regs[IO_PORT_REG..IO_PORT_REG + 3].copy_from_slice(&IO_PORT.to_le_bytes()[..3]);
        self.regs[FW_STATUS..FW_STATUS + 2].copy_from_slice(&FW_READY);
        self.regs[RX_UNIT] = RX_UNIT_SHIFT;
        self.to_host.clear();
        self.up_ld_at = None;
        self.dn_ld_at = None;
        self.hci.power_on();
    }

    pub(crate) fn interrupt_pending(&self) -> bool {
        self.regs[HOST_INT_STATUS] & self.regs[HOST_INT_MASK] != 0
    }

    pub(crate) fn read(&mut self, addr: usize) -> u8 {
        let Some(&value) = self.regs.get(addr) else { return 0xff };
        if addr == HOST_INT_STATUS {
            self.regs[addr] &= !self.regs[HOST_INT_RSR]; // read to clear
        }
        if trace() >= 2 { eprintln!("[BT] read {addr:#04x} = {value:#04x}"); }
        value
    }

    pub(crate) fn write(&mut self, addr: usize, value: u8) {
        if trace() >= 2 { eprintln!("[BT] write {addr:#04x} = {value:#04x}"); }
        match addr {
            HOST_INT_STATUS => self.regs[addr] &= value, // write 0 to clear
            CARD_STATUS | IO_PORT_REG..=RX_UNIT => {}
            0..=0xff => self.regs[addr] = value,
            _ => {}
        }
    }

    /// CMD53 read. Port reads take one packet, padded to the transfer size.
    pub(crate) fn read_block(&mut self, addr: u32, total: usize) -> Vec<u8> {
        if addr & IO_PORT == 0 {
            return (0..total).map(|i| self.read(addr as usize + i)).collect();
        }
        let mut packet = self.to_host.pop_front().unwrap_or_default();
        if packet.len() > total || packet.is_empty() {
            eprintln!("[BT] host read {total} bytes, packet has {}", packet.len());
        }
        packet.resize(total, 0);
        self.regs[RX_LEN] = 0;
        self.up_ld_at = None;
        self.schedule_up_ld();
        packet
    }

    /// CMD53 write.
    pub(crate) fn write_block(&mut self, addr: u32, data: &[u8]) {
        if addr & IO_PORT == 0 {
            for (i, &byte) in data.iter().enumerate() { self.write(addr as usize + i, byte); }
            return;
        }
        let length = match data {
            [a, b, c, ..] => usize::from(*a) | usize::from(*b) << 8 | usize::from(*c) << 16,
            _ => 0,
        };
        if data.len() < 4 || !(4..=data.len()).contains(&length) {
            eprintln!("[BT] bad packet header {:02x?}", &data[..data.len().min(8)]);
        } else {
            if trace() >= 1 { eprintln!("[BT] {} us host type {} {:02x?}", self.now_us, data[3], &data[4..length]); }
            self.hci.host_packet(data[3], &data[4..length], self.now_us);
        }
        self.dn_ld_at = Some(self.now_us + LATENCY_US);
    }

    pub(crate) fn tick(&mut self, now_us: u64) {
        self.now_us = now_us;
        while let Some(Packet { kind, data }) = self.hci.poll(now_us) {
            if trace() >= 1 { eprintln!("[BT] {now_us} us card type {kind} {data:02x?}"); }
            let length = (data.len() + 4) as u32;
            let mut frame = length.to_le_bytes()[..3].to_vec();
            frame.push(kind);
            frame.extend_from_slice(&data);
            self.to_host.push_back(frame);
        }
        self.schedule_up_ld();
        if self.dn_ld_at.is_some_and(|at| now_us >= at) {
            self.dn_ld_at = None;
            self.regs[HOST_INT_STATUS] |= DN_LD;
        }
        if self.up_ld_at.is_some_and(|at| now_us >= at) {
            self.up_ld_at = None;
            if let Some(packet) = self.to_host.front() {
                self.regs[RX_LEN] = packet.len().div_ceil(1 << RX_UNIT_SHIFT) as u8;
                self.regs[HOST_INT_STATUS] |= UP_LD;
            }
        }
    }

    /// Announce the front packet unless the host was already told about it.
    fn schedule_up_ld(&mut self) {
        if !self.to_host.is_empty() && self.regs[RX_LEN] == 0 && self.up_ld_at.is_none() {
            self.up_ld_at = Some(self.now_us + LATENCY_US);
        }
    }
}

fn trace() -> u8 {
    static LEVEL: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    *LEVEL.get_or_init(|| std::env::var("METAEMU_TRACE_BT").ok().and_then(|v| v.parse().ok()).unwrap_or(0))
}
