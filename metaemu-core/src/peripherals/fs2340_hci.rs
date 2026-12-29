//! Bluetooth controller of the FS2340 radios behind the HCI transport.
//!
//! Classic (BR/EDR) only. The firmware's host stack holds no LE opcode and
//! none is sent, so LE commands get the same "unknown command" answer as any
//! other command that is not modelled. Commands, events and error codes follow
//! the Bluetooth Core Specification, volume 4 part E. The identity values
//! (address, version, features, buffer sizes) are plausible for an 88W8977
//! but were not read from a real card.
//!
//! The radio end of a link is this controller; the far end is a scripted
//! phone (`fs2340_bt_phone`). One ACL link at a time, no SCO.

use super::fs2340_bt_phone::{Action, Phone, PHONE_ADDR, PHONE_CLASS, PHONE_NAME};
use std::collections::{BTreeMap, VecDeque};

const HCI_COMMAND: u8 = 1;
const HCI_ACL: u8 = 2;
const HCI_EVENT: u8 = 4;
/// btmrvl sends Marvell's own commands with this type.
const MRVL_VENDOR: u8 = 0xfe;

pub(crate) type Address = [u8; 6]; // little endian, as on the wire

/// Locally chosen, one above the Wi-Fi address (00:22:61:4d:45:02).
const LOCAL_ADDR: Address = [0x02, 0x45, 0x4d, 0x61, 0x22, 0x00];
const ACL_LENGTH: usize = 1021;
const ACL_BUFFERS: usize = 7;
const HANDLE: u16 = 1;

const COMMAND_US: u64 = 300;
/// Paging, LMP exchanges and similar steps with the far end.
const AIR_US: u64 = 20_000;

mod status {
    pub const OK: u8 = 0x00;
    pub const UNKNOWN_COMMAND: u8 = 0x01;
    pub const NO_CONNECTION: u8 = 0x02;
    pub const PAGE_TIMEOUT: u8 = 0x04;
    pub const AUTHENTICATION_FAILURE: u8 = 0x05;
    pub const KEY_MISSING: u8 = 0x06;
    pub const DISALLOWED: u8 = 0x0c;
    pub const INVALID_PARAMETERS: u8 = 0x12;
    pub const REMOTE_USER_TERMINATED: u8 = 0x13;
    pub const LOCAL_HOST_TERMINATED: u8 = 0x16;
}

mod event {
    pub const CONNECTION_COMPLETE: u8 = 0x03;
    pub const CONNECTION_REQUEST: u8 = 0x04;
    pub const DISCONNECTION_COMPLETE: u8 = 0x05;
    pub const AUTHENTICATION_COMPLETE: u8 = 0x06;
    pub const REMOTE_NAME: u8 = 0x07;
    pub const ENCRYPTION_CHANGE: u8 = 0x08;
    pub const COMMAND_COMPLETE: u8 = 0x0e;
    pub const COMMAND_STATUS: u8 = 0x0f;
    pub const ROLE_CHANGE: u8 = 0x12;
    pub const COMPLETED_PACKETS: u8 = 0x13;
    pub const PIN_REQUEST: u8 = 0x16;
    pub const LINK_KEY_REQUEST: u8 = 0x17;
    pub const LINK_KEY: u8 = 0x18;
    pub const IO_CAPABILITY_REQUEST: u8 = 0x31;
    pub const IO_CAPABILITY_RESPONSE: u8 = 0x32;
    pub const USER_CONFIRMATION: u8 = 0x33;
    pub const PAIRING_COMPLETE: u8 = 0x36;
}

const SET_EVENT_MASK: u16 = 0x0c01;
const WRITE_PAGE_TIMEOUT: u16 = 0x0c18;
const WRITE_SCAN_ENABLE: u16 = 0x0c1a;
const WRITE_CLASS: u16 = 0x0c24;
const WRITE_NAME: u16 = 0x0c13;
const WRITE_SSP_MODE: u16 = 0x0c56;

/// Plain stored parameters: write opcode, read opcode (0 = none), length and
/// the first bytes of the reset value (the rest is 0).
const SETTINGS: &[(u16, u16, usize, &[u8])] = &[
    (SET_EVENT_MASK, 0, 8, &[0xff, 0xff, 0xff, 0xff, 0xff, 0x1f]),
    (0x0c63, 0, 8, &[]), // event mask page 2
    (WRITE_NAME, 0x0c14, 248, &[]),
    (0x0c16, 0x0c15, 2, &[0xa0, 0x1f]), // connection accept timeout
    (WRITE_PAGE_TIMEOUT, 0x0c17, 2, &[0x00, 0x20]),
    (WRITE_SCAN_ENABLE, 0x0c19, 1, &[]),
    (0x0c1c, 0x0c1b, 4, &[0x00, 0x08, 0x12, 0x00]), // page scan activity
    (0x0c1e, 0x0c1d, 4, &[0x00, 0x10, 0x12, 0x00]), // inquiry scan activity
    (WRITE_CLASS, 0x0c23, 3, &[]),
    (0x0c26, 0x0c25, 2, &[0x60, 0x00]), // voice setting
    (0x0c45, 0x0c44, 1, &[]), // inquiry mode
    (0x0c52, 0x0c51, 241, &[]), // FEC flag and extended inquiry response
    (WRITE_SSP_MODE, 0x0c55, 1, &[]),
    (0x0c7a, 0x0c79, 1, &[]), // Secure Connections host support
    (0x080f, 0x080e, 2, &[]), // default link policy
];

pub(crate) struct Packet { pub kind: u8, pub data: Vec<u8> }

#[derive(Clone, Copy, PartialEq, Debug)]
enum LinkState { Idle, Requested, Connecting, Up }

/// Authentication steps that wait for a reply from the host.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Auth { Idle, WaitKey, WaitPin, WaitIo, WaitConfirm }

pub(crate) struct HciController {
    out: VecDeque<(u64, Packet)>,
    settings: Vec<Vec<u8>>,
    link: LinkState,
    auth: Auth,
    /// The host started the authentication, so it gets the complete event.
    host_auth: bool,
    encrypted: bool,
    /// Keys the phone holds. They survive an HCI reset: the phone is a
    /// different device.
    phone_keys: BTreeMap<Address, [u8; 16]>,
    /// The host's IO capability and authentication requirements.
    host_io: [u8; 3],
    acl_in_use: usize,
    completed: VecDeque<u64>,
    /// L2CAP frame being reassembled from the host's ACL packets.
    partial: Vec<u8>,
    air_free_at: u64,
    pub(crate) phone: Phone,
}

impl HciController {
    pub(crate) fn new() -> Self {
        Self::with_phone(Phone::from_env())
    }

    fn with_phone(phone: Phone) -> Self {
        let mut hci = Self {
            out: VecDeque::new(), settings: Vec::new(), link: LinkState::Idle, auth: Auth::Idle,
            host_auth: false, encrypted: false, phone_keys: BTreeMap::new(), host_io: [3, 0, 0],
            acl_in_use: 0, completed: VecDeque::new(), partial: Vec::new(), air_free_at: 0, phone,
        };
        hci.power_on();
        hci
    }

    /// Return to the state after power-up or HCI Reset.
    pub(crate) fn power_on(&mut self) {
        self.out.clear();
        self.settings = SETTINGS.iter().map(|&(_, _, length, start)| {
            let mut value = start.to_vec();
            value.resize(length, 0);
            value
        }).collect();
        if self.link != LinkState::Idle { self.phone.disconnected(); }
        self.drop_link();
        self.air_free_at = 0;
    }

    fn drop_link(&mut self) {
        self.link = LinkState::Idle;
        self.auth = Auth::Idle;
        self.host_auth = false;
        self.encrypted = false;
        self.acl_in_use = 0;
        self.completed.clear();
        self.partial.clear();
    }

    fn setting(&self, write_opcode: u16) -> &[u8] {
        let index = SETTINGS.iter().position(|s| s.0 == write_opcode).expect("listed in SETTINGS");
        &self.settings[index]
    }

    // ---- packets to the host -------------------------------------------

    fn send(&mut self, at: u64, kind: u8, data: Vec<u8>) {
        // Packets leave in order.
        let at = self.out.back().map_or(at, |last| at.max(last.0));
        self.out.push_back((at, Packet { kind, data }));
    }

    fn event(&mut self, at: u64, code: u8, parameters: &[u8]) {
        // Bit n of the mask enables event n + 1. These three cannot be masked.
        let mask = u64::from_le_bytes(self.setting(SET_EVENT_MASK).try_into().unwrap());
        let always = matches!(code, event::COMMAND_COMPLETE | event::COMMAND_STATUS | event::COMPLETED_PACKETS);
        if !always && mask >> (code - 1) & 1 == 0 { return; }
        let mut data = vec![code, parameters.len() as u8];
        data.extend_from_slice(parameters);
        self.send(at, HCI_EVENT, data);
    }

    fn complete(&mut self, now: u64, opcode: u16, result: &[u8]) {
        let [low, high] = opcode.to_le_bytes();
        self.event(now + COMMAND_US, event::COMMAND_COMPLETE, &[&[1, low, high], result].concat());
    }

    fn command_status(&mut self, now: u64, opcode: u16, status: u8) {
        let [low, high] = opcode.to_le_bytes();
        self.event(now + COMMAND_US, event::COMMAND_STATUS, &[status, 1, low, high]);
    }

    /// Next packet that is due for the host. Also advances the phone.
    pub(crate) fn poll(&mut self, now: u64) -> Option<Packet> {
        if self.completed.front().is_some_and(|&at| now >= at) {
            self.completed.pop_front();
            self.acl_in_use -= 1;
            let [low, high] = HANDLE.to_le_bytes();
            self.event(now, event::COMPLETED_PACKETS, &[1, low, high, 1, 0]);
        }
        while let Some(action) = self.phone.poll(now) { self.phone_action(action, now); }
        if self.out.front().is_some_and(|(at, _)| now >= *at) {
            return self.out.pop_front().map(|(_, packet)| packet);
        }
        None
    }

    // ---- packets from the host -----------------------------------------

    pub(crate) fn host_packet(&mut self, kind: u8, data: &[u8], now: u64) {
        match (kind, data) {
            (HCI_COMMAND | MRVL_VENDOR, [low, high, length, parameters @ ..]) => {
                let opcode = u16::from_le_bytes([*low, *high]);
                match parameters.get(..usize::from(*length)) {
                    Some(parameters) => self.command(opcode, parameters, now),
                    None => self.complete(now, opcode, &[status::INVALID_PARAMETERS]),
                }
            }
            (HCI_ACL, [a, b, c, d, payload @ ..]) => {
                let header = u16::from_le_bytes([*a, *b]);
                let length = usize::from(u16::from_le_bytes([*c, *d]));
                if length > payload.len() || length > ACL_LENGTH {
                    eprintln!("[BT] bad ACL length {length}");
                    return;
                }
                self.host_acl(header, &payload[..length], now);
            }
            _ => eprintln!("[BT] packet type {kind} ignored"),
        }
    }

    fn host_acl(&mut self, header: u16, payload: &[u8], now: u64) {
        if self.link != LinkState::Up || header & 0xfff != HANDLE { return; }
        self.acl_in_use += 1;
        if self.acl_in_use > ACL_BUFFERS {
            eprintln!("[BT] the host sent more ACL packets than the controller has buffers");
        }
        let at = self.air_time(now, payload.len());
        self.completed.push_back(at);
        if header >> 12 & 3 != 1 { self.partial.clear(); } // 1 = continuation
        self.partial.extend_from_slice(payload);
        let Some(&[a, b, c, d]) = self.partial.first_chunk::<4>() else { return };
        let length = usize::from(u16::from_le_bytes([a, b]));
        if self.partial.len() >= 4 + length {
            let frame = std::mem::take(&mut self.partial);
            self.phone.l2cap(u16::from_le_bytes([c, d]), &frame[4..4 + length], now);
        }
    }

    /// Time at which `bytes` have crossed the 2 Mbit/s air link.
    fn air_time(&mut self, now: u64, bytes: usize) -> u64 {
        self.air_free_at = self.air_free_at.max(now) + 1250 + bytes as u64 * 4;
        self.air_free_at
    }

    fn command(&mut self, opcode: u16, p: &[u8], now: u64) {
        use status::*;
        for (i, &(write, read, length, _)) in SETTINGS.iter().enumerate() {
            if opcode == write {
                let ok = p.len() == length;
                if ok { self.settings[i].copy_from_slice(p); }
                return self.complete(now, opcode, &[if ok { OK } else { INVALID_PARAMETERS }]);
            }
            if opcode == read && read != 0 {
                let result = [&[OK][..], &self.settings[i]].concat();
                return self.complete(now, opcode, &result);
            }
        }
        // Commands that name the far end.
        let address: Option<Address> = p.first_chunk().copied();
        let is_phone = address == Some(PHONE_ADDR);
        let with_address = |code: u8| [&[code][..], &address.unwrap_or_default()].concat();
        let at = now + AIR_US;
        match opcode {
            0x0c03 => { // Reset
                self.power_on();
                self.complete(now, opcode, &[OK]);
            }
            0x1001 => self.complete(now, opcode, &[OK, 8, 0, 0, 8, 72, 0, 0, 0]), // 4.2, Marvell
            0x1003 => self.complete(now, opcode, &[OK, 0xff, 0xfe, 0x8f, 0xfe, 0xdb, 0xff, 0x5b, 0x87]),
            0x1005 => {
                let [low, high] = (ACL_LENGTH as u16).to_le_bytes();
                self.complete(now, opcode, &[OK, low, high, 60, ACL_BUFFERS as u8, 0, 8, 0]);
            }
            0x1009 => self.complete(now, opcode, &[&[OK][..], &LOCAL_ADDR].concat()),
            // Marvell: read firmware revision, four bytes, lowest first.
            0xfc0f => self.complete(now, opcode, &[OK, 0, 0, 0, 1]),

            0x0405 => { // Create Connection
                if self.link != LinkState::Idle { return self.command_status(now, opcode, DISALLOWED); }
                self.command_status(now, opcode, OK);
                if is_phone && self.phone.in_range() {
                    self.link = LinkState::Connecting;
                    self.link_up(at, now, false);
                } else {
                    let slots = u16::from_le_bytes(self.setting(WRITE_PAGE_TIMEOUT).try_into().unwrap());
                    let result = [&[PAGE_TIMEOUT, 0, 0][..], &address.unwrap_or_default(), &[1, 0]].concat();
                    self.event(now + u64::from(slots) * 625, event::CONNECTION_COMPLETE, &result);
                }
            }
            0x0408 => { // Create Connection Cancel: paging has always finished
                let result = with_address(NO_CONNECTION);
                self.complete(now, opcode, &result);
            }
            0x0409 => { // Accept Connection Request
                if self.link != LinkState::Requested || !is_phone {
                    return self.command_status(now, opcode, NO_CONNECTION);
                }
                self.command_status(now, opcode, OK);
                if p.get(6) == Some(&0) { // become central
                    let result = [&[OK][..], &PHONE_ADDR, &[0]].concat();
                    self.event(at, event::ROLE_CHANGE, &result);
                }
                self.link_up(at, now, true);
            }
            0x040a => { // Reject Connection Request
                if self.link != LinkState::Requested { return self.command_status(now, opcode, NO_CONNECTION); }
                self.command_status(now, opcode, OK);
                let reason = p.get(6).copied().unwrap_or(0x0f);
                let result = [&[reason, 0, 0][..], &PHONE_ADDR, &[1, 0]].concat();
                self.event(at, event::CONNECTION_COMPLETE, &result);
                self.drop_link();
                self.phone.disconnected();
            }
            0x0419 => { // Remote Name Request
                self.command_status(now, opcode, OK);
                let found = is_phone && self.phone.in_range();
                let mut result = with_address(if found { OK } else { PAGE_TIMEOUT });
                if found { result.extend_from_slice(PHONE_NAME.as_bytes()); }
                result.resize(255, 0);
                self.event(at, event::REMOTE_NAME, &result);
            }

            // Pairing replies carry an address and complete with it.
            0x040b | 0x040c | 0x040d | 0x040e | 0x042b | 0x042c | 0x042d | 0x0434 => {
                let expected = match opcode {
                    0x040b | 0x040c => Auth::WaitKey,
                    0x040d | 0x040e => Auth::WaitPin,
                    0x042b | 0x0434 => Auth::WaitIo,
                    _ => Auth::WaitConfirm,
                };
                let ok = is_phone && self.auth == expected;
                let result = with_address(if ok { OK } else { DISALLOWED });
                self.complete(now, opcode, &result);
                if ok { self.pairing_reply(opcode, &p[6..], now); }
            }

            // From here on the commands start with the connection handle.
            0x0406 | 0x0411 | 0x0413 | 0x1403 | 0x1405 | 0x1408 => {
                let handle = p.first_chunk().map(|&h| u16::from_le_bytes(h));
                let handle_ok = self.link == LinkState::Up && handle == Some(HANDLE);
                let [low, high] = HANDLE.to_le_bytes();
                match opcode {
                    0x1403 | 0x1405 | 0x1408 => { // link quality, RSSI, key size
                        let value = match opcode { 0x1403 => 0xff, 0x1405 => 0, _ => 16 };
                        let status = if handle_ok { OK } else { NO_CONNECTION };
                        self.complete(now, opcode, &[status, low, high, value]);
                    }
                    _ if !handle_ok => self.command_status(now, opcode, NO_CONNECTION),
                    0x0406 => {
                        self.command_status(now, opcode, OK);
                        self.event(at, event::DISCONNECTION_COMPLETE, &[OK, low, high, LOCAL_HOST_TERMINATED]);
                        self.drop_link();
                        self.phone.disconnected();
                    }
                    0x0411 => {
                        self.command_status(now, opcode, OK);
                        self.host_auth = true;
                        self.auth = Auth::WaitKey;
                        self.event(at, event::LINK_KEY_REQUEST, &PHONE_ADDR);
                    }
                    _ => {
                        self.command_status(now, opcode, OK);
                        let on = u8::from(p.get(2) == Some(&1));
                        self.encryption(at, on != 0);
                    }
                }
            }
            _ if opcode >> 10 == 0x3f => {
                eprintln!("[BT] vendor command {opcode:#06x} {p:02x?} accepted without a model");
                self.complete(now, opcode, &[OK]);
            }
            _ => {
                eprintln!("[BT] command {opcode:#06x} {p:02x?} is not modelled");
                self.complete(now, opcode, &[UNKNOWN_COMMAND]);
            }
        }
    }

    // ---- link and pairing ----------------------------------------------

    fn link_up(&mut self, at: u64, now: u64, by_phone: bool) {
        let [low, high] = HANDLE.to_le_bytes();
        self.link = LinkState::Up;
        let result = [&[status::OK, low, high][..], &PHONE_ADDR, &[1, 0]].concat();
        self.event(at, event::CONNECTION_COMPLETE, &result);
        self.phone.connected(at.max(now), by_phone);
    }

    fn encryption(&mut self, at: u64, on: bool) {
        let [low, high] = HANDLE.to_le_bytes();
        self.encrypted = on;
        self.event(at, event::ENCRYPTION_CHANGE, &[status::OK, low, high, u8::from(on)]);
        if on { self.phone.secured(at); }
    }

    /// Start pairing: numeric comparison, or a PIN if the host left Secure
    /// Simple Pairing off.
    fn start_pairing(&mut self, at: u64) {
        if self.setting(WRITE_SSP_MODE)[0] == 0 {
            self.auth = Auth::WaitPin;
            return self.event(at, event::PIN_REQUEST, &PHONE_ADDR);
        }
        self.auth = Auth::WaitIo;
        // The initiator's capabilities travel first.
        if !self.host_auth { self.send_phone_io(at); }
        self.event(at, event::IO_CAPABILITY_REQUEST, &PHONE_ADDR);
    }

    fn send_phone_io(&mut self, at: u64) {
        // DisplayYesNo, no out-of-band data, general bonding with MITM.
        let result = [&PHONE_ADDR[..], &[1, 0, 5]].concat();
        self.event(at, event::IO_CAPABILITY_RESPONSE, &result);
    }

    fn pairing_reply(&mut self, opcode: u16, p: &[u8], now: u64) {
        let at = now + AIR_US;
        match opcode {
            0x040b => {
                let known = self.phone_keys.get(&LOCAL_ADDR).is_some_and(|key| key[..] == *p);
                if known { self.authenticated(at, status::OK) } else { self.authenticated(at, status::KEY_MISSING) }
            }
            0x040c => self.start_pairing(at),
            0x040d => self.new_key(at, 0),
            0x042b => {
                self.host_io.copy_from_slice(&p[..3]);
                if self.host_auth { self.send_phone_io(at); }
                self.auth = Auth::WaitConfirm;
                let result = [&PHONE_ADDR[..], &123_456u32.to_le_bytes()].concat();
                self.event(at, event::USER_CONFIRMATION, &result);
            }
            0x042c => {
                let result = [&[status::OK][..], &PHONE_ADDR].concat();
                self.event(at, event::PAIRING_COMPLETE, &result);
                // NoInputNoOutput gives "just works": an unauthenticated key.
                self.new_key(at, if self.host_io[0] == 3 { 4 } else { 5 });
            }
            0x042d | 0x0434 => {
                let result = [&[status::AUTHENTICATION_FAILURE][..], &PHONE_ADDR].concat();
                self.event(at, event::PAIRING_COMPLETE, &result);
                self.authenticated(at, status::AUTHENTICATION_FAILURE);
            }
            _ => self.authenticated(at, status::KEY_MISSING),
        }
    }

    fn new_key(&mut self, at: u64, key_type: u8) {
        let key: [u8; 16] = std::array::from_fn(|i| 0x5a ^ (i as u8).wrapping_mul(37));
        self.phone_keys.insert(LOCAL_ADDR, key);
        let result = [&PHONE_ADDR[..], &key, &[key_type]].concat();
        self.event(at, event::LINK_KEY, &result);
        self.authenticated(at, status::OK);
    }

    fn authenticated(&mut self, at: u64, status: u8) {
        self.auth = Auth::Idle;
        let [low, high] = HANDLE.to_le_bytes();
        if self.host_auth {
            // The host decides what follows, normally encryption.
            self.host_auth = false;
            self.event(at, event::AUTHENTICATION_COMPLETE, &[status, low, high]);
        } else if status == status::OK {
            self.encryption(at, true);
        } else {
            self.phone_hangs_up(at, status::AUTHENTICATION_FAILURE);
        }
    }

    fn phone_hangs_up(&mut self, at: u64, reason: u8) {
        if self.link != LinkState::Up { return; }
        let [low, high] = HANDLE.to_le_bytes();
        self.drop_link();
        self.event(at, event::DISCONNECTION_COMPLETE, &[status::OK, low, high, reason]);
        self.phone.disconnected();
    }

    fn phone_action(&mut self, action: Action, now: u64) {
        match action {
            Action::Look => {
                let name = self.setting(WRITE_NAME);
                let end = name.iter().position(|&b| b == 0).unwrap_or(name.len());
                let scan = self.setting(WRITE_SCAN_ENABLE)[0];
                eprintln!("[BT] phone looks for the radio: discoverable={} connectable={} name={:?} class={:02x?}",
                    scan & 1 != 0, scan & 2 != 0, String::from_utf8_lossy(&name[..end]), self.setting(WRITE_CLASS));
            }
            Action::Connect => {
                if self.link != LinkState::Idle || self.setting(WRITE_SCAN_ENABLE)[0] & 2 == 0 {
                    eprintln!("[BT] phone cannot connect: link {:?}, scan enable {:?}", self.link, self.setting(WRITE_SCAN_ENABLE));
                    return self.phone.disconnected();
                }
                self.link = LinkState::Requested;
                let result = [&PHONE_ADDR[..], &PHONE_CLASS, &[1]].concat();
                self.event(now + AIR_US, event::CONNECTION_REQUEST, &result);
            }
            Action::Secure => {
                if self.link != LinkState::Up || self.auth != Auth::Idle || self.encrypted { return; }
                if self.phone_keys.contains_key(&LOCAL_ADDR) {
                    self.auth = Auth::WaitKey;
                    self.event(now + AIR_US, event::LINK_KEY_REQUEST, &PHONE_ADDR);
                } else {
                    self.start_pairing(now + AIR_US);
                }
            }
            Action::Disconnect => self.phone_hangs_up(now + AIR_US, status::REMOTE_USER_TERMINATED),
            Action::Frame { cid, data } => {
                if self.link != LinkState::Up { return; }
                let mut frame = (data.len() as u16).to_le_bytes().to_vec();
                frame.extend_from_slice(&cid.to_le_bytes());
                frame.extend_from_slice(&data);
                for (i, part) in frame.chunks(ACL_LENGTH).enumerate() {
                    let header = HANDLE | if i == 0 { 2 } else { 1 } << 12;
                    let mut packet = header.to_le_bytes().to_vec();
                    packet.extend_from_slice(&(part.len() as u16).to_le_bytes());
                    packet.extend_from_slice(part);
                    let at = self.air_time(now, part.len());
                    self.send(at, HCI_ACL, packet);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn command(hci: &mut HciController, now: u64, opcode: u16, parameters: &[u8]) {
        let mut packet = opcode.to_le_bytes().to_vec();
        packet.push(parameters.len() as u8);
        packet.extend_from_slice(parameters);
        hci.host_packet(HCI_COMMAND, &packet, now);
    }

    /// All packets that are due within a second.
    fn drain(hci: &mut HciController, now: &mut u64) -> Vec<Vec<u8>> {
        let mut packets = Vec::new();
        for _ in 0..1000 {
            *now += 1000;
            while let Some(packet) = hci.poll(*now) { packets.push(packet.data); }
        }
        packets
    }

    /// The parameters the radio writes at start.
    fn started(script: &str) -> (HciController, u64) {
        let mut hci = HciController::with_phone(Phone::scripted(script));
        let mut now = 0;
        command(&mut hci, now, 0x0c03, &[]);
        command(&mut hci, now, SET_EVENT_MASK, &[0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x2f]);
        command(&mut hci, now, WRITE_SSP_MODE, &[1]);
        command(&mut hci, now, WRITE_SCAN_ENABLE, &[2]);
        assert_eq!(drain(&mut hci, &mut now).len(), 4);
        (hci, now)
    }

    #[test]
    fn fs2340_bt_settings_read_back_and_reset() {
        let (mut hci, mut now) = started("");
        command(&mut hci, now, WRITE_CLASS, &[1, 2, 3]);
        command(&mut hci, now, 0x0c03, &[]);
        command(&mut hci, now, 0x0c23, &[]);
        command(&mut hci, now, 0x2006, &[]);
        // Reset drops the replies that were still queued.
        assert_eq!(drain(&mut hci, &mut now), [
            vec![0x0e, 4, 1, 0x03, 0x0c, 0],
            vec![0x0e, 7, 1, 0x23, 0x0c, 0, 0, 0, 0],
            vec![0x0e, 4, 1, 0x06, 0x20, status::UNKNOWN_COMMAND],
        ]);
        command(&mut hci, now, WRITE_CLASS, &[0x14, 0x04, 0x24]);
        command(&mut hci, now, 0x0c23, &[]);
        command(&mut hci, now, WRITE_CLASS, &[0x14]);
        assert_eq!(drain(&mut hci, &mut now), [
            vec![0x0e, 4, 1, 0x24, 0x0c, 0],
            vec![0x0e, 7, 1, 0x23, 0x0c, 0, 0x14, 0x04, 0x24],
            vec![0x0e, 4, 1, 0x24, 0x0c, status::INVALID_PARAMETERS],
        ]);
    }

    #[test]
    fn fs2340_bt_paging_an_absent_device_times_out() {
        let (mut hci, mut now) = started("");
        command(&mut hci, now, WRITE_PAGE_TIMEOUT, &[0x20, 0x03]); // 0.5 s
        command(&mut hci, now, 0x0405, &[1, 2, 3, 4, 5, 6, 0x18, 0xcc, 1, 0, 0, 0, 1]);
        let packets = drain(&mut hci, &mut now);
        assert_eq!(packets[1], [0x0f, 4, 0, 1, 0x05, 0x04]);
        assert_eq!(packets[2][..3], [event::CONNECTION_COMPLETE, 11, status::PAGE_TIMEOUT]);
    }

    #[test]
    fn fs2340_bt_phone_connects_pairs_and_encrypts() {
        let (mut hci, mut now) = started("1000000:connect");
        let request = drain(&mut hci, &mut now).pop().unwrap();
        assert_eq!(request[0], event::CONNECTION_REQUEST);
        command(&mut hci, now, 0x0409, &[&PHONE_ADDR[..], &[1]].concat());
        let codes = |packets: Vec<Vec<u8>>| packets.iter().map(|p| p[0]).collect::<Vec<_>>();
        assert_eq!(codes(drain(&mut hci, &mut now)), [event::COMMAND_STATUS, event::CONNECTION_COMPLETE,
            event::IO_CAPABILITY_RESPONSE, event::IO_CAPABILITY_REQUEST]);
        command(&mut hci, now, 0x042b, &[&PHONE_ADDR[..], &[3, 0, 2]].concat());
        assert_eq!(codes(drain(&mut hci, &mut now)), [event::COMMAND_COMPLETE, event::USER_CONFIRMATION]);
        command(&mut hci, now, 0x042c, &PHONE_ADDR);
        let packets = drain(&mut hci, &mut now);
        assert_eq!(packets[2][0], event::LINK_KEY);
        assert_eq!(packets[2][24], 4); // just works
        assert_eq!(packets[3], [event::ENCRYPTION_CHANGE, 4, 0, 1, 0, 1]);
    }

    #[test]
    fn fs2340_bt_acl_buffers_are_returned() {
        let (mut hci, mut now) = started("1000000:connect");
        drain(&mut hci, &mut now);
        command(&mut hci, now, 0x0409, &[&PHONE_ADDR[..], &[1]].concat());
        drain(&mut hci, &mut now);
        // An L2CAP information request in two ACL packets.
        hci.host_packet(HCI_ACL, &[1, 0x20, 6, 0, 6, 0, 1, 0, 10, 1], now);
        hci.host_packet(HCI_ACL, &[1, 0x10, 4, 0, 2, 0, 2, 0], now);
        assert_eq!(hci.acl_in_use, 2);
        let packets = drain(&mut hci, &mut now);
        assert_eq!(packets.iter().filter(|p| p[0] == event::COMPLETED_PACKETS).count(), 2);
        assert_eq!(hci.acl_in_use, 0);
        let reply = packets.iter().find(|p| p[..2] == [1, 0x20]).unwrap();
        assert_eq!(reply[8..10], [11, 1]); // information response, same identifier
    }
}
