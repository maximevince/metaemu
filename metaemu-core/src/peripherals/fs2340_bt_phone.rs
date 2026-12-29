//! Scripted phone at the far end of the FS2340 radio's Bluetooth link.
//!
//! It pairs, reads the radio's SDP records, streams a test tone over A2DP as
//! SBC and answers AVRCP. It is entirely inside the emulator: the host
//! computer's Bluetooth adapter is never used.
//!
//! `METAEMU_BT_PHONE_US=us:command;us:command;...` with the commands
//! `look` (inquiry), `connect`, `disconnect`, `play`, `pause`, `next`,
//! `volume=0..127` and `track=title|artist|album`. Everything the phone learns
//! is printed with the prefix `[BT] phone`.

use std::collections::VecDeque;

pub(crate) const PHONE_ADDR: [u8; 6] = [0x01, 0x00, 0x00, 0x00, 0x00, 0x02];
pub(crate) const PHONE_CLASS: [u8; 3] = [0x0c, 0x02, 0x5a]; // smartphone
pub(crate) const PHONE_NAME: &str = "Virtual Phone";

const SDP: u16 = 1;
const AVCTP: u16 = 23;
const AVDTP: u16 = 25;
const MTU: u16 = 1000;
/// The phone's single stream endpoint, an SBC source.
const LOCAL_SEID: u8 = 1;
const TONE_FRAME_SAMPLES: u64 = 128;
const SAMPLE_RATE: u64 = 44_100;

pub(crate) enum Action {
    Look,
    Connect,
    /// Authenticate (pairing when there is no key) and encrypt.
    Secure,
    Disconnect,
    Frame { cid: u16, data: Vec<u8> },
}

#[derive(Clone, Debug, PartialEq)]
enum Command { Look, Connect, Disconnect, Play, Pause, Next, Volume(u8), Track([String; 3]) }

fn parse_script(text: &str) -> Vec<(u64, Command)> {
    let mut script: Vec<_> = text.split(';').filter(|item| !item.trim().is_empty()).filter_map(|item| {
        let parsed = (|| {
            let (at, command) = item.trim().split_once(':')?;
            let (name, value) = command.split_once('=').unwrap_or((command, ""));
            let command = match name {
                "look" => Command::Look,
                "connect" => Command::Connect,
                "disconnect" => Command::Disconnect,
                "play" => Command::Play,
                "pause" => Command::Pause,
                "next" => Command::Next,
                "volume" => Command::Volume(value.parse().ok().filter(|v| *v < 128)?),
                "track" => {
                    let mut parts = value.split('|').map(str::to_owned);
                    Command::Track(std::array::from_fn(|_| parts.next().unwrap_or_default()))
                }
                _ => return None,
            };
            Some((at.parse().ok()?, command))
        })();
        if parsed.is_none() { eprintln!("[BT] METAEMU_BT_PHONE_US: cannot read {item:?}"); }
        parsed
    }).collect();
    script.sort_by_key(|step| step.0);
    script
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Use { Sdp, Avctp, Signalling, Media }

struct Channel {
    role: Use,
    /// The phone opened it, so the phone sends the first request.
    outgoing: bool,
    local: u16,
    remote: u16,
    /// MTU of the radio's receive side.
    mtu: usize,
    ours_accepted: bool,
    theirs_accepted: bool,
}

impl Channel {
    fn open(&self) -> bool { self.remote != 0 && self.ours_accepted && self.theirs_accepted }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Stream { Idle, Configured, Open, Starting, Streaming }

pub(crate) struct Phone {
    script: VecDeque<(u64, Command)>,
    scripted: bool,
    actions: VecDeque<Action>,
    linked: bool,
    /// The phone opened the link, so it also opens the profiles.
    initiator: bool,
    channels: Vec<Channel>,
    next_cid: u16,
    identifier: u8,
    label: u8,
    stream: Stream,
    remote_seids: VecDeque<u8>,
    remote_seid: u8,
    want_play: bool,
    playing: bool,
    started_at: u64,
    frames_sent: u64,
    packets_sent: u16,
    tone: Tone,
    track: [String; 3],
    track_number: u32,
    /// Notifications the radio registered for: event and transaction label.
    notify: Vec<(u8, u8)>,
    now: u64,
}

impl Phone {
    pub(crate) fn from_env() -> Self {
        Self::scripted(&std::env::var("METAEMU_BT_PHONE_US").unwrap_or_default())
    }

    pub(crate) fn scripted(script: &str) -> Self {
        let script: VecDeque<_> = parse_script(script).into();
        Self {
            scripted: !script.is_empty(), script, actions: VecDeque::new(), linked: false, initiator: false,
            channels: Vec::new(), next_cid: 0x40, identifier: 0, label: 0, stream: Stream::Idle,
            remote_seids: VecDeque::new(), remote_seid: 0, want_play: false, playing: false,
            started_at: 0, frames_sent: 0, packets_sent: 0, tone: Tone::default(),
            track: ["Test Tone".into(), "Virtual Phone".into(), "MetaEmu".into()], track_number: 1,
            notify: Vec::new(), now: 0,
        }
    }

    /// Whether the phone answers when it is paged.
    pub(crate) fn in_range(&self) -> bool { self.scripted }

    pub(crate) fn connected(&mut self, _at: u64, by_phone: bool) {
        eprintln!("[BT] phone connected ({})", if by_phone { "phone paged" } else { "radio paged" });
        self.linked = true;
        self.initiator = by_phone;
        if by_phone { self.actions.push_back(Action::Secure); }
    }

    pub(crate) fn disconnected(&mut self) {
        eprintln!("[BT] phone: no link");
        self.linked = false;
        self.channels.clear();
        self.stream = Stream::Idle;
        self.playing = false;
        self.notify.clear();
        self.actions.clear();
    }

    pub(crate) fn secured(&mut self, _at: u64) {
        eprintln!("[BT] phone: link encrypted");
        if self.initiator { self.open(Use::Sdp); }
    }

    pub(crate) fn poll(&mut self, now: u64) -> Option<Action> {
        self.now = now;
        if self.script.front().is_some_and(|step| now >= step.0) {
            let command = self.script.pop_front().unwrap().1;
            self.run(command);
        }
        if self.stream == Stream::Streaming { self.stream_audio(); }
        self.actions.pop_front()
    }

    fn run(&mut self, command: Command) {
        eprintln!("[BT] phone script: {command:?}");
        match command {
            Command::Look => self.actions.push_back(Action::Look),
            Command::Connect => self.actions.push_back(Action::Connect),
            Command::Disconnect => self.actions.push_back(Action::Disconnect),
            Command::Play => self.set_playing(true),
            Command::Pause => self.set_playing(false),
            Command::Next => self.next_track(1),
            Command::Volume(level) => self.vendor_command(0, 0x50, &[level]),
            Command::Track(track) => {
                self.track = track;
                self.next_track(1);
            }
        }
    }

    // ---- L2CAP ---------------------------------------------------------

    fn frame(&mut self, cid: u16, data: Vec<u8>) {
        self.actions.push_back(Action::Frame { cid, data });
    }

    fn signal(&mut self, code: u8, identifier: u8, data: &[u8]) {
        let mut frame = vec![code, identifier];
        frame.extend_from_slice(&(data.len() as u16).to_le_bytes());
        frame.extend_from_slice(data);
        self.frame(1, frame);
    }

    fn request(&mut self, code: u8, data: &[u8]) {
        self.identifier = self.identifier % 255 + 1;
        self.signal(code, self.identifier, data);
    }

    fn channel(&self, role: Use) -> Option<&Channel> {
        self.channels.iter().find(|channel| channel.role == role
            // The radio may have its own SDP channel to the phone.
            && (role != Use::Sdp || channel.outgoing))
    }

    fn add_channel(&mut self, role: Use, remote: u16, outgoing: bool) -> u16 {
        let local = self.next_cid;
        self.next_cid += 1;
        self.channels.push(Channel { role, outgoing, local, remote, mtu: 672, ours_accepted: false, theirs_accepted: false });
        local
    }

    fn open(&mut self, role: Use) {
        if !self.linked || self.channel(role).is_some() { return; }
        let local = self.add_channel(role, 0, true);
        let psm = match role { Use::Sdp => SDP, Use::Avctp => AVCTP, _ => AVDTP };
        self.request(2, &words(&[psm, local]));
    }

    fn send(&mut self, role: Use, data: Vec<u8>) {
        match self.channel(role) {
            Some(channel) if channel.open() => self.frame(channel.remote, data),
            _ => eprintln!("[BT] phone: no open {role:?} channel"),
        }
    }

    pub(crate) fn l2cap(&mut self, cid: u16, data: &[u8], now: u64) {
        self.now = now;
        if cid == 1 {
            let mut rest = data;
            while let [code, identifier, low, high, body @ ..] = rest {
                let length = usize::from(u16::from_le_bytes([*low, *high]));
                if length > body.len() { break; }
                self.signalling(*code, *identifier, &body[..length]);
                rest = &body[length..];
            }
            return;
        }
        match self.channels.iter().find(|channel| channel.local == cid).map(|channel| (channel.role, channel.remote)) {
            Some((Use::Sdp, remote)) => self.sdp(remote, data),
            Some((Use::Avctp, _)) => self.avctp(data),
            Some((Use::Signalling, _)) => self.avdtp(data),
            Some((Use::Media, _)) => {}
            None => eprintln!("[BT] phone: data on unknown channel {cid:#x}"),
        }
    }

    fn signalling(&mut self, code: u8, identifier: u8, body: &[u8]) {
        let word = |i: usize| body.get(2 * i..2 * i + 2).map_or(0, |b| u16::from_le_bytes([b[0], b[1]]));
        match code {
            1 => eprintln!("[BT] phone: radio rejected L2CAP request {identifier}: {body:02x?}"),
            2 => { // connection request: PSM, source CID
                let role = match word(0) {
                    SDP => Use::Sdp,
                    AVCTP => Use::Avctp,
                    AVDTP if self.channel(Use::Signalling).is_some() => Use::Media,
                    AVDTP => Use::Signalling,
                    psm => {
                        eprintln!("[BT] phone: radio asked for PSM {psm:#x}, refused");
                        return self.signal(3, identifier, &words(&[0, word(1), 2, 0]));
                    }
                };
                let local = self.add_channel(role, word(1), false);
                self.signal(3, identifier, &words(&[local, word(1), 0, 0]));
                self.configure(word(1));
            }
            3 => { // connection response: destination, source, result, status
                let (remote, local, result) = (word(0), word(1), word(2));
                match result {
                    0 => {
                        if let Some(channel) = self.channels.iter_mut().find(|c| c.local == local) { channel.remote = remote; }
                        self.configure(remote);
                    }
                    1 => {} // pending
                    _ => {
                        eprintln!("[BT] phone: channel refused, result {result}");
                        self.channels.retain(|channel| channel.local != local);
                    }
                }
            }
            4 => { // configuration request: our CID, flags, options
                let mtu = option_mtu(body.get(4..).unwrap_or_default());
                let Some(channel) = self.channels.iter_mut().find(|c| c.local == word(0)) else { return };
                if let Some(mtu) = mtu { channel.mtu = mtu; }
                channel.theirs_accepted = true;
                let remote = channel.remote;
                self.signal(5, identifier, &words(&[remote, 0, 0]));
                self.opened(word(0));
            }
            5 => { // configuration response: our CID, flags, result
                if word(2) != 0 { eprintln!("[BT] phone: configuration result {}", word(2)); }
                let Some(channel) = self.channels.iter_mut().find(|c| c.local == word(0)) else { return };
                channel.ours_accepted = true;
                self.opened(word(0));
            }
            6 => { // disconnection request: our CID, their CID
                self.signal(7, identifier, &words(&[word(0), word(1)]));
                self.closed(word(0));
            }
            7 => self.closed(word(1)),
            8 => self.signal(9, identifier, body),
            10 => match word(0) { // information request
                2 => self.signal(11, identifier, &[&words(&[2, 0])[..], &[0x80, 0, 0, 0]].concat()),
                3 => self.signal(11, identifier, &[&words(&[3, 0])[..], &[2, 0, 0, 0, 0, 0, 0, 0]].concat()),
                kind => self.signal(11, identifier, &words(&[kind, 1])),
            },
            _ => {}
        }
    }

    fn configure(&mut self, remote: u16) {
        let [low, high] = MTU.to_le_bytes();
        self.request(4, &[&words(&[remote, 0])[..], &[1, 2, low, high]].concat());
    }

    fn opened(&mut self, local: u16) {
        let Some(channel) = self.channels.iter().find(|c| c.local == local && c.open()) else { return };
        let role = channel.role;
        let outgoing = channel.outgoing;
        eprintln!("[BT] phone: {role:?} channel open, radio MTU {}", channel.mtu);
        if role == Use::Media { self.stream = Stream::Open; }
        if !outgoing { return; }
        match role {
            Use::Sdp => { // ask for every attribute of every record
                let mut pdu = vec![6, 0, 1, 0, 0];
                pdu.extend([0x35, 3, 0x19, 0x01, 0x00]); // L2CAP: matches all records
                pdu.extend(1000u16.to_be_bytes());
                pdu.extend([0x35, 5, 0x0a, 0, 0, 0xff, 0xff, 0]);
                let length = (pdu.len() - 5) as u16;
                pdu[3..5].copy_from_slice(&length.to_be_bytes());
                self.send(Use::Sdp, pdu);
            }
            Use::Signalling => self.avdtp_command(1, &[]), // discover
            Use::Media => {
                self.open(Use::Avctp);
                if self.want_play { self.set_playing(true); }
            }
            Use::Avctp => {}
        }
    }

    fn closed(&mut self, local: u16) {
        let Some(index) = self.channels.iter().position(|c| c.local == local) else { return };
        let Channel { role, outgoing, .. } = self.channels.remove(index);
        eprintln!("[BT] phone: {role:?} channel closed");
        match role {
            Use::Media | Use::Signalling => self.stream = Stream::Idle,
            Use::Avctp => self.notify.clear(),
            Use::Sdp => if outgoing { self.open(Use::Signalling) },
        }
    }

    // ---- SDP -----------------------------------------------------------

    fn sdp(&mut self, reply_to: u16, pdu: &[u8]) {
        let [kind, t0, t1, _, _, body @ ..] = pdu else { return };
        match kind {
            7 => { // service search attribute response
                let count = body.first_chunk().map_or(0, |&n| usize::from(u16::from_be_bytes(n)));
                let records = body.get(2..2 + count).unwrap_or_default();
                eprintln!("[BT] phone: SDP records {records:02x?}");
                for name in names(records) { eprintln!("[BT] phone: SDP name {name:?}"); }
                if body.get(2 + count).is_some_and(|&more| more != 0) { eprintln!("[BT] phone: SDP answer continues, not read"); }
                if let Some(channel) = self.channel(Use::Sdp) {
                    let ids = words(&[channel.remote, channel.local]);
                    self.request(6, &ids);
                }
            }
            2 | 4 | 6 => {
                let matched: Vec<(u32, &[u8])> = RECORDS.iter().enumerate()
                    .filter(|(i, record)| if *kind == 4 {
                        body.starts_with(&(*i as u32 + 1).to_be_bytes())
                    } else {
                        uuids(body).iter().all(|uuid| contains_uuid(record, *uuid))
                    })
                    .map(|(i, record)| (i as u32 + 1, *record)).collect();
                let mut answer = Vec::new();
                match kind {
                    2 => {
                        answer.extend((matched.len() as u16).to_be_bytes());
                        answer.extend((matched.len() as u16).to_be_bytes());
                        for (handle, _) in &matched { answer.extend(handle.to_be_bytes()); }
                    }
                    _ => {
                        // Whole records: extra attributes are harmless.
                        let mut lists: Vec<u8> = matched.iter()
                            .flat_map(|(_, record)| [&[0x35, record.len() as u8][..], record].concat()).collect();
                        if *kind == 4 { if lists.is_empty() { lists = vec![0x35, 0]; } } else {
                            let mut outer = vec![0x36];
                            outer.extend((lists.len() as u16).to_be_bytes());
                            outer.append(&mut lists);
                            lists = outer;
                        }
                        answer.extend((lists.len() as u16).to_be_bytes());
                        answer.extend(lists);
                    }
                }
                answer.push(0); // no continuation
                let mut reply = vec![kind + 1, *t0, *t1];
                reply.extend((answer.len() as u16).to_be_bytes());
                reply.extend(answer);
                eprintln!("[BT] phone: radio's SDP request {body:02x?} matched {} record(s)", matched.len());
                self.frame(reply_to, reply);
            }
            _ => eprintln!("[BT] phone: SDP PDU {pdu:02x?}"),
        }
    }

    // ---- AVDTP ---------------------------------------------------------

    fn avdtp_command(&mut self, signal: u8, data: &[u8]) {
        self.label = (self.label + 1) & 15;
        self.send(Use::Signalling, [&[self.label << 4, signal][..], data].concat());
    }

    fn avdtp(&mut self, pdu: &[u8]) {
        let [header, signal, body @ ..] = pdu else { return };
        let signal = signal & 0x3f;
        if header & 3 != 0 { return self.avdtp_response(header & 3 == 2, signal, body); }
        // A command from the radio.
        let accept: Vec<u8> = match signal {
            1 => vec![LOCAL_SEID << 2, 0x00], // audio source
            2 | 12 => vec![1, 0, 7, 6, 0, 0, 0xff, 0xff, 2, 53],
            3 => {
                self.remote_seid = body.get(1).map_or(0, |b| b >> 2);
                self.stream = Stream::Configured;
                vec![]
            }
            7 => { self.start_stream(); vec![] }
            9 => { self.stream = Stream::Open; vec![] }
            8 | 10 => { self.stream = Stream::Idle; vec![] }
            6 | 13 => vec![],
            _ => return self.send(Use::Signalling, vec![header | 1, signal]),
        };
        eprintln!("[BT] phone: AVDTP command {signal} {body:02x?} accepted");
        self.send(Use::Signalling, [&[header | 2, signal][..], &accept].concat());
    }

    fn avdtp_response(&mut self, accepted: bool, signal: u8, body: &[u8]) {
        eprintln!("[BT] phone: AVDTP {signal} {} {body:02x?}", if accepted { "accepted" } else { "rejected" });
        if !accepted {
            if signal == 7 { self.stream = Stream::Open; }
            return;
        }
        match signal {
            1 => {
                // Free audio sinks.
                self.remote_seids = body.chunks_exact(2)
                    .filter(|sep| sep[0] & 2 == 0 && sep[1] >> 4 == 0 && sep[1] & 8 != 0)
                    .map(|sep| sep[0] >> 2).collect();
                self.next_endpoint();
            }
            2 => match sbc_capability(body) {
                Some([_, _, low, high]) => {
                    let high = high.min(53);
                    self.tone = Tone::new(high.max(low));
                    self.stream = Stream::Configured;
                    // 44.1 kHz stereo, 16 blocks, 8 subbands, SNR allocation.
                    self.avdtp_command(3, &[self.remote_seid << 2, LOCAL_SEID << 2, 1, 0, 7, 6, 0, 0,
                        0x20 | 0x02, 0x10 | 0x04 | 0x02, low, high]);
                }
                None => self.next_endpoint(),
            },
            3 => self.avdtp_command(6, &[self.remote_seid << 2]),
            6 => self.open(Use::Media),
            7 => self.start_stream(),
            9 => {
                self.stream = Stream::Open;
                eprintln!("[BT] phone: stream suspended after {} SBC frames", self.frames_sent);
            }
            _ => {}
        }
    }

    fn next_endpoint(&mut self) {
        match self.remote_seids.pop_front() {
            Some(seid) => {
                self.remote_seid = seid;
                self.avdtp_command(2, &[seid << 2]);
            }
            None => eprintln!("[BT] phone: the radio has no free SBC sink"),
        }
    }

    fn start_stream(&mut self) {
        self.stream = Stream::Streaming;
        self.started_at = self.now;
        self.frames_sent = 0;
        eprintln!("[BT] phone: streaming");
    }

    fn set_playing(&mut self, on: bool) {
        self.want_play = on;
        match (on, self.stream) {
            (true, Stream::Open) => {
                self.stream = Stream::Starting;
                self.avdtp_command(7, &[self.remote_seid << 2]);
            }
            (false, Stream::Streaming) => self.avdtp_command(9, &[self.remote_seid << 2]),
            _ => {}
        }
        if self.playing != on && self.linked {
            self.playing = on;
            self.changed(1, &[if on { 1 } else { 2 }]);
        }
    }

    /// Send the tone in real time, a packet at a time.
    fn stream_audio(&mut self) {
        let Some(channel) = self.channel(Use::Media).filter(|channel| channel.open()) else { return };
        let (cid, room) = (channel.remote, channel.mtu.saturating_sub(13));
        let count = (room / self.tone.frame_length()).min(15) as u64;
        let due = self.started_at + (self.frames_sent + count) * TONE_FRAME_SAMPLES * 1_000_000 / SAMPLE_RATE;
        if count == 0 || self.now < due { return; }
        let mut packet = vec![0x80, 0x60];
        packet.extend(self.packets_sent.to_be_bytes());
        packet.extend(((self.frames_sent * TONE_FRAME_SAMPLES) as u32).to_be_bytes());
        packet.extend([0, 0, 0, 1, count as u8]);
        for _ in 0..count { packet.extend(self.tone.frame()); }
        self.frames_sent += count;
        self.packets_sent = self.packets_sent.wrapping_add(1);
        self.frame(cid, packet);
    }

    // ---- AVRCP ---------------------------------------------------------

    /// AVCTP header for `label` plus an AV/C frame for the panel subunit.
    fn avc(&mut self, label: u8, response: bool, frame: &[u8]) {
        let header = label << 4 | if response { 2 } else { 0 };
        self.send(Use::Avctp, [&[header, 0x11, 0x0e][..], frame].concat());
    }

    fn vendor(&mut self, label: u8, code: u8, pdu: u8, data: &[u8]) {
        let [high, low] = (data.len() as u16).to_be_bytes();
        self.avc(label, code >= 8, &[&[code, 0x48, 0x00, 0x00, 0x19, 0x58, pdu, 0, high, low][..], data].concat());
    }

    fn vendor_command(&mut self, code: u8, pdu: u8, data: &[u8]) {
        self.label = (self.label + 1) & 15;
        self.vendor(self.label, code, pdu, data);
    }

    /// Tell the radio about a change it registered for.
    fn changed(&mut self, event: u8, value: &[u8]) {
        if let Some(index) = self.notify.iter().position(|n| n.0 == event) {
            let (_, label) = self.notify.remove(index);
            self.vendor(label, 0x0d, 0x31, &[&[event][..], value].concat());
        }
    }

    fn next_track(&mut self, step: i32) {
        self.track_number = self.track_number.wrapping_add_signed(step).max(1);
        eprintln!("[BT] phone: track {} {:?}", self.track_number, self.track);
        let id = u64::from(self.track_number).to_be_bytes();
        self.changed(2, &id);
    }

    fn position(&self) -> u32 {
        if self.stream == Stream::Streaming { ((self.now - self.started_at) / 1000) as u32 } else { 0 }
    }

    fn avctp(&mut self, pdu: &[u8]) {
        let [header, _, _, code, subunit, opcode, operands @ ..] = pdu else { return };
        let label = header >> 4;
        if header & 2 != 0 {
            eprintln!("[BT] phone: AVRCP answer {code:#04x} opcode {opcode:#04x} {operands:02x?}");
            return;
        }
        match opcode {
            0x30 => self.avc(label, true, &[0x0c, 0xff, 0x30, 0x07, 0x48, 0x00, 0x19, 0x58]), // unit info
            0x31 => self.avc(label, true, &[0x0c, 0xff, 0x31, 0x07, 0x48, 0xff, 0xff, 0xff]),
            0x7c => {
                let key = operands.first().copied().unwrap_or(0);
                self.avc(label, true, &[&[0x09, *subunit, 0x7c][..], operands].concat());
                if key & 0x80 == 0 {
                    eprintln!("[BT] phone: radio pressed key {key:#04x}");
                    match key {
                        0x44 => self.set_playing(true),
                        0x45 | 0x46 => self.set_playing(false),
                        0x4b => self.next_track(1),
                        0x4c => self.next_track(-1),
                        _ => {}
                    }
                }
            }
            0x00 => self.avrcp(label, operands),
            _ => self.avc(label, true, &[&[0x08, *subunit, *opcode][..], operands].concat()),
        }
    }

    fn avrcp(&mut self, label: u8, operands: &[u8]) {
        let [0x00, 0x19, 0x58, pdu, _, _, _, body @ ..] = operands else { return };
        eprintln!("[BT] phone: AVRCP request {pdu:#04x} {body:02x?}");
        match pdu {
            0x10 if body.first() == Some(&3) => self.vendor(label, 0x0c, *pdu, &[3, 3, 1, 2, 5]),
            0x10 => self.vendor(label, 0x0c, *pdu, &[2, 1, 0x00, 0x19, 0x58]),
            0x20 => {
                // Identifier (8 bytes), count, attribute ids; count 0 = all.
                let asked: Vec<u8> = body.get(9..).unwrap_or_default().chunks_exact(4).map(|id| id[3]).collect();
                let mut list = Vec::new();
                for id in 1..=7u8 {
                    if !asked.is_empty() && !asked.contains(&id) { continue; }
                    let text = match id {
                        1..=3 => self.track[usize::from(id) - 1].clone(),
                        4 => self.track_number.to_string(),
                        5 => "99".into(),
                        7 => "180000".into(),
                        _ => String::new(),
                    };
                    list.push([&[0, 0, 0, id, 0, 0x6a][..], &(text.len() as u16).to_be_bytes(), text.as_bytes()].concat());
                }
                let data = [&[list.len() as u8][..], &list.concat()].concat();
                self.vendor(label, 0x0c, *pdu, &data);
            }
            0x30 => {
                let mut data = 180_000u32.to_be_bytes().to_vec();
                data.extend(self.position().to_be_bytes());
                data.push(if self.playing { 1 } else { 2 });
                self.vendor(label, 0x0c, *pdu, &data);
            }
            0x31 => {
                let event = body.first().copied().unwrap_or(0);
                let value = match event {
                    1 => vec![if self.playing { 1 } else { 2 }],
                    2 => u64::from(self.track_number).to_be_bytes().to_vec(),
                    5 => self.position().to_be_bytes().to_vec(),
                    _ => return self.vendor(label, 0x0a, *pdu, &[1]),
                };
                self.notify.retain(|n| n.0 != event);
                self.notify.push((event, label));
                self.vendor(label, 0x0f, *pdu, &[&[event][..], &value].concat());
            }
            _ => self.vendor(label, 0x0a, *pdu, &[0]), // invalid command
        }
    }
}

fn words(values: &[u16]) -> Vec<u8> {
    values.iter().flat_map(|value| value.to_le_bytes()).collect()
}

fn option_mtu(mut options: &[u8]) -> Option<usize> {
    while let [kind, length, rest @ ..] = options {
        let value = rest.get(..usize::from(*length))?;
        if kind & 0x7f == 1 { return Some(usize::from(u16::from_le_bytes([*value.first()?, *value.get(1)?]))); }
        options = &rest[usize::from(*length)..];
    }
    None
}

/// SBC parameters among AVDTP service capabilities.
fn sbc_capability(mut capabilities: &[u8]) -> Option<[u8; 4]> {
    while let [category, length, rest @ ..] = capabilities {
        let value = rest.get(..usize::from(*length))?;
        if let (7, [0, 0, a, b, c, d]) = (*category, value) { return Some([*a, *b, *c, *d]); }
        capabilities = &rest[usize::from(*length)..];
    }
    None
}

/// The phone's SDP records: A2DP source and AVRCP target.
const RECORDS: [&[u8]; 2] = [
    &[
        0x09, 0, 0, 0x0a, 0, 0, 0, 1,
        0x09, 0, 1, 0x35, 3, 0x19, 0x11, 0x0a,
        0x09, 0, 4, 0x35, 16, 0x35, 6, 0x19, 0x01, 0x00, 0x09, 0, 25, 0x35, 6, 0x19, 0, 25, 0x09, 1, 3,
        0x09, 0, 9, 0x35, 8, 0x35, 6, 0x19, 0x11, 0x0d, 0x09, 1, 3,
    ],
    &[
        0x09, 0, 0, 0x0a, 0, 0, 0, 2,
        0x09, 0, 1, 0x35, 3, 0x19, 0x11, 0x0c,
        0x09, 0, 4, 0x35, 16, 0x35, 6, 0x19, 0x01, 0x00, 0x09, 0, 23, 0x35, 6, 0x19, 0, 23, 0x09, 1, 4,
        0x09, 0, 9, 0x35, 8, 0x35, 6, 0x19, 0x11, 0x0e, 0x09, 1, 5,
        0x09, 3, 0x11, 0x09, 0, 1, // supported features: player category 1
    ],
];

/// UUIDs of an SDP search pattern, reduced to 16 bits.
fn uuids(body: &[u8]) -> Vec<u16> {
    let Some((&length, list)) = body.get(1).zip(body.get(2..)) else { return Vec::new() };
    let mut list = &list[..list.len().min(usize::from(length))];
    let mut found = Vec::new();
    loop {
        let size = match list.first() { Some(0x19) => 2, Some(0x1a) => 4, Some(0x1c) => 16, _ => return found };
        let Some(value) = list.get(1..1 + size) else { return found };
        let low = if size == 2 { 0 } else { 2 };
        found.push(u16::from_be_bytes([value[low], value[low + 1]]));
        list = &list[1 + size..];
    }
}

fn contains_uuid(record: &[u8], uuid: u16) -> bool {
    let [high, low] = uuid.to_be_bytes();
    record.windows(3).any(|window| window == [0x19, high, low])
}

/// Printable text elements in SDP data.
fn names(records: &[u8]) -> Vec<String> {
    let mut found = Vec::new();
    let mut i = 0;
    while i + 2 <= records.len() {
        let length = usize::from(records[i + 1]);
        match records.get(i + 2..i + 2 + length) {
            Some(text) if records[i] == 0x25 && length > 1 && text.iter().all(|c| *c == 0 || (32..127).contains(c)) => {
                found.push(String::from_utf8_lossy(text).trim_end_matches('\0').to_owned());
                i += 2 + length;
            }
            _ => i += 1,
        }
    }
    found
}

/// SBC test tone: a cosine placed directly in one subband, which the decoder
/// turns into a steady tone at 4.8 kHz. 44.1 kHz stereo, 16 blocks,
/// 8 subbands, SNR bit allocation (A2DP specification, appendix B).
struct Tone { bitpool: u8, block: u64 }

impl Default for Tone {
    fn default() -> Self { Self::new(53) }
}

const TONE_SUBBAND: usize = 1;
/// Scale factor 13 covers amplitudes below 2^14.
const TONE_SCALE: u8 = 13;
const TONE_AMPLITUDE: f64 = 8000.0;

impl Tone {
    fn new(bitpool: u8) -> Self { Self { bitpool, block: 0 } }

    fn frame_length(&self) -> usize { 4 + 8 + (16 * usize::from(self.bitpool)).div_ceil(8) }

    /// Bits per subband; both channels are the same. The rules for stereo
    /// give all bits to the only subband that has a signal, 16 at most, and
    /// then hand out the rest to the others in order.
    fn bits(&self) -> [[u32; 8]; 2] {
        let scale = |sb: usize| if sb == TONE_SUBBAND { i32::from(TONE_SCALE) } else { 0 };
        let pool = i32::from(self.bitpool);
        let (mut count, mut slices, mut slice) = (0, 0, i32::from(TONE_SCALE) + 1);
        loop {
            slice -= 1;
            count += slices;
            slices = 0;
            for sb in 0..8 {
                let need = scale(sb);
                if need > slice + 1 && need < slice + 16 { slices += 2 } else if need == slice + 1 { slices += 4 }
            }
            if count + slices >= pool { break; }
        }
        if count + slices == pool { count += slices; slice -= 1; }
        let mut bits = [[0i32; 8]; 2];
        for channel in &mut bits {
            for (sb, value) in channel.iter_mut().enumerate() {
                let need = scale(sb);
                *value = if need < slice + 2 { 0 } else { (need - slice).min(16) };
            }
        }
        for extra in 0..2 {
            for sb in 0..8 {
                for channel in 0..2 {
                    if count >= pool { break; }
                    let value = &mut bits[channel][sb];
                    if extra == 0 && *value >= 2 && *value < 16 { *value += 1; count += 1; }
                    else if extra == 0 && scale(sb) == slice + 1 && pool > count + 1 { *value = 2; count += 2; }
                    else if extra == 1 && *value < 16 { *value += 1; count += 1; }
                }
            }
        }
        bits.map(|channel| channel.map(|value| value as u32))
    }

    fn frame(&mut self) -> Vec<u8> {
        let bits = self.bits();
        let mut out = vec![0x9c, 0b10_11_10_11, self.bitpool, 0]; // 44.1 kHz, 16, stereo, SNR, 8
        let scale: u8 = TONE_SCALE;
        for _ in 0..2 {
            let mut factors = [0u8; 8];
            factors[TONE_SUBBAND] = scale;
            out.extend(factors.chunks(2).map(|pair| pair[0] << 4 | pair[1]));
        }
        out[3] = crc8(out[1..3].iter().chain(&out[4..12]));
        let (mut acc, mut held) = (0u64, 0u32);
        for _ in 0..16 {
            let sample = (self.block as f64 * std::f64::consts::PI * 0.25).cos() * TONE_AMPLITUDE;
            self.block += 1;
            for channel in &bits {
                for (sb, &count) in channel.iter().enumerate() {
                    if count == 0 { continue; }
                    let (value, factor) = if sb == TONE_SUBBAND { (sample, scale) } else { (0.0, 0) };
                    let levels = f64::from((1u32 << count) - 1);
                    let quantised = ((value / f64::from(2u32 << factor) + 1.0) * levels / 2.0).floor() as u64;
                    acc = acc << count | quantised;
                    held += count;
                    while held >= 8 {
                        held -= 8;
                        out.push((acc >> held) as u8);
                    }
                }
            }
        }
        if held > 0 { out.push((acc << (8 - held)) as u8); }
        out.resize(self.frame_length(), 0);
        out
    }
}

fn crc8<'a>(bytes: impl Iterator<Item = &'a u8>) -> u8 {
    bytes.fold(0x0f, |mut crc: u8, byte| {
        crc ^= byte;
        for _ in 0..8 { crc = if crc & 0x80 != 0 { crc << 1 ^ 0x1d } else { crc << 1 }; }
        crc
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fs2340_bt_phone_script_is_sorted_and_checked() {
        let script = parse_script("20:play;5:connect;7:volume=200;30:track=A|B");
        assert_eq!(script, [(5, Command::Connect), (20, Command::Play),
            (30, Command::Track(["A".into(), "B".into(), "".into()]))]);
    }

    #[test]
    fn fs2340_bt_phone_answers_sdp_searches() {
        let mut phone = Phone::scripted("0:look");
        phone.add_channel(Use::Sdp, 0x80, false);
        phone.channels[0].ours_accepted = true;
        phone.channels[0].theirs_accepted = true;
        // Attributes of the AVRCP target service.
        phone.l2cap(0x40, &[6, 0, 9, 0, 15, 0x35, 3, 0x19, 0x11, 0x0c, 2, 0, 0x35, 5, 0x0a, 0, 0, 0xff, 0xff, 0], 0);
        let Some(Action::Frame { cid: 0x80, data }) = phone.actions.pop_front() else { panic!("no answer") };
        assert_eq!(data[..3], [7, 0, 9]);
        assert!(contains_uuid(&data, 0x110c) && !contains_uuid(&data, 0x110a));
        assert_eq!(usize::from(u16::from_be_bytes([data[3], data[4]])), data.len() - 5);
    }

    #[test]
    fn fs2340_bt_tone_frames_use_the_whole_bitpool() {
        for bitpool in [2, 19, 35, 53] {
            let mut tone = Tone::new(bitpool);
            assert_eq!(tone.bits().iter().flatten().sum::<u32>(), u32::from(bitpool));
            assert_eq!(tone.frame().len(), tone.frame_length());
        }
    }
}
