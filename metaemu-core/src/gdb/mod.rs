//! GDB remote serial protocol server for the emulated CPU.
//!
//! The META hardware threads T0..T3 are GDB threads 1..4 of one process, in
//! all-stop mode. The server owns no loop of its own: a front end replaces
//! `cpu.step()` by `GdbServer::step(cpu)`, which blocks while the machine is
//! halted, or drives `service` and `is_running` itself to stay responsive.
//!
//! See docs/GDB.md for the supported packets and the address-space rules.

mod monitor;
pub mod packet;
pub mod regs;

use crate::cpu::debugger::{DebugEvent, Resume, WatchKind, Watchpoint};
use crate::cpu::{MetaCpu, StopReason, NUM_HW_THREADS};
use packet::{addr_len, hex, hex_u32, number, unhex, unhex_u32, Item, Parser};
pub use regs::Description;
use regs::Regs;
use std::collections::BTreeSet;
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::time::Duration;

/// Limit of one packet in characters, as announced to the client.
const PACKET_SIZE: usize = 0x4000;
/// Instructions between two looks at the socket while running.
const POLL_INSNS: u64 = 20_000;

/// What the machine does before a client gives orders.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Start {
    /// Halt before the first instruction.
    Halt,
    /// Run until a client connects.
    Run,
    /// Run to this instruction count (or until a client connects), then halt.
    At(u64),
}

impl std::str::FromStr for Start {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        match s {
            "halt" => Ok(Start::Halt),
            "run" => Ok(Start::Run),
            n => n.replace('_', "").parse().map(Start::At).map_err(|_| "expected 'halt', 'run' or an instruction count".into()),
        }
    }
}

struct Client {
    stream: TcpStream,
    parser: Parser,
    no_ack: bool,
    swbreak: bool,
    hwbreak: bool,
    /// Last frame sent, repeated when the client asks for it.
    last: Vec<u8>,
    /// A resume packet is waiting for its stop reply.
    owes_stop: bool,
}

impl Client {
    fn send(&mut self, data: &[u8]) -> std::io::Result<()> {
        self.last = packet::frame(data);
        self.stream.write_all(&self.last)
    }
}

pub struct GdbServer {
    listener: TcpListener,
    client: Option<Client>,
    /// None: stand-in for stock GDB, plain META registers for other clients.
    description: Option<Description>,
    regs: Regs,
    start: Start,
    running: bool,
    killed: bool,
    /// Thread of the last stop.
    stopped: usize,
    /// Threads selected by Hg and Hc (None = any).
    general: Option<usize>,
    control: Option<usize>,
    /// The last stop, as a protocol reply body and as text for `monitor why`.
    reply: String,
    last_stop: String,
    /// The machine was stopped on a breakpoint that has not been reported.
    unreported: bool,
    soft: BTreeSet<u32>,
    hard: BTreeSet<u32>,
    polled: u64,
}

enum Answer {
    Text(String),
    Bytes(Vec<u8>),
    /// The machine resumes; the stop reply follows later.
    Resume,
    /// Nothing to send (kill).
    Silent,
    /// OK, then forget the client and let the machine run.
    Detach,
}

fn ok() -> Answer { Answer::Text("OK".into()) }
fn error(n: u8) -> Answer { Answer::Text(format!("E{n:02x}")) }
/// Empty reply: packet not supported.
fn unsupported() -> Answer { Answer::Text(String::new()) }

const EINVAL: u8 = 22;
const EFAULT: u8 = 14;

/// `addr:port`, `:port` or `port`; without an address only this host can connect.
fn listen_address(s: &str) -> String {
    match s.rsplit_once(':') {
        None => format!("127.0.0.1:{s}"),
        Some(("", port)) => format!("127.0.0.1:{port}"),
        Some(_) => s.to_string(),
    }
}

impl GdbServer {
    pub fn bind(address: &str, start: Start, description: Option<Description>) -> std::io::Result<Self> {
        let listener = TcpListener::bind(listen_address(address))?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener, client: None, description, regs: Regs::new(description.unwrap_or(Description::Meta)),
            start, running: start != Start::Halt, killed: false, stopped: 0, general: None, control: None,
            reply: "S05".into(), last_stop: "halted before the first instruction".into(), unreported: false,
            soft: BTreeSet::new(), hard: BTreeSet::new(), polled: 0,
        })
    }

    /// Prepare the CPU; call once before the first `step`.
    pub fn attach(&mut self, cpu: &mut MetaCpu) {
        self.stopped = cpu.active_thread as usize;
        self.polled = cpu.instruction_count;
        self.set_stop(cpu, 5, "");
        if let Start::At(n) = self.start { cpu.debug_until(Some(n)); }
    }

    pub fn local_addr(&self) -> std::io::Result<SocketAddr> { self.listener.local_addr() }
    pub fn is_running(&self) -> bool { self.running }
    /// The client asked to end the program.
    pub fn is_killed(&self) -> bool { self.killed }

    /// Replacement for `MetaCpu::step` in a run loop. Blocks while the machine
    /// is halted. Faults halt the machine for inspection instead of ending the
    /// run, so the result is `None`, or `Halt` once the client has sent a kill.
    pub fn step(&mut self, cpu: &mut MetaCpu) -> StopReason {
        loop {
            if self.killed { return StopReason::Halt; }
            if !self.running { self.service(cpu, Duration::from_millis(50)); continue; }
            if cpu.instruction_count.wrapping_sub(self.polled) >= POLL_INSNS {
                self.polled = cpu.instruction_count;
                self.service(cpu, Duration::ZERO);
                if !self.running { continue; }
            }
            self.advance(cpu);
            return StopReason::None;
        }
    }

    /// Run one step of the machine and handle a stop.
    fn advance(&mut self, cpu: &mut MetaCpu) {
        match cpu.debug_step() {
            Ok(None) => {}
            Ok(Some(ev)) => self.on_event(cpu, ev),
            Err(e) => self.on_event(cpu, DebugEvent::Fault { thread: cpu.active_thread as usize, illegal: false, what: e.to_string() }),
        }
    }

    /// The run loop ends for a reason of its own: tell a waiting client.
    pub fn finish(&mut self) {
        if let Some(c) = self.client.as_mut() {
            if c.owes_stop && !self.killed { let _ = c.send(b"W00"); }
        }
        self.client = None;
    }

    // ---------------- stops ----------------

    fn set_stop(&mut self, cpu: &mut MetaCpu, signal: u8, reason: &str) {
        let t = self.stopped;
        self.general = Some(t);
        let mut s = format!("T{signal:02x}thread:{:x};{reason}", t + 1);
        for n in self.regs.pc_indices() {
            if let Some(v) = self.regs.read(cpu, t, n) { s += &format!("{n:x}:{};", hex_u32(v)); }
        }
        self.reply = s;
    }

    fn on_event(&mut self, cpu: &mut MetaCpu, ev: DebugEvent) {
        self.unreported = false;
        self.stopped = cpu.active_thread as usize;
        let (signal, reason, text) = match ev {
            DebugEvent::Breakpoint { thread, pc } => {
                self.stopped = thread;
                let (sw, hw) = self.client.as_ref().map_or((false, false), |c| (c.swbreak, c.hwbreak));
                let r = if self.soft.contains(&pc) && sw { "swbreak:;" }
                    else if self.hard.contains(&pc) && !self.soft.contains(&pc) && hw { "hwbreak:;" } else { "" };
                (5, r.to_string(), format!("breakpoint {pc:08x}"))
            }
            DebugEvent::Stepped { thread } => { self.stopped = thread; (5, String::new(), "step".to_string()) }
            DebugEvent::Watch(h) => {
                self.stopped = h.thread;
                let key = match h.kind { WatchKind::Write => "watch", WatchKind::Read => "rwatch", WatchKind::Access => "awatch" };
                let hexv = |v: Option<u32>| v.map_or("?".to_string(), |v| format!("{v:0w$x}", w = 2 * h.size as usize));
                let what = if h.write { format!("write of {} (was {})", hexv(h.value), hexv(h.old)) } else { format!("read of {}", hexv(h.old)) };
                (5, format!("{key}:{:x};", h.addr), format!("watchpoint {:08x}: {what}, {} bytes at {:08x} by the instruction at {:08x}", h.addr, h.size, h.access, h.pc))
            }
            DebugEvent::Until => { self.note_unreported(cpu); (5, String::new(), "requested instruction count".to_string()) }
            DebugEvent::Fault { thread, illegal, what } => {
                self.stopped = thread;
                (if illegal { 4 } else { 11 }, String::new(), format!("fault: {what}"))
            }
            DebugEvent::Halted => (5, String::new(), "no hardware thread can run".to_string()),
        };
        self.halt(cpu, signal, &reason, &text);
    }

    fn halt(&mut self, cpu: &mut MetaCpu, signal: u8, reason: &str, text: &str) {
        self.running = false;
        self.set_stop(cpu, signal, reason);
        self.last_stop = format!("T{} pc={:08x} insn={}: {text}", self.stopped, cpu.threads[self.stopped].regs.pc, cpu.instruction_count);
        let reply = self.reply.clone();
        match self.client.as_mut() {
            Some(c) if c.owes_stop => {
                c.owes_stop = false;
                if c.send(reply.as_bytes()).is_err() { self.client = None; }
            }
            Some(_) => {}
            None => eprintln!("\n[GDB] halted, waiting for a client: {}", self.last_stop),
        }
    }

    /// Stop between two instructions at the client's request.
    fn interrupt(&mut self, cpu: &mut MetaCpu, text: &str) {
        self.stopped = cpu.active_thread as usize;
        self.note_unreported(cpu);
        self.halt(cpu, 2, "", text);
    }

    fn note_unreported(&mut self, cpu: &MetaCpu) {
        self.unreported = cpu.debug_has_breakpoint(cpu.threads[cpu.active_thread as usize].regs.pc);
    }

    // ---------------- socket ----------------

    /// Accept a client and process its packets. With `wait` zero this returns
    /// at once, otherwise it may block that long when there is nothing to do.
    pub fn service(&mut self, cpu: &mut MetaCpu, wait: Duration) {
        if self.client.is_none() {
            match self.listener.accept() {
                Ok((stream, peer)) => {
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_nodelay(true);
                    eprintln!("\n[GDB] client {peer} connected at instruction {}", cpu.instruction_count);
                    self.client = Some(Client {
                        stream, parser: Parser::default(), no_ack: false, swbreak: false, hwbreak: false,
                        last: Vec::new(), owes_stop: false,
                    });
                    self.control = None;
                    if self.running { self.interrupt(cpu, "client connected"); }
                }
                Err(_) => { if !wait.is_zero() { std::thread::sleep(wait.min(Duration::from_millis(20))); } return; }
            }
        }
        if let Err(e) = self.receive(wait) {
            // Closing without a detach leaves the machine as it is.
            eprintln!("\n[GDB] client gone ({e}), machine {}", if self.running { "running" } else { "halted" });
            self.client = None;
            return;
        }
        while let Some(item) = self.client.as_mut().and_then(|c| if self.running { c.parser.next_interrupt() } else { c.parser.next() }) {
            if let Err(e) = self.on_item(cpu, item) {
                eprintln!("\n[GDB] client gone ({e})");
                self.client = None;
            }
        }
    }

    fn receive(&mut self, wait: Duration) -> std::io::Result<()> {
        let Some(c) = self.client.as_mut() else { return Ok(()) };
        let mut buf = [0u8; 4096];
        if wait.is_zero() { c.stream.set_nonblocking(true)?; } else { c.stream.set_read_timeout(Some(wait))?; }
        let r = c.stream.read(&mut buf);
        if wait.is_zero() { c.stream.set_nonblocking(false)?; }
        match r {
            Ok(0) => Err(std::io::Error::new(ErrorKind::ConnectionAborted, "connection closed")),
            Ok(n) => { c.parser.push(&buf[..n]); Ok(()) }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => Ok(()),
            Err(e) => Err(e),
        }
    }

    fn on_item(&mut self, cpu: &mut MetaCpu, item: Item) -> std::io::Result<()> {
        let Some(c) = self.client.as_mut() else { return Ok(()) };
        let p = match item {
            Item::Ack => return Ok(()),
            Item::Nak => { let last = c.last.clone(); return c.stream.write_all(&last); }
            Item::BadChecksum => return if c.no_ack { Ok(()) } else { c.stream.write_all(b"-") },
            Item::Interrupt => {
                if self.running { self.interrupt(cpu, "interrupted by the client"); }
                return Ok(());
            }
            Item::Packet(p) => p,
        };
        if !c.no_ack { c.stream.write_all(b"+")?; }
        let answer = self.handle(cpu, &p)?;
        let Some(c) = self.client.as_mut() else { return Ok(()) };
        match answer {
            Answer::Text(s) => c.send(s.as_bytes())?,
            Answer::Bytes(b) => c.send(&b)?,
            Answer::Resume => { c.owes_stop = true; self.running = true; self.polled = cpu.instruction_count; }
            Answer::Silent => {}
            Answer::Detach => {
                c.send(b"OK")?;
                self.client = None;
                self.clear(cpu);
                self.resume(cpu, [Resume::Continue; NUM_HW_THREADS]);
                self.running = true;
                self.polled = cpu.instruction_count;
                eprintln!("\n[GDB] client detached, machine running");
            }
        }
        Ok(())
    }

    fn clear(&mut self, cpu: &mut MetaCpu) {
        cpu.debug_clear();
        self.soft.clear();
        self.hard.clear();
    }

    // ---------------- packets ----------------

    fn exists(cpu: &MetaCpu, t: usize) -> bool { t < NUM_HW_THREADS && cpu.threads[t].running }

    fn thread_list(&self, cpu: &MetaCpu) -> Vec<usize> {
        let v: Vec<usize> = (0..NUM_HW_THREADS).filter(|&t| Self::exists(cpu, t)).collect();
        if v.is_empty() { vec![self.stopped] } else { v }
    }

    /// Thread whose registers are accessed.
    fn selected(&self, _cpu: &MetaCpu) -> usize { self.general.unwrap_or(self.stopped) }

    fn resume(&mut self, cpu: &mut MetaCpu, plan: [Resume; NUM_HW_THREADS]) {
        cpu.debug_resume(plan, (!self.unreported).then_some(self.stopped));
    }

    fn try_resume(&mut self, cpu: &mut MetaCpu, plan: [Resume; NUM_HW_THREADS]) -> Answer {
        if !(0..NUM_HW_THREADS).any(|t| plan[t] != Resume::Hold && Self::exists(cpu, t)) { return error(EINVAL); }
        self.resume(cpu, plan);
        Answer::Resume
    }

    /// `c`, `C`, `s`, `S`: the Hc thread, or all threads.
    fn resume_plain(&mut self, cpu: &mut MetaCpu, step: bool, at: &str) -> Answer {
        let t = self.control.unwrap_or(self.stopped);
        if !at.is_empty() {
            let Some(pc) = number(at) else { return error(EINVAL) };
            cpu.debug_write_reg(t, crate::cpu::U_PC, 0, pc);
        }
        let mut plan = [if self.control.is_some() { Resume::Hold } else { Resume::Continue }; NUM_HW_THREADS];
        plan[t] = if step { Resume::Step } else { Resume::Continue };
        self.try_resume(cpu, plan)
    }

    /// `vCont;action[:thread]...`: the leftmost match applies to a thread,
    /// threads without a match stay stopped.
    fn vcont(&mut self, cpu: &mut MetaCpu, s: &str) -> Answer {
        let mut plan: [Option<Resume>; NUM_HW_THREADS] = [None; NUM_HW_THREADS];
        for part in s.split(';').filter(|p| !p.is_empty()) {
            let (act, thread) = match part.split_once(':') { Some((a, t)) => (a, Some(t)), None => (part, None) };
            let action = match act.as_bytes().first() {
                Some(b'c' | b'C') => Resume::Continue,
                Some(b's' | b'S') => Resume::Step,
                Some(b'r') => match addr_len(&act[1..]) { Some((a, b)) => Resume::Range(a, b), None => return error(EINVAL) },
                _ => return error(EINVAL),
            };
            let only = match thread.map(|t| self.thread_id(cpu, t)) { None => None, Some(Some(t)) => t, Some(None) => return error(EINVAL) };
            for (t, p) in plan.iter_mut().enumerate() {
                if p.is_none() && only.map_or(true, |o| o == t) { *p = Some(action); }
            }
        }
        self.try_resume(cpu, plan.map(|p| p.unwrap_or(Resume::Hold)))
    }

    /// Thread-id field: Some(None) = all or any, None = invalid.
    fn thread_id(&self, cpu: &MetaCpu, s: &str) -> Option<Option<usize>> {
        if s == "-1" || s == "0" { return Some(None); }
        let t = (number(s)? as usize).checked_sub(1)?;
        (Self::exists(cpu, t) || t == self.stopped).then_some(Some(t))
    }

    fn handle(&mut self, cpu: &mut MetaCpu, p: &[u8]) -> std::io::Result<Answer> {
        // `X` is the only request with binary data.
        if p.first() == Some(&b'X') { return Ok(self.write_binary(cpu, &p[1..])); }
        let Ok(text) = std::str::from_utf8(p) else { return Ok(unsupported()) };
        if let Some(cmd) = text.strip_prefix("qRcmd,") {
            let Some(line) = unhex(cmd).and_then(|b| String::from_utf8(b).ok()) else { return Ok(error(EINVAL)) };
            let out = monitor::run(self, cpu, &line);
            if line.trim() == "clear" { self.soft.clear(); self.hard.clear(); }
            if let Some(c) = self.client.as_mut() {
                for part in out.as_bytes().chunks(PACKET_SIZE / 2 - 16) { c.send(format!("O{}", hex(part)).as_bytes())?; }
            }
            return Ok(ok());
        }
        Ok(self.request(cpu, text))
    }

    fn request(&mut self, cpu: &mut MetaCpu, p: &str) -> Answer {
        let Some(first) = p.chars().next() else { return unsupported() };
        let rest = &p[first.len_utf8()..];
        match first {
            '?' => Answer::Text(self.reply.clone()),
            'g' => {
                let t = self.selected(cpu);
                Answer::Text((0..self.regs.count()).map(|n| self.regs.read(cpu, t, n).map_or("xxxxxxxx".into(), hex_u32)).collect())
            }
            'G' => {
                let Some(b) = unhex(rest).filter(|b| b.len() == 4 * self.regs.count()) else { return error(EINVAL) };
                let t = self.selected(cpu);
                // Only changed values: aliases of one register (shared globals,
                // stand-in names) must not undo each other.
                for (n, v) in b.chunks(4).enumerate() {
                    let v = u32::from_le_bytes(v.try_into().unwrap());
                    if self.regs.read(cpu, t, n) != Some(v) { self.regs.write(cpu, t, n, v); }
                }
                ok()
            }
            'p' => {
                let t = self.selected(cpu);
                match number(rest).and_then(|n| self.regs.read_hex(cpu, t, n as usize)) {
                    Some(v) => Answer::Text(v),
                    None => error(EINVAL),
                }
            }
            'P' => {
                let t = self.selected(cpu);
                let parsed = rest.split_once('=').and_then(|(n, v)| Some((number(n)? as usize, unhex_u32(v)?)));
                match parsed { Some((n, v)) if self.regs.write(cpu, t, n, v) => ok(), _ => error(EINVAL) }
            }
            'm' => {
                let Some((a, len)) = addr_len(rest) else { return error(EINVAL) };
                let len = len.min((PACKET_SIZE / 2 - 8) as u32);
                let data: Vec<u8> = (0..len).map_while(|i| cpu.debug_read8(a.wrapping_add(i))).collect();
                if data.is_empty() && len > 0 { error(EFAULT) } else { Answer::Text(hex(&data)) }
            }
            'M' => {
                let parsed = rest.split_once(':').and_then(|(al, d)| Some((addr_len(al)?, unhex(d)?)));
                match parsed { Some(((a, len), d)) if d.len() == len as usize => Self::write_memory(cpu, a, &d), _ => error(EINVAL) }
            }
            'c' => self.resume_plain(cpu, false, rest),
            's' => self.resume_plain(cpu, true, rest),
            'C' | 'S' => self.resume_plain(cpu, first == 'S', rest.split_once(';').map_or("", |x| x.1)),
            'Z' | 'z' => self.breakpoint(cpu, first == 'Z', rest),
            'H' => {
                let (op, id) = rest.split_at(rest.len().min(1));
                match (op, self.thread_id(cpu, id)) {
                    ("g", Some(t)) => { self.general = t; ok() }
                    ("c", Some(t)) => { self.control = t; ok() }
                    _ => error(EINVAL),
                }
            }
            'T' => match self.thread_id(cpu, rest) { Some(Some(_)) => ok(), _ => error(EINVAL) },
            'D' => Answer::Detach,
            'k' => { self.killed = true; Answer::Silent }
            'v' => {
                if p == "vCont?" { return Answer::Text("vCont;c;C;s;S;r".into()); }
                if let Some(a) = p.strip_prefix("vCont;") { return self.vcont(cpu, a); }
                if p.starts_with("vKill") { self.killed = true; return ok(); }
                unsupported()
            }
            'q' | 'Q' => self.query(cpu, p),
            _ => unsupported(),
        }
    }

    fn query(&mut self, cpu: &mut MetaCpu, p: &str) -> Answer {
        if let Some(f) = p.strip_prefix("qSupported") {
            let has = |n: &str| f.trim_start_matches(':').split(';').any(|x| x == n);
            if let Some(c) = self.client.as_mut() { c.swbreak = has("swbreak+"); c.hwbreak = has("hwbreak+"); }
            // GDB lists the architectures it takes register descriptions for.
            let stock = f.contains("xmlRegisters=");
            self.regs = Regs::new(self.description.unwrap_or(if stock { Description::I386 } else { Description::Meta }));
            return Answer::Text(format!("PacketSize={PACKET_SIZE:x};QStartNoAckMode+;qXfer:features:read+;vContSupported+;swbreak+;hwbreak+"));
        }
        if let Some(r) = p.strip_prefix("qXfer:features:read:") {
            let Some((annex, range)) = r.split_once(':') else { return error(EINVAL) };
            let Some((off, len)) = addr_len(range) else { return error(EINVAL) };
            if annex != "target.xml" { return error(0); }
            let xml = self.regs.target_xml().into_bytes();
            let off = (off as usize).min(xml.len());
            let end = off.saturating_add((len as usize).min(PACKET_SIZE - 16)).min(xml.len());
            let mut out = vec![if end == xml.len() { b'l' } else { b'm' }];
            out.extend_from_slice(&xml[off..end]);
            return Answer::Bytes(out);
        }
        if let Some(t) = p.strip_prefix("qThreadExtraInfo,") {
            return match self.thread_id(cpu, t) {
                Some(Some(t)) => Answer::Text(hex(monitor::thread_summary(cpu, t).as_bytes())),
                _ => error(EINVAL),
            };
        }
        match p {
            "QStartNoAckMode" => { if let Some(c) = self.client.as_mut() { c.no_ack = true; } ok() }
            "qC" => Answer::Text(format!("QC{:x}", self.selected(cpu) + 1)),
            "qfThreadInfo" => {
                let ids: Vec<String> = self.thread_list(cpu).iter().map(|t| format!("{:x}", t + 1)).collect();
                Answer::Text(format!("m{}", ids.join(",")))
            }
            "qsThreadInfo" => Answer::Text("l".into()),
            // An existing process: GDB detaches on quit instead of killing it.
            "qAttached" => Answer::Text("1".into()),
            _ => unsupported(),
        }
    }

    fn write_binary(&mut self, cpu: &mut MetaCpu, p: &[u8]) -> Answer {
        let Some(colon) = p.iter().position(|&b| b == b':') else { return error(EINVAL) };
        match std::str::from_utf8(&p[..colon]).ok().and_then(addr_len) {
            Some((a, len)) if len as usize == p.len() - colon - 1 => Self::write_memory(cpu, a, &p[colon + 1..]),
            _ => error(EINVAL),
        }
    }

    /// All or nothing: refused when any byte is not plain memory.
    fn write_memory(cpu: &mut MetaCpu, a: u32, data: &[u8]) -> Answer {
        let at = |i: usize| a.wrapping_add(i as u32);
        if !(0..data.len()).all(|i| cpu.memory.is_plain_mem(at(i))) { return error(EFAULT); }
        if data.iter().enumerate().all(|(i, &v)| cpu.debug_write8(at(i), v)) { ok() } else { error(EFAULT) }
    }

    fn breakpoint(&mut self, cpu: &mut MetaCpu, insert: bool, p: &str) -> Answer {
        let mut f = p.splitn(3, ',');
        let (Some(kind), Some(addr), Some(len)) = (f.next(), f.next().and_then(number), f.next()) else { return error(EINVAL) };
        let Some(len) = number(len.split(';').next().unwrap_or("")) else { return error(EINVAL) };
        let watch = match kind {
            "0" | "1" => {
                let set = if kind == "0" { &mut self.soft } else { &mut self.hard };
                if insert {
                    set.insert(addr);
                    cpu.debug_insert_breakpoint(addr);
                } else {
                    set.remove(&addr);
                    if !self.soft.contains(&addr) && !self.hard.contains(&addr) { cpu.remove_breakpoint(addr); }
                }
                return ok();
            }
            "2" => WatchKind::Write,
            "3" => WatchKind::Read,
            "4" => WatchKind::Access,
            _ => return unsupported(),
        };
        if len == 0 { return error(EINVAL); }
        let w = Watchpoint { addr, len, kind: watch };
        if insert { cpu.debug_insert_watchpoint(w); } else { cpu.debug_remove_watchpoint(w); }
        ok()
    }
}

#[cfg(test)]
mod tests;
