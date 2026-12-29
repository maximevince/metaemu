//! The stub over a real localhost socket, on small programs without firmware.

use super::*;
use crate::memory::{MemRegion, Memory};
use crate::peripherals::{Peripheral, SystemIrqController};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

const CODE: u32 = 0x8210_0000;
const DATA: u32 = 0x8210_1000;
const MMIO: u32 = 0x0200_0000;
const PC: usize = 96;

const ADD_D0_0_1: u32 = 0x0200_0008; // ADD D0.0,D0.0,#1
const SETD: u32 = 0xb600_0062; // SETD [A0.0+#0],D0.0
const GETD: u32 = 0xc608_0062; // GETD D0.1,[A0.0+#0]
fn branch(words: i32) -> u32 { 0xa000_0000 | (words as u32 & 0x7ffff) << 5 }

/// Counter that every read changes.
struct Fifo(Arc<AtomicU32>);
impl Peripheral for Fifo {
    fn read32(&mut self, _: u32) -> Result<u32, String> { Ok(self.0.fetch_add(1, Ordering::SeqCst)) }
    fn write32(&mut self, _: u32, _: u32) -> Result<(), String> { Ok(()) }
    fn name(&self) -> &str { "fifo" }
    fn base_addr(&self) -> u32 { MMIO }
    fn size(&self) -> u32 { 0x100 }
    fn as_any(&self) -> &dyn std::any::Any { self }
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any { self }
}

/// T0 counts in D0.0 and stores it at DATA; T1 only counts, at CODE+0x100.
fn machine(fs2340: bool, reads: Arc<AtomicU32>) -> MetaCpu {
    let mut m = Memory::with_audio_path(crate::audio::AudioPath::Off);
    m.fs2340 = fs2340;
    m.add_region(MemRegion::ram(CODE, 0x1000, "code".into()));
    m.add_region(MemRegion::ram(DATA, 0x1000, "data".into()));
    m.add_region(MemRegion::mmio(MMIO, 0x100, "fifo".into(), Arc::new(Mutex::new(Fifo(reads)))));
    for (i, w) in [ADD_D0_0_1, SETD, GETD, branch(-3)].into_iter().enumerate() { m.write32(CODE + 4 * i as u32, w).unwrap(); }
    for (i, w) in [ADD_D0_0_1, branch(-1)].into_iter().enumerate() { m.write32(CODE + 0x100 + 4 * i as u32, w).unwrap(); }
    let irq = if fs2340 { SystemIrqController::new_fs2340() } else { SystemIrqController::new() };
    let mut cpu = MetaCpu::new(m, Arc::new(Mutex::new(irq)));
    cpu.threads[0].regs.pc = CODE;
    cpu.threads[0].regs.a0[0] = DATA;
    cpu.threads[1].running = true;
    cpu.threads[1].regs.pc = CODE + 0x100;
    cpu
}

struct Target { address: SocketAddr, reads: Arc<AtomicU32>, thread: std::thread::JoinHandle<(u64, u64)> }

/// Run the machine under a server in its own thread until it is killed or has
/// executed `limit` instructions. The thread returns (instructions, native).
fn serve(fs2340: bool, start: Start, limit: u64, setup: fn(&mut MetaCpu)) -> Target {
    let mut server = GdbServer::bind("0", start, None).unwrap();
    let address = server.local_addr().unwrap();
    assert!(address.ip().is_loopback());
    let reads = Arc::new(AtomicU32::new(0));
    let r = reads.clone();
    let thread = std::thread::spawn(move || {
        let mut cpu = machine(fs2340, r);
        setup(&mut cpu);
        server.attach(&mut cpu);
        while cpu.instruction_count < limit && server.step(&mut cpu) == StopReason::None {}
        server.finish();
        (cpu.instruction_count, cpu.jit_stats.1)
    });
    Target { address, reads, thread }
}

struct Tester { stream: TcpStream, parser: Parser }
impl Tester {
    fn new(t: &Target) -> Self {
        let stream = TcpStream::connect(t.address).unwrap();
        stream.set_read_timeout(Some(Duration::from_secs(20))).unwrap();
        let mut s = Self { stream, parser: Parser::default() };
        assert!(s.ask("qSupported:swbreak+;hwbreak+").contains("PacketSize="));
        assert_eq!(s.ask("QStartNoAckMode"), "OK");
        s
    }
    fn send(&mut self, p: &str) { self.stream.write_all(&packet::frame(p.as_bytes())).unwrap(); }
    fn receive(&mut self) -> String {
        loop {
            match self.parser.next() {
                Some(Item::Packet(p)) => return String::from_utf8(p).unwrap(),
                Some(_) => continue,
                None => {}
            }
            let mut b = [0; 4096];
            let n = self.stream.read(&mut b).unwrap();
            assert!(n > 0, "connection closed");
            self.parser.push(&b[..n]);
        }
    }
    fn ask(&mut self, p: &str) -> String { self.send(p); self.receive() }
    fn reg(&mut self, thread: u32, n: usize) -> u32 {
        assert_eq!(self.ask(&format!("Hg{thread}")), "OK");
        unhex_u32(&self.ask(&format!("p{n:x}"))).unwrap()
    }
    fn word(&mut self, a: u32) -> u32 { unhex_u32(&self.ask(&format!("m{a:x},4"))).unwrap() }
    fn monitor(&mut self, cmd: &str) -> String {
        self.send(&format!("qRcmd,{}", hex(cmd.as_bytes())));
        let mut out = String::new();
        loop {
            let r = self.receive();
            if r == "OK" { return out; }
            out += std::str::from_utf8(&unhex(r.strip_prefix('O').unwrap()).unwrap()).unwrap();
        }
    }
}

fn kill(mut c: Tester, t: Target) -> (u64, u64) { c.send("k"); t.thread.join().unwrap() }

#[test]
fn halted_target_answers_queries_and_register_access() {
    let t = serve(true, Start::Halt, u64::MAX, |_| ());
    let mut c = Tester::new(&t);
    assert!(c.ask("?").starts_with("T05thread:1;"));
    assert_eq!(c.ask("qC"), "QC1");
    assert_eq!(c.ask("qfThreadInfo"), "m1,2");
    assert_eq!(c.ask("qsThreadInfo"), "l");
    assert_eq!((c.ask("T2"), c.ask("T3")), ("OK".into(), "E16".into()));
    assert_eq!(c.ask("vMustReplyEmpty"), "");
    assert_eq!((c.reg(1, PC), c.reg(2, PC)), (CODE, CODE + 0x100));
    // D0.3 is private to a thread, D0.16 is shared by all of them.
    assert_eq!(c.ask("Hg2"), "OK");
    assert_eq!(c.ask("P3=78563412"), "OK");
    assert_eq!(c.ask("P10=efbeadde"), "OK");
    assert_eq!((c.reg(1, 3), c.reg(2, 3)), (0, 0x1234_5678));
    assert_eq!((c.reg(1, 16), c.reg(2, 16)), (0xdead_beef, 0xdead_beef));
    let all = c.ask("g");
    assert_eq!(all.len(), 8 * 138);
    assert_eq!(&all[8 * PC..8 * PC + 8], hex_u32(CODE + 0x100));
    // Writing back what was read changes nothing.
    assert_eq!(c.ask(&format!("G{all}")), "OK");
    assert_eq!(c.ask("g"), all);
    let mut xml = String::new();
    loop {
        let part = c.ask(&format!("qXfer:features:read:target.xml:{:x},100", xml.len()));
        xml += &part[1..];
        if part.starts_with('l') { break; }
    }
    assert!(xml.contains("name=\"D1.31\"") && xml.contains("name=\"TXSTATUS\"") && xml.ends_with("</target>\n"));
    assert_eq!(kill(c, t).0, 0);
}

#[test]
fn memory_access_covers_plain_memory_only() {
    let t = serve(true, Start::Halt, u64::MAX, |_| ());
    let mut c = Tester::new(&t);
    assert_eq!(c.word(CODE + 4), SETD);
    assert_eq!(c.ask(&format!("M{:x},3:010203", DATA + 0x11)), "OK");
    c.stream.write_all(&packet::frame(&[format!("X{:x},4:", DATA + 0x14).as_bytes(), b"#$}*"].concat())).unwrap();
    assert_eq!(c.receive(), "OK");
    assert_eq!(c.ask(&format!("m{:x},8", DATA + 0x10)), "0001020323247d2a");
    // A read that runs off the end is short, a write is refused as a whole.
    assert_eq!(c.ask(&format!("m{:x},8", DATA + 0xffe)), "0000");
    assert_eq!(c.ask(&format!("M{:x},4:11111111", DATA + 0xffe)), "E0e");
    assert_eq!(c.ask(&format!("m{:x},2", DATA + 0xffe)), "0000");
    // Peripherals are refused and see nothing; the monitor command is explicit.
    assert_eq!(c.ask(&format!("m{MMIO:x},4")), "E0e");
    assert_eq!(c.ask(&format!("M{MMIO:x},4:00000000")), "E0e");
    assert_eq!(t.reads.load(Ordering::SeqCst), 0);
    assert!(c.monitor("mmio-read 2000000").contains("= 00000000"));
    assert!(c.monitor("mmio-read 2000000").contains("= 00000001"));
    assert!(c.monitor("nonsense").starts_with("error:"));
    kill(c, t);
}

fn breakpoints_and_steps(fs2340: bool) {
    let t = serve(fs2340, Start::Halt, u64::MAX, |_| ());
    let mut c = Tester::new(&t);
    assert_eq!(c.ask(&format!("Z0,{:x},4", CODE + 4)), "OK");
    for n in 1..=3 {
        let stop = c.ask("vCont;c");
        assert!(stop.starts_with("T05thread:1;swbreak:;"), "{stop}");
        assert_eq!((c.reg(1, PC), c.reg(1, 0)), (CODE + 4, n));
    }
    // Step off the breakpoint, then step the other thread only.
    assert!(c.ask("vCont;s:1;c").starts_with("T05thread:1;"));
    assert_eq!(c.reg(1, PC), CODE + 8);
    let count = c.reg(2, 0);
    let at = c.reg(2, PC);
    for _ in 0..2 { assert!(c.ask("vCont;s:2").starts_with("T05thread:2;")); }
    assert_eq!((c.reg(2, PC), c.reg(2, 0)), (at, count + 1));
    assert_eq!(c.reg(1, PC), CODE + 8);
    // Hc selects the thread of the old-style packets.
    assert_eq!(c.ask("Hc1"), "OK");
    assert!(c.ask("s").starts_with("T05thread:1;"));
    assert_eq!((c.reg(1, PC), c.reg(2, PC)), (CODE + 12, at));
    assert_eq!(c.ask("Hc-1"), "OK");
    // Range step: leave [CODE, CODE+0x10) never happens, the breakpoint does.
    assert!(c.ask(&format!("vCont;r{CODE:x},{:x}:1;c", CODE + 0x10)).contains("swbreak"));
    assert_eq!(c.ask(&format!("z0,{:x},4", CODE + 4)), "OK");
    assert_eq!(c.ask(&format!("Z1,{:x},4", CODE + 0x100)), "OK");
    assert!(c.ask("c").starts_with("T05thread:2;hwbreak:;"));
    assert_eq!(c.monitor("clear"), "cleared\n");
    // Ctrl-C.
    c.send("c");
    std::thread::sleep(Duration::from_millis(20));
    c.stream.write_all(&[3]).unwrap();
    assert!(c.receive().starts_with("T02thread:"));
    kill(c, t);
}

#[test]
fn breakpoints_and_steps_fs2340() { breakpoints_and_steps(true); }
#[test]
fn breakpoints_and_steps_fs2026() { breakpoints_and_steps(false); }

fn watchpoints(fs2340: bool) {
    let t = serve(fs2340, Start::Halt, u64::MAX, |_| ());
    let mut c = Tester::new(&t);
    // One byte inside the accessed word.
    assert_eq!(c.ask(&format!("Z2,{:x},1", DATA + 1)), "OK");
    let stop = c.ask("vCont;c");
    assert!(stop.starts_with(&format!("T05thread:1;watch:{:x};", DATA + 1)), "{stop}");
    assert_eq!((c.reg(1, PC), c.word(DATA)), (CODE + 8, 1));
    let why = c.monitor("why");
    assert!(why.contains(&format!("write of 00000001 (was 00000000), 4 bytes at {DATA:08x} by the instruction at {:08x}", CODE + 4)), "{why}");
    assert_eq!(c.ask(&format!("z2,{:x},1", DATA + 1)), "OK");
    assert_eq!(c.ask(&format!("Z3,{DATA:x},4")), "OK");
    assert!(c.ask("vCont;c").contains(&format!("rwatch:{DATA:x};")));
    assert_eq!(c.reg(1, PC), CODE + 12);
    assert_eq!(c.ask(&format!("z3,{DATA:x},4")), "OK");
    assert_eq!(c.ask(&format!("Z4,{DATA:x},4")), "OK");
    for pc in [CODE + 8, CODE + 12] {
        assert!(c.ask("vCont;c").contains(&format!("awatch:{DATA:x};")));
        assert_eq!(c.reg(1, PC), pc);
    }
    kill(c, t);
}

#[test]
fn watchpoints_fs2340() { watchpoints(true); }
#[test]
fn watchpoints_fs2026() { watchpoints(false); }

/// Breakpoints and watchpoints set after the loop has been compiled.
#[test]
fn debugging_works_after_native_code_has_run() {
    let t = serve(false, Start::At(2_000_000), u64::MAX, |_| ());
    // Let the start condition halt the machine before connecting.
    std::thread::sleep(Duration::from_millis(500));
    let mut c = Tester::new(&t);
    c.monitor("until 3000000");
    assert!(c.ask("vCont;c").starts_with("T05"));
    assert!(c.monitor("insn").starts_with("instructions 3000000 "));
    assert_eq!(c.ask(&format!("Z0,{:x},4", CODE + 8)), "OK");
    c.ask("vCont;c");
    let n = c.reg(1, 0);
    for i in 1..=5 {
        assert!(c.ask("vCont;c").contains("swbreak"));
        assert_eq!((c.reg(1, PC), c.reg(1, 0)), (CODE + 8, n + i));
    }
    assert_eq!(c.ask(&format!("z0,{:x},4", CODE + 8)), "OK");
    assert_eq!(c.ask(&format!("Z2,{DATA:x},4")), "OK");
    for i in 6..=8 {
        assert!(c.ask("vCont;c").contains("watch"));
        assert_eq!(c.word(DATA), n + i);
    }
    let (_, native) = kill(c, t);
    #[cfg(feature = "jit")]
    assert!(native > 1_000_000 || std::env::var_os("METAEMU_NO_JIT").is_some(), "only {native} native instructions");
    let _ = native;
}

/// Compact code: the PC advances 4 per halfword and the code is stored at half
/// the offset.
#[test]
fn compact_code_uses_execution_addresses() {
    fn setup(cpu: &mut MetaCpu) {
        cpu.memory.add_region(MemRegion::ram(0x8208_0000, 0x1000, "compact".into()));
        for i in 0..64 { cpu.memory.write8(0x8208_0000 + 2 * i, 0x10).unwrap(); cpu.memory.write8(0x8208_0001 + 2 * i, 0x9d).unwrap(); }
        cpu.threads[0].regs.ct[29] = 0x80;
        cpu.threads[1].running = false;
    }
    let t = serve(true, Start::Halt, u64::MAX, setup);
    let mut c = Tester::new(&t);
    assert_eq!(c.ask(&format!("Z0,{:x},2", CODE + 0x10)), "OK");
    assert!(c.ask("vCont;c").contains("swbreak"));
    assert_eq!(c.reg(1, PC), CODE + 0x10);
    assert!(c.monitor("insn").starts_with("instructions 4 "));
    assert!(c.ask("vCont;s:1").starts_with("T05"));
    assert_eq!(c.reg(1, PC), CODE + 0x14);
    // `m` is a data load: the PC as an address gives other bytes.
    assert_eq!(c.word(CODE), ADD_D0_0_1);
    let code = c.monitor(&format!("code {CODE:x}"));
    assert!(code.contains("stored at 82080000, 2 bytes: 109d"), "{code}");
    assert!(code.contains("a3011020 MOV"), "{code}");
    kill(c, t);
}

#[test]
fn faults_halt_the_machine_for_inspection() {
    let t = serve(true, Start::Halt, u64::MAX, |cpu| {
        cpu.threads[1].running = false;
        cpu.threads[0].regs.a0[0] = 0x9000_0000;
    });
    let mut c = Tester::new(&t);
    for _ in 0..2 {
        assert!(c.ask("vCont;c").starts_with("T0bthread:1;"));
        assert_eq!((c.reg(1, PC), c.reg(1, 0)), (CODE + 4, 1));
    }
    assert!(c.monitor("why").contains("fault:"));
    // Repair A0.0 and go on.
    assert_eq!(c.ask(&format!("P40={}", hex_u32(DATA))), "OK");
    assert!(c.ask("vCont;s:1").starts_with("T05"));
    assert_eq!(c.word(DATA), 1);
    kill(c, t);
}

#[test]
fn closing_keeps_the_state_and_detach_runs_on() {
    let t = serve(true, Start::Run, 30_000_000, |_| ());
    let mut c = Tester::new(&t);
    assert!(c.ask("?").starts_with("T02"));
    assert_eq!(c.ask(&format!("Z0,{:x},4", CODE + 4)), "OK");
    let n = c.reg(1, 0);
    drop(c);
    let mut c = Tester::new(&t);
    assert_eq!(c.reg(1, 0), n);
    assert!(c.ask("vCont;c").contains("swbreak"));
    assert_eq!(c.ask("D"), "OK");
    let begin = Instant::now();
    assert_eq!(t.thread.join().unwrap().0, 30_000_000);
    assert!(begin.elapsed() < Duration::from_secs(60));
}

#[test]
fn the_end_of_the_run_is_reported() {
    let t = serve(true, Start::Halt, 1000, |_| ());
    let mut c = Tester::new(&t);
    assert_eq!(c.ask("vCont;c"), "W00");
    assert_eq!(t.thread.join().unwrap().0, 1000);
}

fn state(cpu: &MetaCpu) -> Vec<u64> {
    let mut v = vec![cpu.instruction_count, cpu.cycle_count, cpu.idle_us, cpu.active_thread as u64];
    for t in &cpu.threads[..2] {
        let r = &t.regs;
        v.extend(r.d0.iter().chain(&r.d1).chain(&r.a0).chain(&r.a1).chain(&r.ct).chain(&r.tr).map(|&x| x as u64));
        v.extend([r.pc as u64, r.pcx as u64]);
    }
    v
}

/// Stops at breakpoints, watchpoints and after steps of the scheduled thread
/// do not change what is executed.
#[test]
fn stops_do_not_disturb_the_run() {
    use crate::cpu::debugger::{Resume::*, Watchpoint};
    // The block runner ends its blocks on multiples of 64 instructions.
    const END: u64 = 64 * 800;
    let mut free = machine(true, Default::default());
    while free.instruction_count < END { free.step().unwrap(); }
    let mut cpu = machine(true, Default::default());
    cpu.debug_insert_breakpoint(CODE + 4);
    cpu.debug_insert_breakpoint(CODE + 0x104);
    cpu.debug_insert_watchpoint(Watchpoint { addr: DATA, len: 4, kind: WatchKind::Access });
    let mut stops = 0;
    while cpu.instruction_count < END {
        if let Some(ev) = cpu.debug_step().unwrap() {
            stops += 1;
            let t = match ev { DebugEvent::Breakpoint { thread, .. } | DebugEvent::Stepped { thread } => thread, _ => cpu.active_thread as usize };
            let mut plan = [Continue; NUM_HW_THREADS];
            if stops % 3 == 0 { plan[t] = Step; }
            cpu.debug_resume(plan, Some(t));
        }
    }
    assert!(stops > 20_000, "{stops}");
    assert_eq!(state(&cpu), state(&free));
}

#[test]
fn start_option_and_address_forms() {
    assert_eq!("halt".parse(), Ok(Start::Halt));
    assert_eq!("run".parse(), Ok(Start::Run));
    assert_eq!("1_300_000_000".parse(), Ok(Start::At(1_300_000_000)));
    assert!("soon".parse::<Start>().is_err());
    assert_eq!(listen_address("1234"), "127.0.0.1:1234");
    assert_eq!(listen_address(":1234"), "127.0.0.1:1234");
    assert_eq!(listen_address("0.0.0.0:1234"), "0.0.0.0:1234");
}
