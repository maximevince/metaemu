//! `monitor` commands (qRcmd): emulator state GDB has no packets for.

use super::GdbServer;
use crate::cpu::{MetaCpu, NUM_HW_THREADS, U_A0, U_CT, U_D0, U_D1, U_TR};
use std::fmt::Write;

const HELP: &str = "\
help                      this text
insn                      instruction count, emulated time
threads                   state of every hardware thread
why                       details of the last stop (watchpoint access, fault)
dis [pc [n]]              instructions at an execution PC, MiniM expanded to 32 bits
code <pc>                 data address of the instruction at an execution PC
trace [n]                 last n executed instructions
bt [thread]               return-address candidates on the stack
tasks                     RTOS task blocks found in RAM (FS2340)
screenshot [file.ppm]     save the panel picture on the emulator's host (FS2340)
break                     list breakpoints and watchpoints
clear                     remove all breakpoints and watchpoints
until <insn>|off          stop the next resume at this instruction count (decimal)
mmio-read <addr>          32-bit load, peripherals included: MAY CHANGE THEIR STATE
mmio-write <addr> <val>   32-bit store, peripherals included
Addresses are hexadecimal. A thread is 1 (T0) to 4 (T3), default: the selected one.
";

fn addr(s: &str) -> Result<u32, String> {
    let h = s.trim_start_matches("0x").trim_start_matches("0X");
    super::packet::number(h).ok_or_else(|| format!("bad hexadecimal number '{s}'"))
}

fn count(s: Option<&&str>, default: usize, max: usize) -> Result<usize, String> {
    s.map_or(Ok(default), |s| s.parse().map(|n: usize| n.min(max)).map_err(|_| format!("bad count '{s}'")))
}

pub(super) fn run(gdb: &mut GdbServer, cpu: &mut MetaCpu, line: &str) -> String {
    let words: Vec<&str> = line.split_whitespace().collect();
    let (cmd, args) = match words.split_first() { Some((c, a)) => (*c, a), None => ("help", &[][..]) };
    command(gdb, cpu, cmd, args).unwrap_or_else(|e| format!("error: {e}\n"))
}

fn command(gdb: &mut GdbServer, cpu: &mut MetaCpu, cmd: &str, args: &[&str]) -> Result<String, String> {
    let mut o = String::new();
    let cur = gdb.selected(cpu);
    match cmd {
        "help" => o += HELP,
        "insn" => {
            let _ = writeln!(o, "instructions {}  emulated {} us ({} us skipped while idle)", cpu.instruction_count, cpu.emulated_us(), cpu.idle_us);
            if let Some(n) = cpu.debug_until_target() { let _ = writeln!(o, "until {n}"); }
        }
        "threads" => for t in 0..NUM_HW_THREADS { thread_state(cpu, t, &mut o); },
        "why" => { let _ = writeln!(o, "{}", gdb.last_stop); }
        "dis" => {
            let mut pc = match args.first() { Some(a) => addr(a)?, None => cpu.threads[cur].regs.pc };
            for _ in 0..count(args.get(1), 8, 4096)? {
                let (text, width) = cpu.debug_disassemble(cur, pc);
                let mark = if pc == cpu.threads[cur].regs.pc { "=>" } else { "  " };
                let _ = writeln!(o, "{mark} {}", text.trim_end());
                pc = pc.wrapping_add(width);
            }
        }
        "code" => {
            let pc = addr(args.first().ok_or("usage: code <pc>")?)?;
            let (a, len) = cpu.debug_code_location(cur, pc);
            let bytes: Option<Vec<u8>> = (0..len).map(|i| cpu.debug_read8(a.wrapping_add(i))).collect();
            let _ = writeln!(o, "pc {pc:08x} is stored at {a:08x}, {len} bytes: {}", bytes.map_or("not readable".into(), |b| super::packet::hex(&b)));
            let _ = writeln!(o, "{}", cpu.debug_disassemble(cur, pc).0.trim_end());
        }
        "trace" => {
            let n = count(args.first(), 20, 10_000)?;
            let last: Vec<_> = cpu.trace.iter().rev().take(n).copied().collect();
            for (t, pc, w) in last.into_iter().rev() {
                let _ = writeln!(o, "T{t} {pc:08x} {w:08x} {}", crate::isa::lookup(w).map_or("?", |t| t.name));
            }
        }
        "bt" => {
            let t = match args.first() {
                Some(a) => a.parse::<usize>().ok().and_then(|n| n.checked_sub(1)).filter(|&t| t < NUM_HW_THREADS).ok_or("thread must be 1 to 4")?,
                None => cur,
            };
            backtrace(cpu, t, &mut o);
        }
        "tasks" => {
            let tasks = tasks(cpu);
            if tasks.is_empty() { o += "no task blocks found\n"; } else {
                o += "block    state    sched    prio context  stack              entry    next     name\n";
                for k in tasks {
                    let _ = writeln!(o, "{:08x} {:08x} {:08x} {:4} {:08x} {:08x}-{:08x}  {:08x} {:08x} {}",
                        k.at, k.state, k.sched, k.prio, k.sp, k.stack.0, k.stack.1, k.entry, k.next, k.name);
                }
            }
        }
        "screenshot" => {
            let image = crate::fs2340::panel_ppm(cpu).ok_or("the firmware has not sent any panel pixels")?;
            let path = std::path::absolute(args.first().copied().unwrap_or("panel.ppm")).map_err(|e| e.to_string())?;
            std::fs::write(&path, &image).map_err(|e| format!("{}: {e}", path.display()))?;
            let _ = writeln!(o, "panel -> {}", path.display());
        }
        "break" => {
            let mut b: Vec<_> = cpu.breakpoints.values().map(|b| (b.address, b.hit_count)).collect();
            b.sort_unstable();
            for (a, hits) in &b { let _ = writeln!(o, "break {a:08x} hits {hits}"); }
            for w in cpu.debug_watchpoints() { let _ = writeln!(o, "watch {:08x}+{:x} {:?}", w.addr, w.len, w.kind); }
            if o.is_empty() { o += "none\n"; }
        }
        "clear" => { cpu.debug_clear(); o += "cleared\n"; }
        "until" => match args.first() {
            Some(&"off") => cpu.debug_until(None),
            Some(n) => {
                let n: u64 = n.replace('_', "").parse().map_err(|_| "bad instruction count")?;
                if n <= cpu.instruction_count { return Err(format!("already at instruction {}", cpu.instruction_count)); }
                cpu.debug_until(Some(n));
                let _ = writeln!(o, "the next continue stops at instruction {n}");
            }
            None => return Err("usage: until <insn>|off".into()),
        },
        "mmio-read" => {
            let a = addr(args.first().ok_or("usage: mmio-read <addr>")?)?;
            let _ = writeln!(o, "[{a:08x}] = {:08x}", cpu.debug_mmio_read(a)?);
        }
        "mmio-write" => {
            let (Some(a), Some(v)) = (args.first(), args.get(1)) else { return Err("usage: mmio-write <addr> <val>".into()) };
            let (a, v) = (addr(a)?, addr(v)?);
            cpu.debug_mmio_write(a, v)?;
            let _ = writeln!(o, "[{a:08x}] <- {v:08x}");
        }
        _ => return Err(format!("unknown command '{cmd}', try 'help'")),
    }
    Ok(o)
}

/// One-line state of a hardware thread, also used for qThreadExtraInfo.
pub(super) fn thread_summary(cpu: &MetaCpu, t: usize) -> String {
    let th = &cpu.threads[t];
    let state = match (th.running && !th.halted, th.regs.waiting) {
        (false, _) => "stopped",
        (true, true) => "waiting for a trigger",
        (true, false) => "running",
    };
    format!("T{t} {state}, {} level", if th.regs.istat { "interrupt" } else { "background" })
}

fn thread_state(cpu: &mut MetaCpu, t: usize, o: &mut String) {
    let next = if cpu.active_thread as usize == t { "  (scheduled)" } else { "" };
    let _ = writeln!(o, "{}{next}", thread_summary(cpu, t));
    if !cpu.threads[t].running { return; }
    let mut rd = |unit, no| cpu.debug_read_reg(t, unit, no).unwrap_or(0);
    let (stat, mask, stati, maski) = (rd(U_TR, 0), rd(U_TR, 1), rd(U_TR, 2), rd(U_TR, 3));
    let (status, timer, timeri) = (rd(U_CT, 2), rd(U_CT, 4), rd(U_CT, 13));
    let (ret, sp, fp) = (rd(U_D1, 4), rd(U_A0, 0), rd(U_A0, 1));
    let args = [rd(U_D1, 3), rd(U_D0, 3), rd(U_D1, 2), rd(U_D0, 2), rd(U_D1, 1), rd(U_D0, 1)];
    let r = &cpu.threads[t].regs;
    let _ = writeln!(o, "   PC={:08x} PCX={:08x} D1RtP={ret:08x} A0StP={sp:08x} A0FrP={fp:08x}", r.pc, r.pcx);
    let _ = writeln!(o, "   D1Ar1..D0Ar6={args:08x?}");
    let _ = writeln!(o, "   TXSTATUS={status:08x} TXSTAT={stat:08x} TXMASK={mask:08x} TXSTATI={stati:08x} TXMASKI={maski:08x} TXTIMER={timer:08x} TXTIMERI={timeri:08x}");
    let _ = writeln!(o, "   pending kicks: background {} interrupt {}", r.kicks, r.kicks_i);
}

/// Stack words inspected when the stack of the thread is not known.
const SCAN_WORDS: u32 = 2048;

/// Walk the stack downwards (META stacks grow up) and list every word that
/// points behind a call instruction. Left-over values of finished calls are
/// listed as well: there is no unwind information to tell them apart.
fn backtrace(cpu: &mut MetaCpu, t: usize, o: &mut String) {
    let (pc, ret, sp) = { let r = &cpu.threads[t].regs; (r.pc, r.d1[4], r.a0[0] & !3) };
    let line = |cpu: &mut MetaCpu, at: u32| cpu.debug_disassemble(t, at).0.trim_end().to_string();
    let _ = writeln!(o, "#0  pc     {}", line(cpu, pc));
    let mut n = 1;
    if let Some(at) = cpu.debug_is_return_address(t, ret) {
        let _ = writeln!(o, "#{n:<2} D1RtP  {ret:08x}  call at {}", line(cpu, at));
        n += 1;
    }
    let stack = tasks(cpu).into_iter().map(|k| k.stack).find(|&(a, b)| (a..=b).contains(&sp));
    let low = stack.map_or(sp.saturating_sub(4 * SCAN_WORDS), |s| s.0);
    let _ = writeln!(o, "stack {sp:08x} down to {low:08x}{}", if stack.is_some() { " (start of the task stack)" } else { "" });
    let mut a = sp;
    while a > low && n < 64 {
        a -= 4;
        let Some(v) = cpu.debug_read32(a) else { break };
        if let Some(at) = cpu.debug_is_return_address(t, v) {
            let _ = writeln!(o, "#{n:<2} [sp-{:x}] {v:08x}  call at {}", sp - a, line(cpu, at));
            n += 1;
        }
    }
}

pub(super) struct Task {
    pub at: u32, pub state: u32, pub sched: u32, pub prio: u32, pub sp: u32,
    pub stack: (u32, u32), pub next: u32, pub entry: u32, pub name: String,
}

/// Find the RTOS task blocks of the FS2340 firmware by their layout. No list
/// head is assumed; every RAM word is tried as the start of a block.
pub(super) fn tasks(cpu: &MetaCpu) -> Vec<Task> {
    const LEN: usize = 0x7c;
    let mut found = Vec::new();
    if !cpu.memory.is_fs2340() { return found; }
    for (base, data) in cpu.memory.ram_slices() {
        for off in (0..data.len().saturating_sub(LEN - 1)).step_by(4) {
            let w = |o: usize| u32::from_le_bytes(data[off + o..off + o + 4].try_into().unwrap());
            let (sp, stack, entry, prio) = (w(0x18), (w(0x2c), w(0x30)), w(0x78), w(0x14));
            // Cheap tests first: this runs on several million words.
            if stack.0 >= stack.1 || stack.1 - stack.0 > 0x10_0000 || stack.0 & 3 != 0 { continue; }
            if sp < stack.0 || sp > stack.1 || entry & 3 != 0 || entry < 0x8000_0000 || prio > 0xffff { continue; }
            if !cpu.memory.is_plain_mem(stack.0) || !cpu.memory.is_plain_mem(stack.1 - 1) { continue; }
            let Some(name) = name(cpu, w(0x24)) else { continue };
            found.push(Task { at: base + off as u32, state: w(0xc), sched: w(0x10), prio, sp, stack, next: w(0x34), entry, name });
        }
    }
    found
}

fn name(cpu: &MetaCpu, p: u32) -> Option<String> {
    let mut s = String::new();
    for i in 0..32 {
        match cpu.debug_read8(p.wrapping_add(i))? {
            0 => return (!s.is_empty()).then_some(s),
            b if b.is_ascii_graphic() || b == b' ' => s.push(b as char),
            _ => return None,
        }
    }
    None
}
