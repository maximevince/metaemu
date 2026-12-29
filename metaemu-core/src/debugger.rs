//! Debugger support of the CPU: controlled execution of the hardware threads,
//! breakpoints, watchpoints and side-effect-free inspection.
//!
//! `debug_step` runs the same prologue and body as `MetaCpu::step`, so a run
//! under the debugger executes the same instruction stream as a free run.
//! A breakpoint is checked after the prologue has picked the thread that
//! executes next; the prologue is then remembered as done (`primed`) and is not
//! repeated on resume, which keeps timers and scheduling unchanged by a stop.
//!
//! The front end (GDB stub, UI) is in `crate::gdb`.

use super::*;

/// What a hardware thread does when the machine is resumed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resume {
    Continue,
    /// Execute one instruction, then stop the machine.
    Step,
    /// Step until the PC leaves [start, end).
    Range(u32, u32),
    /// Do not schedule this thread.
    Hold,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WatchKind { Write, Read, Access }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Watchpoint { pub addr: u32, pub len: u32, pub kind: WatchKind }

/// A data access that matched a watchpoint.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WatchHit {
    pub thread: usize,
    /// PC of the accessing instruction (the thread has already moved on).
    pub pc: u32,
    /// First watched byte touched, in the address space of the watchpoint.
    pub addr: u32,
    pub kind: WatchKind,
    pub write: bool,
    pub access: u32,
    pub size: u32,
    /// Value written (writes only).
    pub value: Option<u32>,
    /// Plain-memory contents before a write, or the value read.
    pub old: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DebugEvent {
    Breakpoint { thread: usize, pc: u32 },
    Stepped { thread: usize },
    Watch(WatchHit),
    /// The instruction count given to `debug_until` has been reached.
    Until,
    Fault { thread: usize, illegal: bool, what: String },
    /// No hardware thread can run.
    Halted,
}

#[derive(Default)]
pub struct DebugState {
    /// At least one watchpoint is set (tested on every load and store).
    pub(super) watching: bool,
    watch: Vec<Watchpoint>,
    hit: Option<WatchHit>,
    plan: Option<[Resume; NUM_HW_THREADS]>,
    /// The prologue for the next instruction has already run.
    primed: bool,
    /// (PC, interrupt level) each thread was resumed from: a breakpoint there
    /// is ignored until the instruction has completed.
    skip: [Option<(u32, bool)>; NUM_HW_THREADS],
    until: Option<u64>,
}

/// Longest run of one `fast_run` call: 64 turns of a 512-instruction trace
/// budget plus chaining. Closer than this to `until`, only interpret.
const JIT_RUN_MAX: u64 = 64 * 1024;

impl MetaCpu {
    /// Choose what every thread does next. Threads in `reported` pass a
    /// breakpoint at their current PC once.
    pub fn debug_resume(&mut self, plan: [Resume; NUM_HW_THREADS], reported: Option<usize>) {
        for t in 0..NUM_HW_THREADS {
            let r = &self.threads[t].regs;
            let stepped = matches!(plan[t], Resume::Step | Resume::Range(..));
            self.dbg.skip[t] = (stepped || reported == Some(t)).then_some((r.pc, r.istat));
        }
        self.dbg.plan = plan.iter().any(|p| *p != Resume::Continue).then_some(plan);
        self.dbg.hit = None;
    }

    /// Stop once `instruction_count` reaches `at`.
    pub fn debug_until(&mut self, at: Option<u64>) { self.dbg.until = at; }
    pub fn debug_until_target(&self) -> Option<u64> { self.dbg.until }

    /// Execute one instruction (or one JIT block when nothing needs instruction
    /// granularity). Some(event) = the machine must stop.
    pub fn debug_step(&mut self) -> Result<Option<DebugEvent>> {
        if self.dbg.until.is_some_and(|n| self.instruction_count >= n) {
            self.dbg.until = None;
            return Ok(Some(DebugEvent::Until));
        }
        if !self.dbg.primed { self.step_prologue(); self.dbg.primed = true; }
        if self.dbg.plan.is_some() && !self.debug_apply_holds() { return Ok(Some(DebugEvent::Halted)); }

        let t = self.active_thread as usize;
        let (pc, istat) = (self.threads[t].regs.pc, self.threads[t].regs.istat);
        if !self.threads[t].running || self.threads[t].halted {
            // The next prologue may wake a thread.
            self.dbg.primed = false;
            return Ok(Some(DebugEvent::Halted));
        }
        if self.debug_has_breakpoint(pc) && self.dbg.skip[t] != Some((pc, istat)) {
            if let Some(b) = self.breakpoints.get_mut(&pc) { b.hit_count += 1; }
            return Ok(Some(DebugEvent::Breakpoint { thread: t, pc }));
        }

        let near_end = self.dbg.until.is_some_and(|n| n - self.instruction_count <= JIT_RUN_MAX);
        if self.jit_on && !self.memory.fs2340 && !self.dbg_any && !self.dbg.watching && !near_end
            && self.dbg.plan.is_none() && self.dbg.skip.iter().all(|s| s.is_none())
        {
            self.dbg.primed = false;
            return Ok(match self.fast_run() {
                Ok(StopReason::Breakpoint) => {
                    self.dbg.primed = true;
                    let t = self.active_thread as usize;
                    Some(DebugEvent::Breakpoint { thread: t, pc: self.threads[t].regs.pc })
                }
                Ok(StopReason::Halt) => Some(DebugEvent::Halted),
                Ok(StopReason::None | StopReason::SingleStep) => None,
                Ok(_) => Some(self.debug_fault()),
                Err(e) => Some(DebugEvent::Fault { thread: self.active_thread as usize, illegal: false, what: e.to_string() }),
            });
        }

        // `single_step` makes `step_body` pass its own breakpoint check.
        self.dbg.primed = false;
        self.single_step = true;
        let res = self.step_body();
        self.single_step = false;
        match res {
            Ok(StopReason::None | StopReason::SingleStep) => {}
            // The PC has not moved: a retry must not run the prologue again.
            Ok(_) => { self.dbg.primed = true; return Ok(Some(self.debug_fault())); }
            Err(e) => { self.dbg.primed = true; return Ok(Some(DebugEvent::Fault { thread: t, illegal: false, what: e.to_string() })); }
        }
        let r = &self.threads[t].regs;
        let now = r.pc;
        match self.dbg.skip[t] {
            // A blocking TXSTAT read retries the same PC until a trigger comes.
            Some(s) if s == (pc, istat) => if !(r.waiting && now == pc) { self.dbg.skip[t] = None; },
            // Code of an interrupt taken before the instruction keeps the mark.
            Some((_, level)) if level || !istat => self.dbg.skip[t] = None,
            _ => {}
        }
        if let Some(h) = self.dbg.hit.take() { return Ok(Some(DebugEvent::Watch(h))); }
        Ok(match self.dbg.plan.map_or(Resume::Continue, |p| p[t]) {
            Resume::Step => Some(DebugEvent::Stepped { thread: t }),
            Resume::Range(a, b) if !(a..b).contains(&now) => Some(DebugEvent::Stepped { thread: t }),
            _ => None,
        })
    }

    /// Give the turn of a held thread to the next one that may run.
    fn debug_apply_holds(&mut self) -> bool {
        let Some(plan) = self.dbg.plan else { return true };
        let a = self.active_thread as usize;
        if plan[a] != Resume::Hold { return true; }
        let next = (1..NUM_HW_THREADS).map(|i| (a + i) % NUM_HW_THREADS)
            .find(|&t| plan[t] != Resume::Hold && self.threads[t].running && !self.threads[t].halted);
        let Some(t) = next else { return false };
        self.active_thread = t as u8;
        self.check_triggers();
        true
    }

    fn debug_fault(&self) -> DebugEvent {
        let what = self.last_fault.as_ref().map(|f| f.what.clone()).unwrap_or_default();
        let illegal = what.starts_with("MiniM decode") || what.starts_with("no matching opcode");
        DebugEvent::Fault { thread: self.active_thread as usize, illegal, what }
    }

    // ---------------- breakpoints and watchpoints ----------------

    #[inline]
    pub fn debug_has_breakpoint(&self, pc: u32) -> bool {
        let b = ((pc >> 2) & 0xFFFF) as usize;
        self.pc_filter[b >> 6] >> (b & 63) & 1 != 0 && self.breakpoints.get(&pc).is_some_and(|b| b.enabled)
    }

    pub fn debug_insert_breakpoint(&mut self, pc: u32) {
        if self.breakpoints.contains_key(&pc) { return; }
        self.add_breakpoint(pc);
        // Drop compiled traces that contain this PC.
        self.memory.code_epoch = self.memory.code_epoch.wrapping_add(1);
    }

    pub fn debug_insert_watchpoint(&mut self, w: Watchpoint) {
        if !self.dbg.watch.contains(&w) { self.dbg.watch.push(w); }
        self.dbg.watching = true;
    }

    pub fn debug_remove_watchpoint(&mut self, w: Watchpoint) -> bool {
        let n = self.dbg.watch.len();
        self.dbg.watch.retain(|x| *x != w);
        self.dbg.watching = !self.dbg.watch.is_empty();
        self.dbg.watch.len() != n
    }

    pub fn debug_watchpoints(&self) -> &[Watchpoint] { &self.dbg.watch }

    /// Remove every breakpoint and watchpoint and let all threads run.
    pub fn debug_clear(&mut self) {
        self.breakpoints.clear();
        self.dbg.watch.clear();
        self.dbg.watching = false;
        self.dbg.until = None;
    }

    /// Called by the load and store paths while a watchpoint is set, before
    /// the access. Addresses are compared after alias translation.
    #[cold]
    pub(super) fn debug_access(&mut self, a: u32, size: u32, write: Option<u32>) {
        if self.dbg.hit.is_some() { return; }
        let first = self.memory.canonical(a);
        for w in &self.dbg.watch {
            let base = self.memory.canonical(w.addr);
            // Offsets relative to the watched range, safe at the address-space end.
            let off = first.wrapping_sub(base);
            let inside = off < w.len;
            if !inside && base.wrapping_sub(first) >= size { continue; }
            match (w.kind, write.is_some()) { (WatchKind::Write, false) | (WatchKind::Read, true) => continue, _ => {} }
            let old = self.debug_peek(a, size);
            self.dbg.hit = Some(WatchHit {
                thread: self.active_thread as usize, pc: self.active_regs_ref().pc,
                addr: if inside { w.addr.wrapping_add(off) } else { w.addr },
                kind: w.kind, write: write.is_some(), access: a, size, value: write, old,
            });
            return;
        }
    }

    // ---------------- inspection without side effects ----------------

    fn debug_peek(&self, a: u32, size: u32) -> Option<u32> {
        (0..size).try_fold(0, |v, i| Some(v | (self.debug_read8(a.wrapping_add(i))? as u32) << (8 * i)))
    }

    /// What a data load at `a` returns, for plain memory only. Peripherals and
    /// unmapped addresses give None: reading them could change their state.
    pub fn debug_read8(&self, a: u32) -> Option<u8> {
        if !self.memory.is_plain_mem(a) { return None; }
        self.memory.read8(a).ok()
    }

    pub fn debug_read32(&self, a: u32) -> Option<u32> { self.debug_peek(a, 4) }

    pub fn debug_write8(&mut self, a: u32, v: u8) -> bool {
        self.memory.is_plain_mem(a) && self.memory.write8(a, v).is_ok()
    }

    /// A real guest-style 32-bit load, peripherals included.
    pub fn debug_mmio_read(&mut self, a: u32) -> Result<u32, String> {
        let hit = self.dbg.hit.take();
        let r = self.ld32(a);
        self.dbg.hit = hit;
        r
    }

    /// A real guest-style 32-bit store, peripherals included.
    pub fn debug_mmio_write(&mut self, a: u32, v: u32) -> Result<(), String> {
        let hit = self.dbg.hit.take();
        let r = self.st32(a, v);
        self.dbg.hit = hit;
        r
    }

    fn debug_as_thread<R>(&mut self, t: usize, f: impl FnOnce(&mut Self) -> R) -> R {
        let saved = std::mem::replace(&mut self.active_thread, t as u8);
        let r = f(self);
        self.active_thread = saved;
        r
    }

    /// Register as thread `t` would read it. Unit RD (the load pipeline) pops
    /// on read and is refused.
    pub fn debug_read_reg(&mut self, t: usize, unit: u32, no: u32) -> Option<u32> {
        match (unit, no) {
            (U_PC, 0) => Some(self.threads[t].regs.pc),
            (U_RD, _) => None,
            _ => self.debug_as_thread(t, |c| c.rd(unit, no)),
        }
    }

    /// Store a register without the side effects of a guest write. False for
    /// registers whose read value is not their state (trigger status, TXENABLE).
    pub fn debug_write_reg(&mut self, t: usize, unit: u32, no: u32, v: u32) -> bool {
        match (unit, no) {
            (U_PC, 0) => {
                let r = &mut self.threads[t].regs;
                if r.pc != v { r.pc = v; r.waiting = false; }
                true
            }
            (U_CT, 0) => false,
            (U_TR, 1 | 3 | 5 | 7) => { self.threads[t].regs.tr[no as usize] = v; true }
            (U_TR | U_RD | U_TT, _) => false,
            _ => self.debug_as_thread(t, |c| c.wr(unit, no, v)).is_ok(),
        }
    }

    /// Data address and size in bytes of the instruction at an execution PC.
    /// For compact MiniM code this differs from the PC.
    pub fn debug_code_location(&mut self, t: usize, pc: u32) -> (u32, u32) {
        self.debug_as_thread(t, |c| {
            if c.memory.fs2340 && c.minim_enabled_at(pc) {
                let width = c.fetch_fs2340_instruction(pc).map_or(4, |(_, w)| w);
                (Self::minim_linear(pc), width / 2)
            } else { (pc, 4) }
        })
    }

    /// Instruction word (expanded to 32 bits for MiniM), its PC width and
    /// template at an execution PC of thread `t`.
    pub fn debug_decode(&mut self, t: usize, pc: u32) -> Option<(u32, u32, &'static Template)> {
        self.debug_as_thread(t, |c| {
            let (w, width) = if c.memory.fs2340 {
                let at = if c.minim_enabled_at(pc) { Self::minim_linear(pc) } else { pc };
                if !c.memory.is_plain_mem(at) { return None; }
                c.fetch_fs2340_instruction(pc).ok()?
            } else { (c.debug_read32(pc)?, 4) };
            Some((w, width, crate::isa::lookup(w)?))
        })
    }

    /// `pc word name operands` and the PC width of one instruction.
    pub fn debug_disassemble(&mut self, t: usize, pc: u32) -> (String, u32) {
        match self.debug_decode(t, pc) {
            Some((w, width, tp)) => (format!("{pc:08x} {w:08x} {:7} {}", tp.name, Self::disasm_args(tp, w, pc)), width),
            None => (format!("{pc:08x} -------- (no instruction)"), 4),
        }
    }

    /// Whether `ret` follows a call instruction of thread `t`.
    pub fn debug_is_return_address(&mut self, t: usize, ret: u32) -> Option<u32> {
        if ret & 3 != 0 { return None; }
        [4u32, 8].into_iter().find_map(|w| {
            let at = ret.wrapping_sub(w);
            let (insn, width, tp) = self.debug_decode(t, at)?;
            let call = match tp.enc {
                Enc::Callr => true,
                Enc::Jump => tp.name == "CALL",
                // SWAP PC,D1RtP: jump to D1RtP and leave the return address there.
                Enc::Swap => matches!(((insn >> 5) & 0xf, (insn >> 10) & 0xf), (U_PC, U_D1) | (U_D1, U_PC)),
                _ => false,
            };
            (call && width == w).then_some(at)
        })
    }
}
