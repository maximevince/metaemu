//! Native traces for the FS2340 block runner (`MetaCpu::fs2340_run`).
//!
//! Traces are the firmware's own instructions, translated by [`crate::jit`].
//! A native run leaves exactly the state the interpreter would: it starts right
//! after a step prologue and is limited to the instructions before the next
//! event (64-instruction poll, end of the time slice, interrupt delivery,
//! timer expiry, scripted key, rescan), so the prologues it skips have
//! nothing to do but count. Whatever cannot be translated, device accesses
//! above all, leaves the trace and is interpreted.
//!
//! Because the two are interchangeable at every instruction, traces are
//! compiled by background threads while the interpreter goes on
//! (METAEMU_JIT_SYNC=1 waits for them instead).
use super::*;
use crate::jit::{Compiler, Ins, Op, Shape, TraceFn, Xop};
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;

const SLOTS: usize = 1 << 17;
const MAX_OPS: usize = 32;
/// Traces kept before everything is dropped and built again.
const MAX_TRACES: usize = 200_000;
/// Most cycles one instruction can be charged (`insn_cycles`, MgetMset).
const MAX_CYCLES: u64 = 31;
/// Times the any-entry variant of a trace is missed before it is compiled.
const ANY_AFTER: u8 = 16;
/// Traces compiled before their code is made executable together.
const BATCH: usize = 32;
const NONE: u32 = u32::MAX;
/// Key of no trace: keys are a word address, with bit 0 set for MiniM.
const EMPTY: u32 = 2;

struct Trace2 {
    key: u32,
    pc: u32,
    /// Address and word of each instruction; empty = nothing translatable here.
    insns: Vec<(u32, u32)>,
    page: u32,
    gen: Cell<u32>,
    epoch: u32,
    /// Where the code lies and what it was when translated.
    start: u32,
    code: Vec<u8>,
    /// Cycles of the first k instructions; `taken`: the k-th redirected the PC.
    prefix: [u16; MAX_OPS + 1],
    taken: [u16; MAX_OPS + 1],
    /// Cycles of a pass that loops back to the start.
    pass: u32,
    hw_loop: u32,
    /// The last instruction may write trigger masks.
    masks: bool,
    f: Option<TraceFn>,
    /// The variant with any entry and exit, compiled when often needed.
    any: Option<TraceFn>,
    any_missed: Cell<u8>,
    /// Trace of the same key built before this one.
    older: u32,
    /// Last two successors: (key, trace).
    links: Cell<[(u32, u32); 2]>,
}

/// A straight run of code, decoded.
struct Run {
    ops: Vec<Ins>,
    first: Fs2340Line,
    start: u32,
    code: Vec<u8>, ends: bool }

struct Job { round: u32, trace: u32, pc: u32, ops: Vec<Ins>, shape: Shape }
struct Done { round: u32, trace: u32, any: bool, f: Option<TraceFn> }

/// The compiler threads. They end when this is dropped.
struct Pool { jobs: mpsc::Sender<Job>, results: mpsc::Receiver<Done>, ready: Arc<AtomicBool>, waiting: usize }

fn new_compiler() -> Option<Compiler> {
    Compiler::new(jit_ld as *const u8, jit_st as *const u8, jit_range as *const u8, jit_exec as *const u8,
        jit_sync as *const u8, jit_cmem as *const u8, jit_trace_lookup as *const u8, true)
}

impl Pool {
    fn new() -> Self {
        let (jobs, queue) = mpsc::channel::<Job>();
        let (out, results) = mpsc::channel();
        let queue = Arc::new(Mutex::new(queue));
        let ready = Arc::new(AtomicBool::new(false));
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        for _ in 0..(cores / 4).clamp(1, 4) {
            let (queue, out, ready) = (queue.clone(), out.clone(), ready.clone());
            let work = move || {
                let mut comp = new_compiler();
                loop {
                    let batch: Vec<Job> = {
                        let q = queue.lock().unwrap();
                        let Ok(first) = q.recv() else { return };
                        std::iter::once(first).chain(q.try_iter().take(BATCH - 1)).collect()
                    };
                    let mut define = |comp: &mut Option<Compiler>| -> Vec<_> {
                        batch.iter().map(|j| comp.as_mut().and_then(|c| c.define(j.pc, &j.ops, j.shape))).collect()
                    };
                    let mut ids = define(&mut comp);
                    if ids.iter().any(|i| i.is_none()) {
                        // Code space used up: go on in a new one.
                        comp = new_compiler();
                        ids = define(&mut comp);
                    }
                    let finished = comp.as_mut().and_then(|c| c.finish(batch[0].pc)).is_some();
                    for (j, id) in batch.iter().zip(ids) {
                        let f = id.filter(|_| finished).and_then(|id| Some(comp.as_ref()?.code(id)));
                        if out.send(Done { round: j.round, trace: j.trace, any: j.shape.any, f }).is_err() { return; }
                    }
                    ready.store(true, Ordering::Release);
                }
            };
            let _ = std::thread::Builder::new().name("fs2340-jit".into()).spawn(work);
        }
        Pool { jobs, results, ready, waiting: 0 }
    }
}

#[derive(Default)]
pub(super) struct Fs2340Jit {
    slots: Vec<(u32, u32)>,
    /// Newest trace of each key, for those that lost their slot.
    newest: HashMap<u32, u32>,
    hot: Vec<u16>,
    traces: Vec<Trace2>,
    /// Counts the times everything was dropped, to tell late results.
    round: u32,
    /// Ends of hardware loops seen inside a trace: traces are cut there.
    loop_ends: HashSet<u32>,
    /// Per thread, where the last run left its trace: (trace, instruction).
    resume: [(u32, u32); NUM_HW_THREADS],
    pool: Option<Pool>,
    stamp: u64,
    epoch: Option<u32>,
    page_tab: Vec<usize>,
    /// (native instructions, native runs, traces compiled, code re-checks,
    /// traces found again).
    stats: (u64, u64, u64, u64, u64),
}

#[inline]
fn slot_of(key: u32) -> usize { ((key >> 2) ^ (key >> 19)) as usize & (SLOTS - 1) }

/// A loop of `r` ends at an instruction of [pc, last), i.e. inside a trace.
#[inline]
fn loop_inside(r: &RegisterFile, pc: u32, last: u32) -> Option<u32> {
    let inside = |a: u32| a >= pc && a < last;
    if r.ct[8] != 0 && r.ct[10] != 0 && inside(r.ct[9]) { return Some(r.ct[9]); }
    if r.ct[5] != 0 && r.ct[7] != 0 && inside(r.ct[6]) { return Some(r.ct[6]); }
    None
}

/// Control register written by `op`.
fn ct_written(op: &Op) -> Option<u32> {
    match *op {
        Op::X(Xop::CtSet { n, .. }) => Some(n),
        Op::Alu { dst: (U_CT, n), .. } | Op::Shift { dst: (U_CT, n), .. } | Op::Mov { dst: (U_CT, n), .. } => Some(n),
        _ => None,
    }
}

/// Template forms left to the interpreter: `DH`, 16-bit memory operands,
/// halving ADD/SUB, MIN and MAX.
fn rare_template(w: u32, dw: u32, dtp: &Template) -> bool {
    let major = dtp.opc >> 28;
    (w >> 24) & 0xf == 5 || dw & if major == 5 { 0x20 } else { 1 } != 0 || (major <= 1 && dw & 0x20 != 0) || matches!(dtp.name, "MIN" | "MAX")
}

impl MetaCpu {
    /// Trace for `pc`, or None. One is built once the address is hot.
    #[inline]
    fn f2_trace(&mut self, key: u32) -> Option<u32> {
        let s = slot_of(key);
        let (k, i) = self.f2.slots[s];
        if k == key && self.f2_valid(i) { return Some(i).filter(|&i| self.f2.traces[i as usize].f.is_some()); }
        // Another trace took its place, or the code changed (back) since.
        if k != EMPTY {
            let mut j = self.f2.newest.get(&key).copied().unwrap_or(NONE);
            while j != NONE {
                if self.f2_valid(j) {
                    self.f2.slots[s] = (key, j);
                    self.f2.stats.4 += 1;
                    return Some(j).filter(|&j| self.f2.traces[j as usize].f.is_some());
                }
                j = self.f2.traces[j as usize].older;
            }
        }
        self.f2.hot[s] += 1;
        if self.f2.hot[s] < self.jit_hot_min { return None; }
        self.f2.hot[s] = 0;
        self.f2_build(key & !1)
    }

    /// The code of trace `i` is unchanged. A write to its page only means that
    /// it has to be compared (data often lies next to code).
    #[inline]
    fn f2_valid(&mut self, i: u32) -> bool {
        let t = &self.f2.traces[i as usize];
        let gen = self.memory.code_gen[t.page as usize];
        if t.gen.get() == gen { return t.epoch == self.memory.code_epoch; }
        self.f2.stats.3 += 1;
        if t.epoch != self.memory.code_epoch || self.memory.plain_bytes(t.start, t.code.len()) != Some(&t.code[..]) { return false; }
        t.gen.set(gen);
        true
    }

    /// Drop every trace when hooks, breakpoints or the memory map changed;
    /// take in finished translations.
    #[inline]
    fn f2_refresh(&mut self) {
        if self.f2.stamp != self.jit_stamp || self.f2.epoch != Some(self.memory.code_epoch) || self.f2.traces.len() >= MAX_TRACES { self.f2_reset(); }
        if self.f2.pool.as_ref().is_some_and(|p| p.ready.load(Ordering::Relaxed)) { self.f2_collect(); }
    }

    #[cold]
    fn f2_reset(&mut self) {
        self.f2.slots = vec![(EMPTY, NONE); SLOTS];
        self.f2.hot.resize(SLOTS, 0);
        self.f2.traces.clear();
        self.f2.newest.clear();
        self.f2.resume = [(NONE, 0); NUM_HW_THREADS];
        self.f2.round += 1;
        self.f2.stamp = self.jit_stamp;
        self.f2.epoch = Some(self.memory.code_epoch);
        self.memory.fill_page_table(&mut self.f2.page_tab);
        self.jit_page_tab = self.f2.page_tab.as_ptr() as usize;
        self.jit_gen_ptr = self.memory.code_gen.as_ptr() as usize;
        self.jit_st_inline = (self.watch.is_empty() && self.pc_write_log.is_none() && self.memory.plain_writes() && !env_on!("METAEMU_TRACE_STRINGS")) as u32;
    }

    #[cold]
    fn f2_collect(&mut self) {
        let Some(pool) = self.f2.pool.as_mut() else { return };
        pool.ready.store(false, Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Acquire);
        for d in pool.results.try_iter() {
            pool.waiting -= 1;
            if d.round != self.f2.round { continue; }
            let t = &mut self.f2.traces[d.trace as usize];
            if d.any { t.any = d.f; } else { t.f = d.f; }
            self.f2.stats.2 += 1;
        }
    }

    fn f2_send(&mut self, trace: u32, pc: u32, ops: Vec<Ins>, shape: Shape) {
        let round = self.f2.round;
        let pool = self.f2.pool.get_or_insert_with(Pool::new);
        if pool.jobs.send(Job { round, trace, pc, ops, shape }).is_ok() { pool.waiting += 1; }
        if cfg!(test) || env_on!("METAEMU_JIT_SYNC") {
            while self.f2.pool.as_ref().is_some_and(|p| p.waiting > 0) { self.f2_collect(); std::thread::yield_now(); }
        }
    }

    /// Decode the straight run of code at `pc`.
    fn f2_decode(&mut self, pc: u32) -> Option<(Run, [u16; MAX_OPS + 1], [u16; MAX_OPS + 1])> {
        let mut defs: [Option<(u32, &'static Template)>; 16] = std::array::from_fn(|n| self.active_regs_ref().tdef(n));
        let mut ops: Vec<Ins> = Vec::new();
        let (mut prefix, mut taken) = ([0u16; MAX_OPS + 1], [0u16; MAX_OPS + 1]);
        let mut a = pc;
        let (mut first, mut start, mut bytes): (Option<Fs2340Line>, _, _) = (None, 0, 0);
        let mut ended = false;
        while ops.len() < MAX_OPS {
            let Ok(line) = self.fs2340_fetch_line(a) else { break };
            let (lin, len) = if line.key & 1 != 0 { (Self::minim_linear(a), line.width / 2) } else { (a, 4) };
            match &first {
                None => { first = Some(line); start = lin; bytes = len; }
                // The code of a trace is one run of bytes in one page.
                Some(f) if line.page != f.page || lin != start.wrapping_add(bytes) => break,
                _ => {}
            }
            if !self.fast_pc_ok(a) || !self.memory.is_plain_mem(lin) || (lin & 0xfff) + len > 0x1000 { break; }
            let Some(tp) = line.tpl else { break };
            let Some((cc, op, ends)) = self.f2_op(line.insn, a, tp, &mut defs) else { break };
            let k = ops.len();
            ops.push(Ins { op, cc, w: line.insn, tp: tp as *const Template as usize, at: a, len: line.width });
            bytes = lin.wrapping_add(len).wrapping_sub(start);
            taken[k + 1] = prefix[k] + self.insn_cycles(tp, line.insn, true) as u16;
            prefix[k + 1] = prefix[k] + self.insn_cycles(tp, line.insn, false) as u16;
            let r = self.active_regs_ref();
            let loop_end = (r.ct[5] != 0 && a == r.ct[6]) || (r.ct[8] != 0 && a == r.ct[9]) || self.f2.loop_ends.contains(&a);
            a = a.wrapping_add(line.width);
            ended = ends;
            if ends || loop_end { break; }
        }
        let code = self.memory.plain_bytes(start, bytes as usize)?.to_vec();
        Some((Run { ops, first: first?, start, code, ends: ended }, prefix, taken))
    }

    /// Enter the code at `pc` as a trace and have it compiled.
    fn f2_build(&mut self, pc: u32) -> Option<u32> {
        let (run, prefix, taken) = self.f2_decode(pc)?;
        let n = run.ops.len();
        let last = run.ops.last().map_or(pc, |i| i.at);
        let r = self.active_regs_ref();
        let by_branch = matches!(run.ops.last(), Some(Ins { op: Op::Branch { .. }, .. }));
        // An instruction that ends its trace is followed by a look at what it
        // wrote (loop registers, masks, instruction set): no pass in line.
        let hw_loop = if by_branch || run.ends { 0 } else if r.ct[8] == pc && r.ct[9] == last { 2 } else if r.ct[5] == pc && r.ct[6] == last { 1 } else { 0 };
        let i = self.f2.traces.len() as u32;
        let older = self.f2.newest.insert(run.first.key, i).unwrap_or(NONE);
        self.f2.traces.push(Trace2 {
            key: run.first.key, pc, insns: run.ops.iter().map(|o| (o.at, o.w)).collect(), page: run.first.page, gen: Cell::new(run.first.gen), epoch: run.first.epoch,
            start: run.start, code: run.code, prefix, taken, pass: if by_branch { taken[n] } else { prefix[n] } as u32, hw_loop,
            masks: matches!(run.ops.last().map(|o| o.op), Some(Op::Interp { .. } | Op::Swap { .. } | Op::Mov { dst: (U_TR, _), .. })),
            f: None, any: None, any_missed: Cell::new(0), older, links: Cell::new([(EMPTY, NONE); 2]),
        });
        self.f2.slots[slot_of(run.first.key)] = (run.first.key, i);
        if n != 0 { self.f2_send(i, pc, run.ops, Shape { any: false, hw_loop }); }
        self.f2.traces[i as usize].f.map(|_| i)
    }

    /// The any-entry variant of trace `i` was needed and is not there.
    #[cold]
    fn f2_want_any(&mut self, i: u32) {
        let t = &self.f2.traces[i as usize];
        if t.any_missed.get() >= ANY_AFTER { return; }
        t.any_missed.set(t.any_missed.get() + 1);
        if t.any_missed.get() < ANY_AFTER { return; }
        let (pc, hw_loop) = (t.pc, t.hw_loop);
        let Some((run, ..)) = self.f2_decode(pc) else { return };
        let t = &self.f2.traces[i as usize];
        // Decoded again, it may end elsewhere (loop ends seen since).
        if run.ops.len() == t.insns.len() && run.first.key == t.key && run.code == t.code { self.f2_send(i, pc, run.ops, Shape { any: true, hw_loop }); }
    }

    /// Translation of one instruction: (condition, op, last of its trace).
    /// None: it needs a fresh prologue and is left to the interpreter.
    fn f2_op(&self, w: u32, pc: u32, tp: &'static Template, defs: &mut [Option<(u32, &'static Template)>; 16]) -> Option<(u32, Op, bool)> {
        let tpa = tp as *const Template as usize;
        // TXDIVTIME reads depend on the pending triggers here.
        if tp.enc == Enc::MovU2U && (w >> 10) & 0xf == U_CT && (w >> 19) & 31 == 28 { return None; }
        if tp.enc == Enc::Dalu && tp.ty == InsnType::Dsp && w & 0x0200_0002 == 2 && tp.opc >> 28 != 9 && !tp.cond {
            defs[((w >> 9) & 0xf) as usize] = Some((w, tp));
        }
        // DSP MOV from an accumulator (`dsp_mov_acc`).
        let mov_acc = tp.ty == InsnType::Dsp && tp.enc == Enc::Dalu && tp.args & 0x40 != 0 && tp.opc >> 28 <= 1 && w & 0x81 == 0x80 && (16..20).contains(&((w >> 9) & 31));
        // Forms only the interpreter knows: halving ADD/SUB, shifts of
        // DSP RAM, 16-bit reads into the pipeline, conditional reads from it,
        // [Ab+Ao++] (bit-reversed or modulo steps).
        let rare = match tp.enc {
            Enc::MovPort => !matches!((w >> 1) & 0xf, 0 | 15),
            Enc::Dalu if tp.ty == InsnType::Dsp => match tp.opc >> 28 {
                0 | 1 => w & 0x0600_0020 == 0x20,
                5 => (w >> 14) & 31 > 15 && w & 1 == 0 || (w >> 19) & 31 > 15 || (w >> 25) & 1 == 0 && (w >> 9) & 31 > 15,
                _ => false,
            },
            Enc::GetSet => tp.opc >> 28 == 0xC && (w >> 1) & 0xf == U_RD && (w >> 19) & 31 == RAMX || w & 0x0200_0081 == 0x81,
            _ => false,
        };
        let native = if mov_acc || rare { None } else if tp.enc == Enc::Dtemplate {
            match defs[(tp.opc & 0xf) as usize] {
                Some((dw, dtp)) if rare_template(w, dw, dtp) => None,
                Some((dw, dtp)) if jit_dsp_ok() => crate::jit::ext::template(w, tp, dw, dtp).map(|x| (0, Op::X(x))),
                _ => None,
            }
        } else {
            crate::jit::decode(w, pc, tp).map(|op| (0, op)).or_else(|| crate::jit::ext::decode(w, pc, tp))
        };
        if let Some((cc, op)) = native {
            let jumps = match op {
                Op::Call { .. } | Op::Jump { .. } => true,
                Op::Swap { a, b, .. } => a.is_none() || b.is_none(),
                Op::Branch { cc, rpt, .. } => cc == 0 && !rpt,
                _ => false,
            };
            // Loop registers are looked at on entry, trigger masks by the next
            // prologue, TXPRIVEXT selects the instruction set.
            let writes = ct_written(&op).is_some_and(|n| crate::jit::ext::ct_loop(n) || n == 29) || match op {
                Op::Mov { dst: (U_TR, _), .. } => true,
                Op::Swap { a, b, .. } => matches!(a, Some((U_TR, _))) || matches!(b, Some((U_TR, _))),
                _ => false,
            };
            return Some((cc, op, jumps && cc == 0 || writes));
        }
        Some(match jit_class(w, tp) {
            // A write of TXPRIVEXT ends the trace here too.
            JitClass::Call => (0, Op::Interp { w, pc, tp: tpa }, tp.enc == Enc::MovU2U && (w >> 5) & 0xf == U_CT && (w >> 14) & 31 == 29),
            JitClass::Tail => (0, Op::Interp { w, pc, tp: tpa }, true),
            JitClass::CallMem => (0, Op::CallMem { w, pc, tp: tpa }, false),
            JitClass::Sync => return None,
        })
    }

    /// Instructions of thread `t` that may run from here without a prologue
    /// having anything to do but count; 0 = interpret this one.
    fn f2_window(&self, t: usize) -> u32 {
        let ic = self.instruction_count;
        let mut n = 64 - (ic & 63);
        let regs = &self.threads[t].regs;
        // A blocked machine skips time on every instruction.
        if regs.waiting && self.all_blocked() { return 0; }
        match self.hw_lock {
            Some((o, 2)) => if o as usize != t { return 0; },
            _ => n = n.min(self.slice_left as u64 + 1),
        }
        if self.irq_status.load(Ordering::Acquire) != 0 { n = n.min(self.irq_batch - ic % self.irq_batch); }
        n = n.min(self.hle_scan_due().saturating_sub(ic));
        // Cycles before a timer of any thread expires, or a scripted key is due.
        let mhz = self.cpu_mhz as u64;
        let mut cycles = u64::MAX;
        for (i, th) in self.threads.iter().enumerate() {
            if !th.running { continue; }
            let r = &th.regs;
            // Such a trigger takes the core at the next microsecond.
            if i != t && !th.halted && r.tr[2] & r.tr[3] & 0xF1 != 0 { return 0; }
            for v in [r.ct[4] as i32, r.ct[13] as i32] {
                if v < 0 { cycles = cycles.min(v.unsigned_abs() as u64 * mhz - self.cycle_frac as u64); }
            }
        }
        if self.keys_on {
            if !env_on!("METAEMU_KEYS_US") { if ic <= self.keys_until { return 0; } }
            else { cycles = cycles.min(self.next_key_us().saturating_sub(self.idle_us).saturating_mul(mhz).saturating_sub(self.cycle_count)); }
        }
        // n instructions tick n-1 times before the next prologue.
        n.min(cycles / MAX_CYCLES) as u32
    }

    /// Run native code from the PC of thread `t`, right after its step
    /// prologue. None: nothing was done, interpret the instruction.
    pub(super) fn f2_native(&mut self, t: usize) -> Result<Option<StopReason>> {
        self.f2_refresh();
        let mut pc = self.threads[t].regs.pc;
        if pc & 3 != 0 { return Ok(None); }
        let key = pc | self.minim_enabled_at(pc) as u32;
        // Instruction `s` of trace `i`: in the middle of the one left last, or
        // the start of another.
        let (mut i, mut s) = self.f2.resume[t & 3];
        self.f2.resume[t & 3].0 = NONE;
        let inside = i != NONE && {
            let tr = &self.f2.traces[i as usize];
            // It was left before `s`, which the interpreter may have run since.
            if tr.insns[s as usize].0 != pc { s += 1; }
            (tr.key ^ key) & 1 == 0 && tr.insns.get(s as usize).is_some_and(|n| n.0 == pc)
        };
        if !inside || !self.f2_valid(i) {
            let Some(j) = self.f2_trace(key) else { return Ok(None) };
            (i, s) = (j, 0);
        }
        let window = self.f2_window(t);
        if window == 0 { return Ok(None); }
        self.jit_gregs = &self.threads[0].regs as *const RegisterFile as usize;
        let me = self as *mut MetaCpu as *mut u8;
        let (mut done, mut cycles, mut last_cycles) = (0u32, 0u32, 1u32);
        let mut fault = None;
        loop {
            let left = window - done;
            let tr = &self.f2.traces[i as usize];
            let n = tr.insns.len() as u32;
            let last = tr.insns[n as usize - 1].0;
            if let Some(end) = loop_inside(&self.threads[t].regs, pc, last) {
                // Cut the trace at the end of the loop, once.
                if s != 0 || !self.f2.loop_ends.insert(end) { break; }
                let Some(j) = self.f2_build(pc) else { break };
                i = j;
                continue;
            }
            let (f, budget) = if s == 0 && n <= left { (tr.f, left as usize) } else { (tr.any, (left + s) as usize | (s as usize) << 32) };
            let Some(f) = f else {
                self.f2.resume[t & 3] = (i, s);
                self.f2_want_any(i);
                break;
            };
            let ret = unsafe { f(&mut self.threads[t].regs as *mut RegisterFile, me, budget as *const u8) };
            // `k` counts from the start of the trace.
            let (mut next, k, taken) = (ret as u32, (ret >> 32) as u32 & 0x7fff_ffff, ret >> 63 != 0);
            if let Some(to) = self.jit_redirect.take() { next = to; }
            fault = self.jit_err.take();
            let tr = &self.f2.traces[i as usize];
            // Leaving at once: this instruction must be interpreted.
            if k == s { self.f2.resume[t & 3] = (i, s); break; }
            let (q, r) = ((k - 1) / n, ((k - 1) % n + 1) as usize);
            let whole = r == n as usize;
            if self.trace_enabled {
                let mut from = s as usize;
                for _ in 0..q { self.trace.push_run(t as u8, &tr.insns[from..]); from = 0; }
                self.trace.push_run(t as u8, &tr.insns[from..r]);
            }
            let part = if taken { tr.taken[r] as u32 } else if whole && next == tr.pc { tr.pass } else { tr.prefix[r] as u32 };
            cycles += q * tr.pass + part - tr.prefix[s as usize] as u32;
            last_cycles = part - tr.prefix[r - 1] as u32;
            done += k - s;
            if !whole && !taken { self.f2.resume[t & 3] = (i, r as u32); }
            if whole && !taken && next != tr.pc {
                // Past the last instruction: hardware loops, inner one first.
                let r = &mut self.threads[t].regs;
                if r.ct[8] != 0 && last == r.ct[9] && r.ct[10] != 0 { r.ct[10] -= 1; next = r.ct[8]; }
                else if r.ct[5] != 0 && last == r.ct[6] && r.ct[7] != 0 { r.ct[7] -= 1; next = r.ct[5]; }
            }
            pc = next;
            // Left before its end without a jump: on to the interpreter.
            if done >= window || fault.is_some() || pc & 3 != 0 || !whole && !taken || whole && tr.masks && self.f2_masks_changed(t) { break; }
            let links = tr.links.get();
            let key = pc | self.minim_enabled_at(pc) as u32;
            s = 0;
            i = if links[0].0 == key && self.f2_valid(links[0].1) { links[0].1 }
                else if links[1].0 == key && self.f2_valid(links[1].1) { links[1].1 }
                else {
                    let Some(j) = self.f2_trace(key) else { break };
                    self.f2.traces[i as usize].links.set([(key, j), links[0]]);
                    j
                };
        }
        if done == 0 { return if let Some(e) = fault { self.f2_fault(pc, e) } else { Ok(None) }; }
        self.threads[t].regs.pc = pc;
        self.f2.stats.0 += done as u64;
        self.f2.stats.1 += 1;
        self.instruction_count += done as u64;
        self.cycle_count += cycles as u64;
        self.thread_cycles[t & 3] += cycles as u64;
        // The prologues of all but the first instruction.
        if !matches!(self.hw_lock, Some((_, 2))) { self.slice_left -= done - 1; }
        self.cycle_frac += cycles - last_cycles;
        if self.cycle_frac >= self.cpu_mhz {
            let us = self.cycle_frac / self.cpu_mhz;
            self.cycle_frac -= us * self.cpu_mhz;
            self.advance_timers(us);
        }
        self.pending_cycles = last_cycles;
        if let Some(e) = fault {
            // The instruction at the PC, in the state the interpreter stops in.
            self.step_prologue();
            return self.f2_fault(pc, e);
        }
        Ok(Some(StopReason::None))
    }

    /// End as the interpreter does (`fs2340_exec`) when the instruction at `pc` failed.
    #[cold]
    fn f2_fault(&mut self, pc: u32, what: String) -> Result<Option<StopReason>> {
        if !std::mem::take(&mut self.jit_stopped) { return Err(anyhow::Error::msg(what)); }
        let line = self.fs2340_fetch_line(pc).map_err(anyhow::Error::msg)?;
        let Some(tp) = line.tpl else { return Err(anyhow::Error::msg(what)) };
        self.pending_cycles = self.insn_cycles(tp, line.insn, false);
        self.last_fault = Some(Fault { pc, insn: line.insn, what: format!("{} ({})", what, tp.name) });
        self.stop_reason = StopReason::InvalidInstruction(line.insn);
        Ok(Some(self.stop_reason))
    }

    /// Why `f2_window` is 0.
    #[cold]
    fn f2_window_reason(&self, t: usize) -> String {
        let ic = self.instruction_count;
        if self.threads[t].regs.waiting && self.all_blocked() { return "event: all threads wait".into(); }
        if matches!(self.hw_lock, Some((o, 2)) if o as usize != t) { return "event: LOCK2 of another thread".into(); }
        for (i, th) in self.threads.iter().enumerate().filter(|(_, th)| th.running) {
            let r = &th.regs;
            if i != t && !th.halted && r.tr[2] & r.tr[3] & 0xF1 != 0 {
                return format!("event: T{i} has trigger {:x}, mask {:x}, handler {}, waits {}", r.tr[2] & 0xF1, r.tr[3] & 0xF1, r.istat, r.waiting);
            }
            for (n, v) in [(4, r.ct[4] as i32), (13, r.ct[13] as i32)] {
                if v < 0 && (v.unsigned_abs() as u64 * self.cpu_mhz as u64 - self.cycle_frac as u64) < MAX_CYCLES { return format!("event: timer CT{n} of T{i} expires"); }
            }
        }
        if self.hle_scan_due() <= ic { "event: scan for native routines" } else { "event: scripted key" }.into()
    }

    /// METAEMU_JIT_MISS_STATS: what the interpreter runs, and why, every 200 M
    /// instructions.
    #[cold]
    pub(super) fn f2_note_miss(&mut self, t: usize, w: u32, tp: &'static Template) {
        use std::collections::HashMap;
        thread_local! { static MISS: std::cell::RefCell<(u64, u64, u64, HashMap<(String, u32), (u64, u32)>)> = Default::default(); }
        let pc = self.threads[t].regs.pc;
        let why = if self.f2_window(t) == 0 { self.f2_window_reason(t) } else {
            let mut defs: [Option<(u32, &'static Template)>; 16] = std::array::from_fn(|n| self.active_regs_ref().tdef(n));
            if let Some((_, op, _)) = self.f2_op(w, pc, tp, &mut defs) { format!("translatable: {}", format!("{op:?}").split([' ', '(']).next().unwrap_or("")) }
            else if tp.enc == Enc::Dtemplate { format!("no code: template of {}", defs[(tp.opc & 0xf) as usize].map_or("?", |d| d.1.name)) }
            else { format!("no code: {} {:?} {:?}", tp.name, tp.enc, tp.ty) }
        };
        let (ic, native) = (self.instruction_count, self.f2.stats.0);
        MISS.with_borrow_mut(|(from, nat, runs, map)| {
            let e = map.entry((why, w)).or_default();
            e.0 += 1;
            e.1 = pc;
            if ic < *from + 200_000_000 { return; }
            let total: u64 = map.values().map(|e| e.0).sum();
            eprintln!("[JITMISS] insn {ic}: {total} interpreted, {} native in {} runs; since the start {} compiled, {} found again, {} kept, round {}", native - *nat, self.f2.stats.1 - *runs, self.f2.stats.2, self.f2.stats.4, self.f2.traces.len(), self.f2.round);
            let mut by: HashMap<&str, (u64, u64, u32, u32)> = HashMap::new();
            for ((why, w), (n, pc)) in map.iter() {
                let b = by.entry(why).or_default();
                b.0 += n;
                if *n > b.1 { (b.1, b.2, b.3) = (*n, *w, *pc); }
            }
            let mut v: Vec<_> = by.into_iter().collect();
            v.sort_by_key(|e| std::cmp::Reverse(e.1.0));
            for (why, (n, m, w, pc)) in v.iter().take(40) { eprintln!("[JITMISS] {:5.1}%  {why:<48} most: {w:08x} at {pc:08x} ({m})", *n as f64 * 100.0 / total as f64); }
            (*from, *nat, *runs) = (ic, native, self.f2.stats.1);
            map.clear();
        });
    }

    /// The next prologue may take a trigger: the masks were just written.
    fn f2_masks_changed(&self, t: usize) -> bool {
        let r = &self.threads[t].regs;
        r.waiting || !r.istat && r.tr[2] != 0
    }

    /// (native instructions, native runs, traces compiled, code re-checks,
    /// traces found again).
    pub fn fs2340_jit_stats(&self) -> (u64, u64, u64, u64, u64) { self.f2.stats }
}

#[cfg(test)]
impl MetaCpu {
    /// Fuzzer: translate the code at `pc` in both variants, forgetting others.
    /// Returns the instructions covered.
    pub(super) fn f2_test_build(&mut self, pc: u32) -> usize {
        self.f2_refresh();
        self.f2.slots.fill((EMPTY, NONE));
        self.f2.resume = [(NONE, 0); NUM_HW_THREADS];
        self.f2.loop_ends.clear();
        let Some(i) = self.f2_build(pc) else { return 0 };
        self.f2.traces[i as usize].any_missed.set(ANY_AFTER - 1);
        self.f2_want_any(i);
        assert!(self.f2.traces[i as usize].any.is_some(), "any-entry variant not compiled");
        self.f2.traces[i as usize].insns.len()
    }
}
