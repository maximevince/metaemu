//! Differential fuzzer: native code against `MetaCpu::exec`, one instruction
//! and short sequences at a time, on random operands and machine state.
//! `cargo test --release -p metaemu-core jit_fuzz -- --nocapture`
//! (METAEMU_FUZZ_N = cases per encoding family, METAEMU_FUZZ_SEED).
use super::*;
use crate::isa::OPTAB;
use crate::memory::MemRegion;

const CODE: u32 = 0xB000_0000;
const DATA: u32 = 0xB010_0000;
const DLEN: u32 = 0x4000;

struct Rng(u64);
impl Rng {
    fn n(&mut self) -> u32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 16) as u32 }
    fn below(&mut self, k: u32) -> u32 { self.n() % k }
    fn val(&mut self) -> u32 {
        match self.below(8) {
            0 => 0, 1 => u32::MAX, 2 => [0x8000_0000, 0x7fff_ffff, 1, 0x8000, 0xffff, 31, 32, 33][self.below(8) as usize],
            3 => self.below(64), 4 => (self.below(80) as i32 - 40) as u32, _ => self.n(),
        }
    }
}

fn cpu() -> MetaCpu {
    let mut m = Memory::new();
    m.add_region(MemRegion::ram(CODE, 0x1000, "code".into()));
    m.add_region(MemRegion::ram(DATA, DLEN as usize as _, "data".into()));
    let irq = Arc::new(Mutex::new(crate::peripherals::SystemIrqController::new()));
    let mut c = MetaCpu::new(m, irq);
    c.jit_hot_min = 0;
    c.slice_left = 1;
    c.hle.next_scan = u64::MAX;
    c.hle.pc_bits = vec![0; 1024];
    c
}

fn randomise(c: &mut MetaCpu, g: &mut Rng, defs: &[(u32, &'static Template)]) {
    let r = c.active_regs();
    for i in 0..32 { r.d0[i] = g.val(); r.d1[i] = g.val(); }
    for i in 0..32 {
        // Mostly pointers into the data area; some small offsets, some bad.
        let mut p = |g: &mut Rng| match g.below(12) { 0 => 8, 1 => (-16i32) as u32, 2 => 4, 3 => 0x0200_0000 + g.below(64), 4 => DATA + g.below(DLEN), _ => DATA + 0x800 + (g.below(0x2000) & !7) };
        r.a0[i] = p(g); r.a1[i] = p(g);
    }
    r.ct = [0; 32];
    for n in [1usize, 2, 3, 12, 14, 15, 20, 28] { r.ct[n] = g.n(); }
    r.ct[1] = [0, 4, 2, 6, 0x10, 0x14, 0x300, 0x3000, 0x3306, 0x3300][g.below(10) as usize];
    r.ct[2] &= 0xF;
    r.ct[3] = g.below(9);
    r.ct[12] = [0, 1, 0x40, 0x60, 0xBB0, 0x100][g.below(6) as usize];
    r.ct[15] = [0, 0x0010_0010, 0x0060_0030, 0x0001_0007, g.0 as u32][g.below(5) as usize];
    r.tr = [0, g.n(), 0, g.n(), 0, 0, 0, 0];
    for u in 0..2 {
        for p in 0..4 { r.acc[u][p] = ((g.val() as u64) << 32 | g.n() as u64) as i64 >> g.below(33); }
        for p in 0..8 { r.dsp_ram_regs[u][p] = if g.below(20) == 0 { g.n() } else { g.below(0x400) }; }
        for p in 8..16 { r.dsp_ram_regs[u][p] = [0, 1, 2, u32::MAX, g.0 as u32 & 0x3f, g.0 as u32][g.below(6) as usize]; }
    }
    { let f = r.rd_fifo.borrow_mut(); *f = Default::default(); f.head = g.below(RD_CAP as u32);
      for _ in 0..[0, 1, 3, RD_CAP as u32][g.below(4) as usize] { let e = (g.n(), g.n()); if f.len() < RD_CAP { f.push_back(e); } } }
    for n in 0..16 {
        let (w, tp) = defs[g.below(defs.len() as u32) as usize];
        r.tdef_t[n] = Some(tp); r.tdef_w[n] = w; r.tdef_mac[n] = tmpl_mac_shape(w, tp);
    }
}

#[derive(Clone)]
struct Snap { regs: RegisterFile, mem: Vec<u8> }
fn snap(c: &MetaCpu) -> Snap {
    Snap { regs: c.active_regs_ref().clone(), mem: (0..DLEN / 4).flat_map(|i| c.memory.read32(DATA + 4 * i).unwrap().to_le_bytes()).collect() }
}
fn restore(c: &mut MetaCpu, s: &Snap) {
    *c.active_regs() = s.regs.clone();
    for (i, w) in s.mem.chunks(4).enumerate() { c.memory.write32(DATA + 4 * i as u32, u32::from_le_bytes(w.try_into().unwrap())).unwrap(); }
}
fn diff(a: &Snap, b: &Snap) -> Vec<String> {
    let mut v = Vec::new();
    let (x, y) = (&a.regs, &b.regs);
    for i in 0..32 {
        for (n, p, q) in [("D0", x.d0[i], y.d0[i]), ("D1", x.d1[i], y.d1[i]), ("A0", x.a0[i], y.a0[i]), ("A1", x.a1[i], y.a1[i]), ("CT", x.ct[i], y.ct[i])] {
            if p != q { v.push(format!("{n}.{i} int={p:08x} jit={q:08x}")); }
        }
    }
    if x.pc != y.pc { v.push(format!("PC int={:08x} jit={:08x}", x.pc, y.pc)); }
    if x.tr != y.tr { v.push(format!("TR {:x?} {:x?}", x.tr, y.tr)); }
    if x.istat != y.istat || x.pcx != y.pcx { v.push("istat/pcx".into()); }
    if x.acc != y.acc { v.push(format!("ACC int={:x?} jit={:x?}", x.acc, y.acc)); }
    if x.dsp_ram_regs != y.dsp_ram_regs { v.push(format!("DREG int={:x?} jit={:x?}", x.dsp_ram_regs, y.dsp_ram_regs)); }
    if x.dsp_ram != y.dsp_ram { v.push("DSPRAM".into()); }
    if x.tmpl != y.tmpl || x.tdef_w != y.tdef_w || x.tdef_mac != y.tdef_mac || (0..16).any(|n| x.tdef_t[n].map(|t| t as *const _) != y.tdef_t[n].map(|t| t as *const _)) { v.push("TMPL".into()); }
    let f = |r: &RegisterFile| { let mut q = r.rd_fifo.borrow().clone(); let mut o = Vec::new(); while let Some(e) = q.pop_front() { o.push(e); } o };
    if f(x) != f(y) { v.push(format!("FIFO int={:x?} jit={:x?}", f(x), f(y))); }
    if a.mem != b.mem { v.push("MEM".into()); }
    v
}

/// Reference: `k` instructions through exec, as `step_body` applies them.
fn interp(c: &mut MetaCpu, k: u32) -> bool {
    for _ in 0..k {
        let pc = c.active_regs_ref().pc;
        let w = c.memory.read32(pc).unwrap();
        let Some(tp) = c.decode.get(w) else { return false };
        match c.exec(w, pc, tp) {
            Ok(Flow::Next) => c.active_regs().pc = pc.wrapping_add(4),
            Ok(Flow::Jump(t)) => c.active_regs().pc = t,
            _ => return false,
        }
    }
    true
}

fn native_form(w: u32, tp: &'static Template) -> bool {
    if tp.enc == Enc::Dtemplate { return true; }
    crate::jit::decode(w, CODE, tp).is_some() || crate::jit::ext::decode(w, CODE, tp).is_some()
}

fn env_n(k: &str, d: u64) -> u64 { std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d) }

fn definitions(g: &mut Rng) -> Vec<(u32, &'static Template)> {
    let t: Vec<_> = OPTAB.iter().filter(|t| t.enc == Enc::Dalu && t.ty == InsnType::Dsp && t.opc >> 28 != 9 && !t.cond).collect();
    let mut v = Vec::new();
    while v.len() < 600 {
        let t = t[g.below(t.len() as u32) as usize];
        let w = ((t.opc | (g.n() & !t.mask)) & !0x0200_0000) | 2;
        if let Some(tp) = crate::isa::lookup(w) { if tp.enc == Enc::Dalu && tp.opc >> 28 <= 7 && !tp.cond { v.push((w, tp)); } }
    }
    v
}

fn run_case(c: &mut MetaCpu, g: &mut Rng, words: &[u32], sync: bool, tally: &mut (u64, u64)) -> Option<String> {
    for (i, w) in words.iter().enumerate() { c.memory.write32(CODE + 4 * i as u32, *w).unwrap(); }
    c.active_regs().pc = CODE;
    let s0 = snap(c);
    c.jit_loop_ends.clear();
    c.jit_loop_ends.insert(CODE + 4 * (words.len() as u32 - 1));
    let slot = jit_idx(CODE);
    c.jit_keys[slot ^ 1] = (1, 0, 0);
    c.jit_fail[slot] = (1, 0, 0); c.jit_keys[slot] = (1, 0, 0); c.jit_traces[slot] = None; c.jit_hot[slot] = 0;
    c.slice_left = 1; c.jit_sync_ok = sync; c.jit_pending_err = None;
    let n = c.jit_try_native(0, CODE, 0);
    c.jit_sync_ok = false; c.jit_chain_stop = false;
    // Fatal access error: the emulation stops there in both engines.
    if c.jit_pending_err.take().is_some() { restore(c, &s0); return None; }
    let nat = snap(c);
    let _ = g;
    let k = n.unwrap_or(0);
    restore(c, &s0);
    if !interp(c, k) { return Some(format!("interpreter fails within the {k} insns run natively")); }
    let d = diff(&snap(c), &nat);
    tally.0 += 1; if k as usize == words.len() { tally.1 += 1; }
    if k > 1 { let _ = &mut tally.1; }
    if d.is_empty() { None } else { Some(format!("k={k} {}", d.join("; "))) }
}

fn describe(words: &[u32]) -> String {
    words.iter().map(|w| { let t = crate::isa::lookup(*w); format!("{w:08x} {} {:?}/{:?}", t.map_or("?", |t| t.name), t.map(|t| t.enc), t.map(|t| t.ty)) }).collect::<Vec<_>>().join(" | ")
}

#[test]
fn jit_fuzz_single() {
    let mut g = Rng(env_n("METAEMU_FUZZ_SEED", 0x1234_5678_9abc_def1));
    let per = env_n("METAEMU_FUZZ_N", 4000);
    let defs = definitions(&mut g);
    let mut fam: std::collections::BTreeMap<String, Vec<&'static Template>> = Default::default();
    for t in OPTAB.iter() { fam.entry(format!("{:?}/{:?}/{:x}", t.ty, t.enc, if matches!(t.enc, Enc::Alu | Enc::Dalu) { t.opc >> 28 } else { 0 })).or_default().push(t); }
    let mut c = cpu();
    let (mut bad, mut cases) = (0, 0u64);
    for (name, ts) in &fam {
        let (mut done, mut tally, mut errs) = (0, (0u64, 0u64), 0);
        for _ in 0..per * 20 {
            if done >= per { break; }
            let t = ts[g.below(ts.len() as u32) as usize];
            let w = t.opc | (g.n() & !t.mask);
            let Some(tp) = crate::isa::lookup(w) else { continue };
            if tp.enc != t.enc || tp.ty != t.ty || !native_form(w, tp) { continue; }
            done += 1; cases += 1;
            if cases % 6000 == 0 { c = cpu(); }
            randomise(&mut c, &mut g, &defs);
            if let Some(e) = run_case(&mut c, &mut g, &[w], false, &mut tally) {
                errs += 1; bad += 1;
                if errs <= 4 { eprintln!("  BAD {name} {} :: {e}", describe(&[w])); if tp.enc == Enc::Dtemplate { let r = c.active_regs_ref(); let (dw, dt) = r.tdef((tp.opc & 0xf) as usize).unwrap(); eprintln!("      def {dw:08x} {} args={:x} txmode={:x}", dt.name, dt.args, r.ct[1]); } }
            }
        }
        // The test is void if the code under test does not run.
        assert!(done == 0 || tally.1 * 10 >= done, "{name}: only {} of {done} cases ran natively", tally.1);
        if done > 0 { eprintln!("{name:24} cases {done:6} native {:6} bad {errs}", tally.1); }
    }
    assert_eq!(bad, 0);
}

#[test]
fn jit_fuzz_sequences() {
    let mut g = Rng(env_n("METAEMU_FUZZ_SEED", 0xfeed_beef_1357_2468));
    let per = env_n("METAEMU_FUZZ_N", 4000) * 5;
    let defs = definitions(&mut g);
    let pool: Vec<&'static Template> = OPTAB.iter().filter(|t| matches!(t.ty, InsnType::Gp | InsnType::Dsp)).collect();
    let mut by: HashMap<(Enc, InsnType), Vec<&'static Template>> = HashMap::new();
    for t in pool { by.entry((t.enc, t.ty)).or_default().push(t); }
    let mut keys: Vec<_> = by.keys().copied().collect();
    keys.sort_by_key(|k| format!("{k:?}"));
    let mut c = cpu();
    let (mut bad, mut insns, mut tally) = (0, 0u64, (0u64, 0u64));
    for i in 0..per {
        if i % 4000 == 0 { c = cpu(); }
        let mut words = Vec::new();
        while words.len() < 10 {
            let ts = &by[&keys[g.below(keys.len() as u32) as usize]];
            let t = ts[g.below(ts.len() as u32) as usize];
            let mut w = t.opc | (g.n() & !t.mask);
            // Template definitions too: the build-time tracking must follow them.
            if t.enc == Enc::Dalu && g.below(3) == 0 { w = defs[g.below(600) as usize].0; }
            let Some(tp) = crate::isa::lookup(w) else { continue };
            if !matches!(tp.ty, InsnType::Gp | InsnType::Dsp) || matches!(tp.enc, Enc::Branch | Enc::Callr | Enc::Jump) && words.len() < 6 { continue; }
            if !native_form(w, tp) && matches!(jit_class(w, tp), JitClass::Sync) { continue; }
            words.push(w);
        }
        randomise(&mut c, &mut g, &defs);
        let before = tally.1;
        if let Some(e) = run_case(&mut c, &mut g, &words, false, &mut tally) {
            bad += 1;
            if bad <= 8 { eprintln!("BAD {} :: {e}", describe(&words)); }
        }
        insns += (tally.1 - before) * 10;
    }
    eprintln!("sequences {per}, complete {} ({insns} insns in full traces), bad {bad}", tally.1);
    assert_eq!(bad, 0);
}

/// FS2340: random code through the native driver and through the interpreter
/// alone must end in the same machine, time and all. Runs on thread 1, so that
/// the registers shared with thread 0 are told apart.
/// Reads TXSTAT: always interpreted.
const STOP: u32 = 0xa300_1c20;
struct Machine { regs: [Snap; 2], count: [u64; 7], code: Vec<u32> }

fn fs2340_cpu() -> MetaCpu {
    let mut m = Memory::new();
    m.fs2340 = true;
    m.add_region(MemRegion::ram(CODE & 0x7fff_ffff, 0x1000, "code".into()));
    m.add_region(MemRegion::ram(DATA & 0x7fff_ffff, DLEN as usize as _, "data".into()));
    let mut c = MetaCpu::new(m, Arc::new(Mutex::new(crate::peripherals::SystemIrqController::new_fs2340())));
    c.start_fs2340(&[(1, CODE, 0)]);
    c.jit_hot_min = u16::MAX;
    c.hle.next_scan = u64::MAX;
    c.hle.pc_bits = vec![0; 1024];
    c
}

fn machine(c: &mut MetaCpu) -> Machine {
    let regs = [0u8, 1].map(|t| { c.active_thread = t; snap(c) });
    c.active_thread = 1;
    // The code too: transfers sometimes write over it.
    let code = (0..0x400).map(|i| c.memory.read32(CODE + 4 * i).unwrap()).collect();
    Machine { code, regs, count: [c.instruction_count, c.cycle_count, c.slice_left as u64, c.cycle_frac as u64, c.pending_cycles as u64, c.thread_cycles[1], c.idle_us] }
}

fn set_machine(c: &mut MetaCpu, m: &Machine) {
    for t in [0u8, 1] { c.active_thread = t; *c.active_regs() = m.regs[t as usize].regs.clone(); }
    restore(c, &m.regs[1]);
    for (i, w) in m.code.iter().enumerate() {
        let a = CODE + 4 * i as u32;
        if c.memory.read32(a).unwrap() != *w { c.memory.write32(a, *w).unwrap(); }
    }
    let n = m.count;
    (c.instruction_count, c.cycle_count, c.slice_left, c.cycle_frac, c.pending_cycles, c.thread_cycles[1], c.idle_us) =
        (n[0], n[1], n[2] as u32, n[3] as u32, n[4] as u32, n[5], n[6]);
    c.hw_lock = None;
}

/// Up to `limit` instructions from CODE while the PC stays in the code; false
/// when one faults.
fn fs2340_go(c: &mut MetaCpu, native: bool, limit: u64, end: u32, by_native: &mut u64) -> bool {
    let from = c.instruction_count;
    c.mmio_regs.clear();
    while c.instruction_count - from < limit {
        let pc = c.threads[1].regs.pc;
        if !(CODE..end).contains(&pc) || pc & 3 != 0 { break; }
        if c.instruction_count != from { c.step_prologue(); }
        let pc = c.threads[1].regs.pc;
        let ic = c.instruction_count;
        if native {
            match c.f2_native(1) {
                Ok(Some(StopReason::None)) => { *by_native += c.instruction_count - ic; continue; }
                Ok(None) => {}
                _ => return false,
            }
        }
        let line = match c.fs2340_line(pc) { Some(l) => l, None => match c.fs2340_fetch_line(pc) { Ok(l) => l, Err(_) => return false } };
        let Some(tp) = line.tpl else { return false };
        c.cur_pc_width = line.width;
        if !matches!(c.fs2340_exec(1, pc, &line, tp), Ok(StopReason::None)) { return false; }
    }
    true
}

#[test]
fn jit_fuzz_fs2340() {
    let mut g = Rng(env_n("METAEMU_FUZZ_SEED", 0x0f52_3400_c0de_0001));
    let cases = env_n("METAEMU_FUZZ_N", 4000) * 5;
    let defs = definitions(&mut g);
    let mut by: HashMap<(Enc, InsnType), Vec<&'static Template>> = HashMap::new();
    for t in OPTAB.iter().filter(|t| matches!(t.ty, InsnType::Gp | InsnType::Dsp)) { by.entry((t.enc, t.ty)).or_default().push(t); }
    let mut keys: Vec<_> = by.keys().copied().collect();
    keys.sort_by_key(|k| format!("{k:?}"));
    assert_eq!(crate::isa::lookup(STOP).map(|t| jit_class(STOP, t)), Some(JitClass::Sync));
    let mut c = fs2340_cpu();
    let (mut bad, mut insns, mut by_native, mut faults, mut rewritten) = (0, 0u64, 0u64, 0, 0);
    for case in 0..cases {
        if case % 2000 == 0 { c = fs2340_cpu(); }
        let len = 1 + g.below(12) as usize;
        let mut words = Vec::new();
        while words.len() < len {
            let ts = &by[&keys[g.below(keys.len() as u32) as usize]];
            let t = ts[g.below(ts.len() as u32) as usize];
            let mut w = t.opc | (g.n() & !t.mask);
            if t.enc == Enc::Dalu && g.below(3) == 0 { w = defs[g.below(600) as usize].0; }
            // Branches mostly within the code, some onto its start.
            if t.enc == Enc::Branch {
                let to = if g.below(2) == 0 { 0 } else { g.below(len as u32 + 1) as i32 } - words.len() as i32;
                w = w & !(0x7ffff << 5) | (to as u32 & 0x7ffff) << 5;
            }
            let Some(tp) = crate::isa::lookup(w) else { continue };
            if !matches!(tp.ty, InsnType::Gp | InsnType::Dsp) || !native_form(w, tp) && jit_class(w, tp) == JitClass::Sync { continue; }
            words.push(w);
        }
        // Ends where no trace goes on.
        for (i, w) in words.iter().chain([&STOP]).enumerate() { c.memory.write32(CODE + 4 * i as u32, *w).unwrap(); }
        for t in [0u8, 1] {
            c.active_thread = t;
            randomise(&mut c, &mut g, &defs);
            let r = c.active_regs();
            (r.pc, r.pcx, r.istat, r.waiting) = (CODE, CODE, g.below(2) == 0, false);
            r.ct[29] = 0;
            // Bit-reversed steps and the 32-bit multiplication mode too.
            if g.below(3) == 0 { r.ct[1] = g.n() & 0x7717; }
            // Timers: off, far, or about to expire.
            for n in [4, 13] { r.ct[n] = [0, (-100_000i32) as u32, (-(g.below(40) as i32)) as u32][g.below(3) as usize]; }
            // A hardware loop on some part of the code, or on all of it.
            if g.below(2) == 0 {
                let (a, b) = if g.below(2) == 0 { (0, len as u32 - 1) } else { let b = g.below(len as u32); (g.below(b + 1), b) };
                let n = [5, 8][g.below(2) as usize];
                (r.ct[n], r.ct[n + 1], r.ct[n + 2]) = (CODE + 4 * a, CODE + 4 * b, g.below(20));
            }
        }
        c.active_thread = 1;
        c.hw_lock = None;
        c.instruction_count = 1 + g.below(200) as u64;
        c.cycle_count = g.below(1 << 20) as u64;
        (c.slice_left, c.cycle_frac, c.pending_cycles) = (g.below(64), g.below(c.cpu_mhz), 1 + g.below(3));
        let s0 = machine(&mut c);
        let end = CODE + 4 * len as u32;
        let limit = 1 + g.below(90) as u64;
        c.f2_test_build(CODE);
        let ok = fs2340_go(&mut c, true, limit, end, &mut by_native);
        let nat = machine(&mut c);
        let ran = nat.count[0] - s0.count[0];
        set_machine(&mut c, &s0);
        // The native run may pass `limit` within its last window.
        let mut none = 0;
        let ok2 = fs2340_go(&mut c, false, if ok { ran } else { limit + 64 }, end, &mut none);
        let int = machine(&mut c);
        insns += ran;
        if !ok && !ok2 { faults += 1; }
        let mut d = Vec::new();
        if ok != ok2 { d.push(format!("fault int={} jit={}", !ok2, !ok)); }
        if int.count != nat.count { d.push(format!("counters int={:?} jit={:?}", int.count, nat.count)); }
        for t in 0..2 { d.extend(diff(&int.regs[t], &nat.regs[t]).into_iter().map(|e| format!("T{t} {e}"))); }
        if int.code != nat.code { d.push("CODE".into()); }
        if int.code != s0.code { rewritten += 1; }
        if !d.is_empty() {
            bad += 1;
            if bad <= 8 { eprintln!("BAD case {case} after {ran}: {} :: {}", describe(&words), d.join("; ").chars().take(500).collect::<String>()); }
        }
    }
    eprintln!("fs2340: {cases} cases, {insns} insns, {by_native} native, {faults} end in a fault, {rewritten} write their code, bad {bad}");
    assert!(by_native * 2 > insns, "native code hardly ran");
    assert_eq!(bad, 0);
}
