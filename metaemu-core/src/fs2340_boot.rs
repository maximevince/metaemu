//! FS2340 full-LLE boot: run the primary Master Loader read from the flash
//! panic prefix, with the processor reset-ROM services emulated at the call
//! veneers the loader uses.
//!
//! The primary body is stored compacted at `0xb00f4000` and executes in the
//! large MiniM window at `0xb01e8000` (`pc = base + 2 * storage_offset`).
//! Its external calls target the reset-ROM services at `0xb0000xxx` and the
//! MiniM helper at `0xb01ff868`. Those services are not in the flash dump, so
//! this module supplies the small set of primitives the loader needs:
//! boot context, task creation, two blocking message queues, a software
//! display sink, validation stubs and raw SPI-flash reads into guest RAM.
//!
//! The loader itself then does the real work: it parses the boot header and
//! `enco` block table, verifies CRCs, decompresses every block, applies the
//! setup writes, loads the resident chain, starts the secondary hardware
//! threads and hands control to the application entry with its stack.

use crate::audio::AudioBus;
use crate::cpu::{MetaCpu, StopReason, ThreadContext};
use crate::memory::MemRegion;
use anyhow::{anyhow, bail, Context, Result};
use std::collections::{HashMap, VecDeque};
use std::path::Path;
use std::sync::{Arc, Mutex};

use crate::fs2340::make_memory;
use crate::hw::keytable::{self, KeyTable};
use crate::peripherals::emu_strap::{set_encoder, PhaseSrc};
use crate::peripherals::fs2340_gpio::KNOB_PINS;
use crate::peripherals::fs2340_serial::FlashWindow;

/// Storage address of the reconstructed primary loader body.
const PRIMARY_BASE: u32 = 0xb00f_4000;
/// MiniM entry of the primary loader (`boot_primary_entry`).
const PRIMARY_ENTRY: u32 = 0xb01e_8670;
/// Application hand-off: `boot_primary_entry`'s final jump. On this path the
/// loader chain-loaded the application into `0x3200_0000`.
const APP_HANDOFF: u32 = 0xb01e_8810;
/// Recovery-branch decision in the loader main (`FUN_code_b01e8a50`, at
/// `GETD [0xb00f6e10]`). The loader's own key-scan (it samples the front-panel
/// ADC ladders during boot) selects this branch when the USB-DFU combo is held;
/// the branch reads the secondary carrier's flash offset and length from the
/// image descriptor baked at 0xb00f6e10/0xb00f6e14 (0x3700 / 0xdc31), flash-
/// reads the carrier, checks its CRC16 (residual `crc - 0x1d0f == 0`, table at
/// 0xb00f6e58), decompresses it to 0xb0090000 and jumps to the secondary entry.
const RECOVERY_DECIDE: u32 = 0xb01e_8dd0;
/// Recovery hand-off: `SWAP PC,D1RtP` with `D1RtP = 0xb0120000`. The real
/// primary loader has decompressed the secondary USB-DFU loader to its data
/// storage (0xb0090000, exec-viewed at 0xb0120000) and jumps to its entry here.
const RECOVERY_HANDOFF: u32 = 0xb01e_9174;
/// Secondary (USB-DFU) loader entry, the target of the recovery hand-off.
const SECONDARY_ENTRY: u32 = 0xb012_0000;
/// Small boot RAM window covering `0xb0000000..0xb0200000` (including the
/// primary loader's stack/data, reset block, scratch buffers and MiniM code).
const BOOT_RAM_BASE: u32 = 0x3000_0000;
const BOOT_RAM_SIZE: u32 = 0x0020_0000;
/// Our synthetic reset-ROM boot-parameter block (`struct` in the loader).
const BOOT_BLOCK: u32 = 0xb00c_8000;
/// Pointer target read for the loader's boot/display validation call.
const BOOT_PAIR: u32 = 0xb00c_9000;
/// Scratch buffers referenced through the initial message fields.
const MSG_BUF_A: u32 = 0xb00e_0000;
const MSG_BUF_B: u32 = 0xb00e_2000;
/// Stack given to the Master Loader task (grows upward on META).
const LOADER_STACK: u32 = 0xb004_0000;

const HLE_CTX: u32 = 0xb000_01f0;
const HLE_TASK_NAME: u32 = 0xb000_0208;
const HLE_VALIDATE1: u32 = 0xb000_0210;
const HLE_TASK_CREATE: u32 = 0xb000_0218;
const HLE_QUEUE_INIT: u32 = 0xb000_0220;
const HLE_QUEUE_PUT: u32 = 0xb000_0228;
const HLE_QUEUE_GET: u32 = 0xb000_0230;
const HLE_TASK_WAKE: u32 = 0xb000_0258;
const HLE_IO_SETUP: u32 = 0xb000_02f8;
const HLE_ENTRY_FIX: u32 = 0xb000_0310;
const HLE_DISPLAY: u32 = 0xb000_0338;
const HLE_VALIDATE2: u32 = 0xb000_0340;
const HLE_FLASH_READ: u32 = 0xb000_0348;
const HLE_MEMSET: u32 = 0xb000_01a0;
const HLE_RESET_MINIM: u32 = 0xb01f_f868;

// ---------------------------------------------------------------------------
// Secondary USB-DFU loader microkernel: register-bank context-switch helpers.
//
// The secondary loader runs its own small META microkernel (entry 0xb0120000,
// init 0xb01387e8, scheduler `FUN_code_b012364c`). That scheduler performs a
// full META thread context switch. The CORE context (A0StP/A0FrP/A0.2/A0.3,
// D0Re0/D1Re0, TXSTATUS, PC) is saved/restored by in-image code with
// MSETL/MGETL/GETL/RTI (`FUN_code_b0138f98`/`b0139530`, which the emulator runs
// faithfully). For the EXTENDED register banks (the rest of the data/address
// unit register file, accumulators and DSP-RAM partitions, whose element counts
// depend on TXMODE) it calls a table of trampolines at 0xb0146c60..0xb0146cb8
// that tail-jump (`MOVT A0.3,#0xb18a; JUMP A0.3,0xb18a3xxx`) into a plain-META32
// helper module the loader expects RESIDENT at 0xb18a0000. On hardware the SoC
// mask ROM places that module with the rest of the resident image; it is NOT in
// the SPI flash dump (0xb18a0000 reads as zero both at the fault and after a 40M
// -instruction app boot), so its code is unavailable and these stubs INFER each
// helper's behaviour from the scheduler call sites and the two in-image siblings
// `FUN_code_b0146d10`/`b0146e10` (which save/restore the trigger-state registers
// TXDEFR/TXMODE/TXENABLE, gated on bit 0x10 of the status word).
//
// Inferred contracts (roles PROVISIONAL until the on-chip mask ROM is dumped on
// hardware; see EMU_DEVICE_MODE_PLAN.md "TODO: dump the on-chip mask ROM"):
//
//   tramp      entry       call-site shape (args: D1Ar1,D0Ar2,D1Ar3)   inferred role
//   0xb0146c80 0xb18a3778  (ctx_ptr, status|0x40000000, buffer)        save ext. context
//   0xb0146c90 0xb18a3910  (ctx_ptr, status,            buffer)        restore ext. context
//   0xb0146c60 0xb18a3aa8  (count<<8, buffer)                          bulk bank transfer
//   0xb0146c70 0xb18a3a38  (count<<8, buffer)                          bulk bank transfer
//   0xb0146ca0 0xb18a3ae0  (count,    buffer)                          bulk bank transfer
//   0xb0146cb0 0xb18a3a70  (count,    buffer)                          bulk bank transfer
//
// CONFIRMED from the call sites (FUN_code_b012364c decompile): in every call the
// return value is DISCARDED, so the helpers run only for their side effect of
// copying the extended register banks between the live register file and the
// scheduler's in-RAM TCB save images; and the arg layout above. The 0x40000000
// bit in c80's status word (vs its absence in c90's) is the scheduler's
// save-vs-restore marker; hence the save/restore role split, which is
// PROVISIONAL (inferred from the packing, not from the helper code).
//
// OBSERVED on the USB-DFU boot (METAEMU_SEC_TRACE): only c80 (0xb18a3778) and
// c90 (0xb18a3910) are ever called, each with D1Ar3 (buffer) = 0 -- i.e. the
// scheduler computes a ZERO extended-bank size for the loader's tasks, so even
// on hardware these calls move no extended state. The four bulk helpers
// (c60/c70/ca0/cb0) are NEVER reached on this path: they are only called when a
// task has a non-zero data/address/accumulator bank count, which the DFU control
// tasks do not. They are stubbed by inference for completeness.
//
// The secondary loader's tasks are plain USB/DFU control code that uses none of
// the accumulators or DSP-RAM; the core context (SP/FP/PC/status/the main
// data+address regs) is saved and restored by in-image code (MSETL/MGETL/GETL/
// RTI in FUN_code_b0138f98/b0139530, run faithfully by the emulator). The stub
// therefore returns immediately, matching the in-image siblings
// FUN_code_b0146d10/b0146e10's exit (`MOV D0Re0,D1Ar3; MOV PC,D1RtP`): D0Re0 =
// the buffer pointer, PC = D1RtP. That this is behaviourally exact for the DFU
// path is validated empirically -- the real loader reaches DWC2 init and the
// virtual host enumerates VID/PID 10a4:c252 "Test DFU device" -- NOT from the
// helper's own (unavailable) code.
const SEC_HLP_ENTRIES: [u32; 6] = [
    0xb18a_3aa8, 0xb18a_3a38, 0xb18a_3778, 0xb18a_3910, 0xb18a_3ae0, 0xb18a_3a70,
];

#[inline]
fn is_sec_hlp_pc(pc: u32) -> bool {
    SEC_HLP_ENTRIES.contains(&pc)
}

/// State shared by the synthetic reset-ROM service hooks.
pub(crate) struct BootRomState {
    flash: Vec<u8>,
    boot_struct: u32,
    queues: HashMap<u32, VecDeque<u32>>,
    waiters: HashMap<u32, usize>,
    calls: HashMap<u32, u64>,
}

impl BootRomState {
    fn count(&mut self, pc: u32) {
        *self.calls.entry(pc).or_insert(0) += 1;
    }
}

/// PCs handled by [`rom_step`] before instruction fetch.
pub(crate) fn is_rom_hle_pc(pc: u32) -> bool {
    matches!(pc,
        HLE_MEMSET | HLE_CTX | HLE_TASK_NAME | HLE_VALIDATE1 | HLE_TASK_CREATE |
        HLE_QUEUE_INIT | HLE_QUEUE_PUT | HLE_QUEUE_GET | HLE_TASK_WAKE |
        HLE_IO_SETUP | HLE_ENTRY_FIX | HLE_DISPLAY | HLE_VALIDATE2 |
        HLE_FLASH_READ | HLE_RESET_MINIM) || is_sec_hlp_pc(pc)
}

#[inline]
fn arg1(r: &crate::cpu::RegisterFile) -> u32 { r.d1[3] }
#[inline]
fn arg2(r: &crate::cpu::RegisterFile) -> u32 { r.d0[3] }
#[inline]
fn arg3(r: &crate::cpu::RegisterFile) -> u32 { r.d1[2] }
#[inline]
fn arg4(r: &crate::cpu::RegisterFile) -> u32 { r.d0[2] }
#[inline]
fn arg5(r: &crate::cpu::RegisterFile) -> u32 { r.d1[1] }
#[inline]
fn arg6(r: &crate::cpu::RegisterFile) -> u32 { r.d0[1] }

fn ret(r: &mut crate::cpu::RegisterFile, value: u32) {
    r.d0[0] = value;
    r.pc = r.d1[4];
}

/// Execute a synthetic reset-ROM service at `pc`. Returns `None` when `pc`
/// is not one of the hooked service addresses.
pub(crate) fn rom_step(cpu: &mut MetaCpu, pc: u32, t: usize) -> Result<Option<StopReason>> {
    if !is_rom_hle_pc(pc) { return Ok(None); }
    let Some(rom) = cpu.fs2340_rom.clone() else { return Ok(None); };
    let mut st = rom.lock().unwrap();
    st.count(pc);
    let trace = std::env::var_os("METAEMU_BOOT_TRACE").is_some();
    if trace && matches!(pc, HLE_TASK_CREATE | HLE_FLASH_READ | HLE_TASK_NAME | HLE_VALIDATE1 | HLE_VALIDATE2) {
        let r = &cpu.threads[t].regs;
        eprintln!("[BOOTROM] T{} pc={pc:#010x} from={:#010x} args={:08x} {:08x} {:08x} {:08x} {:08x} {:08x}",
            t, r.d1[4], arg1(r), arg2(r), arg3(r), arg4(r), arg5(r), arg6(r));
    }
    match pc {
        HLE_MEMSET => {
            let (dst, val, len) = (arg1(&cpu.threads[t].regs), arg2(&cpu.threads[t].regs), arg3(&cpu.threads[t].regs));
            if let Ok(slice) = cpu.memory.get_slice_mut(dst, len as usize) {
                slice.fill(val as u8);
            } else {
                for i in 0..len { let _ = cpu.memory.write8(dst.wrapping_add(i), val as u8); }
            }
            ret(&mut cpu.threads[t].regs, dst);
        }
        HLE_CTX => {
            // boot_get_context(thread_index) -> boot parameter block pointer
            ret(&mut cpu.threads[t].regs, st.boot_struct);
        }
        HLE_TASK_NAME => {
            // task/io-handler lookup by name: return an opaque non-zero handle.
            ret(&mut cpu.threads[t].regs, 1);
        }
        HLE_VALIDATE1 => {
            // The loader's early flash/config validation expects 1.
            ret(&mut cpu.threads[t].regs, 1);
        }
        HLE_TASK_CREATE => {
            let entry = arg1(&cpu.threads[t].regs);
            if trace { eprintln!("[BOOTROM] create task entry={entry:#010x}"); }
            // Reset-ROM tasks are hardware threads. T0 is the boot thread and
            // T1 is reserved for the application's second thread (the startup
            // command configures it through the UXX port); put the Master
            // Loader task on T2.
            let th = &mut cpu.threads[2];
            *th = ThreadContext::default();
            th.regs.pc = entry;
            th.regs.a0[0] = LOADER_STACK;
            th.regs.ct[0] = 1;
            th.regs.ct[29] |= 0x80; // MiniM enable
            th.running = true;
            th.halted = false;
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_QUEUE_INIT => {
            let q = arg1(&cpu.threads[t].regs);
            st.queues.insert(q, VecDeque::new());
            st.waiters.remove(&q);
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_QUEUE_PUT => {
            let (q, msg) = (arg1(&cpu.threads[t].regs), arg2(&cpu.threads[t].regs));
            st.queues.entry(q).or_default().push_back(msg);
            if let Some(w) = st.waiters.remove(&q) {
                cpu.threads[w].regs.waiting = false;
            }
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_QUEUE_GET => {
            let q = arg1(&cpu.threads[t].regs);
            if let Some(msg) = st.queues.entry(q).or_default().pop_front() {
                ret(&mut cpu.threads[t].regs, msg);
            } else {
                // No message yet: block this hardware thread until a put wakes it.
                st.waiters.insert(q, t);
                let r = &mut cpu.threads[t].regs;
                r.waiting = true;
                cpu.slice_left = 0;
                return Ok(Some(StopReason::None));
            }
        }
        HLE_TASK_WAKE => {
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_IO_SETUP => {
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_ENTRY_FIX => {
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_DISPLAY => {
            // The real reset ROM pushes display commands/pixels to the panel.
            // The application redraws the whole screen; count the requests so
            // a trace can prove the splash path ran, and succeed immediately.
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_VALIDATE2 => {
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_FLASH_READ => {
            let (dst, len, offset) = (arg3(&cpu.threads[t].regs), arg4(&cpu.threads[t].regs), arg5(&cpu.threads[t].regs));
            let off = offset as usize;
            let n = len as usize;
            let src = st.flash.get(off..off.saturating_add(n));
            if let Ok(slice) = cpu.memory.get_slice_mut(dst, n) {
                if let Some(src) = src {
                    slice.copy_from_slice(src);
                } else {
                    slice.fill(0xff);
                }
            } else {
                for i in 0..n {
                    let b = src.and_then(|s| s.get(i)).copied().unwrap_or(0xff);
                    let _ = cpu.memory.write8(dst.wrapping_add(i as u32), b);
                }
            }
            ret(&mut cpu.threads[t].regs, 0);
        }
        HLE_RESET_MINIM => {
            ret(&mut cpu.threads[t].regs, 0);
        }
        pc if is_sec_hlp_pc(pc) => {
            // Secondary microkernel extended-bank context helper (resident at
            // 0xb18a0000 on hardware; absent from the flash dump). See the
            // SEC_HLP_ENTRIES table above for the inferred per-entry contract.
            // The return value is discarded by every call site, so emulate the
            // in-image siblings' exit and skip the extended-bank copy.
            let r = &cpu.threads[t].regs;
            if std::env::var_os("METAEMU_SEC_TRACE").is_some() {
                let n = st.calls.get(&pc).copied().unwrap_or(0);
                if n <= 48 {
                    eprintln!("[SECHLP] ic={} T{} {pc:#010x} D1Ar1={:#010x} D0Ar2={:#010x} \
                               D1Ar3={:#010x} D0Ar4={:#010x} D1RtP={:#010x}",
                        cpu.instruction_count, t, arg1(r), arg2(r), arg3(r), arg4(r), r.d1[4]);
                }
            }
            let buf = arg3(&cpu.threads[t].regs);
            ret(&mut cpu.threads[t].regs, buf);
        }
        _ => return Ok(None),
    }
    Ok(Some(StopReason::None))
}

fn le32(b: &[u8], at: usize) -> Result<u32> {
    let s = b.get(at..at + 4).ok_or_else(|| anyhow!("truncated at {at:#x}"))?;
    Ok(u32::from_le_bytes(s.try_into().unwrap()))
}

/// Reconstruct the compact primary loader from the flash record chain.
fn extract_primary(flash: &[u8]) -> Result<Vec<u8>> {
    if flash.len() < 0x100 { bail!("flash dump too small for the FS2340 boot prefix"); }
    if le32(flash, 0)? != 0x01aa_5500 { bail!("FS2340 boot header magic not found"); }
    let header_crc = crate::isu::crc16(&flash[..14]) ^ 0xffff;
    let stored_crc = u16::from_be_bytes([flash[14], flash[15]]);
    if header_crc != stored_crc { bail!("FS2340 boot header CRC mismatch"); }
    let first = le32(flash, 4)?;
    let marker = le32(flash, 8)?;
    if first < 0x100 || marker < 0x100 { bail!("invalid FS2340 boot header pointers"); }
    let mut body = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let mut at = first;
    while at != 0 {
        if !seen.insert(at) { bail!("cyclic primary record link at {at:#x}"); }
        let end = at as usize + 128;
        if at < 0x100 || at % 128 != 0 || end > flash.len() { bail!("primary record outside flash at {at:#x}"); }
        let rec = &flash[at as usize..end];
        if (crate::isu::crc16(&rec[..126]) ^ 0xffff) != u16::from_be_bytes([rec[126], rec[127]]) {
            bail!("primary record CRC mismatch at {at:#x}");
        }
        let next = le32(rec, 120)?;
        let len = u16::from_le_bytes([rec[124], rec[125]]);
        if len != 128 { bail!("unexpected primary record length {len} at {at:#x}"); }
        body.extend_from_slice(&rec[..120]);
        at = next;
        if body.len() > 0x1_0000 { bail!("primary loader body too large"); }
    }
    Ok(body)
}

fn write_words(memory: &mut crate::memory::Memory, addr: u32, words: &[(u32, u32)]) -> Result<()> {
    for &(off, val) in words {
        memory.write32(addr.wrapping_add(off), val)
            .with_context(|| format!("boot block write at {addr:#010x}+{off:#x}"))?;
    }
    Ok(())
}

/// Boot the FS2340 through the real primary loader of a full SPI flash dump.
/// Load a raw image-B payload at `load_addr` and start T0 at `entry`, skipping
/// the flash loader entirely. For fast iteration on image-B code (e.g. the USB
/// CDC-ACM stack) in the emulator: the full loader chain costs hundreds of
/// millions of instructions of image-A decompression before it hands off to
/// image B. The machine (the FS2340 RAM windows + peripherals) is built as for
/// `load_fs2340_boot`, but the primary loader never runs; T0 enters image B's
/// `_start` directly with the image-B stack (crt0 zeroes .bss). Pair with
/// `attach_usb_device_host` to bring up a device-mode stack.
pub fn load_fs2340_imageb_direct(
    payload_path: &Path,
    load_addr: u32,
    entry: u32,
    flash_path: Option<&Path>,
    audio: Option<Arc<AudioBus>>,
) -> Result<MetaCpu> {
    /// Image-B stack top, as `imageb.S` / `crt0.S` set it.
    const IMAGEB_STACK: u32 = 0x32b0_0000;
    let payload = std::fs::read(payload_path)
        .with_context(|| format!("reading image-B payload {}", payload_path.display()))?;
    // A flash window is only needed so the SPI-flash peripheral is well formed;
    // image-B USB code does not read flash. Use the dump if given, else a stub.
    let bytes = match flash_path {
        Some(p) => std::fs::read(p).with_context(|| format!("reading flash dump {}", p.display()))?,
        None => vec![0u8; 0x1000],
    };
    let flash = FlashWindow { base: 0, bytes };
    let (mut memory, irq) = make_memory(flash, audio)?;
    memory.add_region(MemRegion::ram(BOOT_RAM_BASE, BOOT_RAM_SIZE, "fs2340_boot_ram".to_string()));
    {
        let dst = memory
            .get_slice_mut(load_addr, payload.len())
            .context("image-B payload load (a RAM window must cover the load address)")?;
        dst.copy_from_slice(&payload);
    }
    let mut cpu = MetaCpu::new(memory, irq);
    cpu.start_fs2340(&[(0, entry, IMAGEB_STACK)]);
    println!(
        "[FS2340] direct image-B load: {} bytes at {load_addr:#010x}, entry {entry:#010x}, \
         stack {IMAGEB_STACK:#010x} (loader skipped)",
        payload.len()
    );
    Ok(cpu)
}

pub fn load_fs2340_boot(flash_path: &Path, _thread: u8, audio: Option<Arc<AudioBus>>) -> Result<MetaCpu> {
    let bytes = std::fs::read(flash_path)
        .with_context(|| format!("reading FS2340 flash dump {}", flash_path.display()))?;
    if bytes.is_empty() || bytes.len() > 0x0100_0000 {
        bail!("FS2340 flash dump must fit in the 24-bit flash address space");
    }
    let primary = extract_primary(&bytes)?;
    let flash = FlashWindow { base: 0, bytes: bytes.clone() };
    let (mut memory, irq) = make_memory(flash, audio)?;
    memory.add_region(MemRegion::ram(BOOT_RAM_BASE, BOOT_RAM_SIZE, "fs2340_boot_ram".to_string()));

    // Put the compact primary body at its storage base; the MiniM fetch
    // linearises execution addresses into this window.
    {
        let dst = memory.get_slice_mut(PRIMARY_BASE, primary.len()).context("primary loader load")?;
        dst.copy_from_slice(&primary);
    }

    // Synthetic boot parameter block: the reset ROM would fill this from the
    // header/hardware. The fields the primary loader consumes are:
    //   +0x00 block length (0x100), copied to 0xb00f7050 by the entry,
    //   +0x0c/+0x10 task attributes (ignored by our task_create),
    //   +0x14/+0x18 first validation args (our check returns success),
    //   +0x1c/+0x20 IO-handler setup args (no-op),
    //   +0x24 non-zero display context handle,
    //   +0xa8/+0xbc preallocated message buffers (advanced by the loader),
    //   +0xcc initial flash offset (0: read the boot header),
    //   +0xe8 pointer to the validation/driver context pair.
    let mut block = vec![0u8; 0x100];
    let put = |b: &mut [u8], off: usize, v: u32| b[off..off + 4].copy_from_slice(&v.to_le_bytes());
    put(&mut block, 0x00, 0x100);
    put(&mut block, 0x24, BOOT_PAIR.wrapping_add(8));
    put(&mut block, 0xa8, MSG_BUF_A);
    put(&mut block, 0xbc, MSG_BUF_B);
    put(&mut block, 0xcc, 0);
    put(&mut block, 0xe8, BOOT_PAIR);
    {
        let dst = memory.get_slice_mut(BOOT_BLOCK, block.len()).context("boot block")?;
        dst.copy_from_slice(&block);
    }
    write_words(&mut memory, BOOT_PAIR, &[(0, 0), (4, 0), (8, 0), (12, 0)])?;

    let mut cpu = MetaCpu::new(memory, irq);
    let rom = Arc::new(Mutex::new(BootRomState {
        flash: bytes,
        boot_struct: 0xb00f_7050,
        queues: HashMap::new(),
        waiters: HashMap::new(),
        calls: HashMap::new(),
    }));
    cpu.fs2340_rom = Some(rom.clone());

    // The recovery branch is driven by the REAL primary loader. When the USB-DFU
    // combo is held the loader's own front-panel key-scan selects recovery at
    // RECOVERY_DECIDE; it then reads the secondary carrier's flash offset/length
    // from the descriptor baked into the loader image (0xb00f6e10 = 0x3700,
    // 0xb00f6e14 = 0xdc31), flash-reads the carrier through the HLE'd reset-ROM
    // read service, checks its CRC16 and decompresses it to 0xb0090000, all in
    // the loader's own code. The emulator only has to make the combo reachable
    // by the loader's ADC scan: `fs2340_adc` returns the injected METAEMU_KEYS
    // ch1/ch2 levels (set_adc_key). Inject the DFU combo with
    // `METAEMU_KEYS_US="0:1:220,0:2:788"` (select-press window [169,272] on ADC
    // ch0, Mode window [730,847] on ch1; the windows are the loader's own, from
    // the flash key-window table). No descriptor/flag patching is needed or
    // wanted: overwriting 0xb00f6e10/0xb00f6e14 corrupts the carrier read.

    // Recovery hand-off: the real primary loader has decompressed the secondary
    // USB-DFU loader into 0xb0090000 (data storage, exec-viewed at 0xb0120000)
    // and is about to jump to its entry (0xb0120000) with `SWAP PC,D1RtP`. Tear
    // down the helper threads (as the app hand-off does) but do NOT attach the
    // application key table: the secondary loader is a USB device, driven through
    // the DWC2 core and (optionally) the attached virtual host. Let the REAL
    // secondary loader run from here.
    let rom_for_recovery = rom.clone();
    cpu.add_fix_hook(RECOVERY_HANDOFF, Box::new(move |cpu: &mut MetaCpu| {
        for i in 2..crate::NUM_HW_THREADS {
            let th = &mut cpu.threads[i];
            th.running = false;
            th.halted = true;
            th.regs.ct[0] = 0;
            th.regs.waiting = false;
        }
        if let Ok(mut st) = rom_for_recovery.lock() { st.waiters.clear(); }
        println!("[FS2340] handing off to the secondary USB-DFU loader \
                  (entry {SECONDARY_ENTRY:#010x})");
    }));

    // Secondary-loader scheduler resume trace (opt-in): the secondary is a
    // self-contained META microkernel. Its scheduler (FUN_code_b012364c) calls a
    // table of trampolines at 0xb0146c60..0xb0146cb8 that jump to a plain-META32
    // helper module the loader expects resident at 0xb18a0000 (entries 0xb18a3778
    // etc.). That module is NOT part of the decompressed carrier nor the
    // reconstructed primary body, and nothing in either loader writes it: on
    // hardware the SoC mask ROM places it with the rest of the resident image,
    // which this flash-reconstruction boot does not replicate. The first call
    // into it therefore runs off into zero-filled RAM. Log those calls so a
    // follow-up can source the module; also report any task resume whose target
    // leaves the secondary code window.
    if std::env::var_os("METAEMU_SEC_TRACE").is_some() {
        cpu.add_fix_hook(RECOVERY_DECIDE, Box::new(|cpu: &mut MetaCpu| {
            let off = cpu.memory.read32(0xb00f_6e10).unwrap_or(0);
            let len = cpu.memory.read32(0xb00f_6e14).unwrap_or(0);
            eprintln!("[SECREC] ic={} recovery selected: carrier off={off:#x} len={len:#x}",
                cpu.instruction_count);
        }));
        for vpc in [0xb014_6c60u32, 0xb014_6c70, 0xb014_6c80, 0xb014_6c90, 0xb014_6ca0, 0xb014_6cb0] {
            cpu.add_fix_hook(vpc, Box::new(move |cpu: &mut MetaCpu| {
                let r = &cpu.threads[cpu.active_thread as usize].regs;
                eprintln!("[SECMOD] ic={} call 0xb18a module via trampoline {vpc:#010x} from D1RtP={:#010x}",
                    cpu.instruction_count, r.d1[4]);
            }));
        }
        cpu.add_fix_hook(0xb013_9078, Box::new(move |cpu: &mut MetaCpu| {
            let t = cpu.active_thread as usize;
            let r = &cpu.threads[t].regs;
            let tgt = r.d1[0];
            if !(0xb012_0000..0xb016_2000).contains(&tgt) {
                eprintln!("[SECRES] ic={} resume PC=D1Re0={tgt:#010x} A0StP={:#010x} A0.3={:#010x} D1RtP={:#010x}",
                    cpu.instruction_count, r.a0[0], r.a0[3], r.d1[4]);
            }
        }));
        // Reachability probes for the secondary's USB/DFU bring-up. Each prints
        // only its first hit, so a trace shows how far init got before the
        // scheduler idle loop (named from work/ghidra-bootloader).
        for (pc, name) in [
            (0xb012_aa04u32, "DFU init (b012aa04)"),
            (0xb012_0bc0u32, "USB handler install (b0120bc0)"),
            (0xb012_5794u32, "DFU setup/VID-PID (b0125794)"),
            (0xb012_d48c_u32, "prime EP0-OUT (b012d48c)"),
            (0xb012_f504u32, "USB reset/event (b012f504)"),
            (0xb012_9b30u32, "control dispatch (b0129b30)"),
        ] {
            let mut seen = false;
            cpu.add_fix_hook(pc, Box::new(move |cpu: &mut MetaCpu| {
                if !seen {
                    seen = true;
                    eprintln!("[SECUSB] ic={} reached {}", cpu.instruction_count, name);
                }
            }));
        }
    }

    // At `boot_primary_entry`'s final jump (0xb01e8810) the reset-ROM task
    // host must be gone; real reset ROM tears its tasks down before handing
    // off. We ran the Master Loader on T2, so stop T2 (and any other helper
    // thread) at the handoff so the application only sees T0/T1.
    let rom_for_hook = rom.clone();
    cpu.add_fix_hook(APP_HANDOFF, Box::new(move |cpu: &mut MetaCpu| {
        for i in 2..crate::NUM_HW_THREADS {
            let th = &mut cpu.threads[i];
            th.running = false;
            th.halted = true;
            th.regs.ct[0] = 0;
            th.regs.waiting = false;
        }
        if let Ok(mut st) = rom_for_hook.lock() { st.waiters.clear(); }
        // The application code is now in RAM: attach the panel key table and
        // the knob encoders, exactly as the direct-loader path does.
        const APP_RAM: (u32, usize) = (0x3200_0000, 0x0100_0000);
        if let Ok(app) = cpu.memory.get_slice_mut(APP_RAM.0, APP_RAM.1) {
            if let Some(table) = KeyTable::find_fs2340(app, APP_RAM.0) {
                println!("[FS2340] {} panel keys", table.keys.len());
                keytable::set_current(table);
            }
        }
        let [a, b] = KNOB_PINS.map(|(bank, pin)| PhaseSrc::Gpio(bank, pin));
        set_encoder(0, a, b, true);
        set_encoder(1, PhaseSrc::Ladder(1, 4), PhaseSrc::Ladder(2, 8), false);
    }));

    // Start the primary loader entry on T0 with the reset-ROM calling
    // convention: D1Ar1 = boot parameter block, D1.5 = code/stack bias base.
    cpu.start_fs2340(&[(0, PRIMARY_ENTRY, 0xb00f_7050)]);
    // All hardware threads executed MiniM code on the real chip once the
    // reset ROM entered the loader; the startup command only writes A0StP
    // and PC for T1, not TXPRIVEXT.
    for i in 0..crate::NUM_HW_THREADS { cpu.threads[i].regs.ct[29] |= 0x80; }
    let r = &mut cpu.threads[0].regs;
    r.d1[3] = BOOT_BLOCK;      // D1Ar1: boot parameter block
    r.d0[3] = 0;               // D0Ar2
    r.d1[5] = 0xb01e_c678;     // D1.5: bias base (entry computes a small frame)
    r.d1[4] = 0;               // return address (the loader never returns to ROM)
    println!("[FS2340] booting through the real primary loader ({} bytes, entry {PRIMARY_ENTRY:#010x})", primary.len());
    Ok(cpu)
}

/// Summary of synthetic reset-ROM calls (diagnostics).
pub fn rom_calls(cpu: &MetaCpu) -> HashMap<u32, u64> {
    cpu.fs2340_rom.as_ref().map(|s| s.lock().unwrap().calls.clone()).unwrap_or_default()
}
