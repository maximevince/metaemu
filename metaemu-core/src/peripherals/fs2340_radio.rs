//! FS2340 broadcast receiver: the host side of the signal conditioning
//! processor (SCP) and the modulation coprocessor (MCP).
//!
//! Register use and addresses: docs/FS2340_HARDWARE.md, "DAB and FM".
//!
//! The MCP is a programmable processor. The firmware loads its code, writes the
//! code address of a command into the mailbox and gets events back through a
//! ring in the radio memory. The instruction set is not documented, so the code
//! does not run here. In its place this model answers the commands the DAB
//! code sends as if the antenna received nothing: the scan completes and finds
//! no station. There is no sample path.
//!
//! Inferred: the order of the events of one command, and the time they take.

use super::fs2340_dab::{Receiver, Tuning, SOFT_BITS};
use super::fs2340_fm::{self as fm, Demodulator, Heard};
use super::sdr::Sdr;
use super::signals::{Recording, Signals, SAMPLE_RATE};
use super::{Peripheral, SystemIrqController};
use crate::memory::{Memory, GRAM_BASE, GRAM_SIZE};
use std::any::Any;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

pub(crate) const MCP: u32 = 0x0200_1000;
const SCP: u32 = 0x0204_1000;
/// Where the MCP's data memory lies in the radio memory.
const MCP_MAP: u32 = 0x0204_e800;
const MCP_IRQ: u32 = 8;
const SCP_IRQ: u32 = 9;

// MCP registers (word index).
const CONTROL: usize = 0x004 / 4;
const MCP_ENABLE: usize = 0x010 / 4;
const MCP_STATUS: usize = 0x014 / 4;
const MCP_CLEAR: usize = 0x018 / 4;
const CODE_ADDRESS: usize = 0x200 / 4;
const RESET: u32 = 1 << 31;
const RUN: u32 = 1 << 30;
const CODE_READY: u32 = 1 << 31;
/// Raised for every event.
const EVENT: u32 = 1 << 29;

// MCP data items of the DAB code.
const MAILBOX: u32 = 0x1_8020;
const RING_CODE: u32 = 0x1_9004;
const RING_VALUE: u32 = 0x1_9014;
const RING_WRITE: u32 = 0x1_9024;
const RING_SIZE: u32 = 16;
/// Items from here on are 16 bits wide and have their own base.
const NARROW: u32 = 0x1_8000;
/// 32-bit view of the radio memory with the item in bits 23:0.
const ITEM_VIEW: u32 = 0x3500_0000;

// Commands: code addresses of the DAB image.
const PREPARE: u32 = 0xaa;
const FIND_FRAME: u32 = 0xc9;
const FIND_NULL_SYMBOL: u32 = 0xd0;
const MEASURE_SPECTRUM: u32 = 0xd7;
const RECEIVE: u32 = 0xe4;
const FIND_CARRIERS: u32 = 0xf7;
/// All commands. The others only need an acknowledgement here. Any other value
/// is left alone: the FM code may use the item for something else.
const COMMANDS: [u32; 10] = [PREPARE, 0xb9, 0xc2, FIND_FRAME, FIND_NULL_SYMBOL, MEASURE_SPECTRUM, RECEIVE, FIND_CARRIERS, 0x101, 0x108];

// Events.
const LOGICAL_FRAME: u32 = 1;
const FREQUENCY: u32 = 2;
const NULL_SYMBOL: u32 = 3;
const ACKNOWLEDGE: u32 = 4;
const SYMBOL_STORED: u32 = 5;
const TIMING: u32 = 6;
const CARRIERS: u32 = 7;
const FRAME_FOUND: u32 = 8;
const PREPARED: u32 = 9;
const SPECTRUM: u32 = 10;

/// Null symbol correlation; the firmware wants more than 1000.
const NO_CORRELATION: u32 = 0;
/// From 0x2800 on the firmware sees no interferer to filter out.
const FLAT_SPECTRUM: u32 = 0x7fff;

const HANDSHAKE_US: u64 = 20;
/// One transmission frame of mode I, the longest.
const FRAME_US: u64 = 96_000;
const SPECTRUM_US: u64 = 10_000;

// SCP registers (word index); values are in bits 31:8.
const SCP_STATUS: usize = 0x008 / 4;
const SCP_ENABLE: usize = 0x00c / 4;
const SCP_CLEAR: usize = 0x010 / 4;
/// Gain control window in samples, minus one, from bit 14 on.
const GAIN_WINDOW: usize = 0x0c8 / 4;
const GAIN_MEASURED: u32 = 1 << 31;
/// Input clock of the SCP, nominal. The real one follows the tuner PLL.
const SCP_CLOCK_HZ: u64 = 9_741_000;

// MCP data items used in reception.
/// Symbols per frame and length of the last one minus 2048, for one frame:
/// 0x4102 is -1 when nothing is pending. After it the next three count again.
const FRAME_SYMBOLS_ONCE: u32 = 0x402c;
const FRAME_SKIP_ONCE: u32 = 0x4102;
const FRAME_SYMBOLS: u32 = 0x4103;
const FRAME_SKIP: u32 = 0x4101;
/// Samples kept of a symbol: with or without its guard interval.
const FRAME_KEEP: u32 = 0x404b;
/// Where the 16 FIC and the 16 MSC streams of soft bits go: radio memory items.
const FIC_STREAMS: u32 = 0x409c;
const MSC_STREAMS: u32 = 0x40ac;
/// Start and end of the MSC ring, and the length of a row.
const MSC_RING: u32 = 0x40fc;
/// Two copies of the capacity unit bitmap (54 words) and of the symbol flags
/// (144); 0x19817 and 0x19816 hold the offset of the copy in use.
const UNIT_BITMAP: u32 = 0x1_9064;
const UNIT_BITMAP_OFFSET: u32 = 0x1_9817;
const SYMBOL_FLAGS: u32 = 0x1_96e9;
const SYMBOL_FLAGS_OFFSET: u32 = 0x1_9816;
/// Logical frame counter, and the count at which the copies change.
const FRAME_COUNT: u32 = 0x1_9813;
const SWITCH_COUNT: u32 = 0x1_9815;
const STREAMS: usize = 16;
// Symbol flags.
const STORE: u32 = 2;
const NOTIFY: u32 = 4;
const LAST_OF_FRAME: u32 = 8;

/// The first FIC symbol, the first MSC symbol, and the symbols per logical frame.
const FIRST_FIC: usize = 2;
const FIRST_MSC: usize = 5;
const MSC_SYMBOLS: usize = 18;
/// Soft bits are in memory two symbols after their symbol: the numbers the
/// firmware waits for (b7036df8) say so.
const LATENCY: usize = 2;
/// Counters of the firmware run modulo 5000, as those of the FIC.
const FRAME_COUNT_LIMIT: i32 = 5000;

// Tuner registers, in the window of the key ladder's converter.
const VCO: u32 = 0x0201_7304;
const LO_DIVIDER: u32 = 0x0201_7324;
const CRYSTAL_HZ: f64 = 38_400_000.0;
/// SCP: mixer frequency and resampling ratio, each a high and a low part.
const MIXER: usize = 0x100 / 4;
const RATIO: usize = 0x120 / 4;
/// Symbol number of the frame timer.
const SYMBOL_COUNT: usize = 0x16c / 4;

// The FM program has its data items elsewhere, which tells it from the DAB one.
const FM_ITEMS: u32 = 0xb800;
/// Queues between the FM program and the CPU, each five items: first data item,
/// items per record, the MCP's position, the CPU's position, size of the queue.
const FM_STATUS: u32 = 0x1d00;
const FM_RDS: u32 = 0x1d6b;
const FM_CONTROL: u32 = 0x1c60;
const FM_CONTROL_ITEMS: u32 = 50;
/// Bit 3 of the first control item: stereo.
const FM_STEREO: i32 = 8;
/// RDS bits come eight at a time, in this bit of an item each.
const FM_RDS_BIT: i32 = 1 << 22;
/// SCP: digital gain and its exponent, power before and behind the channel
/// filter, end of their measurement.
const DIGITAL_GAIN: usize = 0x078 / 4;
const DIGITAL_SHIFT: usize = 0x23c / 4;
const POWER_ALL: usize = 0x054 / 4;
const POWER_CHANNEL: usize = 0x058 / 4;
const POWER_MEASURED: u32 = 1 << 27;

/// Scale of the values given to the firmware. It multiplies the sound by 3
/// (e28a0bd0), so the largest deviation must stay below a third. The pilot tone
/// is judged against the gain (b703a400), the frequency offset in units of
/// 1 Hz * 243 / 10 (b703a224). The others put a good station in the middle of
/// what the firmware accepts.
const FM_LEVEL: f32 = 0.25 * 8_388_607.0;
const FM_PILOT: f32 = 2.3;
const FM_QUALITY: f32 = 156_250.0;
const FM_CARRIER: i32 = 11_719;
const FM_OFFSET: f32 = 24.3;
const FM_NOISE: f32 = 100_000.0;
const FM_POWER: f32 = 67_108_864.0;
/// State of the reception: a station is received or not.
const FM_LOCKED: i32 = 3;
const FM_UNLOCKED: i32 = 1;

/// The FM program at work.
struct FmProgram {
    /// End of the current block of sound.
    due: u64,
    hz: f64,
    receiving: bool,
    demodulator: Demodulator,
    bits: Vec<bool>,
}

/// What the replacement of the MCP code works on.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Task { #[default] Idle, FindNull(u64), Spectrum(u64), FindFrame(u64), FindCarriers, Receive }

/// Soft bits of one symbol on their way to the radio memory.
struct Pending { due: usize, symbol: usize, soft: Box<[i8; SOFT_BITS]>, bitmap: u32 }

#[derive(Default)]
struct Reception {
    receiver: Receiver,
    task: Task,
    /// The frame timer runs: a frame was found.
    timed: bool,
    /// FIND_CARRIERS and RECEIVE begin with a whole frame.
    in_frame: bool,
    pending: VecDeque<Pending>,
}

struct Radio {
    reception: Option<Reception>,
    mcp: [u32; 0x100],
    scp: [u32; 0x100],
    map: [u32; 0x10],
    /// Events under way: due time, code, value.
    events: VecDeque<(u64, u32, u32)>,
    gain_due: Option<u64>,
    fm: Option<FmProgram>,
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Radio {
    fn update_irq(&self) {
        let mut irq = self.irq.lock().unwrap();
        irq.set_level(MCP_IRQ, self.mcp[MCP_STATUS] & self.mcp[MCP_ENABLE] != 0);
        irq.set_level(SCP_IRQ, self.scp[SCP_STATUS] & self.scp[SCP_ENABLE] != 0);
    }

    fn write_mcp(&mut self, register: usize, value: u32) {
        match register {
            CONTROL => {
                // The driver polls bits 30:28 until they clear after a reset.
                self.mcp[CONTROL] = if value & RESET != 0 { 0 } else { value };
                if value & RUN == 0 { self.events.clear(); }
            }
            MCP_STATUS => {}
            MCP_CLEAR => self.mcp[MCP_STATUS] &= !value,
            _ => self.mcp[register] = value,
        }
        self.update_irq();
    }

    fn write_scp(&mut self, register: usize, value: u32) {
        match register {
            SCP_STATUS => {}
            SCP_CLEAR => self.scp[SCP_STATUS] &= !value,
            _ => self.scp[register] = value,
        }
        self.update_irq();
    }

    /// Address of an MCP data item.
    fn item(&self, item: u32) -> u32 {
        let index = if item < NARROW {
            item + (self.map[0x24 / 4] >> 8)
        } else {
            item - NARROW + (self.map[0x28 / 4] >> 8)
        };
        ITEM_VIEW + 4 * index
    }

    fn command(&mut self, now: u64, command: u32) {
        let last = self.events.back().map_or(now, |e| e.0.max(now));
        let mut event = |delay: u64, code: u32, value: u32| {
            self.events.push_back((last + delay, code, value));
        };
        match command {
            PREPARE => event(HANDSHAKE_US, PREPARED, 0),
            FIND_NULL_SYMBOL => {
                event(HANDSHAKE_US, ACKNOWLEDGE, 0);
                event(FRAME_US, NULL_SYMBOL, NO_CORRELATION);
            }
            MEASURE_SPECTRUM => {
                event(HANDSHAKE_US, ACKNOWLEDGE, 0);
                event(SPECTRUM_US, SPECTRUM, FLAT_SPECTRUM);
            }
            _ => event(HANDSHAKE_US, ACKNOWLEDGE, 0),
        }
    }

    /// Frequencies of the oscillator, of the mixer and of the clock of the
    /// signal path from the registers (docs, "DAB and FM").
    fn oscillator(&self, memory: &Memory) -> (f64, f64, f64) {
        let (vco, divider) = (memory.read32(VCO).unwrap_or(0), memory.read32(LO_DIVIDER).unwrap_or(0) & 0x7ff);
        let reference = CRYSTAL_HZ / f64::from((vco >> 28 & 3) + 1);
        let vco = reference * (f64::from(128 + (vco & 0x7f)) + f64::from(vco >> 8 & 0x3_ffff) / f64::from(1 << 18));
        let clock = vco / 320.0;
        let mixer = ((self.parts(MIXER) << 38) >> 38) as f64 / f64::from(1 << 26) * clock;
        (vco / f64::from(divider.max(1)), mixer, clock)
    }

    /// Bits 31:29 of the first register and, signed, bits 31:8 of the second.
    fn parts(&self, register: usize) -> i64 {
        i64::from(self.scp[register] >> 29) * (1 << 23) + i64::from(self.scp[register + 1] as i32 >> 8)
    }

    /// Receive frequency and rate for DAB.
    fn tuning(&self, memory: &Memory) -> Tuning {
        let (oscillator, mixer, clock) = self.oscillator(memory);
        let ratio = self.parts(RATIO) as f64 / f64::from(1 << 24);
        Tuning { hz: oscillator + mixer, step: SAMPLE_RATE * 6.0 * ratio / clock }
    }

    /// Receive frequency for FM. The mixer moves the signal by 175 kHz, half of
    /// what the same value means for DAB.
    fn fm_hz(&self, memory: &Memory) -> f64 {
        let (oscillator, mixer, _) = self.oscillator(memory);
        oscillator + mixer / 2.0
    }

    fn get(&self, memory: &Memory, item: u32) -> i32 { memory.read32(self.item(item)).unwrap_or(0) as i32 }

    fn put(&self, memory: &mut Memory, item: u32, value: i32) -> anyhow::Result<()> {
        Ok(memory.write32(self.item(item), value as u32)?)
    }

    /// Take over a command if the tuned channel has a signal.
    fn start(&mut self, reception: &mut Reception, memory: &Memory, now: u64, command: u32) -> bool {
        if !reception.receiver.tune(self.tuning(memory), true) {
            (reception.task, reception.timed) = (Task::Idle, false);
            return false;
        }
        if matches!(command, FIND_NULL_SYMBOL | MEASURE_SPECTRUM | FIND_FRAME) { reception.receiver.signals.begin(now); }
        let task = match command {
            FIND_NULL_SYMBOL => Task::FindNull(now + FRAME_US),
            MEASURE_SPECTRUM => Task::Spectrum(now + SPECTRUM_US),
            FIND_FRAME => {
                reception.receiver.start_grid(now);
                Task::FindFrame(now + 2 * FRAME_US)
            }
            FIND_CARRIERS => Task::FindCarriers,
            RECEIVE => Task::Receive,
            PREPARE => return false,
            _ => Task::Idle,
        };
        if matches!(task, Task::FindNull(_) | Task::Spectrum(_)) { reception.timed = false; }
        reception.task = task;
        reception.in_frame = false;
        reception.pending.clear();
        if task == Task::Idle { return false; }
        self.events.push_back((now + HANDSHAKE_US, ACKNOWLEDGE, 0));
        true
    }

    fn run(&mut self, reception: &mut Reception, memory: &mut Memory) -> anyhow::Result<()> {
        let now = memory.now_us;
        match reception.task {
            Task::FindNull(due) if due <= now => {
                // The length of a symbol tells the transmission mode.
                let length = (self.get(memory, 0x1_b6b5) as usize & 0xffff) / 2;
                let (useful, guard) = [(2048, 504), (512, 126), (256, 63), (1024, 252)].into_iter()
                    .find(|(useful, guard)| useful + guard == length).unwrap_or((2048, 504));
                let correlation = reception.receiver.guard_correlation(now, useful, guard, self.tuning(memory));
                log::debug!("DAB: symbol length {length}, correlation {correlation:.4}");
                self.post(memory, NULL_SYMBOL, (correlation * 32767.0) as u32)?;
                reception.task = Task::Idle;
            }
            Task::Spectrum(due) if due <= now => {
                let (share, carrier) = reception.receiver.strongest_bin(now, self.tuning(memory));
                self.put(memory, 0x1_b66a, (carrier * 32) & 0xffff)?;
                self.post(memory, SPECTRUM, (f64::from(FLAT_SPECTRUM) * (1.0 - share)) as u32)?;
                reception.task = Task::Idle;
            }
            Task::FindFrame(due) if due <= now => {
                // The constants of the firmware (e28b9a30, e28b9a44).
                let steps = reception.receiver.align(now, self.tuning(memory), |steps| if steps < 5 { 1528 } else { 1632 });
                log::debug!("DAB: frame found, {steps} symbols on");
                self.post(memory, FRAME_FOUND, steps as u32)?;
                reception.task = Task::Idle;
                reception.timed = true;
            }
            _ => {}
        }
        while reception.timed && reception.receiver.window_end_us() <= now {
            self.symbol(reception, memory)?;
        }
        Ok(())
    }

    /// The next symbol is complete.
    fn symbol(&mut self, reception: &mut Reception, memory: &mut Memory) -> anyhow::Result<()> {
        let tuning = self.tuning(memory);
        if !reception.receiver.tune(tuning, false) { reception.timed = false; return Ok(()); }
        let index = reception.receiver.index();
        if index == 0 { reception.in_frame = true; }
        let mut frame_end = 0;
        if index == 76 {
            let (symbols, once) = (self.get(memory, FRAME_SYMBOLS), self.get(memory, FRAME_SKIP_ONCE));
            let (length, extra) = if once == -1 { (self.get(memory, FRAME_KEEP) + self.get(memory, FRAME_SKIP), 0) } else {
                (2048 + once, self.get(memory, FRAME_SYMBOLS_ONCE) - symbols)
            };
            frame_end = (extra * 2552 + length).max(0) as usize;
            self.put(memory, FRAME_SKIP_ONCE, -1)?;
            self.put(memory, FRAME_SYMBOLS_ONCE, symbols)?;
        }
        let receive = reception.in_frame && reception.task == Task::Receive;
        let symbol = reception.receiver.next_symbol(tuning, receive, frame_end);
        self.scp[SYMBOL_COUNT] = (reception.receiver.index() as u32) << 8;
        if reception.in_frame && reception.task == Task::FindCarriers && symbol.index == 1 {
            let offset = reception.receiver.carrier_offset(tuning);
            log::debug!("DAB: carrier offset {offset:?} at {:.0} Hz, step {:.7}", tuning.hz, tuning.step);
            // A signal half way between two carriers must not go back and forth.
            let value = offset.map_or(0x7f_ffff, |o| if o.abs() < 0.6 { 0 } else { o.round() as i32 });
            self.post(memory, CARRIERS, value as u32)?;
        }
        if !receive { return Ok(()); }

        while reception.pending.front().is_some_and(|p| p.due == symbol.index) {
            let pending = reception.pending.pop_front().unwrap();
            self.store(memory, &pending)?;
        }
        let due = (symbol.index + LATENCY) % 77;
        if symbol.index < FIRST_MSC {
            if let Some(soft) = symbol.soft {
                reception.pending.push_back(Pending { due, symbol: symbol.index, soft, bitmap: 0 });
            }
        } else {
            let position = (symbol.index - FIRST_MSC) % MSC_SYMBOLS;
            let flags = self.get(memory, SYMBOL_FLAGS + self.get(memory, SYMBOL_FLAGS_OFFSET) as u32 + position as u32) as u32;
            let bitmap = if flags & STORE != 0 { UNIT_BITMAP + self.get(memory, UNIT_BITMAP_OFFSET) as u32 } else { 0 };
            if let Some(soft) = symbol.soft {
                reception.pending.push_back(Pending { due, symbol: symbol.index, soft, bitmap });
            }
            if flags & NOTIFY != 0 { self.post(memory, SYMBOL_STORED, symbol.index as u32)?; }
            if flags & LAST_OF_FRAME != 0 {
                // Before the first frame it is -1, in 16 bits.
                let count = (self.get(memory, FRAME_COUNT) as i16 as i32 + 1) % FRAME_COUNT_LIMIT;
                self.put(memory, FRAME_COUNT, count)?;
                if count == self.get(memory, SWITCH_COUNT) {
                    for (offset, size) in [(SYMBOL_FLAGS_OFFSET, 0x90), (UNIT_BITMAP_OFFSET, 0x36)] {
                        let other = size - self.get(memory, offset);
                        self.put(memory, offset, other)?;
                    }
                }
                self.post(memory, LOGICAL_FRAME, count as u32)?;
            }
        }
        if symbol.index == 1 {
            // Symbols 75 and 76 are stored in the next frame.
            self.post(memory, SYMBOL_STORED, 1)?;
            // Early, so that the correction still changes the end of this frame.
            self.post(memory, TIMING, reception.receiver.late() as u32)?;
        }
        if symbol.index == 76 {
            let carriers = reception.receiver.residual_offset();
            log::debug!("DAB: {carriers:+.3} carriers, {:+} samples, rate {:+.1} ppm", reception.receiver.late(), (tuning.step - 1.0) * 1e6);
            self.post(memory, FREQUENCY, (carriers * 32768.0) as i32 as u32)?;
        }
        Ok(())
    }

    /// Sort the soft bits of a symbol into their 16 streams. Bit i of a logical
    /// frame (or of the FIC) goes to stream i modulo 16. The time deinterleaver
    /// is a ring of rows: each stream has its own, one further every frame.
    fn store(&mut self, memory: &mut Memory, pending: &Pending) -> anyhow::Result<()> {
        let fic = pending.symbol < FIRST_MSC;
        let streams: [usize; STREAMS] = std::array::from_fn(|i| {
            self.get(memory, if fic { FIC_STREAMS } else { MSC_STREAMS } + i as u32) as usize
        });
        if fic {
            let gram = memory.get_slice_mut(GRAM_BASE, GRAM_SIZE as usize)?;
            for (i, &bit) in ((pending.symbol - FIRST_FIC) * SOFT_BITS..).zip(pending.soft.iter()) {
                write_soft_bit(gram, 6 * streams[i % STREAMS] + i / STREAMS, bit);
            }
            return Ok(());
        }
        let position = (pending.symbol - FIRST_MSC) % MSC_SYMBOLS;
        let [start, end, row] = [0, 1, 2].map(|i| self.get(memory, MSC_RING + i));
        if pending.bitmap != 0 {
            let chosen: Vec<bool> = (0..864).map(|u| {
                self.get(memory, pending.bitmap + u / 16) >> (15 - u % 16) & 1 != 0
            }).collect();
            // Only the chosen capacity units, of 64 bits, are kept.
            let first = position * SOFT_BITS / 64;
            let mut place = chosen[..first].iter().filter(|c| **c).count();
            let gram = memory.get_slice_mut(GRAM_BASE, GRAM_SIZE as usize)?;
            for (_, bits) in chosen[first..].iter().zip(pending.soft.chunks_exact(64)).filter(|(c, _)| **c) {
                for (i, &bit) in bits.iter().enumerate() {
                    let at = 4 * place + i / STREAMS;
                    if at < 6 * row as usize { write_soft_bit(gram, 6 * streams[i % STREAMS] + at, bit); }
                }
                place += 1;
            }
        }
        if position == MSC_SYMBOLS - 1 {
            for (i, stream) in streams.into_iter().enumerate() {
                let next = stream as i32 + row;
                self.put(memory, MSC_STREAMS + i as u32, if next >= end { next - end + start } else { next })?;
            }
        }
        Ok(())
    }

    /// Take the next record of a queue the CPU fills.
    fn queue_take(&mut self, memory: &mut Memory, queue: u32) -> anyhow::Result<Option<Vec<i32>>> {
        let [data, count, position, end, size] = [0, 1, 2, 3, 4].map(|i| self.get(memory, queue + i));
        if position == end || !(0..size).contains(&position) { return Ok(None); }
        let record = (0..count as u32).map(|i| self.get(memory, (data + position) as u32 + i) << 8 >> 8).collect();
        self.put(memory, queue + 2, (position + count) % size)?;
        Ok(Some(record))
    }

    /// Add a record to a queue the CPU empties. False if it is full.
    fn queue_add(&mut self, memory: &mut Memory, queue: u32, record: &[i32]) -> anyhow::Result<bool> {
        let [data, count, position, start, size] = [0, 1, 2, 3, 4].map(|i| self.get(memory, queue + i));
        if !(0..size).contains(&position) || count as usize != record.len() { return Ok(false); }
        let next = (position + count) % size;
        if next == start { return Ok(false); }
        for (i, &value) in record.iter().enumerate() { self.put(memory, (data + position) as u32 + i as u32, value & 0xff_ffff)?; }
        self.put(memory, queue + 2, next)?;
        Ok(true)
    }

    /// The gain the firmware has set, as it calculates with it itself (b7037a40).
    fn fm_gain(&self) -> f32 {
        let gain = self.scp[DIGITAL_GAIN] >> 20 << if self.scp[DIGITAL_GAIN - 1] != 0 { 4 } else { 2 };
        let shift = self.scp[DIGITAL_SHIFT] >> 8 & 0xf;
        (gain * if shift > 2 { 2 * (shift - 2) } else { 1 }) as f32
    }

    /// The FM program: every 10 ms a buffer of sound, a record of measurements
    /// and the RDS bits.
    fn run_fm(&mut self, mut signals: Option<&mut Signals>, memory: &mut Memory) -> anyhow::Result<()> {
        let now = memory.now_us;
        let mut program = self.fm.take().unwrap_or_else(|| FmProgram { due: now + fm::BLOCK_US, hz: 0.0, receiving: false, demodulator: Demodulator::default(), bits: Vec::new() });
        while program.due <= now {
            let due = program.due;
            program.due += fm::BLOCK_US;
            // The firmware sets up the queues after it has started the program.
            if self.get(memory, FM_CONTROL + 1) as u32 != FM_CONTROL_ITEMS { continue; }
            let control = self.queue_take(memory, FM_CONTROL)?;
            let hz = self.fm_hz(memory);
            if hz != program.hz {
                // The tuner registers are written one by one: wait until they stay.
                (program.hz, program.receiving) = (hz, false);
            } else if let Some(signals) = &mut signals {
                let (found, changed) = signals.tune(hz, true, &fm::FM);
                if found && (changed || !program.receiving) {
                    if changed { signals.begin(due); }
                    program.demodulator = Demodulator::default();
                    program.bits.clear();
                    log::debug!("FM: {:.3} MHz", hz / 1e6);
                }
                program.receiving = found;
            }
            let heard = match &mut signals {
                Some(signals) if program.receiving => {
                    let first = Signals::position(due) as i64 - fm::BLOCK as i64;
                    let samples = signals.read(first, fm::BLOCK, hz, 0.0, 0.0, fm::BLOCK);
                    Some(program.demodulator.block(&samples, control.as_ref().is_some_and(|c| c[0] & FM_STEREO != 0)))
                }
                _ => None,
            };
            self.fm_block(memory, &mut program, control, heard)?;
        }
        self.fm = Some(program);
        Ok(())
    }

    fn fm_block(&mut self, memory: &mut Memory, program: &mut FmProgram, control: Option<Vec<i32>>, heard: Option<Heard>) -> anyhow::Result<()> {
        let buffer = control.as_ref().map_or(-1, |c| c[1]);
        if (0..NARROW as i32).contains(&buffer) {
            for n in 0..fm::SOUND {
                let (left, right) = heard.as_ref().map_or((0.0, 0.0), |h| h.sound[n]);
                for (side, value) in [left, right].into_iter().enumerate() {
                    self.put(memory, (buffer as usize + 2 * n + side) as u32, (value * FM_LEVEL) as i32 & 0xff_ffff)?;
                }
            }
        }
        let mut status = [0; 34];
        status[1] = buffer;
        status[8] = FM_UNLOCKED;
        (self.scp[POWER_ALL], self.scp[POWER_CHANNEL]) = (0, 0);
        if let Some(heard) = &heard {
            // Without a carrier that stands out there is no station: a search
            // goes by the power alone.
            let quality = (1.0 - 2.0 * heard.flutter).max(0.0);
            status[3] = (heard.pilot_hz.max(0.0) / fm::PILOT_HZ * FM_PILOT * self.fm_gain()) as i32;
            status[4] = (FM_QUALITY * quality) as i32;
            for (item, hz) in status[13..].iter_mut().zip(heard.offset_hz) { *item = (hz * FM_OFFSET) as i32; }
            for item in &mut status[23..33] { *item = (heard.flutter * FM_NOISE) as i32; }
            let (all, channel) = heard.power;
            self.scp[POWER_ALL] = ((all * FM_POWER) as u32).min(0x7f_ffff) << 8;
            if quality > 0.0 {
                (status[6], status[8]) = (FM_CARRIER, FM_LOCKED);
                self.scp[POWER_CHANNEL] = ((channel * FM_POWER) as u32).min(0x7f_ffff) << 8;
            }
            program.bits.extend(&heard.rds);
        }
        self.queue_add(memory, FM_STATUS, &status)?;
        while program.bits.len() >= 8 {
            // A word that is not understood comes first.
            let bits = program.bits[..8].iter().map(|&bit| if bit { FM_RDS_BIT } else { 0 });
            let record: Vec<i32> = std::iter::once(0).chain(bits).collect();
            if !self.queue_add(memory, FM_RDS, &record)? { break; }
            program.bits.drain(..8);
        }
        // The firmware does not take them, for instance during a search.
        if program.bits.len() > 256 { program.bits.clear(); }
        self.mcp[MCP_STATUS] |= EVENT;
        if self.scp[SCP_ENABLE] & POWER_MEASURED != 0 { self.scp[SCP_STATUS] |= POWER_MEASURED; }
        Ok(())
    }

    fn post(&mut self, memory: &mut Memory, code: u32, value: u32) -> anyhow::Result<()> {
        let write = self.item(RING_WRITE);
        let index = memory.read32(write)? % RING_SIZE;
        memory.write32(self.item(RING_CODE + index), code)?;
        memory.write32(self.item(RING_VALUE + index), value)?;
        memory.write32(write, (index + 1) % RING_SIZE)?;
        self.mcp[MCP_STATUS] |= EVENT;
        Ok(())
    }

    fn poll(&mut self, memory: &mut Memory) -> anyhow::Result<()> {
        let now = memory.now_us;
        if self.mcp[CONTROL] & RUN == 0 || self.map[0x24 / 4] != FM_ITEMS { self.fm = None; }
        else {
            let mut reception = self.reception.take();
            let result = self.run_fm(reception.as_mut().map(|r| &mut r.receiver.signals), memory);
            self.reception = reception;
            result?;
        }
        if self.mcp[CONTROL] & RUN != 0 && self.fm.is_none() {
            let mailbox = self.item(MAILBOX);
            let command = memory.read32(mailbox)?;
            if COMMANDS.contains(&command) {
                memory.write32(mailbox, 0)?;
                // A new command replaces the one in progress.
                self.events.retain(|e| e.1 == ACKNOWLEDGE);
                let mut reception = self.reception.take();
                if !reception.as_mut().is_some_and(|r| self.start(r, memory, now, command)) { self.command(now, command); }
                self.reception = reception;
            }
            while let Some(&(due, code, value)) = self.events.front() {
                if due > now { break; }
                self.events.pop_front();
                self.post(memory, code, value)?;
            }
            if let Some(mut reception) = self.reception.take() {
                let result = self.run(&mut reception, memory);
                self.reception = Some(reception);
                result?;
            }
        }
        if self.scp[SCP_ENABLE] & GAIN_MEASURED == 0 {
            self.gain_due = None;
        } else if self.gain_due.is_none_or(|due| due <= now) {
            if self.gain_due.is_some() { self.scp[SCP_STATUS] |= GAIN_MEASURED; }
            let samples = u64::from(self.scp[GAIN_WINDOW] >> 14) + 1;
            self.gain_due = Some(now + (samples * 1_000_000 / SCP_CLOCK_HZ).max(100));
        }
        let received = self.reception.as_ref().and_then(|r| match r.task {
            Task::FindNull(due) | Task::Spectrum(due) | Task::FindFrame(due) => Some(due),
            _ => r.timed.then(|| r.receiver.window_end_us()),
        });
        memory.next_radio_us = self.events.front().map(|e| e.0).into_iter().chain(self.gain_due).chain(received).chain(self.fm.as_ref().map(|f| f.due)).min();
        self.update_irq();
        Ok(())
    }
}

/// The packing of the soft bits is inferred: 4 bits each, from the size of the
/// buffers, six to an item. Order (first in the highest bits) and sign (two's
/// complement, positive for 0) only have to agree with the error corrector.
pub(crate) fn write_soft_bit(gram: &mut [u8], index: usize, value: i8) {
    let (byte, shift) = (index / 6 * 3 + 2 - index % 6 / 2, 4 * (1 - index % 2));
    if let Some(byte) = gram.get_mut(byte) { *byte = *byte & !(0xf << shift) | (value as u8 & 0xf) << shift; }
}

/// Register window of one part of the receiver.
pub(crate) struct Fs2340RadioPort {
    base: u32,
    radio: Arc<Mutex<Radio>>,
}

impl Fs2340RadioPort {
    pub(crate) fn all(irq: Arc<Mutex<SystemIrqController>>) -> [Arc<Mutex<dyn Peripheral>>; 3] {
        let radio = Arc::new(Mutex::new(Radio {
            mcp: [0; 0x100],
            scp: [0; 0x100],
            map: [0; 0x10],
            events: VecDeque::new(),
            gain_due: None,
            fm: None,
            irq,
            reception: None,
        }));
        [MCP, SCP, MCP_MAP].map(|base| {
            Arc::new(Mutex::new(Self { base, radio: radio.clone() })) as Arc<Mutex<dyn Peripheral>>
        })
    }
}

/// Give the receiver recordings: `[FREQ_KHZ=]FILE` each.
pub(crate) fn attach_recordings(port: &mut dyn Any, specs: &[String]) -> anyhow::Result<()> {
    let port = port.downcast_mut::<Fs2340RadioPort>().ok_or_else(|| anyhow::anyhow!("this machine has no FS2340 radio"))?;
    let mut radio = port.radio.lock().unwrap();
    for spec in specs {
        radio.reception.get_or_insert_default().receiver.signals.add(Recording::open(spec)?);
    }
    Ok(())
}

/// Let the receiver hear an RTL-SDR stick (see [`Sdr::open`]).
pub(crate) fn attach_sdr(port: &mut dyn Any, address: &str, gain: Option<f32>) -> anyhow::Result<()> {
    let port = port.downcast_mut::<Fs2340RadioPort>().ok_or_else(|| anyhow::anyhow!("this machine has no FS2340 radio"))?;
    let sdr = Sdr::open(address, gain)?;
    port.radio.lock().unwrap().reception.get_or_insert_default().receiver.signals.set_live(sdr);
    Ok(())
}

impl Fs2340RadioPort {
    /// Keep hearing the same signals after a reset.
    pub(crate) fn keep_signals(&mut self, old: &mut Self) {
        if let Some(old) = &mut old.radio.lock().unwrap().reception {
            self.radio.lock().unwrap().reception.get_or_insert_default().receiver.signals = std::mem::take(&mut old.receiver.signals);
        }
    }
}

impl Peripheral for Fs2340RadioPort {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let radio = self.radio.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        Ok(match (self.base, register) {
            (MCP, CODE_ADDRESS) => radio.mcp[register] | CODE_READY,
            (MCP, _) => radio.mcp[register],
            (SCP, _) => radio.scp[register],
            _ => radio.map[register],
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let mut radio = self.radio.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        match self.base {
            MCP => radio.write_mcp(register, value),
            SCP => radio.write_scp(register, value),
            _ => radio.map[register] = value,
        }
        Ok(())
    }

    fn is_bus_master(&self) -> bool { self.base == MCP }

    fn bus_poll(&mut self, memory: &mut Memory) {
        if let Err(e) = self.radio.lock().unwrap().poll(memory) {
            log::warn!("FS2340 radio: {e}");
        }
    }

    fn name(&self) -> &str {
        match self.base {
            MCP => "fs2340-radio-mcp",
            SCP => "fs2340-radio-scp",
            _ => "fs2340-radio-map",
        }
    }
    fn base_addr(&self) -> u32 { self.base }
    fn size(&self) -> u32 { if self.base == MCP_MAP { 0x40 } else { 0x400 } }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::{MemRegion, GRAM_BASE, GRAM_SIZE};

    struct Rig { memory: Memory, ports: [Arc<Mutex<dyn Peripheral>>; 3], irq: Arc<Mutex<SystemIrqController>> }

    impl Rig {
        /// A running MCP with the memory map of the DAB code.
        fn new() -> Self {
            let mut memory = Memory::new();
            memory.fs2340 = true;
            memory.add_region(MemRegion::ram(GRAM_BASE, GRAM_SIZE, "gram".into()));
            let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
            let mut rig = Self { memory, ports: Fs2340RadioPort::all(irq.clone()), irq };
            rig.write(MCP_MAP + 0x24, 0x40800);
            rig.write(MCP_MAP + 0x28, 0x480800);
            rig.write(MCP + 0x10, EVENT);
            rig.write(MCP + 0x04, RUN);
            rig
        }

        fn port(&self, address: u32) -> &Arc<Mutex<dyn Peripheral>> {
            self.ports.iter().find(|p| p.lock().unwrap().base_addr() == address & !0x3ff || address >= MCP_MAP && p.lock().unwrap().base_addr() == MCP_MAP).unwrap()
        }
        fn write(&mut self, address: u32, value: u32) { self.port(address).lock().unwrap().write32(address, value).unwrap(); }
        fn read(&mut self, address: u32) -> u32 { self.port(address).lock().unwrap().read32(address).unwrap() }
        fn poll_at(&mut self, us: u64) {
            self.memory.now_us = us;
            self.ports[0].lock().unwrap().bus_poll(&mut self.memory);
        }
        /// Word of a narrow MCP item.
        fn narrow(item: u32) -> u32 { ITEM_VIEW + 4 * (item - NARROW + 0x4808) }
        fn send(&mut self, command: u32) { self.memory.write32(Self::narrow(MAILBOX), command).unwrap(); }
        fn event(&mut self, index: u32) -> (u32, u32) {
            (self.memory.read32(Self::narrow(RING_CODE + index)).unwrap(), self.memory.read32(Self::narrow(RING_VALUE + index)).unwrap())
        }
        fn written(&mut self) -> u32 { self.memory.read32(Self::narrow(RING_WRITE)).unwrap() }
        fn line(&self, irq: u32) -> bool { self.irq.lock().unwrap().is_asserted(irq) }
    }

    #[test]
    fn code_address_reads_ready_and_reset_completes() {
        let mut rig = Rig::new();
        assert_eq!(rig.read(MCP + 0x200), CODE_READY);
        rig.write(MCP + 0x04, RESET);
        assert_eq!(rig.read(MCP + 0x04), 0);
    }

    #[test]
    fn null_symbol_search_finds_nothing_after_a_frame() {
        let mut rig = Rig::new();
        rig.send(PREPARE);
        rig.poll_at(0);
        assert_eq!((rig.memory.read32(Rig::narrow(MAILBOX)).unwrap(), rig.written()), (0, 0));
        rig.poll_at(HANDSHAKE_US);
        assert_eq!((rig.written(), rig.event(0)), (1, (PREPARED, 0)));
        assert!(rig.line(MCP_IRQ));
        rig.write(MCP + 0x18, EVENT);
        assert!(!rig.line(MCP_IRQ));

        rig.send(FIND_NULL_SYMBOL);
        rig.poll_at(100);
        rig.poll_at(200);
        assert_eq!((rig.written(), rig.event(1)), (2, (ACKNOWLEDGE, 0)));
        rig.poll_at(200 + FRAME_US);
        assert_eq!((rig.written(), rig.event(2)), (3, (NULL_SYMBOL, NO_CORRELATION)));
    }

    #[test]
    fn a_new_command_drops_the_pending_result_but_not_the_acknowledgement() {
        let mut rig = Rig::new();
        rig.send(FIND_NULL_SYMBOL);
        rig.poll_at(0);
        rig.send(0xc2);
        rig.poll_at(1);
        rig.poll_at(2 * FRAME_US);
        assert_eq!(rig.written(), 2);
        assert_eq!((rig.event(0).0, rig.event(1).0), (ACKNOWLEDGE, ACKNOWLEDGE));
    }

    #[test]
    fn a_stopped_coprocessor_ignores_the_mailbox() {
        let mut rig = Rig::new();
        rig.write(MCP + 0x04, RESET);
        rig.send(PREPARE);
        rig.poll_at(0);
        rig.poll_at(1000);
        assert_eq!(rig.written(), 0);
    }

    #[test]
    fn gain_control_interrupts_every_window_while_enabled() {
        let mut rig = Rig::new();
        rig.write(SCP + 0xc8, 4870 << 14); // half a millisecond
        rig.poll_at(0);
        rig.poll_at(1000);
        assert!(!rig.line(SCP_IRQ));
        rig.write(SCP + 0x0c, GAIN_MEASURED);
        rig.poll_at(1000);
        assert_eq!(rig.memory.next_radio_us, Some(1500));
        rig.poll_at(1499);
        assert!(!rig.line(SCP_IRQ));
        rig.poll_at(1500);
        assert!(rig.line(SCP_IRQ));
        rig.write(SCP + 0x10, GAIN_MEASURED);
        assert!(!rig.line(SCP_IRQ));
    }

    /// Item of the FM program, which has another memory map.
    fn fm_item(item: u32) -> u32 { ITEM_VIEW + 4 * (item + (FM_ITEMS >> 8)) }

    #[test]
    fn fm_program_fills_sound_buffers() {
        let mut rig = Rig::new();
        rig.write(MCP_MAP + 0x24, FM_ITEMS);
        rig.write(MCP_MAP + 0x28, 0x44b800);
        for (queue, count, size) in [(FM_CONTROL, 50, 150), (FM_STATUS, 34, 102), (FM_RDS, 9, 27)] {
            for (i, value) in [queue + 5, count, 0, 0, size].into_iter().enumerate() {
                rig.memory.write32(fm_item(queue + i as u32), value).unwrap();
            }
        }
        // One buffer to fill, then none.
        rig.memory.write32(fm_item(FM_CONTROL + 6), 0x5a62).unwrap();
        rig.memory.write32(fm_item(FM_CONTROL + 3), 50).unwrap();
        rig.memory.write32(fm_item(0x5a62), 1234).unwrap();
        rig.poll_at(0);
        assert_eq!(rig.memory.next_radio_us, Some(fm::BLOCK_US));
        assert!(!rig.line(MCP_IRQ));
        for (block, buffer) in [(1, 0x5a62), (2, 0xffff_ffff)] {
            rig.poll_at(block * fm::BLOCK_US);
            assert!(rig.line(MCP_IRQ));
            rig.write(MCP + 0x18, EVENT);
            let record = FM_STATUS + 5 + 34 * (block as u32 - 1);
            assert_eq!(rig.memory.read32(fm_item(record + 1)).unwrap(), buffer);
            assert_eq!(rig.memory.read32(fm_item(record + 8)).unwrap(), FM_UNLOCKED as u32);
            assert_eq!(rig.memory.read32(fm_item(FM_STATUS + 2)).unwrap(), 34 * block as u32);
        }
        // Silence without a signal. The queue holds two records.
        assert_eq!(rig.memory.read32(fm_item(0x5a62)).unwrap(), 0);
        rig.poll_at(3 * fm::BLOCK_US);
        assert_eq!(rig.memory.read32(fm_item(FM_STATUS + 2)).unwrap(), 68);
    }
}
