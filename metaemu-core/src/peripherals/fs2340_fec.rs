//! FS2340 error correction: the convolutional decoder (0x02048000), the
//! Reed-Solomon decoder (0x0204c000), and the pipelines that move their data
//! between them and the radio memory.
//!
//! Convolutional decoder. The firmware describes a block by its puncturing
//! segments and starts the output pipeline (4), then the input pipeline (3).
//! The input gathers soft bits through 16 pointers, bit i of the block through
//! pointer i modulo 16. The block is depunctured, decoded, freed from its tail
//! and descrambled, all by the registers.
//!
//! Reed-Solomon decoder. Pipeline 1 corrects code words in place and counts the
//! corrected symbols and the uncorrectable words in the radio memory.
//!
//! A pipeline interrupts when it has finished. See docs/FS2340_HARDWARE.md.
//!
//! The pipelines are programmable; only what the DAB code does with these is
//! modelled, so the trigger numbers and the places of the descriptors are
//! constants here. The time a block takes is assumed. The RS decoder's code
//! word length, field polynomial and parity come from its registers; that the
//! first root of its generator is alpha^0 comes from TS 102 563.

use super::{Peripheral, SystemIrqController};
use crate::memory::{Memory, GRAM_BASE, GRAM_SIZE};
use std::any::Any;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

const CORRECTOR: u32 = 0x0204_8000;
const REED_SOLOMON: u32 = 0x0204_c000;
const PIPELINE_IRQ: u32 = 0x0205_5a00;
const TRIGGERS: u32 = 0x0207_f000;
const IRQ_LINE: u32 = 36;

// Corrector registers (word index).
const CONTROL: usize = 0;
/// Four generators of seven bits, two to a register: bits 26:20 and 14:8.
const GENERATORS: usize = 0x04 / 4;
/// Puncturing vector, first bit highest: bits 31:8, then 7:0 in bits 31:24.
const PUNCTURING: usize = 0x18 / 4;
/// Bits 11:8: trellis steps of a vector, minus one. Bit 16: last segment.
const STEPS: usize = 0x24 / 4;
/// Bits 31:8: how many vectors. Writing it adds the segment.
const REPEAT: usize = 0x28 / 4;
/// Energy dispersal: polynomial and first state, in bits 31:16.
const DISPERSAL: usize = 0x2c / 4;
const DISPERSAL_START: usize = 0x30 / 4;
/// Corrected channel bits, in bits 31:16.
const CORRECTED: usize = 0x44 / 4;

// Interrupt of the pipelines (word index).
const IRQ_ENABLE: usize = 1;
const IRQ_CLEAR: usize = 2;
const PIPELINE: u32 = 1 << 8;

// Trigger registers (word index), values in bits 31:8.
/// Number of the pipeline that finished.
const FINISHED: usize = 0x400 / 4;
const INPUT_START: usize = 0x86c / 4;
const INPUT_BASE: usize = 0x874 / 4;
const INPUT_COUNT: usize = 0x87c / 4;
const INPUT_POINTERS: usize = 0x880 / 4;
const OUTPUT_PIPELINE: u32 = 4;
/// Radio memory items of the output descriptor: byte count, address.
const OUTPUT_COUNT: u32 = 0xe2;
const OUTPUT_ADDRESS: u32 = 0xe4;

const STREAMS: usize = 16;
/// The input counter and the pointers count units of four soft bits.
const UNIT: usize = 4;
/// Decoded bits per microsecond.
const SPEED: u64 = 16;

// Reed-Solomon decoder registers (word index), values in bits 31:8.
/// Field polynomial without its highest term.
const RS_FIELD: usize = 0;
/// Code word length in symbols.
const RS_LENGTH: usize = 0x14 / 4;
/// Parity symbols, in bits 31:24.
const RS_PARITY: usize = 0x1804 / 4;
const RS_START: usize = 0x848 / 4;
const RS_PIPELINE: u32 = 1;
/// Radio memory items: corrected symbols, number of code words,
/// uncorrectable code words, address of the first. The counters run on.
/// Items 0x73 and 0x7d are counters too, but the DAB code ignores them.
const RS_CORRECTED: u32 = 0x7f;
const RS_WORDS: u32 = 0x91;
const RS_FAILED: u32 = 0x97;
const RS_ADDRESS: u32 = 0xde;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Segment { pub(crate) puncturing: u32, pub(crate) steps: usize, pub(crate) repeat: usize }

#[derive(Clone, Copy, Debug)]
pub(crate) struct Code { pub(crate) generators: [u8; 4], pub(crate) dispersal: u16, pub(crate) dispersal_start: u16 }

/// Four code bits of one trellis step for the last seven input bits, newest highest.
fn outputs(generators: [u8; 4], register: usize) -> [bool; 4] {
    generators.map(|g| (register as u8 & g).count_ones() % 2 == 1)
}

/// Decode the punctured soft bits `input` (positive for 0). Returns the bytes
/// without the six tail bits, and how many channel bits were wrong.
pub(crate) fn decode(code: Code, segments: &[Segment], input: impl IntoIterator<Item = i8>) -> (Vec<u8>, usize) {
    let mut input = input.into_iter();
    let soft: Vec<[i32; 4]> = segments.iter().flat_map(|s| {
        (0..s.repeat * s.steps).map(move |i| {
            let nibble = s.puncturing >> (28 - 4 * (i % s.steps % 8)) & 0xf;
            [8, 4, 2, 1].map(|bit| nibble & bit != 0)
        })
    }).map(|kept| kept.map(|kept| if kept { i32::from(input.next().unwrap_or(0)) } else { 0 })).collect();

    // State: the last six input bits, newest highest.
    let table: Vec<[i32; 4]> = (0..128).map(|r| outputs(code.generators, r).map(|b| if b { -1 } else { 1 })).collect();
    let mut metric = [i32::MIN / 2; 64];
    metric[0] = 0;
    let mut decisions = Vec::with_capacity(soft.len());
    for step in &soft {
        let gain: [i32; 128] = std::array::from_fn(|r| (0..4).map(|i| step[i] * table[r][i]).sum());
        let mut next = [0; 64];
        let mut decision = 0u64;
        for (state, next) in next.iter_mut().enumerate() {
            let register = state << 1;
            let (a, b) = (metric[register & 63] + gain[register], metric[register & 63 | 1] + gain[register | 1]);
            *next = a.max(b);
            decision |= u64::from(b > a) << state;
        }
        metric = next;
        decisions.push(decision);
    }
    // The tail leads back to state 0.
    let mut state = 0;
    let mut bits = vec![false; soft.len()];
    let mut corrected = 0;
    for (i, decision) in decisions.iter().enumerate().rev() {
        bits[i] = state >> 5 != 0;
        let register = state << 1 | (decision >> state & 1) as usize;
        corrected += (0..4).filter(|&j| soft[i][j] * table[register][j] < 0).count();
        state = register & 63;
    }
    bits.truncate(soft.len().saturating_sub(6));

    let mut register = code.dispersal_start & 0x1ff;
    let bytes = bits.chunks(8).map(|byte| byte.iter().fold(0, |value, &bit| {
        let noise = (register & code.dispersal >> 1).count_ones() as u16 % 2;
        register = register << 1 & 0x1ff | noise;
        value << 1 | (u8::from(bit) ^ noise as u8)
    })).collect();
    (bytes, corrected)
}

/// Reed-Solomon code over GF(256) with the roots alpha^0 to alpha^(parity - 1).
pub(crate) struct ReedSolomon { exp: [u8; 510], log: [usize; 256], parity: usize }

impl ReedSolomon {
    pub(crate) fn new(field: u8, parity: usize) -> Self {
        let (mut exp, mut log) = ([0; 510], [0; 256]);
        let mut value = 1u8;
        for i in 0..255 {
            (exp[i], exp[i + 255], log[usize::from(value)]) = (value, value, i);
            value = value << 1 ^ if value & 0x80 != 0 { field } else { 0 };
        }
        Self { exp, log, parity }
    }

    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 { 0 } else { self.exp[self.log[usize::from(a)] + self.log[usize::from(b)]] }
    }

    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 { 0 } else { self.exp[self.log[usize::from(a)] + 255 - self.log[usize::from(b)]] }
    }

    /// Value of a polynomial, lowest coefficient first.
    fn at(&self, polynomial: &[u8], x: u8) -> u8 {
        polynomial.iter().rev().fold(0, |sum, &c| self.mul(sum, x) ^ c)
    }

    /// Correct a word, highest power first. Returns the number of corrected
    /// symbols, or none if there are too many errors; the word is then unchanged.
    pub(crate) fn correct(&self, word: &mut [u8]) -> Option<usize> {
        let syndromes: Vec<u8> = (0..self.parity)
            .map(|i| word.iter().fold(0, |sum, &symbol| self.mul(sum, self.exp[i]) ^ symbol)).collect();
        if syndromes.iter().all(|&s| s == 0) { return Some(0); }

        // Berlekamp-Massey: the error locator.
        let (mut locator, mut previous) = (vec![0; self.parity + 1], vec![0; self.parity + 1]);
        (locator[0], previous[0]) = (1, 1);
        let (mut errors, mut discrepancy_before) = (0, 1);
        for n in 0..self.parity {
            previous.rotate_right(1);
            previous[0] = 0;
            let discrepancy = (0..=errors).fold(0, |sum, i| sum ^ self.mul(locator[i], syndromes[n - i]));
            if discrepancy == 0 { continue; }
            let scale = self.div(discrepancy, discrepancy_before);
            let next = locator.iter().zip(&previous).map(|(&l, &p)| l ^ self.mul(scale, p)).collect();
            if 2 * errors <= n {
                (errors, discrepancy_before) = (n + 1 - errors, discrepancy);
                previous = locator;
            }
            locator = next;
        }
        if errors > self.parity / 2 { return None; }

        // The error at power p has the inverse locator alpha^-p.
        let powers: Vec<usize> = (0..word.len()).filter(|p| self.at(&locator, self.exp[(255 - p % 255) % 255]) == 0).collect();
        if powers.len() != errors { return None; }
        let evaluator: Vec<u8> = (0..self.parity)
            .map(|n| (0..=n).fold(0, |sum, i| sum ^ self.mul(locator[i], syndromes[n - i]))).collect();
        // Formal derivative of the locator, as a polynomial in x^2.
        let derivative: Vec<u8> = locator.iter().skip(1).step_by(2).copied().collect();
        for p in powers {
            let inverse = self.exp[(255 - p) % 255];
            let value = self.div(self.at(&evaluator, inverse), self.at(&derivative, self.mul(inverse, inverse)));
            let last = word.len() - 1;
            word[last - p] ^= self.mul(value, self.exp[p]);
        }
        Some(errors)
    }
}

/// Item of the radio memory, 24 bits.
fn read_item(gram: &[u8], item: u32) -> anyhow::Result<usize> {
    let at = 3 * item as usize;
    let bytes = gram.get(at..at + 3).ok_or_else(|| anyhow::anyhow!("item {item:#x} outside the radio memory"))?;
    Ok(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], 0]) as usize)
}

fn add_to_item(gram: &mut [u8], item: u32, value: usize) -> anyhow::Result<()> {
    let sum = read_item(gram, item)? + value;
    let at = 3 * item as usize;
    gram[at..at + 3].copy_from_slice(&sum.to_le_bytes()[..3]);
    Ok(())
}

/// Soft bit `index` of the radio memory, as `fs2340_radio` stores it.
fn read_soft_bit(gram: &[u8], index: usize) -> i8 {
    let (byte, shift) = (index / 6 * 3 + 2 - index % 6 / 2, 4 * (1 - index % 2));
    gram.get(byte).map_or(0, |b| ((b >> shift) << 4) as i8 >> 4)
}

struct Corrector {
    corrector: [u32; 0x40],
    interrupt: [u32; 4],
    reed_solomon: Vec<u32>,
    triggers: Vec<u32>,
    segments: Vec<Segment>,
    start: bool,
    start_reed_solomon: bool,
    /// Pipelines at work: when they finish, and their number.
    running: Vec<(u64, u32)>,
    /// Finished pipelines not acknowledged yet; the first one interrupts.
    finished: VecDeque<u32>,
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Corrector {
    fn update_irq(&self) {
        self.irq.lock().unwrap().set_level(IRQ_LINE, !self.finished.is_empty() && self.interrupt[IRQ_ENABLE] & PIPELINE != 0);
    }

    fn show_finished(&mut self) {
        if let Some(pipeline) = self.finished.front() { self.triggers[FINISHED] = pipeline << 8; }
    }

    fn write_corrector(&mut self, register: usize, value: u32) {
        self.corrector[register] = value;
        match register {
            CONTROL => self.segments.clear(),
            REPEAT => {
                let [high, low] = [self.corrector[PUNCTURING], self.corrector[PUNCTURING + 1]];
                self.segments.push(Segment {
                    puncturing: high & 0xffff_ff00 | low >> 24,
                    steps: (self.corrector[STEPS] >> 8 & 0xf) as usize + 1,
                    repeat: (value >> 8) as usize,
                });
            }
            _ => {}
        }
    }

    fn write_interrupt(&mut self, register: usize, value: u32) {
        if register == IRQ_CLEAR {
            if value & PIPELINE != 0 {
                self.finished.pop_front();
                self.show_finished();
            }
        } else {
            self.interrupt[register] = value;
        }
        self.update_irq();
    }

    fn run(&mut self, memory: &mut Memory) -> anyhow::Result<()> {
        let value = |register: usize| (self.triggers[register] >> 8) as usize;
        let gram = memory.get_slice_mut(GRAM_BASE, GRAM_SIZE as usize)?;
        let mut streams = [0; STREAMS];
        for (i, stream) in streams.iter_mut().enumerate() {
            *stream = 6 * value(INPUT_BASE) + UNIT * read_item(gram, (value(INPUT_POINTERS) + i) as u32)?;
        }
        let count = value(INPUT_COUNT) * UNIT;
        let input: Vec<i8> = (0..count).map(|i| read_soft_bit(gram, streams[i % STREAMS] + i / STREAMS)).collect();
        let [a, b] = [self.corrector[GENERATORS], self.corrector[GENERATORS + 1]];
        let code = Code {
            generators: [a >> 20, a >> 8, b >> 20, b >> 8].map(|g| g as u8 & 0x7f),
            dispersal: (self.corrector[DISPERSAL] >> 16) as u16,
            dispersal_start: (self.corrector[DISPERSAL_START] >> 16) as u16,
        };
        let (bytes, corrected) = decode(code, &self.segments, input);
        let (size, address) = (read_item(gram, OUTPUT_COUNT)? & 0xffff, 3 * read_item(gram, OUTPUT_ADDRESS)?);
        if size != bytes.len() { log::warn!("FS2340 error corrector: {} bytes decoded, {size} expected", bytes.len()); }
        let size = size.min(bytes.len());
        gram.get_mut(address..address + size).ok_or_else(|| anyhow::anyhow!("output outside the radio memory"))?
            .copy_from_slice(&bytes[..size]);
        log::debug!("block of {count} soft bits, {size} bytes to {address:#x}, {corrected} corrected");
        self.corrector[CORRECTED] = (corrected.min(0xffff) as u32) << 16;
        self.running.push((memory.now_us + 8 * bytes.len() as u64 / SPEED, OUTPUT_PIPELINE));
        Ok(())
    }

    fn run_reed_solomon(&mut self, memory: &mut Memory) -> anyhow::Result<()> {
        let length = (self.reed_solomon[RS_LENGTH] >> 8) as usize;
        let parity = (self.reed_solomon[RS_PARITY] >> 24) as usize;
        anyhow::ensure!(length <= 255 && parity < length, "Reed-Solomon code ({length}, -{parity})");
        let code = ReedSolomon::new((self.reed_solomon[RS_FIELD] >> 8) as u8, parity);
        let gram = memory.get_slice_mut(GRAM_BASE, GRAM_SIZE as usize)?;
        let (words, address) = (read_item(gram, RS_WORDS)?, 3 * read_item(gram, RS_ADDRESS)?);
        let data = gram.get_mut(address..address + words * length).ok_or_else(|| anyhow::anyhow!("code words outside the radio memory"))?;
        let (mut corrected, mut failed) = (0, 0);
        for word in data.chunks_exact_mut(length) {
            match code.correct(word) {
                Some(symbols) => corrected += symbols,
                None => failed += 1,
            }
        }
        log::debug!("{words} code word(s) of {length} bytes at {address:#x}: {corrected} corrected, {failed} failed");
        add_to_item(gram, RS_CORRECTED, corrected)?;
        add_to_item(gram, RS_FAILED, failed)?;
        self.running.push((memory.now_us + (8 * words * length) as u64 / SPEED, RS_PIPELINE));
        Ok(())
    }

    fn poll(&mut self, memory: &mut Memory) {
        if std::mem::take(&mut self.start) {
            if let Err(e) = self.run(memory) { log::warn!("FS2340 error corrector: {e}"); }
        }
        if std::mem::take(&mut self.start_reed_solomon) {
            if let Err(e) = self.run_reed_solomon(memory) { log::warn!("FS2340 error corrector: {e}"); }
        }
        let now = memory.now_us;
        for (_, pipeline) in self.running.extract_if(.., |(due, _)| *due <= now) { self.finished.push_back(pipeline); }
        self.show_finished();
        self.update_irq();
        memory.next_corrector_us = self.running.iter().map(|r| r.0).min();
    }
}

/// Register window of one of the correctors, the pipelines or their interrupt.
pub(crate) struct Fs2340FecPort { base: u32, corrector: Arc<Mutex<Corrector>> }

impl Fs2340FecPort {
    pub(crate) fn all(irq: Arc<Mutex<SystemIrqController>>) -> [Arc<Mutex<dyn Peripheral>>; 4] {
        let corrector = Arc::new(Mutex::new(Corrector {
            corrector: [0; 0x40],
            interrupt: [0; 4],
            reed_solomon: vec![0; 0x800],
            triggers: vec![0; 0x400],
            segments: Vec::new(),
            start: false,
            start_reed_solomon: false,
            running: Vec::new(),
            finished: VecDeque::new(),
            irq,
        }));
        [CORRECTOR, REED_SOLOMON, PIPELINE_IRQ, TRIGGERS].map(|base| {
            Arc::new(Mutex::new(Self { base, corrector: corrector.clone() })) as Arc<Mutex<dyn Peripheral>>
        })
    }
}

impl Peripheral for Fs2340FecPort {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let corrector = self.corrector.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        Ok(match self.base {
            CORRECTOR => corrector.corrector[register],
            REED_SOLOMON => corrector.reed_solomon[register],
            PIPELINE_IRQ => corrector.interrupt[register],
            _ => corrector.triggers[register],
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let mut corrector = self.corrector.lock().unwrap();
        let register = (address - self.base) as usize / 4;
        match self.base {
            CORRECTOR => corrector.write_corrector(register, value),
            REED_SOLOMON => corrector.reed_solomon[register] = value,
            PIPELINE_IRQ => corrector.write_interrupt(register, value),
            _ => {
                corrector.triggers[register] = value;
                corrector.start |= register == INPUT_START;
                corrector.start_reed_solomon |= register == RS_START;
            }
        }
        Ok(())
    }

    fn is_bus_master(&self) -> bool { self.base == TRIGGERS }
    fn bus_poll(&mut self, memory: &mut Memory) { self.corrector.lock().unwrap().poll(memory); }

    fn name(&self) -> &str {
        match self.base {
            CORRECTOR => "fs2340-viterbi",
            REED_SOLOMON => "fs2340-reed-solomon",
            PIPELINE_IRQ => "fs2340-pipeline-irq",
            _ => "fs2340-pipeline-triggers",
        }
    }
    fn base_addr(&self) -> u32 { self.base }
    fn size(&self) -> u32 {
        match self.base { CORRECTOR => 0x100, REED_SOLOMON => 0x2000, PIPELINE_IRQ => 0x10, _ => 0x1000 }
    }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

/// The transmitter's side, for tests: scramble, add the tail, encode, puncture.
#[cfg(test)]
pub(crate) fn encode(code: Code, segments: &[Segment], data: &[u8]) -> Vec<bool> {
    let mut noise = code.dispersal_start & 0x1ff;
    let bits = data.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1 != 0)).map(|bit| {
        let n = (noise & code.dispersal >> 1).count_ones() % 2 == 1;
        noise = noise << 1 & 0x1ff | u16::from(n);
        bit ^ n
    }).collect::<Vec<_>>();
    let mut kept = segments.iter().flat_map(|s| (0..s.repeat * s.steps * 4).map(|i| s.puncturing >> (31 - i % (4 * s.steps)) & 1 != 0));
    let mut state = 0;
    let mut out = Vec::new();
    for bit in bits.into_iter().chain([false; 6]) {
        let register = usize::from(bit) << 6 | state;
        out.extend(outputs(code.generators, register).into_iter().filter(|_| kept.next().unwrap()));
        state = register >> 1;
    }
    assert_eq!(kept.next(), None);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::MemRegion;

    pub(super) const DAB: Code = Code { generators: [0x5b, 0x79, 0x65, 0x5b], dispersal: 0x221, dispersal_start: 0x3ff };

    fn port(ports: &[Arc<Mutex<dyn Peripheral>>; 4], address: u32, value: u32) {
        let port = ports.iter().find(|p| {
            let p = p.lock().unwrap();
            (p.base_addr()..p.base_addr() + p.size()).contains(&address)
        }).unwrap();
        port.lock().unwrap().write32(address, value).unwrap();
    }

    /// The register writes of the firmware for a FIC block, taken from a run.
    #[test]
    fn a_fic_block_decodes_through_the_registers_in_spite_of_errors() {
        let data: Vec<u8> = (0..96u32).map(|i| (i * 37 + 11) as u8).collect();
        let segments = [(0xeeee_eeee, 8, 84), (0xeeee_eeec, 8, 12), (0xcccc_cc00, 6, 1)]
            .map(|(puncturing, steps, repeat)| Segment { puncturing, steps, repeat });
        let sent = encode(DAB, &segments, &data);
        assert_eq!(sent.len(), 2304);

        let mut memory = Memory::new();
        memory.fs2340 = true;
        memory.add_region(MemRegion::ram(GRAM_BASE, GRAM_SIZE, "gram".into()));
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let ports = Fs2340FecPort::all(irq.clone());
        let item = |i: u32| 0x3500_0000 + 4 * i;
        // Every tenth channel bit is wrong, but uncertain.
        let gram = memory.get_slice_mut(GRAM_BASE, GRAM_SIZE as usize).unwrap();
        for (i, bit) in sent.iter().enumerate() {
            let strength = if i % 10 == 3 { -2 } else { 5 };
            let at = 6 * 0xc208 + 4 * 0x90 * (i % 16) + i / 16;
            crate::peripherals::fs2340_radio::write_soft_bit(gram, at, if *bit { -strength } else { strength });
        }
        for i in 0..16 { memory.write32(item(0x12bec + i), 0x90 * i).unwrap(); }
        memory.write32(item(OUTPUT_COUNT), 0x1_0060).unwrap();
        memory.write32(item(OUTPUT_ADDRESS), 0x12c08).unwrap();
        for (address, value) in [
            (0x0204_8004, 0x05b0_7900), (0x0204_8008, 0x0650_5b00), (0x0204_802c, 0x0221_0000), (0x0204_8030, 0x03ff_0000),
            (0x0205_5a04, 0x100), (0x0204_8000, 0xa_0000), (0x0207_f878, 0x7c600),
        ] { port(&ports, address, value); }
        for (low, steps, repeat) in [(0xee00_0000, 0x700, 0x5400), (0xec00_0000, 0x700, 0x400), (0xec00_0000, 0x700, 0x400), (0xec00_0000, 0x700, 0x400)] {
            for (address, value) in [(0x18, 0xeeee_ee00), (0x1c, low), (0x20, 0), (0x24, steps), (0x28, repeat)] { port(&ports, CORRECTOR + address, value); }
        }
        for (address, value) in [(0x18, 0xcccc_cc00), (0x1c, 0), (0x20, 0), (0x24, 0x1_0500), (0x28, 0x100)] { port(&ports, CORRECTOR + address, value); }
        for (address, value) in [(0x0207_f87c, 0x24000), (0x0207_f874, 0xc2_0800), (0x0207_f880, 0x12b_ec00), (0x0207_f86c, 0x7be00)] { port(&ports, address, value); }

        let line = || irq.lock().unwrap().is_asserted(IRQ_LINE);
        ports[3].lock().unwrap().bus_poll(&mut memory);
        assert!(!line());
        memory.now_us = memory.next_corrector_us.unwrap();
        ports[3].lock().unwrap().bus_poll(&mut memory);
        assert!(line());
        assert_eq!(ports[3].lock().unwrap().read32(0x0207_f400).unwrap(), 0x400);
        assert_eq!(memory.get_slice(GRAM_BASE + 3 * 0x12c08, 96).unwrap(), data);
        assert_eq!(ports[0].lock().unwrap().read32(0x0204_8044).unwrap() >> 16, 231);
        port(&ports, 0x0205_5a08, 0x100);
        assert!(!line());
    }

    fn parity(code: &ReedSolomon, data: &[u8]) -> Vec<u8> {
        // Generator, highest power first, without the leading 1.
        let mut generator = vec![1];
        for i in 0..code.parity {
            generator.push(0);
            for j in (1..generator.len()).rev() { generator[j] ^= code.mul(generator[j - 1], code.exp[i]); }
        }
        let mut rest = vec![0; code.parity];
        for &symbol in data {
            let factor = symbol ^ rest[0];
            rest.rotate_left(1);
            *rest.last_mut().unwrap() = 0;
            for (r, &g) in rest.iter_mut().zip(&generator[1..]) { *r ^= code.mul(factor, g); }
        }
        rest
    }

    #[test]
    fn reed_solomon_corrects_five_symbols_and_reports_six() {
        let code = ReedSolomon::new(0x1d, 10);
        let mut sent: Vec<u8> = (0..110u32).map(|i| (i * 73 + 5) as u8).collect();
        sent.extend(parity(&code, &sent));
        for errors in 0..=5usize {
            let mut word = sent.clone();
            // Includes the first and the last symbol.
            for e in 0..errors { word[(e * 119) % 120 + e / 2] ^= 0x31 + e as u8; }
            let wrong = word.iter().zip(&sent).filter(|(a, b)| a != b).count();
            assert_eq!(code.correct(&mut word), Some(wrong));
            assert_eq!(word, sent);
        }
        let mut word = sent.clone();
        for e in 0..6 { word[7 + 19 * e] ^= 0x80 >> e; }
        let received = word.clone();
        assert_eq!(code.correct(&mut word), None);
        assert_eq!(word, received);
    }

    /// Both pipelines finish at the same time: one interrupt after the other.
    #[test]
    fn finished_pipelines_queue_for_the_interrupt() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let ports = Fs2340FecPort::all(irq.clone());
        let mut memory = Memory::new();
        memory.fs2340 = true;
        memory.add_region(MemRegion::ram(GRAM_BASE, GRAM_SIZE, "gram".into()));
        let item = |i: u32| 0x3500_0000 + 4 * i;
        let code = ReedSolomon::new(0x1d, 10);
        let mut word: Vec<u8> = (0..110).collect();
        word.extend(parity(&code, &word));
        let sent = word.clone();
        (word[3], word[118]) = (0xff, !word[118]);
        memory.get_slice_mut(GRAM_BASE + 3 * 0x8243, 120).unwrap().copy_from_slice(&word);
        for (i, value) in [(RS_ADDRESS, 0x8243), (RS_WORDS, 1), (RS_CORRECTED, 0xff_ffff)] { memory.write32(item(i), value).unwrap(); }
        for (address, value) in [
            (0x0204_c000, 0x0700_1d00), (0x0204_c014, 0x7800), (0x0204_d804, 0x0a00_0000), (0x0205_5a04, 0x100),
            (0x0207_f848, 0x79800), (0x0207_f86c, 0x7be00),
        ] { port(&ports, address, value); }
        let finished = || ports[3].lock().unwrap().read32(0x0207_f400).unwrap() >> 8;
        let line = || irq.lock().unwrap().is_asserted(IRQ_LINE);
        ports[3].lock().unwrap().bus_poll(&mut memory);
        memory.now_us += 1000;
        ports[3].lock().unwrap().bus_poll(&mut memory);
        assert_eq!(memory.get_slice(GRAM_BASE + 3 * 0x8243, 120).unwrap(), sent);
        assert_eq!(memory.read32(item(RS_CORRECTED)).unwrap() & 0xff_ffff, 1);
        assert_eq!(memory.read32(item(RS_FAILED)).unwrap() & 0xff_ffff, 0);
        let first = finished();
        assert!(line());
        port(&ports, 0x0205_5a08, 0x100);
        assert!(line());
        assert_eq!([first, finished()].iter().sum::<u32>(), OUTPUT_PIPELINE + RS_PIPELINE);
        port(&ports, 0x0205_5a08, 0x100);
        assert!(!line());
    }
}
