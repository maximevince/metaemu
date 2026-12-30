//! Native replacement of the FS2340 modulation coprocessor's FM code.
//!
//! In FM the firmware (overlay 6) loads another program into the MCP. It turns
//! the samples of the tuned station into 48 kHz stereo sound, RDS bits and
//! measurements of the signal. This file does the signal processing of that
//! program; `fs2340_radio` exchanges the results with the firmware, which tunes,
//! searches stations, judges the signal and decodes RDS itself.
//!
//! The scale of the measurements is inferred from the limits the firmware
//! compares them with (docs/FS2340_HARDWARE.md, "FM").

use super::signals::{Complex, Service, SAMPLE_RATE};
use std::f32::consts::TAU;
use std::sync::OnceLock;

/// Time the firmware's sound buffers and records stand for.
pub(crate) const BLOCK_US: u64 = 10_000;
/// Samples of the signal, of the demodulated multiplex and of the sound in it.
pub(crate) const BLOCK: usize = 20_480;
const MULTIPLEX: usize = BLOCK / DECIMATION;
pub(crate) const SOUND: usize = 480;
/// Parts of a block that the frequency offset is measured over.
pub(crate) const PARTS: usize = 10;

const DECIMATION: usize = 8;
const MULTIPLEX_RATE: f32 = SAMPLE_RATE as f32 / DECIMATION as f32;
/// Largest deviation of a station, and the part of it that is the pilot tone.
const DEVIATION_HZ: f32 = 75_000.0;
pub(crate) const PILOT_HZ: f32 = 6_750.0;

/// The phase step between two samples is the mean frequency between them, which
/// weakens 38 kHz: sin(x) / x with x = pi * 38 / 256.
const DISCRIMINATOR_38K: f32 = 0.9642;

/// Stations are 100 kHz apart; a search goes through them in one direction. The
/// filter of the stick begins to cut 850 kHz from its centre.
pub(crate) const FM: Service = Service { near_hz: 800_000.0, band_hz: 87e6..=108.5e6, ahead_hz: 500_000.0 };

/// Low pass of `length` taps with its -6 dB point at `cutoff` (part of the
/// sampling rate), Hamming window, sum 1.
fn low_pass(length: usize, cutoff: f64) -> Vec<f32> {
    use std::f64::consts::PI;
    let middle = (length - 1) as f64 / 2.0;
    let taps: Vec<f64> = (0..length).map(|i| {
        let x = i as f64 - middle;
        let sinc = if x == 0.0 { 2.0 * cutoff } else { (2.0 * PI * cutoff * x).sin() / (PI * x) };
        sinc * (0.54 + 0.46 * (PI * x / (middle + 0.5)).cos())
    }).collect();
    let sum: f64 = taps.iter().sum();
    taps.iter().map(|t| (t / sum) as f32).collect()
}

/// Written so that the compiler can use vector instructions.
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let mut sums = [0.0f32; 16];
    let (a16, b16) = (a.chunks_exact(16), b.chunks_exact(16));
    let rest: f32 = a16.remainder().iter().zip(b16.remainder()).map(|(a, b)| a * b).sum();
    for (a, b) in a16.zip(b16) {
        for (s, (a, b)) in sums.iter_mut().zip(a.iter().zip(b)) { *s += a * b; }
    }
    sums.iter().sum::<f32>() + rest
}

/// The last samples of a stream in front of the new ones.
#[derive(Default)]
struct Delay { data: Vec<f32> }

impl Delay {
    /// Append a block; at most `taps - 1` older samples stay in front of it.
    fn push(&mut self, taps: usize, block: impl Iterator<Item = f32>) {
        let old = self.data.len().saturating_sub(taps - 1);
        self.data.drain(..old);
        if self.data.len() < taps - 1 { self.data.splice(..0, std::iter::repeat_n(0.0, taps - 1 - self.data.len())); }
        self.data.extend(block);
    }
    /// Filter output for sample `i` of the last block.
    fn filter(&self, taps: &[f32], i: usize) -> f32 { dot(taps, &self.data[i..i + taps.len()]) }
}

/// What one block of the signal gave.
pub(crate) struct Heard {
    /// Left and right, 1.0 = largest deviation.
    pub(crate) sound: Vec<(f32, f32)>,
    /// RDS bits after differential decoding.
    pub(crate) rds: Vec<bool>,
    /// Mean frequency above the tuned one, for each part of the block.
    pub(crate) offset_hz: [f32; PARTS],
    /// Deviation by the pilot tone; near 0 for a mono station.
    pub(crate) pilot_hz: f32,
    /// Variation of the power: near 0 for a clean carrier, which has a constant
    /// envelope, and 1 for noise.
    pub(crate) flutter: f32,
    /// Power of everything received and of the carrier without the noise around
    /// it, 1.0 = full scale.
    pub(crate) power: (f32, f32),
}

#[derive(Default)]
pub(crate) struct Demodulator {
    channel: [Delay; 2],
    previous: Complex,
    /// Pilot tone: phase in turns, deviation from 19 kHz, amplitude in Hz.
    phase: f32,
    drift_hz: f32,
    pilot_hz: f32,
    /// Pilot periods, modulo 16: one RDS bit.
    periods: u32,
    mean_hz: f32,
    mono: Delay,
    side: Delay,
    /// Of the de-emphasis: last input and output of both channels.
    deemphasis: [(f32, f32); 2],
    blend: f32,
    rds: Rds,
}

impl Demodulator {
    /// Demodulate a block of [`BLOCK`] samples. `stereo`: the firmware wants it.
    pub(crate) fn block(&mut self, samples: &[Complex], stereo: bool) -> Heard {
        const CHANNEL_TAPS: usize = 128;
        const SOUND_TAPS: usize = 240;
        static CHANNEL: OnceLock<Vec<f32>> = OnceLock::new();
        static RESAMPLER: OnceLock<[Vec<f32>; 3]> = OnceLock::new();
        let channel = CHANNEL.get_or_init(|| low_pass(CHANNEL_TAPS, 120e3 / SAMPLE_RATE));
        // 256 to 48 kHz is 3 / 16: three filters, a third of a sample apart.
        let resampler = RESAMPLER.get_or_init(|| {
            let fine = low_pass(3 * SOUND_TAPS, 16.2e3 / (3.0 * f64::from(MULTIPLEX_RATE)));
            [2, 1, 0].map(|part| fine.iter().skip(part).step_by(3).map(|t| 3.0 * t).collect())
        });

        self.channel[0].push(CHANNEL_TAPS, samples.iter().map(|s| s.re));
        self.channel[1].push(CHANNEL_TAPS, samples.iter().map(|s| s.im));
        let mut powers = (0.0f64, 0.0f64);
        let mut offset_hz = [0.0; PARTS];
        let (mut mono, mut side) = (Vec::with_capacity(MULTIPLEX), Vec::with_capacity(MULTIPLEX));
        for i in 0..MULTIPLEX {
            let [re, im] = [0, 1].map(|c| self.channel[c].filter(channel, i * DECIMATION));
            let z = Complex { re, im };
            let turn = z * self.previous.conj();
            self.previous = z;
            let power = f64::from(z.power());
            powers = (powers.0 + power, powers.1 + power * power);
            let hz = turn.im.atan2(turn.re) / TAU * MULTIPLEX_RATE;
            offset_hz[i * PARTS / MULTIPLEX] += hz / (MULTIPLEX / PARTS) as f32;
            self.mean_hz += (hz - self.mean_hz) / (0.05 * MULTIPLEX_RATE);
            let hz = hz - self.mean_hz;

            // Phase-locked loop on the pilot, about 20 Hz wide.
            let (sin, cos) = (self.phase * TAU).sin_cos();
            let error = (hz * cos / PILOT_HZ).clamp(-4.0, 4.0);
            self.drift_hz = (self.drift_hz + 3.1e-3 * error).clamp(-20.0, 20.0);
            self.pilot_hz += (2.0 * hz * sin - self.pilot_hz) / (0.03 * MULTIPLEX_RATE);
            let (sin2, cos2) = (2.0 * sin * cos, 1.0 - 2.0 * sin * sin);
            let third = Complex { re: cos2 * cos - sin2 * sin, im: -(sin2 * cos + cos2 * sin) };
            self.rds.push(third, hz, self.periods, i);
            mono.push(hz);
            side.push(2.0 / DISCRIMINATOR_38K * hz * sin2);
            self.phase += (19_000.0 + self.drift_hz) / MULTIPLEX_RATE + 1.6e-4 * error;
            if self.phase >= 1.0 {
                self.phase -= 1.0;
                self.periods = (self.periods + 1) % 16;
            }
        }
        self.mono.push(SOUND_TAPS, mono.into_iter());
        self.side.push(SOUND_TAPS, side.into_iter());

        let target = if stereo && self.pilot_hz > PILOT_HZ / 3.0 { 1.0 } else { 0.0 };
        let sound = (0..SOUND).map(|n| {
            let (at, part) = (n * 16 / 3, n * 16 % 3);
            let [mono, side] = [&self.mono, &self.side].map(|d| d.filter(&resampler[part], at) / DEVIATION_HZ);
            self.blend += (target - self.blend) * 0.001;
            let side = side * self.blend;
            // 50 microseconds, as in Europe (bilinear transform).
            let mut channels = [mono + side, mono - side];
            for (value, (input, output)) in channels.iter_mut().zip(&mut self.deemphasis) {
                const K: f32 = 2.0 * 50e-6 * 48_000.0;
                *output = (*value + *input + (K - 1.0) * *output) / (K + 1.0);
                *input = *value;
                *value = *output;
            }
            (channels[0], channels[1])
        }).collect();

        let count = MULTIPLEX as f64;
        let mean = powers.0 / count;
        let flutter = if mean > 0.0 { (powers.1 / count / (mean * mean) - 1.0) as f32 } else { 1.0 };
        const FULL: f32 = 127.5 * 127.5;
        let all = samples.iter().map(|s| f64::from(s.power())).sum::<f64>() / samples.len().max(1) as f64;
        Heard { sound, rds: self.rds.take(), offset_hz, pilot_hz: self.pilot_hz, flutter: flutter.clamp(0.0, 1.0), power: (all as f32 / FULL, mean as f32 / FULL * (1.0 - flutter).clamp(0.0, 1.0).sqrt()) }
    }
}

/// RDS: two-phase coded bits on the third harmonic of the pilot, 16 pilot
/// periods each (EN 50067). The carrier phase does not matter, because the bits
/// are the differences between neighbours.
#[derive(Default)]
struct Rds {
    base: [Delay; 2],
    pending: [Vec<f32>; 2],
    /// Eighth of a bit now being summed, and the last eight sums.
    chip: usize,
    sum: Complex,
    chips: [Complex; 8],
    /// Mean energy for each of the eight possible starts of a bit.
    energy: [f32; 8],
    start: usize,
    last: Complex,
    bits: Vec<bool>,
    ready: Vec<u32>,
}

impl Rds {
    const TAPS: usize = 192;

    fn push(&mut self, carrier: Complex, hz: f32, period: u32, index: usize) {
        self.pending[0].push(hz * carrier.re);
        self.pending[1].push(hz * carrier.im);
        if index % 8 == 7 { self.ready.push(period); }
    }

    fn take(&mut self) -> Vec<bool> {
        static TAPS: OnceLock<Vec<f32>> = OnceLock::new();
        let taps = TAPS.get_or_init(|| low_pass(Self::TAPS, 3.0e3 / f64::from(MULTIPLEX_RATE)));
        for (delay, pending) in self.base.iter_mut().zip(&mut self.pending) { delay.push(Self::TAPS, pending.drain(..)); }
        for (n, period) in std::mem::take(&mut self.ready).into_iter().enumerate() {
            let chip = period as usize / 2;
            if chip != self.chip { self.next_chip(chip); }
            let [re, im] = [0, 1].map(|c| self.base[c].filter(taps, 8 * n + 7));
            self.sum = self.sum + Complex { re, im };
        }
        std::mem::take(&mut self.bits)
    }

    fn next_chip(&mut self, next: usize) {
        self.chips.rotate_left(1);
        self.chips[7] = std::mem::take(&mut self.sum);
        let symbol = self.chips[..4].iter().copied().sum::<Complex>() - self.chips[4..].iter().copied().sum::<Complex>();
        let phase = self.chip;
        self.chip = next;
        self.energy[phase] += (symbol.power() - self.energy[phase]) / 64.0;
        if phase == self.start {
            self.bits.push((symbol * self.last.conj()).re < 0.0);
            self.last = symbol;
            let best = (0..8).max_by(|&a, &b| self.energy[a].total_cmp(&self.energy[b])).unwrap();
            if self.energy[best] > 1.3 * self.energy[self.start] { self.start = best; }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    /// RDS bits of the test station.
    fn sent(n: usize) -> bool { (n * n + n / 3) % 7 < 3 }

    /// A station `offset` Hz beside the tuned frequency: 1 kHz left, 3 kHz
    /// right, pilot tone and RDS, with noise from nothing to 1.
    fn station(blocks: usize, offset: f64, noise: f32) -> Vec<Complex> {
        let (mut phase, mut coded, mut bit, mut seed) = (0.0f64, false, usize::MAX, 1u32);
        (0..blocks * BLOCK).map(|n| {
            let t = n as f64 / SAMPLE_RATE;
            let (left, right) = ((TAU * 1000.0 * t).sin(), (TAU * 3000.0 * t).sin());
            let pilot = TAU * 19_000.0 * t;
            let position = t * 19_000.0 / 16.0;
            if position as usize != bit { bit = position as usize; coded ^= sent(bit); }
            // A bit is a sine wave, one way round or the other.
            let symbol = (TAU * position.fract()).sin() * if coded { 1.0 } else { -1.0 };
            let hz = 30_000.0 * (left + right) / 2.0 + 30_000.0 * (left - right) / 2.0 * (2.0 * pilot).sin()
                + 6_750.0 * pilot.sin() + 3_000.0 * symbol * (3.0 * pilot).sin() + offset;
            phase = (phase + hz / SAMPLE_RATE).fract();
            let mut random = || { seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (seed >> 8) as f32 / 8_388_608.0 - 1.0 };
            let clean = Complex::turn(phase);
            Complex { re: (clean.re * (1.0 - noise) + random() * noise) * 60.0, im: (clean.im * (1.0 - noise) + random() * noise) * 60.0 }
        }).collect()
    }

    fn receive(signal: &[Complex], stereo: bool) -> Vec<Heard> {
        let mut demodulator = Demodulator::default();
        signal.chunks_exact(BLOCK).map(|b| demodulator.block(b, stereo)).collect()
    }

    /// Amplitude of a tone in the last 100 ms of one side.
    fn tone(heard: &[Heard], hz: f64, side: fn(&(f32, f32)) -> f32) -> f64 {
        let sound: Vec<f64> = heard[heard.len() - 10..].iter().flat_map(|h| h.sound.iter().map(side)).map(f64::from).collect();
        let (re, im) = sound.iter().enumerate().fold((0.0, 0.0), |(re, im), (n, x)| {
            let (sin, cos) = (TAU * hz * n as f64 / 48_000.0).sin_cos();
            (re + x * cos, im + x * sin)
        });
        2.0 * re.hypot(im) / sound.len() as f64
    }

    #[test]
    fn stereo_station() {
        let heard = receive(&station(60, 0.0, 0.0), true);
        // 30 of 75 kHz, less 0.4 and 2.8 dB by the de-emphasis.
        assert!((tone(&heard, 1000.0, |s| s.0) - 0.4 * 0.954).abs() < 0.01);
        assert!((tone(&heard, 3000.0, |s| s.1) - 0.4 * 0.728).abs() < 0.01);
        assert!(tone(&heard, 1000.0, |s| s.1) < 0.005);
        assert!(tone(&heard, 3000.0, |s| s.0) < 0.005);
        let last = heard.last().unwrap();
        assert!((last.pilot_hz - PILOT_HZ).abs() < 200.0, "{}", last.pilot_hz);
        assert!(last.flutter < 0.05, "{}", last.flutter);
        let full = 60.0 * 60.0 / (127.5 * 127.5);
        assert!((last.power.1 / full - 1.0).abs() < 0.05);
    }

    #[test]
    fn mono_if_the_firmware_wants_it() {
        let heard = receive(&station(40, 0.0, 0.0), false);
        assert!((tone(&heard, 1000.0, |s| s.0) - tone(&heard, 1000.0, |s| s.1)).abs() < 1e-6);
        assert!((tone(&heard, 1000.0, |s| s.0) - 0.2 * 0.954).abs() < 0.01);
    }

    #[test]
    fn rds_bits() {
        let bits: Vec<bool> = receive(&station(60, 0.0, 0.0), true).into_iter().flat_map(|h| h.rds).collect();
        assert!((700..=720).contains(&bits.len()), "{}", bits.len());
        let tail = &bits[200..];
        assert!((190..210).any(|shift| tail.iter().enumerate().all(|(i, &b)| b == sent(i + shift))));
    }

    #[test]
    fn frequency_offset() {
        let heard = receive(&station(30, 25_000.0, 0.0), true);
        let mean = heard[20..].iter().flat_map(|h| h.offset_hz).sum::<f32>() / (10 * PARTS) as f32;
        assert!((mean - 25_000.0).abs() < 1000.0, "{mean}");
    }

    #[test]
    fn noise_is_not_a_station() {
        let heard = receive(&station(30, 0.0, 1.0), true);
        for h in &heard[5..] {
            assert!(h.flutter > 0.7, "{}", h.flutter);
            assert!(h.pilot_hz.abs() < PILOT_HZ, "{}", h.pilot_hz);
        }
    }
}
