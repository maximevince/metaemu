//! Native replacement of the FS2340 modulation coprocessor's DAB code.
//!
//! The firmware loads a program into the MCP that turns the 2.048 MHz samples
//! of the signal conditioning processor into soft bits (transmission mode I of
//! EN 300 401). The instruction set of the MCP is not documented, so this file
//! does the work of that program, and nothing else: synchronisation, FFT,
//! differential demodulation, frequency deinterleaving, sorting the soft bits
//! into the buffers the firmware prepared, and the events. Error correction is
//! hardware (`fs2340_fec`); everything after it is firmware.
//!
//! The samples come from recordings, one per channel, or live from an RTL-SDR
//! stick (`sdr`), instead of the tuner, mixer and resampler. What the firmware
//! writes to those still counts: the signal is shifted by the difference between its centre and the tuned
//! frequency and read at the rate of the resampler. So the firmware's own
//! frequency, timing and rate control loops close over this file.
//!
//! Inferred, not known: the scale of the null symbol correlation and of the
//! spectrum value, who aligns the symbol grid within a symbol (`align`), and
//! the format of the soft bits (`write_soft_bit`).

use super::sdr::Sdr;
use anyhow::{bail, Context, Result};
use std::f64::consts::TAU;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

pub(crate) const SAMPLE_RATE: f64 = 2_048_000.0;

/// Useful part of a symbol, and the FFT size.
const USEFUL: usize = 2048;
const GUARD: usize = 504;
const SYMBOL: usize = USEFUL + GUARD;
const NULL_SYMBOL: usize = 2656;
/// Null symbol, phase reference, 3 FIC and 72 MSC symbols.
const SYMBOLS: usize = 77;
const FRAME: usize = NULL_SYMBOL + (SYMBOLS - 1) * SYMBOL;
const CARRIERS: usize = 1536;
pub(crate) const SOFT_BITS: usize = 2 * CARRIERS;
/// The FFT window begins this many samples inside the guard interval.
const MARGIN: usize = 126;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub(crate) struct Complex { pub(crate) re: f32, pub(crate) im: f32 }

impl Complex {
    fn turn(turns: f64) -> Self {
        let (im, re) = (turns * TAU).sin_cos();
        Self { re: re as f32, im: im as f32 }
    }
    fn conj(self) -> Self { Self { re: self.re, im: -self.im } }
    fn power(self) -> f32 { self.re * self.re + self.im * self.im }
    /// Phase in turns, -0.5 to 0.5.
    fn turns(self) -> f64 { f64::from(self.im).atan2(f64::from(self.re)) / TAU }
}
impl std::ops::Mul for Complex {
    type Output = Self;
    fn mul(self, o: Self) -> Self { Self { re: self.re * o.re - self.im * o.im, im: self.re * o.im + self.im * o.re } }
}
impl std::ops::Add for Complex {
    type Output = Self;
    fn add(self, o: Self) -> Self { Self { re: self.re + o.re, im: self.im + o.im } }
}
impl std::ops::Sub for Complex {
    type Output = Self;
    fn sub(self, o: Self) -> Self { Self { re: self.re - o.re, im: self.im - o.im } }
}
impl std::iter::Sum for Complex {
    fn sum<I: Iterator<Item = Self>>(items: I) -> Self { items.fold(Self::default(), |a, b| a + b) }
}

/// Fourier transform in place, exp(-j 2 pi k n / N) (radix 2).
pub(crate) fn fft(data: &mut [Complex; USEFUL]) {
    static TWIDDLES: std::sync::OnceLock<Vec<Complex>> = std::sync::OnceLock::new();
    let twiddles = TWIDDLES.get_or_init(|| (0..USEFUL / 2).map(|k| Complex::turn(-(k as f64) / USEFUL as f64)).collect());
    for i in 0..USEFUL {
        let j = i.reverse_bits() >> (usize::BITS - USEFUL.trailing_zeros());
        if i < j { data.swap(i, j); }
    }
    let mut half = 1;
    while half < USEFUL {
        for block in data.chunks_exact_mut(2 * half) {
            let (low, high) = block.split_at_mut(half);
            for (k, (a, b)) in low.iter_mut().zip(high).enumerate() {
                let t = *b * twiddles[k * (USEFUL / 2 / half)];
                (*a, *b) = (*a + t, *a - t);
            }
        }
        half *= 2;
    }
}

/// FFT bin of carrier `k`.
pub(crate) fn bin(k: i32) -> usize { k.rem_euclid(USEFUL as i32) as usize }

/// Carriers in the order of the QPSK symbols (EN 300 401, 14.6).
pub(crate) fn interleaver() -> &'static [i32] {
    static CARRIER: std::sync::OnceLock<Vec<i32>> = std::sync::OnceLock::new();
    CARRIER.get_or_init(|| {
        let mut position = 0;
        (0..USEFUL).filter_map(|_| {
            let k = position - 1024;
            position = (13 * position + 511) % USEFUL as i32;
            (k != 0 && k.abs() <= CARRIERS as i32 / 2).then_some(k)
        }).collect()
    })
}

/// Phase reference symbol: quarter turns of each carrier (EN 300 401, 14.3.2).
pub(crate) fn phase_reference() -> &'static [(i32, u8)] {
    // The table of the standard has 32 columns; the second half repeats the first.
    const H: [&[u8; 16]; 4] = [b"0200001120002211", b"0323013021232330", b"0002021322022013", b"0121033223212132"];
    // (i, n) of each block of 32 carriers, from -768 on without carrier 0.
    const BLOCKS: [(u8, u8); 48] = [
        (0, 1), (1, 2), (2, 0), (3, 1), (0, 3), (1, 2), (2, 2), (3, 3), (0, 2), (1, 1), (2, 2), (3, 3),
        (0, 1), (1, 2), (2, 3), (3, 3), (0, 2), (1, 2), (2, 2), (3, 1), (0, 1), (1, 3), (2, 1), (3, 2),
        (0, 3), (3, 1), (2, 1), (1, 1), (0, 2), (3, 2), (2, 1), (1, 0), (0, 2), (3, 2), (2, 3), (1, 3),
        (0, 0), (3, 2), (2, 1), (1, 3), (0, 3), (3, 3), (2, 3), (1, 0), (0, 3), (3, 0), (2, 1), (1, 1),
    ];
    static PHASES: std::sync::OnceLock<Vec<(i32, u8)>> = std::sync::OnceLock::new();
    PHASES.get_or_init(|| {
        BLOCKS.iter().enumerate().flat_map(|(block, &(i, n))| {
            let first = -768 + 32 * block as i32 + i32::from(block >= 24);
            (0..32).map(move |j| (first + j as i32, (H[usize::from(i)][j % 16] - b'0' + n) % 4))
        }).collect()
    })
}

fn quarter(value: Complex, turns: u8) -> Complex {
    match turns {
        0 => value,
        1 => Complex { re: -value.im, im: value.re },
        2 => Complex { re: -value.re, im: -value.im },
        _ => Complex { re: value.im, im: -value.re },
    }
}

/// One recording: unsigned 8-bit I and Q pairs at 2.048 Msps, as from rtl_sdr.
/// It repeats without end.
pub(crate) struct Recording { centre_hz: f64, file: File, samples: u64 }

impl Recording {
    /// `[FREQ_KHZ=]FILE`. Without a frequency the name must hold one, as in
    /// `12A-223936kHz-2048k.cu8`.
    pub(crate) fn open(spec: &str) -> Result<Self> {
        let (khz, path) = match spec.split_once('=') {
            Some((khz, path)) if khz.parse::<u32>().is_ok() => (khz.parse::<u32>().ok(), PathBuf::from(path)),
            _ => (khz_in_name(Path::new(spec)), PathBuf::from(spec)),
        };
        let khz = khz.with_context(|| format!("no channel frequency for {}: use FREQ_KHZ=FILE", path.display()))?;
        let file = File::open(&path).with_context(|| format!("DAB recording {}", path.display()))?;
        let samples = file.metadata()?.len() / 2;
        if samples < 2 * FRAME as u64 { bail!("DAB recording {} is shorter than two frames", path.display()); }
        Ok(Self { centre_hz: f64::from(khz) * 1000.0, file, samples })
    }

    /// `count` samples from position `first` on.
    fn read(&mut self, first: i64, count: usize) -> Vec<Complex> {
        let mut bytes = vec![0; 2 * count];
        let mut done = 0;
        while done < count {
            let at = (first + done as i64).rem_euclid(self.samples as i64) as u64;
            let part = (count - done).min((self.samples - at) as usize);
            let target = &mut bytes[2 * done..2 * (done + part)];
            if let Err(e) = self.file.seek(SeekFrom::Start(2 * at)).and_then(|_| self.file.read_exact(target)) {
                log::warn!("DAB recording: {e}");
                target.fill(128);
            }
            done += part;
        }
        bytes.chunks_exact(2).map(|s| Complex { re: f32::from(s[0]) - 127.5, im: f32::from(s[1]) - 127.5 }).collect()
    }
}

fn khz_in_name(path: &Path) -> Option<u32> {
    let name = path.file_name()?.to_str()?;
    let digits = &name[..name.find("kHz")?];
    digits[digits.rfind(|c: char| !c.is_ascii_digit()).map_or(0, |i| i + 1)..].parse().ok()
}

/// What the firmware has set in the tuner and the signal conditioner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Tuning {
    pub(crate) hz: f64,
    /// Samples of the recording per output sample of the resampler.
    pub(crate) step: f64,
}

/// One OFDM symbol after the FFT.
pub(crate) struct Symbol {
    /// 0: null symbol, 1: phase reference, 2-4: FIC, 5-76: MSC.
    pub(crate) index: usize,
    /// Soft bits in transmission order, positive for 0. FIC and MSC only.
    pub(crate) soft: Option<Box<[i8; SOFT_BITS]>>,
}

/// Where the samples of the tuned channel come from.
#[derive(Clone, Copy, PartialEq)]
enum Source { Recording(usize), Live }

/// Channels are at most this far from the frequency tuned to; neighbours are
/// 1.7 MHz apart.
const NEAR_HZ: f64 = 600_000.0;
/// Band III, with room for the offset of the tuner.
const BAND_HZ: std::ops::RangeInclusive<f64> = 174e6..=240e6;

/// The receiver: a window that moves over the signal of the tuned channel.
#[derive(Default)]
pub(crate) struct Receiver {
    recordings: Vec<Recording>,
    live: Option<Sdr>,
    current: Option<Source>,
    /// Start of the next FFT window in the signal, and its symbol.
    window: f64,
    index: usize,
    /// Phase of the frequency shift at `window`, in turns.
    phase: f64,
    previous: Option<Box<[Complex; USEFUL]>>,
    guard_sum: Complex,
    late: i32,
}

impl Receiver {
    pub(crate) fn add(&mut self, recording: Recording) { self.recordings.push(recording); }

    /// Receive live what no recording holds.
    pub(crate) fn set_live(&mut self, sdr: Sdr) { self.live = Some(sdr); }

    /// Take the signals of the receiver before a reset.
    pub(crate) fn keep_signals(&mut self, old: &mut Self) {
        self.recordings = std::mem::take(&mut old.recordings);
        self.live = old.live.take();
    }

    /// Follow the tuner. False if there is no signal of the tuned channel. The
    /// stick moves to another channel only if `retune`: between two commands
    /// the firmware may have written half of the tuner registers.
    pub(crate) fn tune(&mut self, tuning: Tuning, retune: bool) -> bool {
        let near = |hz: f64| (hz - tuning.hz).abs() < NEAR_HZ;
        let near = self.recordings.iter().position(|r| near(r.centre_hz)).map(Source::Recording).or_else(|| {
            let sdr = self.live.as_mut().filter(|sdr| BAND_HZ.contains(&tuning.hz) && !sdr.ended())?;
            if !near(sdr.centre_hz()) {
                if !retune { return None; }
                sdr.set_frequency(tuning.hz);
            }
            Some(Source::Live)
        });
        if near != self.current { self.previous = None; }
        self.current = near;
        near.is_some()
    }

    /// A search begins at `now_us`; nothing earlier will be asked for.
    pub(crate) fn begin(&mut self, now_us: u64) {
        if let (Some(Source::Live), Some(sdr)) = (self.current, &mut self.live) { sdr.anchor(Self::position(now_us) as i64); }
    }

    fn position(now_us: u64) -> f64 { now_us as f64 * (SAMPLE_RATE / 1e6) }

    /// Turns of the frequency shift per sample.
    fn shift(&self, tuning: Tuning) -> f64 {
        let centre = match self.current {
            Some(Source::Recording(r)) => self.recordings[r].centre_hz,
            Some(Source::Live) => self.live.as_ref().map_or(tuning.hz, Sdr::centre_hz),
            None => return 0.0,
        };
        (centre - tuning.hz) / SAMPLE_RATE
    }

    /// `count` samples from `first` on, shifted to the tuned frequency with
    /// `phase` turns at position `origin`.
    fn samples(&mut self, first: i64, count: usize, tuning: Tuning, origin: f64, phase: f64) -> Vec<Complex> {
        let shift = self.shift(tuning);
        let mut samples = match (self.current, &mut self.live) {
            (Some(Source::Recording(r)), _) => self.recordings[r].read(first, count),
            (Some(Source::Live), Some(sdr)) => sdr.read(first, count, FRAME),
            _ => return vec![Complex::default(); count],
        };
        // The oscillator steps by rotation and is set anew every 256 samples.
        let step = Complex::turn(shift);
        for (block, samples) in samples.chunks_mut(256).enumerate() {
            let mut oscillator = Complex::turn((phase + shift * (first as f64 + 256.0 * block as f64 - origin)).fract());
            for sample in samples {
                *sample = *sample * oscillator;
                oscillator = oscillator * step;
            }
        }
        samples
    }

    /// Guard interval correlation of the frame before `now_us` for a symbol of
    /// `useful` + `guard` samples: 0 to 1.
    pub(crate) fn guard_correlation(&mut self, now_us: u64, useful: usize, guard: usize, tuning: Tuning) -> f64 {
        let first = Self::position(now_us) as i64 - (FRAME + useful) as i64;
        let x = self.samples(first, FRAME + useful, tuning, first as f64, 0.0);
        fold(&x, useful, guard).1
    }

    /// Largest share of one FFT bin in the received power, and its carrier.
    pub(crate) fn strongest_bin(&mut self, now_us: u64, tuning: Tuning) -> (f64, i32) {
        const BLOCKS: usize = 16;
        let first = Self::position(now_us) as i64 - (BLOCKS * USEFUL) as i64;
        let x = self.samples(first, BLOCKS * USEFUL, tuning, first as f64, 0.0);
        let mut power = vec![0.0; USEFUL];
        for block in x.chunks_exact(USEFUL) {
            let mut z: [Complex; USEFUL] = block.try_into().unwrap();
            fft(&mut z);
            for (p, z) in power.iter_mut().zip(z) { *p += f64::from(z.power()); }
        }
        let (at, peak) = power.iter().copied().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        let carrier = if at < USEFUL / 2 { at as i32 } else { at as i32 - USEFUL as i32 };
        (peak / power.iter().sum::<f64>().max(1.0), carrier)
    }

    /// Start counting symbols at `now_us`, at any point of the frame.
    pub(crate) fn start_grid(&mut self, now_us: u64) {
        (self.window, self.index, self.previous) = (Self::position(now_us), 0, None);
    }

    /// Find the frame in the signal before `now_us`. The firmware moves its
    /// symbol counter by `steps * SYMBOL` plus a constant given by `constant`;
    /// the coprocessor has to report the steps, and moves the counter itself
    /// by what remains, less than a symbol.
    pub(crate) fn align(&mut self, now_us: u64, tuning: Tuning, constant: impl Fn(usize) -> usize) -> usize {
        let count = FRAME + NULL_SYMBOL + 2 * SYMBOL;
        let first = Self::position(now_us) as i64 - count as i64;
        let x = self.samples(first, count, tuning, first as f64, 0.0);
        let energy: Vec<f64> = std::iter::once(0.0).chain(x.iter().scan(0.0, |sum, x| { *sum += f64::from(x.power()); Some(*sum) })).collect();
        let null = (0..FRAME).min_by(|&a, &b| {
            (energy[a + NULL_SYMBOL] - energy[a]).total_cmp(&(energy[b + NULL_SYMBOL] - energy[b]))
        }).unwrap();
        // The energy is flat around the null symbol; the phase reference after
        // it gives the start exactly.
        let useful = first + (null + NULL_SYMBOL + GUARD) as i64;
        let origin = useful - MARGIN as i64;
        let late = self.reference_delay(origin, tuning);
        let wanted = (origin + i64::from(late)) as f64 - SYMBOL as f64 * tuning.step;
        let frame_start = self.window - (self.index * SYMBOL) as f64 * tuning.step;
        let distance = ((wanted - frame_start) / tuning.step).rem_euclid(FRAME as f64);
        let mut steps = ((distance - constant(0) as f64) / SYMBOL as f64).round() as i64;
        if steps < 0 { steps += SYMBOLS as i64 - 1; }
        let steps = steps as usize;
        let remains = (distance - (steps * SYMBOL + constant(steps)) as f64 + FRAME as f64 / 2.0).rem_euclid(FRAME as f64) - FRAME as f64 / 2.0;
        self.window += remains * tuning.step;
        steps
    }

    /// Delay of the phase reference against a window at `origin`, less the margin.
    fn reference_delay(&mut self, origin: i64, tuning: Tuning) -> i32 {
        // The null symbol estimate can be off by hundreds of samples, and the
        // carrier frequency by many carriers: try the shifts that matter.
        let (offset, _) = self.carrier_offset_at(origin, tuning);
        let shifted = Tuning { hz: tuning.hz + offset * 1000.0, ..tuning };
        let x = self.samples(origin, USEFUL, shifted, origin as f64, 0.0);
        delay(&spectrum(&x, 0.0)) - MARGIN as i32
    }

    /// Offset of the signal from the tuned frequency in carriers, from the
    /// phase reference with its FFT window at `origin`, and how well it fits: 0 to 1.
    fn carrier_offset_at(&mut self, origin: i64, tuning: Tuning) -> (f64, f32) {
        // The reference resembles itself 128 carriers on.
        const RANGE: i32 = 100;
        let lead = GUARD - MARGIN;
        let x = self.samples(origin - lead as i64, lead + USEFUL, tuning, origin as f64, 0.0);
        let fraction = (0..lead).map(|n| x[n + USEFUL] * x[n].conj()).sum::<Complex>().turns();
        let fine = Tuning { hz: tuning.hz + fraction * 1000.0, ..tuning };
        let z = spectrum(&self.samples(origin, USEFUL, fine, origin as f64, 0.0), 0.0);
        // Neighbouring carriers against each other: a delay only turns the sum.
        let steps: Vec<(i32, u8)> = phase_reference().windows(2).filter(|w| w[1].0 == w[0].0 + 1)
            .map(|w| (w[0].0, (4 + w[1].1 - w[0].1) % 4)).collect();
        let fit = |offset: i32| {
            steps.iter().map(|&(k, turns)| {
                quarter(z[bin(k + 1 + offset)] * z[bin(k + offset)].conj(), (4 - turns) % 4)
            }).sum::<Complex>().power()
        };
        let (best, fit) = (-RANGE..=RANGE).map(|o| (o, fit(o))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        let energy = steps.iter().map(|&(k, _)| z[bin(k + best)].power()).sum::<f32>();
        (f64::from(best) + fraction, fit.sqrt() / energy.max(f32::MIN_POSITIVE))
    }

    /// The last window was the phase reference: offset of the signal in
    /// carriers, if it could be measured.
    pub(crate) fn carrier_offset(&mut self, tuning: Tuning) -> Option<f64> {
        let origin = (self.window - SYMBOL as f64 * tuning.step) as i64;
        let (offset, fit) = self.carrier_offset_at(origin, tuning);
        // Noise stays below 0.1.
        (fit > 0.3).then_some(offset)
    }

    /// Emulated time at which the current window is complete.
    pub(crate) fn window_end_us(&self) -> u64 { ((self.window + USEFUL as f64 + 1.0) * (1e6 / SAMPLE_RATE)).ceil() as u64 }

    pub(crate) fn index(&self) -> usize { self.index }

    /// Receive the current symbol and move to the next one. `frame_end` is the
    /// distance from the last window of this frame to the first of the next.
    pub(crate) fn next_symbol(&mut self, tuning: Tuning, demodulate: bool, frame_end: usize) -> Symbol {
        let index = self.index;
        let mut soft = None;
        if demodulate && index > 0 {
            let base = self.window.floor();
            let lead = GUARD - MARGIN;
            let x = self.samples(base as i64 - lead as i64, lead + USEFUL, tuning, self.window, self.phase);
            self.guard_sum = self.guard_sum + (0..lead).map(|n| x[n + USEFUL] * x[n].conj()).sum();
            let z = spectrum(&x[lead..], self.window - base);
            if index == 1 { self.late = delay(&z) - MARGIN as i32; }
            if let (true, Some(previous)) = (index > 1, &self.previous) { soft = Some(soft_bits(&z, previous)); }
            self.previous = Some(z);
        }
        let last = index == SYMBOLS - 1;
        let advance = if last { frame_end } else { SYMBOL } as f64 * tuning.step;
        self.phase = (self.phase + self.shift(tuning) * advance).fract();
        self.window += advance;
        self.index = if last { 0 } else { index + 1 };
        Symbol { index, soft }
    }

    /// The signal lies this many carriers above the tuned frequency, modulo 1,
    /// measured since the last call.
    pub(crate) fn residual_offset(&mut self) -> f64 { std::mem::take(&mut self.guard_sum).turns() }

    /// The last phase reference came this many samples later than assumed.
    pub(crate) fn late(&self) -> i32 { self.late }
}

/// Fold the correlation at distance `useful` over the symbol length: the best
/// symbol start and its normalised correlation.
fn fold(x: &[Complex], useful: usize, guard: usize) -> (usize, f64) {
    let length = useful + guard;
    let mut sums = vec![(0.0f64, 0.0f64, 0.0f64); length];
    for n in 0..x.len() - useful {
        let (c, sum) = (x[n + useful] * x[n].conj(), &mut sums[n % length]);
        sum.0 += f64::from(c.re);
        sum.1 += f64::from(c.im);
        sum.2 += f64::from(x[n].power() + x[n + useful].power()) / 2.0;
    }
    let mut window = (0..guard).fold((0.0, 0.0, 0.0), |a, n| (a.0 + sums[n].0, a.1 + sums[n].1, a.2 + sums[n].2));
    let mut best = (0, 0.0);
    for start in 0..length {
        let value = window.0.hypot(window.1) / window.2.max(1.0);
        if value > best.1 { best = (start, value); }
        let (old, new) = (sums[start], sums[(start + guard) % length]);
        window = (window.0 + new.0 - old.0, window.1 + new.1 - old.1, window.2 + new.2 - old.2);
    }
    best
}

/// Spectrum of a window that should begin `fraction` samples later.
fn spectrum(x: &[Complex], fraction: f64) -> Box<[Complex; USEFUL]> {
    let mut z: Box<[Complex; USEFUL]> = Box::new(x.try_into().expect("one FFT window"));
    fft(&mut z);
    if fraction != 0.0 {
        let half = CARRIERS as i32 / 2;
        for k in -half..=half { z[bin(k)] = z[bin(k)] * Complex::turn(f64::from(k) * fraction / USEFUL as f64); }
    }
    z
}

/// Delay of the phase reference symbol: peak of the channel's impulse response.
fn delay(z: &[Complex; USEFUL]) -> i32 {
    let mut h = [Complex::default(); USEFUL];
    // The conjugate turns the forward transform into the inverse one.
    for &(k, turns) in phase_reference() { h[bin(k)] = quarter(z[bin(k)], (4 - turns) % 4).conj(); }
    fft(&mut h);
    let peak = (0..USEFUL).max_by(|&a, &b| h[a].power().total_cmp(&h[b].power())).unwrap() as i32;
    if peak >= USEFUL as i32 * 3 / 4 { peak - USEFUL as i32 } else { peak }
}

/// Differential demodulation. The two bits of a carrier are the signs of the
/// real and the imaginary part; stronger carriers count more.
fn soft_bits(z: &[Complex; USEFUL], previous: &[Complex; USEFUL]) -> Box<[i8; SOFT_BITS]> {
    let turned: Vec<Complex> = interleaver().iter().map(|&k| z[bin(k)] * previous[bin(k)].conj()).collect();
    let mean = turned.iter().map(|t| t.re.abs() + t.im.abs()).sum::<f32>() / SOFT_BITS as f32;
    let scale = 4.0 / mean.max(f32::MIN_POSITIVE);
    let mut soft = Box::new([0; SOFT_BITS]);
    for (n, t) in turned.iter().enumerate() {
        soft[n] = (t.re * scale).round().clamp(-7.0, 7.0) as i8;
        soft[n + CARRIERS] = (t.im * scale).round().clamp(-7.0, 7.0) as i8;
    }
    soft
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic noise for the test signals.
    struct Noise(u64);
    impl Noise {
        fn bits(&mut self) -> u32 {
            self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 33) as u32
        }
        /// Roughly normal, variance 1.
        fn value(&mut self) -> f32 { (0..12).map(|_| self.bits() as f32 / (1u32 << 31) as f32).sum::<f32>() - 6.0 }
    }

    #[test]
    fn transform_matches_its_definition() {
        let mut noise = Noise(1);
        let mut data = [Complex::default(); USEFUL];
        for x in &mut data { *x = Complex { re: noise.value(), im: noise.value() }; }
        let input = data;
        fft(&mut data);
        for k in [0, 1, 767, 1024, 2047] {
            let expected: Complex = input.iter().enumerate().map(|(n, &x)| x * Complex::turn(-((k * n % USEFUL) as f64) / USEFUL as f64)).sum();
            assert!((expected - data[k]).power() < 1e-3, "bin {k}");
        }
    }

    #[test]
    fn interleaver_uses_every_carrier_once() {
        // 0, 511, 1010, 1353, 1716 by the rule for mode I, less 1024; 0 gives no carrier.
        assert_eq!(interleaver()[..4], [-513, -14, 329, 692]);
        let mut carriers = interleaver().to_vec();
        carriers.sort_unstable();
        assert_eq!(carriers, (-768..=768).filter(|&k| k != 0).collect::<Vec<_>>());
    }

    #[test]
    fn frequency_comes_from_the_file_name() {
        assert_eq!(khz_in_name(Path::new("/x/12A-223936kHz-2048k.cu8")), Some(223_936));
        assert_eq!(khz_in_name(Path::new("recording.cu8")), None);
    }

    /// One transmission frame with random bits, and those bits per symbol.
    fn frame(noise: &mut Noise) -> (Vec<Complex>, Vec<Vec<bool>>) {
        let mut out = vec![Complex::default(); NULL_SYMBOL];
        let mut z = [Complex::default(); USEFUL];
        for &(k, turns) in phase_reference() { z[bin(k)] = quarter(Complex { re: 1.0, im: 0.0 }, turns); }
        let mut sent = Vec::new();
        for symbol in 1..SYMBOLS {
            if symbol > 1 {
                let bits: Vec<bool> = (0..SOFT_BITS).map(|_| noise.bits() & 1 != 0).collect();
                for (n, &k) in interleaver().iter().enumerate() {
                    let sign = |bit: bool| if bit { -std::f32::consts::FRAC_1_SQRT_2 } else { std::f32::consts::FRAC_1_SQRT_2 };
                    z[bin(k)] = z[bin(k)] * Complex { re: sign(bits[n]), im: sign(bits[n + CARRIERS]) };
                }
                sent.push(bits);
            }
            // Inverse transform by conjugation.
            let mut x = z.map(Complex::conj);
            fft(&mut x);
            out.extend((0..SYMBOL).map(|n| x[(n + USEFUL - GUARD) % USEFUL].conj()));
        }
        (out, sent)
    }

    /// Without prior knowledge of time and frequency the receiver returns the
    /// bits of a noisy signal 3.25 kHz off the channel centre.
    #[test]
    fn a_generated_frame_is_received() {
        const OFFSET: f64 = 3.25;
        const FRAMES: usize = 4;
        let mut noise = Noise(2);
        let (signal, sent) = frame(&mut noise);
        let mut bytes = Vec::new();
        for n in 0..FRAMES * FRAME {
            let x = signal[n % FRAME] * Complex::turn((OFFSET * n as f64 / USEFUL as f64).fract());
            // 39 is the amplitude of the signal: 25 against noise of 5 per axis.
            for v in [x.re, x.im] { bytes.push((v * 25.0 / 39.0 + 5.0 * noise.value() + 127.5).round().clamp(0.0, 255.0) as u8); }
        }
        let path = std::env::temp_dir().join(format!("metaemu-dab-{}-200000kHz.cu8", std::process::id()));
        std::fs::write(&path, bytes).unwrap();
        let recording = Recording::open(path.to_str().unwrap());
        // The open file outlives its name.
        std::fs::remove_file(&path).unwrap();
        let mut receiver = Receiver::default();
        receiver.add(recording.unwrap());

        assert!(!receiver.tune(Tuning { hz: 201.712e6, step: 1.0 }, true));
        let mut tuning = Tuning { hz: 200e6, step: 1.0 };
        assert!(receiver.tune(tuning, true));
        let now = 300_123;
        assert!(receiver.guard_correlation(now, USEFUL, GUARD, tuning) > 0.8);
        assert!(receiver.guard_correlation(now, USEFUL / 2, GUARD / 2, tuning) < 0.1);

        receiver.start_grid(now);
        let steps = receiver.align(now, tuning, |_| 0);
        receiver.window += (steps * SYMBOL) as f64;
        for _ in 0..2 { receiver.next_symbol(tuning, true, NULL_SYMBOL); }
        let offset = receiver.carrier_offset(tuning).expect("a phase reference");
        assert!((offset - OFFSET).abs() < 0.02, "offset {offset}");

        tuning.hz += offset * 1000.0;
        while receiver.index() != 0 { receiver.next_symbol(tuning, true, NULL_SYMBOL); }
        receiver.residual_offset();
        for index in 0..SYMBOLS {
            let symbol = receiver.next_symbol(tuning, true, NULL_SYMBOL);
            assert_eq!(symbol.index, index);
            assert_eq!(symbol.soft.is_some(), index > 1);
            let Some(soft) = symbol.soft else { continue };
            let wrong = soft.iter().zip(&sent[index - 2]).filter(|(&s, &bit)| (s < 0) != bit && s != 0).count();
            assert!(wrong < SOFT_BITS / 500, "symbol {index}: {wrong} wrong bits");
        }
        assert!(receiver.late().abs() <= 1, "late by {}", receiver.late());
        assert!(receiver.residual_offset().abs() < 0.02);
    }
}
