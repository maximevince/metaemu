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
//! The samples come from recordings, one per channel, instead of the tuner,
//! mixer and resampler. What the firmware writes to those still counts: the
//! recording is shifted by the difference between its centre and the tuned
//! frequency and read at the rate of the resampler. So the firmware's own
//! frequency, timing and rate control loops close over this file.
//!
//! Inferred, not known: the scale of the null symbol correlation and of the
//! spectrum value, who aligns the symbol grid within a symbol (`align`), and
//! the format of the soft bits (`write_soft_bit`).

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

/// The receiver: a window that moves over the recording of the tuned channel.
#[derive(Default)]
pub(crate) struct Receiver {
    recordings: Vec<Recording>,
    current: Option<usize>,
    /// Start of the next FFT window in the recording, and its symbol.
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

    /// Follow the tuner. False if no recording holds the tuned channel.
    pub(crate) fn tune(&mut self, tuning: Tuning) -> bool {
        // Neighbouring channels are 1.7 MHz apart.
        let near = self.recordings.iter().position(|r| (r.centre_hz - tuning.hz).abs() < 600_000.0);
        if near != self.current { self.previous = None; }
        self.current = near;
        near.is_some()
    }

    fn position(now_us: u64) -> f64 { now_us as f64 * (SAMPLE_RATE / 1e6) }

    /// Turns of the frequency shift per sample.
    fn shift(&self, tuning: Tuning) -> f64 {
        self.current.map_or(0.0, |r| (self.recordings[r].centre_hz - tuning.hz) / SAMPLE_RATE)
    }

    /// `count` samples from `first` on, shifted to the tuned frequency with
    /// `phase` turns at position `origin`.
    fn samples(&mut self, first: i64, count: usize, tuning: Tuning, origin: f64, phase: f64) -> Vec<Complex> {
        let shift = self.shift(tuning);
        let Some(recording) = self.current.map(|r| &mut self.recordings[r]) else { return vec![Complex::default(); count] };
        let mut samples = recording.read(first, count);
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
