//! Radio signals for the FS2340 receiver, in place of the antenna, the tuner
//! and the mixer: recordings, one per frequency, or an RTL-SDR stick (`sdr`).

use super::sdr::Sdr;
use anyhow::{bail, Context, Result};
use std::f64::consts::TAU;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

pub(crate) const SAMPLE_RATE: f64 = 2_048_000.0;
/// Shortest recording: two DAB transmission frames.
const SHORTEST: u64 = 2 * 196_608;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub(crate) struct Complex { pub(crate) re: f32, pub(crate) im: f32 }

impl Complex {
    pub(crate) fn turn(turns: f64) -> Self {
        let (im, re) = (turns * TAU).sin_cos();
        Self { re: re as f32, im: im as f32 }
    }
    pub(crate) fn conj(self) -> Self { Self { re: self.re, im: -self.im } }
    pub(crate) fn power(self) -> f32 { self.re * self.re + self.im * self.im }
    /// Phase in turns, -0.5 to 0.5.
    pub(crate) fn turns(self) -> f64 { f64::from(self.im).atan2(f64::from(self.re)) / TAU }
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
        let khz = khz.with_context(|| format!("no frequency for {}: use FREQ_KHZ=FILE", path.display()))?;
        let file = File::open(&path).with_context(|| format!("recording {}", path.display()))?;
        let samples = file.metadata()?.len() / 2;
        if samples < SHORTEST { bail!("recording {} is shorter than 0.2 s", path.display()); }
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
                log::warn!("recording: {e}");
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

/// Where the samples come from.
#[derive(Clone, Copy, PartialEq)]
enum Source { Recording(usize), Live }

/// How a kind of broadcast uses the signals.
pub(crate) struct Service {
    /// Largest distance between the centre of the signal and the frequency tuned to.
    pub(crate) near_hz: f64,
    /// Frequencies the stick is used for.
    pub(crate) band_hz: std::ops::RangeInclusive<f64>,
    /// The stick is tuned this far beyond the wanted frequency, in the
    /// direction the firmware moves.
    pub(crate) ahead_hz: f64,
}

#[derive(Default)]
pub(crate) struct Signals {
    recordings: Vec<Recording>,
    live: Option<Sdr>,
    current: Option<Source>,
}

impl Signals {
    pub(crate) fn add(&mut self, recording: Recording) { self.recordings.push(recording); }

    /// Receive live what no recording holds.
    pub(crate) fn set_live(&mut self, sdr: Sdr) { self.live = Some(sdr); }

    /// Look for a signal at `hz`. The stick moves only if `retune`. Returns
    /// whether there is one, and whether it is another than before.
    pub(crate) fn tune(&mut self, hz: f64, retune: bool, service: &Service) -> (bool, bool) {
        let near = |centre: f64| (centre - hz).abs() < service.near_hz;
        let mut moved = false;
        let found = self.recordings.iter().position(|r| near(r.centre_hz)).map(Source::Recording).or_else(|| {
            let sdr = self.live.as_mut().filter(|sdr| service.band_hz.contains(&hz) && !sdr.ended())?;
            if !near(sdr.centre_hz()) {
                if !retune { return None; }
                sdr.set_frequency(hz + if hz < sdr.centre_hz() { -service.ahead_hz } else { service.ahead_hz });
                moved = true;
            }
            Some(Source::Live)
        });
        let changed = moved || found != self.current;
        self.current = found;
        (found.is_some(), changed)
    }

    /// A reader begins at `now_us`; nothing earlier will be asked for.
    pub(crate) fn begin(&mut self, now_us: u64) {
        if let (Some(Source::Live), Some(sdr)) = (self.current, &mut self.live) { sdr.anchor(Self::position(now_us) as i64); }
    }

    pub(crate) fn position(now_us: u64) -> f64 { now_us as f64 * (SAMPLE_RATE / 1e6) }

    /// Turns per sample that bring `hz` to zero.
    pub(crate) fn shift(&self, hz: f64) -> f64 {
        let centre = match self.current {
            Some(Source::Recording(r)) => self.recordings[r].centre_hz,
            Some(Source::Live) => self.live.as_ref().map_or(hz, Sdr::centre_hz),
            None => return 0.0,
        };
        (centre - hz) / SAMPLE_RATE
    }

    /// `count` samples from `first` on, shifted to `hz` with `phase` turns at
    /// position `origin`. A reader that is too late for the stick goes on whole
    /// periods later.
    pub(crate) fn read(&mut self, first: i64, count: usize, hz: f64, origin: f64, phase: f64, period: usize) -> Vec<Complex> {
        let shift = self.shift(hz);
        let mut samples = match (self.current, &mut self.live) {
            (Some(Source::Recording(r)), _) => self.recordings[r].read(first, count),
            (Some(Source::Live), Some(sdr)) => sdr.read(first, count, period),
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frequency_comes_from_the_file_name() {
        assert_eq!(khz_in_name(Path::new("/x/12A-223936kHz-2048k.cu8")), Some(223_936));
        assert_eq!(khz_in_name(Path::new("recording.cu8")), None);
    }
}
