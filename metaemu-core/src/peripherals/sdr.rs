//! Live radio signal from an RTL-SDR stick, through the `rtl_tcp` program of
//! the rtl-sdr package: started here, or already running on another computer.
//!
//! The emulator counts samples in emulated time, the stick delivers them in
//! real time. `anchor` ties the two together a little behind the newest
//! sample. From then on a reader ahead of the stick waits for it, and one that
//! falls too far behind skips whole periods of the signal.

use super::fs2340_dab::Complex;
use anyhow::{bail, Context, Result};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

const SAMPLE_RATE: u32 = 2_048_000;
/// Samples kept for a slow reader.
const KEPT: u64 = 4 * SAMPLE_RATE as u64;
/// Samples between the newest one and the emulated present when both are tied
/// together. rtl_tcp sends blocks of 64 ms.
const CUSHION: u64 = SAMPLE_RATE as u64 / 5;
/// Samples that may still come from the old frequency after a change.
const SETTLE: u64 = SAMPLE_RATE as u64 * 3 / 20;
/// Longest wait for samples.
const PATIENCE: Duration = Duration::from_secs(2);

// Commands of rtl_tcp: one byte and a 32-bit argument.
const FREQUENCY: u8 = 1;
const RATE: u8 = 2;
const MANUAL_GAIN: u8 = 3;
/// In tenths of a decibel.
const GAIN: u8 = 4;

struct Ring { bytes: Vec<u8>, /** Bytes received so far. */ received: u64, ended: bool }

impl Ring {
    fn newest(&self) -> u64 { self.received / 2 }
    fn push(&mut self, data: &[u8]) {
        let size = self.bytes.len();
        for &byte in data {
            self.bytes[(self.received % size as u64) as usize] = byte;
            self.received += 1;
        }
    }
}

/// `rtl_tcp` as a child of this process; it ends with it.
struct Server { child: Child }

impl Server {
    fn start(port: u16) -> Result<Self> {
        let port = port.to_string();
        let arguments = ["-a", "127.0.0.1", "-p", &port];
        // rtl_tcp waits for the next client when one goes away and would keep
        // the stick. The shell ends it when the pipe closes, however this
        // process ends. Version 2.0.3 does not end on SIGTERM, and
        // the shell must outlive a Ctrl-C to see to it.
        let mut command = if cfg!(unix) {
            let mut shell = Command::new("sh");
            shell.args(["-c", "trap '' INT TERM HUP; rtl_tcp \"$@\" </dev/null >/dev/null 2>&1 & p=$!; cat >/dev/null; kill -9 $p 2>/dev/null; wait $p 2>/dev/null", "rtl_tcp"]);
            shell
        } else { Command::new("rtl_tcp") };
        let child = command.args(arguments).stdin(Stdio::piped()).stdout(Stdio::null()).stderr(Stdio::null()).spawn()
            .context("cannot start rtl_tcp")?;
        Ok(Self { child })
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        drop(self.child.stdin.take());
        if !cfg!(unix) { let _ = self.child.kill(); }
        let _ = self.child.wait();
    }
}

pub(crate) struct Sdr {
    control: TcpStream,
    ring: Arc<(Mutex<Ring>, Condvar)>,
    centre_hz: f64,
    /// First sample of the present frequency.
    valid_from: u64,
    /// The sample at position `.0` of the reader is number `.1` of the stick.
    tie: (i64, i64),
    silent: bool,
    _server: Option<Server>,
}

impl Sdr {
    /// `address`: `HOST:PORT` of a running rtl_tcp, or empty to start one for
    /// the stick in this computer. `gain` in decibels; automatic if None.
    pub(crate) fn open(address: &str, gain: Option<f32>) -> Result<Self> {
        let (server, mut stream) = if address.is_empty() {
            // A free port. rtl_tcp opens it once it has the stick.
            let port = TcpListener::bind("127.0.0.1:0")?.local_addr()?.port();
            let server = Server::start(port)?;
            let begin = Instant::now();
            let stream = loop {
                match TcpStream::connect(("127.0.0.1", port)) {
                    Ok(stream) => break stream,
                    Err(_) if begin.elapsed() < Duration::from_secs(5) => std::thread::sleep(Duration::from_millis(50)),
                    Err(_) => bail!("rtl_tcp does not run: is it installed, the RTL-SDR stick plugged in, and no other program using it?"),
                }
            };
            (Some(server), stream)
        } else {
            (None, TcpStream::connect(address).with_context(|| format!("no rtl_tcp at {address}"))?)
        };
        stream.set_nodelay(true)?;
        stream.set_read_timeout(Some(Duration::from_secs(5)))?;
        // "RTL0", tuner type, number of gains.
        let mut header = [0; 12];
        stream.read_exact(&mut header).context("rtl_tcp does not answer")?;
        if &header[..4] != b"RTL0" { bail!("this is not an rtl_tcp server"); }
        let ring = Arc::new((Mutex::new(Ring { bytes: vec![0; 2 * KEPT as usize], received: 0, ended: false }), Condvar::new()));
        let mut sdr = Self { control: stream.try_clone()?, ring: ring.clone(), centre_hz: 0.0, valid_from: 0, tie: (0, 0), silent: false, _server: server };
        sdr.command(RATE, SAMPLE_RATE)?;
        sdr.command(MANUAL_GAIN, gain.is_some().into())?;
        if let Some(gain) = gain { sdr.command(GAIN, (gain * 10.0).round() as i32 as u32)?; }
        std::thread::Builder::new().name("rtl-sdr".into()).spawn(move || {
            let mut block = vec![0; 1 << 16];
            loop {
                let end = match stream.read(&mut block) {
                    Ok(0) => "the connection was closed".to_string(),
                    Ok(n) => {
                        ring.0.lock().unwrap().push(&block[..n]);
                        ring.1.notify_all();
                        continue;
                    }
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(e) => e.to_string(),
                };
                let mut state = ring.0.lock().unwrap();
                // Not if the receiver itself went away.
                if !state.ended { eprintln!("[SDR] no more samples from the stick: {end}"); }
                state.ended = true;
                ring.1.notify_all();
                return;
            }
        })?;
        Ok(sdr)
    }

    fn command(&mut self, code: u8, argument: u32) -> std::io::Result<()> {
        let mut message = [code; 5];
        message[1..].copy_from_slice(&argument.to_be_bytes());
        self.control.write_all(&message)
    }

    pub(crate) fn centre_hz(&self) -> f64 { self.centre_hz }
    pub(crate) fn ended(&self) -> bool { self.ring.0.lock().unwrap().ended }

    /// Tune the stick. The samples up to the change are not used any more.
    pub(crate) fn set_frequency(&mut self, hz: f64) {
        let hz = (hz / 1000.0).round() * 1000.0;
        log::debug!("SDR: {:.3} MHz", hz / 1e6);
        self.centre_hz = hz;
        // A failure shows in the reader thread as well.
        let _ = self.command(FREQUENCY, hz as u32);
        self.valid_from = self.ring.0.lock().unwrap().newest() + SETTLE;
    }

    /// Wait until sample `end` is there. False if it does not come.
    fn wait(&self, end: u64) -> bool {
        let state = self.ring.0.lock().unwrap();
        let (state, _) = self.ring.1.wait_timeout_while(state, PATIENCE, |s| !s.ended && s.newest() < end).unwrap();
        state.newest() >= end
    }

    /// The present is position `now` of the reader.
    pub(crate) fn anchor(&mut self, now: i64) {
        self.wait(self.valid_from + CUSHION);
        let newest = self.ring.0.lock().unwrap().newest();
        self.tie = (now, newest as i64 - CUSHION as i64);
    }

    /// `count` samples from position `first` on. A reader that is too late goes
    /// on `period` samples later, or a multiple of it.
    pub(crate) fn read(&mut self, first: i64, count: usize, period: usize) -> Vec<Complex> {
        let mut at = first - self.tie.0 + self.tie.1;
        let newest = self.ring.0.lock().unwrap().newest() as i64;
        // Leave room for what arrives meanwhile.
        if at < newest - (KEPT - CUSHION) as i64 {
            let late = newest - CUSHION as i64 - (at + count as i64);
            let skipped = (late as u64).div_ceil(period as u64) as i64 * period as i64;
            log::warn!("SDR: the emulation is too slow, {} ms of the signal skipped", skipped * 1000 / i64::from(SAMPLE_RATE));
            self.tie.1 += skipped;
            at += skipped;
        }
        let there = at >= 0 && self.wait(at as u64 + count as u64);
        if !there && !self.silent { log::warn!("SDR: no samples"); }
        self.silent = !there;
        if !there { return vec![Complex::default(); count]; }
        let state = self.ring.0.lock().unwrap();
        let sample = |i: usize| {
            let byte = |n: u64| f32::from(state.bytes[(n % state.bytes.len() as u64) as usize]) - 127.5;
            let n = 2 * (at as u64 + i as u64);
            Complex { re: byte(n), im: byte(n + 1) }
        };
        (0..count).map(sample).collect()
    }
}

impl Drop for Sdr {
    fn drop(&mut self) {
        self.ring.0.lock().unwrap().ended = true;
        let _ = self.control.shutdown(std::net::Shutdown::Both);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sends sample n as (n, n >> 8), and returns the commands it got.
    fn fake_server(blocks: usize) -> (String, std::thread::JoinHandle<Vec<u8>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let address = listener.local_addr().unwrap().to_string();
        let server = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            stream.write_all(b"RTL0\0\0\0\x05\0\0\0\x1d").unwrap();
            let mut n = 0u32;
            for _ in 0..blocks {
                let block: Vec<u8> = (0..32768).flat_map(|_| { let v = n; n += 1; [v as u8, (v >> 8) as u8] }).collect();
                // An odd cut in the stream.
                stream.write_all(&block[..999]).unwrap();
                stream.write_all(&block[999..]).unwrap();
            }
            let mut commands = Vec::new();
            stream.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
            let _ = stream.read_to_end(&mut commands);
            commands
        });
        (address, server)
    }

    fn number(sample: Complex) -> u32 { (sample.re + 127.5) as u32 | ((sample.im + 127.5) as u32) << 8 }

    #[test]
    fn samples_keep_their_order_and_late_readers_skip_periods() {
        // 40 blocks are 0.64 s, 340 are 5.4 s.
        for (blocks, period) in [(40, 1000), (340, 1000)] {
            let (address, server) = fake_server(blocks);
            let mut sdr = Sdr::open(&address, Some(38.6)).unwrap();
            sdr.set_frequency(223_936_400.0);
            assert_eq!(sdr.centre_hz(), 223_936_000.0);
            sdr.anchor(5000);
            let first = number(sdr.read(5000, 1, period)[0]);
            let next: Vec<u32> = sdr.read(5001, 300, period).into_iter().map(number).collect();
            assert!(next.iter().enumerate().all(|(i, &n)| n == (first + 1 + i as u32) & 0xffff));
            assert!(sdr.wait(blocks as u64 * 32768));
            let before = sdr.tie.1;
            sdr.read(5000, 1, period);
            let skipped = sdr.tie.1 - before;
            assert_eq!(skipped % period as i64, 0);
            if blocks == 40 { assert_eq!(skipped, 0); }
            drop(sdr);
            let commands = server.join().unwrap();
            assert_eq!(commands[..20], [2, 0, 0x1f, 0x40, 0, 3, 0, 0, 0, 1, 4, 0, 0, 1, 0x82, 1, 0x0d, 0x58, 0xfe, 0]);
        }
    }

    #[test]
    fn a_reader_too_late_goes_on_near_the_present() {
        let (address, server) = fake_server(340);
        let mut sdr = Sdr::open(&address, None).unwrap();
        assert!(sdr.wait(340 * 32768));
        sdr.tie = (0, 1000);
        let sample = sdr.read(0, 1, 777)[0];
        let at = sdr.tie.1;
        assert_eq!((at - 1000) % 777, 0);
        assert!((340 * 32768 - at - CUSHION as i64).abs() <= 777);
        assert_eq!(number(sample), at as u32 & 0xffff);
        drop(sdr);
        server.join().unwrap();
    }
}
