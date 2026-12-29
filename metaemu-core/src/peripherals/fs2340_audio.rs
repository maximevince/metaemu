//! FS2340 audio: the I2S and S/PDIF ports and the list DMA channels that feed
//! them.
//!
//! The register maps come from the T0 audio driver (0xb1939dxx-0xb193b4xx) and
//! the DMA library (0x80914cxx-0x809156xx). The I2S and S/PDIF blocks have the
//! layout and control bits of the public Linux drivers for the same vendor's
//! blocks (sound/soc/img: img-i2s-out, img-i2s-in, img-spdif-out).
//!
//! I2S out, 0x02013a00: +0x00 FIFO, +0x04 control (bit 0 run, bit 5 = master
//! clock is 384 instead of 256 times the frame rate, bits 13.. = channel pairs
//! - 1), +0x84 + 0x20 n channel control (bit 0 run), +0x88 interrupt status,
//! +0x8c enable, +0x90 clear (bit 0 = underrun).
//!
//! I2S in, 0x02013800 (Aux-In): +0x00 FIFO, +0x04 control (bit 0 run; the
//! driver's 0xe06 selects 32-bit left-justified samples), +0x08 status (bit 3
//! overrun, never raised here), +0x0c interrupt enable. METAEMU_AUX_IN_WAV
//! names a 48 kHz 16-bit stereo WAV file to play into it, once; without it the
//! input is silent.
//!
//! List DMA, 0x02014000 + 0x20 n: +0x00 address (list: first descriptor),
//! +0x04 count and control, +0x0c status, +0x10 the next descriptor of the one
//! in progress, +0x14 port address. A descriptor is eight words: 1 = count and
//! control, 2 = port address, 6 = buffer, 7 = next. The next pointer (and +0x10)
//! counts in words, the list start in bytes.
//!
//! Inferred, not documented: a descriptor completes when its last sample has
//! been played (the FIFO depth is unknown), each descriptor raises the
//! completion bit, and the end-of-list bit is evaluated at completion. The
//! driver supports the last two: it retires descriptors by comparing +0x10, and
//! clears the end bit of a queued descriptor when it appends another.

use super::{Peripheral, SystemIrqController};
use crate::audio::{AudioBus, AudioFormat};
use crate::memory::Memory;
use std::any::Any;
use std::sync::{Arc, Mutex};

const I2S_IN: u32 = 0x0201_3800;
const I2S_OUT: u32 = 0x0201_3a00;
const SPDIF_OUT: u32 = 0x0201_3e00;
const CLOCK: u32 = 0x0201_3110;
const DMA: u32 = 0x0201_4000;
const CHANNELS: usize = 6;
const CHANNEL_SIZE: u32 = 0x20;
const DMA_IRQ: u32 = 112;
const I2S_OUT_IRQ: u32 = 82;

// DMA count and control word.
const COUNT: u32 = 0xffff;
const ENABLE: u32 = 1 << 16;
const LIST: u32 = 1 << 18;
const RESET: u32 = 1 << 19;
const IRQ_ENABLE: u32 = 1 << 29;
/// In a descriptor: the last one of the list.
const LIST_END: u32 = 1 << 31;
/// DMA status: a transfer has completed.
const COMPLETE: u32 = 1 << 17;

const RUN: u32 = 1;
/// The driver reports 48000 Hz for the input; the port's clock is external.
const I2S_IN_RATE: u32 = 48_000;
const UNDERRUN: u32 = 1;

fn trace() -> bool {
    static T: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *T.get_or_init(|| crate::env_flag!("METAEMU_TRACE_AUDIO"))
}

/// Registers of the audio ports, shared by the port windows and the DMA.
pub(crate) struct Fs2340AudioRegs {
    i2s_in: [u32; 8],
    i2s_out: [u32; 0x40],
    spdif_out: [u32; 8],
    /// 0x02013110 (I2S) and 0x02013114 (S/PDIF): clock source, gate, divider.
    clock: [u32; 2],
    irq: Arc<Mutex<SystemIrqController>>,
}

impl Fs2340AudioRegs {
    pub(crate) fn new(irq: Arc<Mutex<SystemIrqController>>) -> Self {
        Self { i2s_in: [0; 8], i2s_out: [0; 0x40], spdif_out: [0; 8], clock: [0; 2], irq }
    }

    fn i2s_running(&self) -> bool {
        self.i2s_out[1] & RUN != 0 && self.i2s_out[0x84 / 4] & RUN != 0
    }

    /// Two-channel frames carried by one DMA frame.
    fn i2s_pairs(&self) -> u32 {
        (self.i2s_out[1] >> 13 & 0x7ff) + 1
    }

    /// I2S frame rate. The divider is bits 28:23, minus one: 24 on the only
    /// setting the driver uses for this port, which with the 38.4 MHz crystal
    /// times 8 gives 256 x 48 kHz. The source frequency is inferred from that.
    fn i2s_rate(&self) -> u32 {
        const SOURCE: u32 = 307_200_000;
        let master = SOURCE / ((self.clock[0] >> 23 & 0x3f) + 1);
        master / if self.i2s_out[1] & 0x20 != 0 { 384 } else { 256 }
    }

    fn set_underrun(&mut self) {
        self.i2s_out[0x88 / 4] |= UNDERRUN;
        self.update_irq();
    }

    fn update_irq(&self) {
        let active = self.i2s_out[0x88 / 4] & self.i2s_out[0x8c / 4] != 0;
        self.irq.lock().unwrap().set_level(I2S_OUT_IRQ, active);
    }
}

/// Register window of one audio block.
pub(crate) struct Fs2340AudioPort {
    base: u32,
    regs: Arc<Mutex<Fs2340AudioRegs>>,
}

impl Fs2340AudioPort {
    pub(crate) fn all(regs: &Arc<Mutex<Fs2340AudioRegs>>) -> [Arc<Mutex<dyn Peripheral>>; 4] {
        [I2S_IN, I2S_OUT, SPDIF_OUT, CLOCK].map(|base| {
            Arc::new(Mutex::new(Self { base, regs: regs.clone() })) as Arc<Mutex<dyn Peripheral>>
        })
    }
}

impl Peripheral for Fs2340AudioPort {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let regs = self.regs.lock().unwrap();
        let index = (address - self.base) as usize / 4;
        Ok(match self.base {
            I2S_IN => regs.i2s_in[index],
            I2S_OUT => regs.i2s_out[index],
            SPDIF_OUT => regs.spdif_out[index],
            _ => regs.clock[index],
        })
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        if trace() { eprintln!("[AUDIO] W {address:08x} <- {value:08x}"); }
        let mut regs = self.regs.lock().unwrap();
        let index = (address - self.base) as usize / 4;
        match (self.base, address - self.base) {
            (I2S_IN, _) => regs.i2s_in[index] = value,
            (I2S_OUT, 0x88) => {}
            (I2S_OUT, 0x8c) => {
                regs.i2s_out[index] = value;
                regs.update_irq();
            }
            (I2S_OUT, 0x90) => {
                regs.i2s_out[0x88 / 4] &= !value;
                regs.update_irq();
            }
            (I2S_OUT, _) => regs.i2s_out[index] = value,
            (SPDIF_OUT, _) => regs.spdif_out[index] = value,
            _ => regs.clock[index] = value,
        }
        Ok(())
    }

    fn name(&self) -> &str {
        match self.base {
            I2S_IN => "fs2340-i2s-in",
            I2S_OUT => "fs2340-i2s-out",
            SPDIF_OUT => "fs2340-spdif-out",
            _ => "fs2340-audio-clock",
        }
    }
    fn base_addr(&self) -> u32 { self.base }
    fn size(&self) -> u32 {
        match self.base {
            I2S_OUT => 0x100,
            I2S_IN | SPDIF_OUT => 0x20,
            _ => 8,
        }
    }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[derive(Default)]
struct Channel {
    regs: [u32; 8],
    /// Descriptor in progress and when its last sample has been played (ns).
    node: Option<(u32, u64)>,
    /// End of the last descriptor, to keep a running stream gapless.
    played_ns: u64,
}

/// Sample data of a 48 kHz 16-bit stereo PCM WAV file.
fn read_wav(path: &std::path::Path) -> Result<Vec<u8>, String> {
    let file = std::fs::read(path).map_err(|e| e.to_string())?;
    if file.len() < 12 || &file[..4] != b"RIFF" || &file[8..12] != b"WAVE" { return Err("not a WAV file".into()); }
    let mut rest = &file[12..];
    let mut format_ok = false;
    while rest.len() >= 8 {
        let size = u32::from_le_bytes(rest[4..8].try_into().unwrap()) as usize;
        let body = &rest[8..rest.len().min(8 + size)];
        match &rest[..4] {
            // PCM, 2 channels, 48000 Hz ... 16 bits.
            b"fmt " => format_ok = body.len() >= 16
                && body[..8] == [1, 0, 2, 0, 0x80, 0xbb, 0, 0] && body[14..16] == [16, 0],
            b"data" if format_ok => return Ok(body.to_vec()),
            _ => {}
        }
        rest = &rest[(8 + size + (size & 1)).min(rest.len())..];
    }
    Err("needs 48 kHz 16-bit stereo PCM".into())
}

/// DMA channels 0-5. The driver uses 0 for I2S out, 1 for I2S in and 2 for
/// S/PDIF out.
pub(crate) struct Fs2340AudioDma {
    channels: [Channel; CHANNELS],
    regs: Arc<Mutex<Fs2340AudioRegs>>,
    irq: Arc<Mutex<SystemIrqController>>,
    bus: Arc<AudioBus>,
    /// What is connected to Aux-In (16-bit stereo) and how far it has played.
    aux: Vec<u8>,
    aux_position: usize,
}

fn ram(address: u32) -> u32 {
    0x3000_0000 | (address & 0x0fff_ffff)
}

impl Fs2340AudioDma {
    pub(crate) fn new(
        regs: Arc<Mutex<Fs2340AudioRegs>>,
        irq: Arc<Mutex<SystemIrqController>>,
        bus: Arc<AudioBus>,
    ) -> Self {
        let aux = std::env::var_os("METAEMU_AUX_IN_WAV").map_or(Vec::new(), |path| {
            read_wav(path.as_ref()).unwrap_or_else(|e| {
                eprintln!("[AUDIO] Aux-In {}: {e}", path.display());
                Vec::new()
            })
        });
        Self { channels: Default::default(), regs, irq, bus, aux, aux_position: 0 }
    }

    fn update_irq(&self, index: usize) {
        let regs = &self.channels[index].regs;
        let active = regs[3] & COMPLETE != 0 && regs[1] & IRQ_ENABLE != 0;
        self.irq.lock().unwrap().set_level(DMA_IRQ + index as u32, active);
    }

    /// Pass the 32-bit samples of `data` to the host.
    fn capture(&self, data: &[u8], rate: u32, pairs: u32) {
        let format = AudioFormat { sample_rate: rate, channels: 2 };
        if self.bus.format() != format { self.bus.set_format(format); }
        // Samples are left-justified; the host path takes the first pair.
        let samples: Vec<i16> = data
            .chunks_exact(8 * pairs as usize)
            .flat_map(|frame| [frame[2..4].try_into().unwrap(), frame[6..8].try_into().unwrap()])
            .map(i16::from_le_bytes)
            .collect();
        self.bus.push(&samples);
    }

    /// The next `length` bytes from Aux-In, as left-justified 32-bit samples.
    fn record(&mut self, length: usize) -> Vec<u8> {
        let mut data = vec![0; length];
        let rest = &self.aux[self.aux_position..];
        for (sample, source) in data.chunks_exact_mut(4).zip(rest.chunks_exact(2)) {
            sample[2..].copy_from_slice(source);
        }
        self.aux_position += rest.len().min(length / 2);
        data
    }

    fn poll_channel(&mut self, index: usize, memory: &mut Memory) {
        let now = memory.now_us * 1000;
        loop {
            let channel = &mut self.channels[index];
            if channel.regs[1] & (ENABLE | LIST) != ENABLE | LIST { return; }
            if let Some((node, end)) = channel.node {
                if now < end { return; }
                if 0x0200_0000 | (memory.read32(node + 8).unwrap_or(0) & 0x00ff_ffff) == I2S_IN {
                    let length = (memory.read32(node + 4).unwrap_or(0) & COUNT) * 4;
                    let buffer = ram(memory.read32(node + 24).unwrap_or(0));
                    let data = self.record(length as usize);
                    for (i, word) in data.chunks_exact(4).enumerate() {
                        let _ = memory.write32(buffer + 4 * i as u32, u32::from_le_bytes(word.try_into().unwrap()));
                    }
                }
                let channel = &mut self.channels[index];
                channel.node = None;
                channel.played_ns = end;
                channel.regs[3] |= COMPLETE;
                let last = memory.read32(node + 4).unwrap_or(LIST_END) & LIST_END != 0;
                if last {
                    channel.regs[1] &= !(ENABLE | LIST);
                } else {
                    channel.regs[0] = channel.regs[4] << 2;
                }
                self.update_irq(index);
                if last {
                    if trace() { eprintln!("[AUDIO] dma {index} end of list at {now} ns"); }
                    if index == 0 { self.regs.lock().unwrap().set_underrun(); }
                    return;
                }
                continue;
            }

            let node = ram(channel.regs[0]);
            let word = |i: u32| memory.read32(node + 4 * i).unwrap_or(0);
            let port = 0x0200_0000 | (word(2) & 0x00ff_ffff);
            let (running, pairs, rate) = {
                let regs = self.regs.lock().unwrap();
                match port {
                    I2S_IN => (regs.i2s_in[1] & RUN != 0, 1, I2S_IN_RATE),
                    I2S_OUT => (regs.i2s_running(), regs.i2s_pairs(), regs.i2s_rate()),
                    // Bit 1 runs the S/PDIF port. It carries the same stream
                    // as I2S; its own clock is not modelled.
                    SPDIF_OUT => (regs.spdif_out[1] & 2 != 0, 1, regs.i2s_rate()),
                    _ => (false, 1, 0),
                }
            };
            if !running || rate == 0 { return; }

            let length = (word(1) & COUNT) * 4;
            let buffer = ram(word(6));
            channel.regs[4] = word(7);
            // A stream that ran dry restarts now; one that is only late
            // because of the polling interval continues where it ended.
            let start = if now > channel.played_ns + 1_000_000 { now } else { channel.played_ns };
            let frames = u64::from(length / (8 * pairs));
            channel.node = Some((node, start + frames * 1_000_000_000 / u64::from(rate)));
            if trace() {
                eprintln!("[AUDIO] dma {index} node {node:08x} count {:08x} buffer {buffer:08x} next {:08x} port {port:08x} {rate} Hz start {start} ns", word(1), word(7));
            }
            if port == I2S_OUT {
                if let Ok(data) = memory.get_slice(buffer, length as usize) {
                    self.capture(data, rate, pairs);
                }
            }
        }
    }
}

impl Peripheral for Fs2340AudioDma {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let offset = address - DMA;
        Ok(self.channels[(offset / CHANNEL_SIZE) as usize].regs[(offset % CHANNEL_SIZE / 4) as usize])
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        if trace() { eprintln!("[AUDIO] W {address:08x} <- {value:08x}"); }
        let offset = address - DMA;
        let index = (offset / CHANNEL_SIZE) as usize;
        let channel = &mut self.channels[index];
        match offset % CHANNEL_SIZE / 4 {
            1 => {
                channel.regs[1] = value;
                if value & RESET != 0 {
                    channel.regs = [0, value & !(ENABLE | LIST), 0, 0, 0, 0, 0, 0];
                }
                // Starting a list loads its first descriptor, which sets the
                // enable bit; the driver polls for it.
                if channel.regs[1] & LIST != 0 {
                    channel.regs[1] |= ENABLE;
                } else {
                    channel.node = None;
                }
            }
            3 => channel.regs[3] &= value,
            reg => channel.regs[reg as usize] = value,
        }
        self.update_irq(index);
        Ok(())
    }

    fn is_bus_master(&self) -> bool { true }

    fn bus_poll(&mut self, memory: &mut Memory) {
        for index in 0..CHANNELS { self.poll_channel(index, memory); }
        memory.next_audio_us = self.channels.iter()
            .filter_map(|c| c.node).map(|(_, end)| end.div_ceil(1000)).min();
    }

    fn name(&self) -> &str { "fs2340-audio-dma" }
    fn base_addr(&self) -> u32 { DMA }
    fn size(&self) -> u32 { CHANNELS as u32 * CHANNEL_SIZE }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIST_BASE: u32 = 0x3200_0000;
    const BUFFER: u32 = 0x3200_1000;
    const FRAMES: u32 = 48;

    struct Rig { memory: Memory, dma: Fs2340AudioDma, ports: [Arc<Mutex<dyn Peripheral>>; 4], bus: Arc<AudioBus> }

    /// Two descriptors of 48 frames (1 ms each), the second one the last.
    fn rig(port: u32) -> Rig {
        let mut memory = Memory::with_audio_path(crate::audio::AudioPath::Off);
        memory.fs2340 = true;
        memory.add_region(crate::memory::MemRegion::ram(LIST_BASE, 0x2000, "test-ram".into()));
        for n in 0..2 {
            let node = LIST_BASE + 0x20 * n;
            let end = if n == 1 { LIST_END } else { 0 };
            memory.write32(node + 4, end | ENABLE | LIST | FRAMES * 2).unwrap();
            memory.write32(node + 8, port).unwrap();
            memory.write32(node + 24, BUFFER + n * FRAMES * 8).unwrap();
            memory.write32(node + 28, (node + 0x20) >> 2).unwrap();
        }
        for i in 0..FRAMES * 4 { memory.write32(BUFFER + 4 * i, (i + 1) << 16 | 0xffff).unwrap(); }
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        let regs = Arc::new(Mutex::new(Fs2340AudioRegs::new(irq.clone())));
        let bus = Arc::new(AudioBus::new());
        let ports = Fs2340AudioPort::all(&regs);
        Rig { memory, dma: Fs2340AudioDma::new(regs, irq, bus.clone()), ports, bus }
    }

    impl Rig {
        fn start(&mut self, channel: u32) {
            self.ports[3].lock().unwrap().write32(CLOCK, 0x0c50_0000).unwrap();
            let base = DMA + CHANNEL_SIZE * channel;
            self.dma.write32(base, LIST_BASE).unwrap();
            self.dma.write32(base + 4, IRQ_ENABLE | LIST).unwrap();
            assert_ne!(self.dma.read32(base + 4).unwrap() & ENABLE, 0);
        }
        fn poll_at(&mut self, us: u64) {
            self.memory.now_us = us;
            self.dma.bus_poll(&mut self.memory);
        }
        fn status(&mut self) -> u32 { self.dma.read32(DMA + 12).unwrap() }
    }

    #[test]
    fn fs2340_audio_out_plays_a_list_in_real_time() {
        let mut rig = rig(I2S_OUT);
        rig.start(0);
        rig.poll_at(10_000);
        assert_eq!(rig.bus.stats().0, 0, "nothing plays before the port runs");
        rig.ports[1].lock().unwrap().write32(I2S_OUT + 4, RUN).unwrap();
        rig.ports[1].lock().unwrap().write32(I2S_OUT + 0x84, RUN).unwrap();

        rig.poll_at(10_000);
        assert_eq!(rig.memory.next_audio_us, Some(11_000));
        assert_eq!(rig.dma.read32(DMA + 16).unwrap(), (LIST_BASE + 0x20) >> 2);
        rig.poll_at(10_999);
        assert_eq!(rig.status() & COMPLETE, 0);
        rig.poll_at(11_000);
        assert_ne!(rig.status() & COMPLETE, 0);
        rig.dma.write32(DMA + 12, 0).unwrap();
        assert_eq!(rig.status(), 0);

        // The end of the list stops the channel and starves the port.
        rig.poll_at(12_000);
        assert_ne!(rig.status() & COMPLETE, 0);
        assert_eq!(rig.dma.read32(DMA + 4).unwrap() & ENABLE, 0);
        assert_eq!(rig.ports[1].lock().unwrap().read32(I2S_OUT + 0x88).unwrap(), UNDERRUN);
        assert_eq!(rig.memory.next_audio_us, None);

        assert_eq!(rig.bus.format(), AudioFormat { sample_rate: 48_000, channels: 2 });
        let samples = rig.bus.drain(usize::MAX);
        assert!(samples.into_iter().eq(1..=4 * FRAMES as i16));
    }

    #[test]
    fn fs2340_audio_in_records_into_the_list() {
        let mut rig = rig(I2S_IN);
        rig.dma.aux = (1..=20i16).flat_map(i16::to_le_bytes).collect();
        rig.start(1);
        rig.ports[0].lock().unwrap().write32(I2S_IN + 4, RUN).unwrap();
        rig.poll_at(1_000_000);
        rig.poll_at(1_001_000);
        assert_eq!(rig.memory.read32(BUFFER).unwrap(), 1 << 16);
        assert_eq!(rig.memory.read32(BUFFER + 19 * 4).unwrap(), 20 << 16);
        assert_eq!(rig.memory.read32(BUFFER + 20 * 4).unwrap(), 0, "silence after the input ends");
        assert_eq!(rig.bus.stats().0, 0);
    }
}
