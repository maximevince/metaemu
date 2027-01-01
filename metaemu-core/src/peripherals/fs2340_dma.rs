//! FS2340 serial DMA channels observed during the firmware's startup.

use super::{fs2340_serial::Fs2340Serial, Peripheral, SystemIrqController};
use crate::memory::Memory;
use std::any::Any;
use std::sync::{Arc, Mutex};

const BASE: u32 = 0x0201_40c0;
const CHANNEL_SIZE: u32 = 0x20;
const CHANNELS: usize = 4;
const FIRST_IRQ: u32 = 118;
const CONTROL: usize = 1;
const STATUS: usize = 3;
const ENDPOINT: usize = 5;
const ENABLE: u32 = 1 << 16;
const COMPLETE: u32 = 1 << 17;

#[derive(Default)]
struct Channel {
    registers: [u32; (CHANNEL_SIZE / 4) as usize],
    armed_at: u64,
}

pub(crate) struct Fs2340Dma {
    channels: [Channel; CHANNELS],
    irq: Arc<Mutex<SystemIrqController>>,
    serial: [Arc<Mutex<Fs2340Serial>>; 2],
}

impl Fs2340Dma {
    pub(crate) fn new(
        irq: Arc<Mutex<SystemIrqController>>,
        serial: [Arc<Mutex<Fs2340Serial>>; 2],
    ) -> Self {
        Self {
            channels: Default::default(),
            irq,
            serial,
        }
    }

    fn location(&self, address: u32) -> Result<(usize, usize), String> {
        let offset = address.wrapping_sub(BASE);
        if offset < self.size() && offset % 4 == 0 {
            Ok((
                (offset / CHANNEL_SIZE) as usize,
                (offset % CHANNEL_SIZE / 4) as usize,
            ))
        } else {
            Err(format!("invalid FS2340 DMA address {address:#010x}"))
        }
    }
}

impl Peripheral for Fs2340Dma {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        let (channel, reg) = self.location(address)?;
        Ok(self.channels[channel].registers[reg])
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        let (index, reg) = self.location(address)?;
        if std::env::var_os("METAEMU_TRACE_DMA").is_some() {
            eprintln!("DMAW ch={} reg={} val={:08x}", index, reg, value);
        }
        let channel = &mut self.channels[index];
        if reg == STATUS {
            channel.registers[STATUS] &= value;
            let active = channel.registers[STATUS] & COMPLETE != 0;
            self.irq
                .lock()
                .unwrap()
                .set_level(FIRST_IRQ + index as u32, active);
        } else {
            channel.registers[reg] = value;
            if reg == CONTROL {
                channel.armed_at = self.serial[index / 2].lock().unwrap().transfer_count;
            }
        }
        Ok(())
    }

    fn is_bus_master(&self) -> bool {
        true
    }

    fn bus_poll(&mut self, memory: &mut Memory) {
        for (index, channel) in self.channels.iter_mut().enumerate() {
            let control = channel.registers[CONTROL];
            if control & ENABLE == 0 {
                continue;
            }

            let mut serial = self.serial[index / 2].lock().unwrap();
            let receive = index % 2 == 1;
            let endpoint = 0x0200_0000 | (channel.registers[ENDPOINT] & 0x00ff_ffff);
            let offset = endpoint.wrapping_sub(serial.base_addr());
            let width = match (receive, offset) {
                (true, 0x28) | (false, 0x20) => 4,
                (true, 0x2c) | (false, 0x24) => 1,
                _ => continue,
            };
            if serial.transfer_count == channel.armed_at {
                continue;
            }

            let address = 0x3000_0000 | (channel.registers[0] & 0x0fff_ffff);
            let length = (control & 0xffff) as usize * width;
            if receive {
                let Ok(buffer) = memory.get_slice_mut(address, length) else {
                    continue;
                };
                for chunk in buffer.chunks_exact_mut(width) {
                    let value = serial.read32(endpoint).unwrap_or(u32::MAX);
                    chunk.copy_from_slice(&value.to_le_bytes()[..width]);
                }
            } else {
                let Ok(buffer) = memory.get_slice(address, length) else {
                    continue;
                };
                serial.transmit_dma(buffer);
            }

            channel.registers[CONTROL] = control & !ENABLE;
            channel.registers[STATUS] |= COMPLETE;
            self.irq
                .lock()
                .unwrap()
                .set_level(FIRST_IRQ + index as u32, true);
            if super::trace_mmio() {
                eprintln!("[FS2340 DMA] ch {index} endpoint={endpoint:#010x} address={address:#010x} bytes={length}");
            }
        }
    }

    fn name(&self) -> &str {
        "fs2340-dma"
    }
    fn base_addr(&self) -> u32 {
        BASE
    }
    fn size(&self) -> u32 {
        CHANNELS as u32 * CHANNEL_SIZE
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory::MemRegion;

    #[test]
    fn serial_receive_moves_byte_and_clears_irq_on_acknowledgment() {
        let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
        irq.lock()
            .unwrap()
            .write32(0x0482_0048, 1 << (119 - 96))
            .unwrap();
        irq.lock().unwrap().write32(0x0482_37b8, 9).unwrap();
        let flash_base = 0x0201_6500;
        let flash = Arc::new(Mutex::new(Fs2340Serial::new(
            flash_base,
            92,
            irq.clone(),
            None,
        )));
        let aux = Arc::new(Mutex::new(Fs2340Serial::new(
            0x0201_5e00,
            90,
            irq.clone(),
            None,
        )));
        let mut dma = Fs2340Dma::new(irq.clone(), [flash.clone(), aux]);
        let mut memory = Memory::with_audio_path(crate::audio::AudioPath::Off);
        let buffer_base = 0x3253_1000;
        memory.add_region(MemRegion::ram(buffer_base, 0x1000, "test-ram".into()));
        let dest = buffer_base + 0x18;
        memory.get_slice_mut(dest, 2).unwrap().fill(0xff);

        let channel = BASE + CHANNEL_SIZE;
        dma.write32(channel, dest - 0x3000_0000).unwrap();
        dma.write32(channel + 0x14, 0x0001_652c).unwrap();
        dma.write32(channel + 0x04, 0x3401_0001).unwrap();
        dma.bus_poll(&mut memory);
        assert_eq!(memory.get_slice(dest, 2).unwrap(), [0xff, 0xff]);
        assert!(irq.lock().unwrap().active_lines().is_empty());

        flash
            .lock()
            .unwrap()
            .write32(flash_base + 0x24, 0x05)
            .unwrap();
        flash
            .lock()
            .unwrap()
            .write32(flash_base + 0x18, 0x0001_0000)
            .unwrap();
        dma.bus_poll(&mut memory);
        assert_eq!(memory.get_slice(dest, 2).unwrap(), [0, 0xff]);
        assert_eq!(dma.read32(channel + 0x0c).unwrap(), COMPLETE);
        assert_eq!(irq.lock().unwrap().active_lines()[0].0, 119);

        dma.write32(channel + 0x0c, 0).unwrap();
        assert_eq!(dma.read32(channel + 0x0c).unwrap(), 0);
        assert!(irq.lock().unwrap().active_lines().is_empty());
    }
}
