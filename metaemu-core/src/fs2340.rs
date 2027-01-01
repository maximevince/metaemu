//! FS2340 (Venice X) HLE loader.
//!
//! Loads the application from an update file (`fs2340_image.rs`) into the machine
//! and starts one of the two startup threads described by the chain-0 type-3
//! record. This skips the unavailable flash bootloader while exercising the
//! real META/MiniM code of the application image.

use crate::audio::AudioBus;
use crate::cpu::MetaCpu;
use crate::fs2340_image::{Command, UpdateImage, FLASH_BASE};
use crate::hw::keytable::{self, KeyTable};
use crate::memory::{MemRegion, Memory};
use crate::peripherals::emu_strap::{set_encoder, PhaseSrc};
use crate::peripherals::fs2340_audio::{Fs2340AudioDma, Fs2340AudioPort, Fs2340AudioRegs};
use crate::peripherals::{
    fs2340_adc::{Fs2340Adc, Fs2340AdcTrigger}, dw_mmc::DwMmc, fs2340_gpio::{Fs2340Gpio, Fs2340KnobGpio, KNOB_PINS}, sd8782::Sd8782, fs2340_reset::Fs2340Reset, fs2340_reset_bank::Fs2340ResetBank, fs2340_startup::Fs2340Startup, fs2340_usb::Fs2340Usb, fs2340_rtc::Fs2340Rtc, fs2340_i2c::Fs2340I2c, fs2340_radio::Fs2340RadioPort, fs2340_fec::Fs2340FecPort, usb_host_fat32::MscDevice,
    fs2340_dma::Fs2340Dma, fs2340_panel::Fs2340PanelGpio, fs2340_serial::{FlashWindow, Fs2340Serial}, IrqShare, Peripheral, SystemIrqController,
};
use anyhow::{anyhow, bail, Context, Result};
use std::path::Path;
use std::sync::{Arc, Mutex};

/// RAM windows needed by the FS2340 application image.
pub(crate) const RAM_WINDOWS: &[(u32, u32, &str)] = &[
    (0x3180_0000, 0x0010_0000, "fs2340_ram_318"),
    (0x3200_0000, 0x0100_0000, "fs2340_ram_320"),
    // Include ldlkgbl's 0x64100-byte workspace at 0x33cf4910.
    (0x3300_0000, 0x00d6_0000, "fs2340_ram_330"),
    (0x3700_0000, 0x0008_0000, "fs2340_ram_370"),
    (0x8088_0000, 0x0002_0000, "fs2340_ram_8088"),
    (0x8200_0000, 0x0002_0000, "fs2340_ram_8200"),
    // The T0 image reserves driver state at 0x82105090 and initializes
    // it in CRT0. Map the observed bank separately from the loader RAM.
    (0x8210_0000, 0x0001_0000, "fs2340_ram_8210"),
];

fn add_fs2340_ram(memory: &mut Memory) {
    for &(base, size, name) in RAM_WINDOWS {
        memory.add_region(MemRegion::ram(base, size, name.to_string()));
    }
}

fn write_ram(memory: &mut Memory, address: u32, data: &[u8]) -> Result<()> {
    memory.get_slice_mut(address, data.len())
        .with_context(|| format!("FS2340 load out of RAM at {address:#010x} len {:#x}", data.len()))?
        .copy_from_slice(data);
    Ok(())
}

fn fill_ram(memory: &mut Memory, address: u32, size: u32, value: u32) -> Result<()> {
    let slice = memory.get_slice_mut(address, size as usize)
        .with_context(|| format!("FS2340 fill out of RAM at {address:#010x} len {size:#x}"))?;
    let pat = value.to_le_bytes();
    for (i, b) in slice.iter_mut().enumerate() { *b = pat[i % 4]; }
    Ok(())
}

/// Build the machine and start the application of `image`.
/// `thread`: 0 = T0 only, 1 = T1 only, 2 = start both startup threads.
/// The SPI flash holds the update, or `flash_dump` if there is one.
pub fn load_fs2340(image: &UpdateImage, chain_index: usize, thread: u8, flash_dump: Option<&Path>) -> Result<MetaCpu> {
    let boot = Boot { image: image.clone(), chain: chain_index, thread };
    let mut cpu = build(&boot, flash_dump, None)?;
    cpu.fs2340_boot = Some(Arc::new(boot));
    // The second name is the older one.
    if let Ok(list) = std::env::var("METAEMU_RADIO_IQ").or_else(|_| std::env::var("METAEMU_DAB_IQ")) {
        attach_radio_iq(&mut cpu, &list.split(',').filter(|s| !s.is_empty()).map(str::to_owned).collect::<Vec<_>>())?;
    }
    if let Ok(address) = std::env::var("METAEMU_SDR") {
        let gain = std::env::var("METAEMU_SDR_GAIN").ok().map(|g| g.parse().context("METAEMU_SDR_GAIN")).transpose()?;
        attach_sdr(&mut cpu, &address, gain)?;
    }
    Ok(cpu)
}

/// What the machine was started with.
pub(crate) struct Boot {
    image: UpdateImage,
    chain: usize,
    thread: u8,
}

/// Bit of the boot status that asks the boot loader for its USB recovery mode.
const STATUS_RECOVERY: u32 = 0x10;

/// Reset `cpu`: load the firmware again into a new machine, as the boot loader
/// does. The flash, the clock and the boot status keep their contents, and
/// whatever is plugged into the radio stays there.
pub(crate) fn restart(cpu: &mut MetaCpu, boot: &Arc<Boot>, status: u32) {
    eprintln!("[RESET] FS2340 restarts, boot status {status:#x}");
    if status & STATUS_RECOVERY != 0 {
        eprintln!("[RESET] USB recovery mode is part of the boot loader, which is not emulated; starting the application");
    }
    let new = build(boot, None, Some(cpu.memory.audio.clone())).and_then(|mut new| {
        new.continue_from(cpu);
        new.fs2340_boot = Some(boot.clone());
        both::<Fs2340Serial>(cpu, &new, 0x0201_6500, |old, new| new.move_flash(old))?;
        both::<Fs2340Rtc>(cpu, &new, Fs2340Rtc::BASE, |old, new| new.keep_time(old))?;
        both::<Fs2340Reset>(cpu, &new, Fs2340Reset::BASE, |old, new| *new = Fs2340Reset::after_reset(old))?;
        both::<Fs2340Usb>(cpu, &new, Fs2340Usb::BASE, |old, new| if let Some(device) = old.unplug() { new.attach(device) })?;
        both::<Fs2340RadioPort>(cpu, &new, crate::peripherals::fs2340_radio::MCP, |old, new| new.keep_signals(old))?;
        both::<DwMmc>(cpu, &new, crate::peripherals::dw_mmc::host_base(true), |old, new| new.keep_network(old))?;
        Ok(new)
    });
    match new {
        Ok(new) => *cpu = new,
        // The same image loaded before, so this is a fault of the emulator.
        Err(e) => {
            eprintln!("[RESET] failed: {e:#}");
            for thread in &mut cpu.threads { thread.halted = true; }
        }
    }
}

/// Run `f` on the peripheral at `base` of the old and the new machine.
fn both<T: 'static>(old: &MetaCpu, new: &MetaCpu, base: u32, f: impl FnOnce(&mut T, &mut T)) -> Result<()> {
    let find = |cpu: &MetaCpu| cpu.memory.get_peripheral(base).with_context(|| format!("no peripheral at {base:#010x}"));
    let (old, new) = (find(old)?, find(new)?);
    let (mut old, mut new) = (old.lock().unwrap(), new.lock().unwrap());
    let kind = "unexpected peripheral type";
    f(old.as_any_mut().downcast_mut().context(kind)?, new.as_any_mut().downcast_mut().context(kind)?);
    Ok(())
}

/// Build the common FS2340 machine (RAM windows, peripherals, radio, audio).
pub(crate) fn make_memory(flash: FlashWindow, audio: Option<Arc<AudioBus>>) -> Result<(Memory, Arc<Mutex<SystemIrqController>>)> {
    let mut memory = Memory::new();
    memory.fs2340 = true;
    if let Some(audio) = audio { memory.audio = audio; }
    add_fs2340_ram(&mut memory);
    let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
    let panel_gpio = Arc::new(std::sync::atomic::AtomicU16::new(0));
    let mut flash_serial = Fs2340Serial::new(0x0201_6500, 92, irq.clone(), Some(flash));
    flash_serial.attach_panel(panel_gpio.clone());
    let flash_serial = Arc::new(Mutex::new(flash_serial));
    let aux_serial = Arc::new(Mutex::new(Fs2340Serial::new(0x0201_5e00, 90, irq.clone(), None)));
    let gpio = Arc::new(Mutex::new(Fs2340Gpio::new(irq.clone())));
    let mut wlan_host = DwMmc::new_fs2340(irq.clone(), gpio.clone());
    wlan_host.attach_sdio(Sd8782::new_sd8977());
    let adc = Arc::new(Mutex::new(Fs2340Adc::new(irq.clone())));
    let peripherals: [Arc<Mutex<dyn Peripheral>>; 16] = [
        Arc::new(Mutex::new(IrqShare(irq.clone()))),
        Arc::new(Mutex::new(Fs2340PanelGpio(panel_gpio))),
        Arc::new(Mutex::new(Fs2340Dma::new(irq.clone(), [flash_serial.clone(), aux_serial.clone()]))),
        flash_serial,
        aux_serial,
        adc.clone(),
        Arc::new(Mutex::new(Fs2340AdcTrigger::new(adc))),
        Arc::new(Mutex::new(Fs2340KnobGpio::new())),
        Arc::new(Mutex::new(Fs2340Startup::default())),
        Arc::new(Mutex::new(Fs2340Usb::new(irq.clone()))),
        Arc::new(Mutex::new(Fs2340Rtc::new(irq.clone()))),
        Arc::new(Mutex::new(Fs2340I2c::new(irq.clone()))),
        Arc::new(Mutex::new(wlan_host)),
        gpio,
        Arc::new(Mutex::new(Fs2340ResetBank::panel_control())),
        Arc::new(Mutex::new(Fs2340Reset::default())),
    ];
    let audio_regs = Arc::new(Mutex::new(Fs2340AudioRegs::new(irq.clone())));
    let audio_dma = Fs2340AudioDma::new(audio_regs.clone(), irq.clone(), memory.audio.clone());
    let audio = Fs2340AudioPort::all(&audio_regs).into_iter().chain([Arc::new(Mutex::new(audio_dma)) as _]);
    let radio = Fs2340RadioPort::all(irq.clone());
    let corrector = Fs2340FecPort::all(irq.clone());
    for peripheral in peripherals.into_iter().chain(audio).chain(radio).chain(corrector) {
        let map = peripheral.lock().unwrap();
        let region = MemRegion::mmio(map.base_addr(), map.size(), map.name().to_owned(), peripheral.clone());
        memory.add_region(region);
    }
    Ok((memory, irq))
}

/// `audio`: the sound output to use instead of a new one.
fn build(boot: &Boot, flash_dump: Option<&Path>, audio: Option<Arc<AudioBus>>) -> Result<MetaCpu> {
    let &Boot { ref image, chain: chain_index, thread } = boot;
    let chain = image.chains.get(chain_index)
        .ok_or_else(|| anyhow!("FS2340 chain index {chain_index} out of range (have {})", image.chains.len()))?;

    let flash = match flash_dump {
        Some(path) => {
            let bytes = std::fs::read(path)
                .with_context(|| format!("reading FS2340 flash dump {}", path.display()))?;
            if bytes.is_empty() || bytes.len() > 0x0100_0000 {
                bail!("FS2340 flash dump must fit in the 24-bit flash address space");
            }
            FlashWindow { base: 0, bytes }
        }
        None if image.flash.len() > 0x0100_0000 - FLASH_BASE => bail!("the update does not fit in the flash"),
        None => FlashWindow { base: FLASH_BASE, bytes: image.flash.clone() },
    };
    let (mut memory, irq) = make_memory(flash, audio)?;

    let mut startup_words: Option<&Vec<u32>> = None;
    let mut setup_writes: Vec<(u32, u32)> = Vec::new();
    let mut loads = 0usize;
    let mut fills = 0usize;
    let mut loaded_bytes = 0usize;
    let mut module_names: Vec<&String> = Vec::new();

    for command in &chain.commands {
        match command {
            Command::Module(name) => if !module_names.contains(&name) { module_names.push(name); },
            Command::Load { address, data } => {
                write_ram(&mut memory, *address, &chain.data[data.clone()])?;
                loads += 1;
                loaded_bytes += data.len();
            }
            Command::Fill { address, size, value } => {
                fill_ram(&mut memory, *address, *size, *value)?;
                fills += 1;
            }
            Command::Setup(writes) => setup_writes.extend(writes),
            Command::Startup(words) => if startup_words.is_none() && words.len() == 8 { startup_words = Some(words); },
        }
    }

    // The records split the image into small blocks: search the loaded RAM.
    const APP_RAM: (u32, usize) = (0x3200_0000, 0x0100_0000);
    let app = memory.get_slice_mut(APP_RAM.0, APP_RAM.1).context("FS2340 application RAM")?;
    if let Some(table) = KeyTable::find_fs2340(app, APP_RAM.0) {
        println!("[FS2340] {} panel keys", table.keys.len());
        keytable::set_current(table);
    }
    // The key scanner's configuration names GPIO 0x34 and 0x36 (navigate knob)
    // and ladder bits 4 and 17 (volume knob). As on the other radios, encoder 0
    // navigates and encoder 1 is the volume: positive steps move up a list
    // and make it louder.
    let [a, b] = KNOB_PINS.map(|(bank, pin)| PhaseSrc::Gpio(bank, pin));
    set_encoder(0, a, b, true);
    set_encoder(1, PhaseSrc::Ladder(1, 4), PhaseSrc::Ladder(2, 8), false);

    let words = startup_words.ok_or_else(|| anyhow!("no type-3 startup record in chain {chain_index}"))?;
    // Record layout (verified against the two startup PCs):
    //   [1, stack1, entry1, 0, 0, stack0, entry0, 0]
    let (stack0, entry0, stack1, entry1) = (words[5], words[6], words[1], words[2]);
    let selected: Vec<(u8, u32, u32)> = match thread {
        0 => vec![(0, entry0, stack0)],
        1 => vec![(1, entry1, stack1)],
        2 => vec![(0, entry0, stack0), (1, entry1, stack1)],
        _ => bail!("FS2340 thread must be 0, 1 or 2 (both)"),
    };
    for &(_, entry, _) in &selected {
        if memory.find_region(entry).is_none() && !(0xb000_0000..0xc000_0000).contains(&entry) {
            bail!("entry {entry:#010x} is not mapped");
        }
    }

    let mut cpu = MetaCpu::new(memory, irq);
    // The real primary loader applies these records before handing off.
    cpu.apply_fs2340_setup(&setup_writes);
    // Configure the selected thread(s) last so their PC/stack/TXENABLE/TXPRIVEXT
    // are in their final state regardless of what the init script wrote.
    cpu.start_fs2340(&selected);

    println!("[FS2340] {} {}", image.product, image.version);
    println!("[FS2340] chain {} ({}), modules={:?}", chain_index, chain.name, module_names);
    println!("[FS2340] loaded {loads} load(s) ({loaded_bytes} bytes), {fills} fill(s), {} setup write(s)",
        setup_writes.len());
    println!("[FS2340] type-3 words: {:08x?}", words);
    for &(t, entry, stack) in &selected {
        println!("[FS2340] starting T{} entry={:#010x} stack={:#010x}", t, entry, stack);
    }
    Ok(cpu)
}

/// Attach a virtual USB host to the DWC2 core so the firmware running in
/// device mode (the DFU loader) enumerates. Mutually exclusive with a USB
/// stick on the same port.
pub fn attach_usb_device_host(cpu: &MetaCpu) -> Result<()> {
    let port = cpu.memory.get_peripheral(Fs2340Usb::BASE).context("this machine has no FS2340 USB port")?;
    let mut guard = port.lock().unwrap();
    let usb = guard.as_any_mut().downcast_mut::<Fs2340Usb>().context("no FS2340 USB port")?;
    usb.attach_device_host();
    // Real firmware drives the DWC2 soft-connect when its USB stack is ready;
    // hold the virtual host's bus reset until then so enumeration starts at the
    // right moment rather than during the loader chain.
    usb.wait_for_device_connect();
    Ok(())
}

/// Print what the virtual USB host enumerated from the device-mode firmware
/// (the DFU loader): the device descriptor VID/PID and the product string.
/// Returns true when a device descriptor was read.
pub fn report_usb_device_enumeration(cpu: &MetaCpu) -> bool {
    let Some(port) = cpu.memory.get_peripheral(Fs2340Usb::BASE) else { return false };
    let guard = port.lock().unwrap();
    let Some(usb) = guard.as_any().downcast_ref::<Fs2340Usb>() else { return false };
    match (usb.device_descriptor().map(|d| d.to_vec()), usb.enumerated_vid_pid()) {
        (Some(desc), Some((vid, pid))) => {
            println!("[USBDEV] enumerated device: VID/PID {vid:04x}:{pid:04x} \
                      (bLength {}, bcdUSB {:04x}){}",
                desc.first().copied().unwrap_or(0),
                desc.get(2..4).map(|b| u16::from_le_bytes([b[0], b[1]])).unwrap_or(0),
                match usb.enumerated_product() {
                    Some(p) => format!(", product \"{p}\""),
                    None => String::new(),
                });
            true
        }
        _ => {
            println!("[USBDEV] no device descriptor was enumerated");
            false
        }
    }
}

/// When a virtual USB host is attached, also drive a CDC-ACM configuration and
/// a bulk echo round-trip on EP2: GET_DESCRIPTOR(CONFIG), SET_CONFIGURATION, the
/// CDC class requests, then send `payload` to the device and read it back. Use
/// with `--usb-device-host` to validate an image-B CDC-ACM stack in the emulator.
pub fn drive_usb_cdc_echo(cpu: &MetaCpu, payload: &[u8]) -> Result<()> {
    let port = cpu.memory.get_peripheral(Fs2340Usb::BASE).context("this machine has no FS2340 USB port")?;
    let mut guard = port.lock().unwrap();
    let usb = guard.as_any_mut().downcast_mut::<Fs2340Usb>().context("no FS2340 USB port")?;
    usb.cdc_configure();
    // Drain anything the device sends on mount (e.g. a printf banner), so the
    // echo read below captures the echo and not the banner. The drain reads
    // whatever is queued then times out to the next bulk op.
    usb.cdc_bulk_in(2, 4096);
    usb.cdc_bulk_out(2, payload);
    usb.cdc_bulk_in(2, payload.len());
    Ok(())
}

/// Print the CDC-ACM configuration descriptor summary and the bytes the virtual
/// host read back on the bulk IN endpoint (the echo). Returns true if anything
/// was echoed.
pub fn report_usb_cdc(cpu: &MetaCpu, payload: &[u8]) -> bool {
    let Some(port) = cpu.memory.get_peripheral(Fs2340Usb::BASE) else { return false };
    let guard = port.lock().unwrap();
    let Some(usb) = guard.as_any().downcast_ref::<Fs2340Usb>() else { return false };
    if let Some(cfg) = usb.config_descriptor() {
        println!("[USBCDC] configuration descriptor: {} bytes, {} interface(s)",
            cfg.len(), cfg.get(4).copied().unwrap_or(0));
    }
    let rx = usb.cdc_received();
    if rx.is_empty() {
        println!("[USBCDC] no bytes received on the bulk IN endpoint");
        return false;
    }
    println!("[USBCDC] received {} bytes on EP2-IN: {:?}", rx.len(), String::from_utf8_lossy(rx));
    // The echo of `payload` arrives after any mount banner; confirm it is the
    // tail of what we read.
    let echoed = !payload.is_empty() && rx.ends_with(payload);
    if echoed {
        println!("[USBCDC] echo confirmed: device returned the {}-byte payload {:?}",
            payload.len(), String::from_utf8_lossy(payload));
    } else if rx.windows(payload.len().max(1)).any(|w| w == payload) {
        println!("[USBCDC] echo confirmed (payload present in the IN stream)");
    } else {
        println!("[USBCDC] payload was not echoed back (got other data only)");
    }
    echoed
}

/// Frame an RSP command payload as `$<payload>#<csum2>` (checksum = sum of the
/// payload bytes mod 256, two lower-case hex digits).
fn rsp_frame(payload: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 4);
    out.push(b'$');
    let mut sum: u8 = 0;
    for &b in payload.as_bytes() {
        out.push(b);
        sum = sum.wrapping_add(b);
    }
    out.push(b'#');
    out.extend_from_slice(format!("{sum:02x}").as_bytes());
    out
}

/// Drive a single GDB remote-serial-protocol (RSP) command to an image-B GDB
/// stub over the CDC-ACM data endpoint: configure the port, send `$cmd#csum` on
/// EP2-OUT, and read the stub's reply (`+` ack then `$<payload>#csum`) on
/// EP2-IN. Validates the image-B GDB stub (memory server) end to end. Use with
/// `--usb-device-host` and the GDB-stub image B.
pub fn drive_usb_cdc_gdb(cpu: &MetaCpu, cmd: &str) -> Result<()> {
    let port = cpu.memory.get_peripheral(Fs2340Usb::BASE).context("this machine has no FS2340 USB port")?;
    let mut guard = port.lock().unwrap();
    let usb = guard.as_any_mut().downcast_mut::<Fs2340Usb>().context("no FS2340 USB port")?;
    usb.cdc_configure();
    // A `;`-separated list drives several commands in one session (e.g. a write
    // then a read-back): each is framed, sent on EP2-OUT, and its reply read on
    // EP2-IN. Replies concatenate in `cdc_received()`.
    for part in cmd.split(';') {
        usb.cdc_bulk_out(2, &rsp_frame(part));
        // Each reply is short and checksum-terminated; a generous read with the
        // bulk-wait timeout advancing is fine.
        usb.cdc_bulk_in(2, 4096);
    }
    Ok(())
}

/// Print the raw RSP reply the virtual host read back from the image-B GDB stub
/// and, for a memory read (`$<hexbytes>#`), decode the hex payload. Returns the
/// decoded packet payload (between `$` and `#`) if one was found.
pub fn report_usb_gdb(cpu: &MetaCpu) -> Option<String> {
    let port = cpu.memory.get_peripheral(Fs2340Usb::BASE)?;
    let guard = port.lock().unwrap();
    let usb = guard.as_any().downcast_ref::<Fs2340Usb>()?;
    let rx = usb.cdc_received();
    if rx.is_empty() {
        println!("[USBGDB] no RSP reply received on EP2-IN");
        return None;
    }
    println!("[USBGDB] raw RSP reply ({} bytes): {:?}", rx.len(), String::from_utf8_lossy(rx));
    // Extract every packet payload between a '$' and the following '#'.
    let mut first: Option<String> = None;
    let mut i = 0;
    while let Some(rel) = rx[i..].iter().position(|&b| b == b'$') {
        let start = i + rel;
        let Some(erel) = rx[start..].iter().position(|&b| b == b'#') else { break };
        let end = start + erel;
        let payload = String::from_utf8_lossy(&rx[start + 1..end]).into_owned();
        println!("[USBGDB] packet payload: {payload:?}");
        // An even run of hex digits is a memory-read result: decode the bytes.
        if !payload.is_empty() && payload.len() % 2 == 0
            && payload.bytes().all(|b| b.is_ascii_hexdigit())
        {
            let bytes: Vec<u8> = (0..payload.len())
                .step_by(2)
                .filter_map(|j| u8::from_str_radix(&payload[j..j + 2], 16).ok())
                .collect();
            println!("[USBGDB] decoded {} memory byte(s): {:02x?}", bytes.len(), bytes);
        }
        if first.is_none() { first = Some(payload); }
        i = (end + 1).min(rx.len());
    }
    first
}

/// Plug a USB stick with the files of `folder` (read-only) into the front port.
pub fn attach_usb_folder(cpu: &MetaCpu, folder: &Path) -> Result<()> {
    if !folder.is_dir() {
        bail!("USB folder {} does not exist", folder.display());
    }
    let port = cpu.memory.get_peripheral(Fs2340Usb::BASE).context("this machine has no FS2340 USB port")?;
    port.lock().unwrap().as_any_mut().downcast_mut::<Fs2340Usb>().context("no FS2340 USB port")?
        .attach(MscDevice::new(folder.to_owned()));
    Ok(())
}

/// Let the DAB and FM receiver hear recordings (unsigned 8-bit I/Q at
/// 2.048 Msps), one per centre frequency: `[FREQ_KHZ=]FILE`. One recording
/// holds a DAB channel or the FM stations up to 800 kHz from its centre.
/// Every other frequency stays without a signal.
///
/// Reception needs the real speed of the core: the firmware programs the timer
/// divider 0x04830140 with 0x154 for 1 MHz, so the core runs at 341 MHz, and
/// the default of the emulator is too slow to decode the audio in time while
/// the other thread is busy. `METAEMU_CPU_MHZ` overrides it.
pub fn attach_radio_iq(cpu: &mut MetaCpu, recordings: &[String]) -> Result<()> {
    if recordings.is_empty() { return Ok(()); }
    with_radio(cpu, |port| crate::peripherals::fs2340_radio::attach_recordings(port, recordings))
}

/// Let the DAB and FM receiver hear an RTL-SDR stick, for channels without a
/// recording. `address`: `HOST:PORT` of a running `rtl_tcp`, or empty to start
/// it for the stick in this computer. `gain` in decibels, None = automatic.
pub fn attach_sdr(cpu: &mut MetaCpu, address: &str, gain: Option<f32>) -> Result<()> {
    with_radio(cpu, |port| crate::peripherals::fs2340_radio::attach_sdr(port, address, gain))
}

fn with_radio(cpu: &mut MetaCpu, f: impl FnOnce(&mut dyn std::any::Any) -> Result<()>) -> Result<()> {
    if std::env::var_os("METAEMU_CPU_MHZ").is_none() { cpu.cpu_mhz = CORE_MHZ; }
    let port = cpu.memory.get_peripheral(crate::peripherals::fs2340_radio::MCP).context("this machine has no FS2340 radio")?;
    let mut port = port.lock().unwrap();
    f(port.as_any_mut())
}

/// Core clock the firmware sets up (see [`attach_radio_iq`]).
const CORE_MHZ: u32 = 341;

/// Make the flash chip ignore erase/program commands (write-protected mode).
pub fn set_flash_readonly(cpu: &mut MetaCpu, readonly: bool) -> Result<()> {
    let peripheral = cpu.memory.get_peripheral(0x0201_6500).context("this machine has no FS2340 flash")?;
    let mut guard = peripheral.lock().unwrap();
    guard.as_any_mut().downcast_mut::<Fs2340Serial>()
        .context("no FS2340 serial port at 0x02016500")?
        .set_flash_readonly(readonly);
    Ok(())
}

/// Size of the picture returned by [`panel_rgb`].
pub const PANEL_SIZE: (u32, u32) = (320, 240);

/// The panel as RGB888, once the firmware has transferred pixels.
pub fn panel_rgb(cpu: &MetaCpu) -> Option<Vec<u8>> {
    let peripheral = cpu.memory.get_peripheral(0x0201_6500)?;
    let serial = peripheral.lock().unwrap();
    serial.as_any().downcast_ref::<Fs2340Serial>()?.panel.as_ref()?.rgb()
}

/// [`panel_rgb`] as a PPM image.
pub fn panel_ppm(cpu: &MetaCpu) -> Option<Vec<u8>> {
    let rgb = panel_rgb(cpu)?;
    let mut ppm = format!("P6\n{} {}\n255\n", PANEL_SIZE.0, PANEL_SIZE.1).into_bytes();
    ppm.extend_from_slice(&rgb);
    Some(ppm)
}
