//! FS2340 (Venice X) HLE loader.
//!
//! Loads the decoded module/command output produced by
//! `frontier-fs2340/tools/extract_fs2340_modules.py` into a RAM-only machine
//! and starts one of the two startup threads described by the chain-0 type-3
//! record. This skips the unavailable flash bootloader while exercising the
//! real META/MiniM code of the application image.

use crate::cpu::MetaCpu;
use crate::hw::keytable::{self, KeyTable};
use crate::memory::{MemRegion, Memory};
use crate::peripherals::emu_strap::{set_encoder, PhaseSrc};
use crate::peripherals::fs2340_audio::{Fs2340AudioDma, Fs2340AudioPort, Fs2340AudioRegs};
use crate::peripherals::{
    fs2340_adc::{Fs2340Adc, Fs2340AdcTrigger}, dw_mmc::DwMmc, fs2340_gpio::{Fs2340Gpio, Fs2340KnobGpio, KNOB_PINS}, sd8782::Sd8782, fs2340_reset_bank::Fs2340ResetBank, fs2340_startup::Fs2340Startup, fs2340_usb::Fs2340Usb, fs2340_rtc::Fs2340Rtc, fs2340_i2c::Fs2340I2c, fs2340_radio::Fs2340RadioPort, usb_host_fat32::MscDevice,
    fs2340_dma::Fs2340Dma, fs2340_panel::Fs2340PanelGpio, fs2340_serial::{FlashWindow, Fs2340Serial}, IrqShare, Peripheral, SystemIrqController,
};
use anyhow::{anyhow, bail, Context, Result};
use serde::Deserialize;
use std::path::Path;
use std::sync::{Arc, Mutex};

#[derive(Debug, Deserialize)]
pub(crate) struct Manifest {
    pub(crate) chains: Vec<ChainInfo>,
    payload_offset: Option<usize>,
    flash_payload_base: Option<usize>,
    size: Option<usize>,
}

#[derive(Debug, Deserialize)]
pub(crate) struct ChainInfo {
    pub(crate) name: String,
    pub(crate) file: String,
}

#[derive(Debug, Deserialize)]
pub(crate) struct SetupOp {
    op: String,
    #[serde(default)]
    address: Option<u32>,
    #[serde(default)]
    value: Option<u32>,
}

#[derive(Debug, Deserialize)]
pub(crate) struct Cmd {
    pub(crate) tag: u32,
    #[serde(default)]
    arg: Option<u32>,
    #[serde(default)]
    length: Option<usize>,
    #[serde(default)]
    payload_hex: Option<String>,
    #[serde(default)]
    ops: Option<Vec<SetupOp>>,
    #[serde(default, rename = "u32")]
    pub(crate) words: Option<Vec<u32>>,
    #[serde(default)]
    pub(crate) module: Option<String>,
    #[serde(default)]
    pub(crate) address: Option<u32>,
    #[serde(default)]
    pub(crate) size: Option<u32>,
    #[serde(default)]
    pub(crate) value: Option<u32>,
    #[serde(default)]
    pub(crate) data_offset: Option<u64>,
    #[serde(default)]
    data_length: Option<u64>,
}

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

/// Load decoded FS2340 output directory into a RAM-only MetaCpu and select one
/// startup thread (`thread` 0 or 1; 0 = entry 0xb1932e40, 1 = entry 0xb2000000).
/// `thread`: 0 = T0 only, 1 = T1 only, 2 = start both startup threads.
pub fn load_fs2340_extracted(dir: &Path, chain_index: usize, thread: u8) -> Result<MetaCpu> {
    load_fs2340_with_flash(dir, chain_index, thread, None, None)
}

/// Start the application with an optional read-only SPI backing image.
pub fn load_fs2340_with_flash(
    dir: &Path,
    chain_index: usize,
    thread: u8,
    update_image: Option<&Path>,
    flash_dump: Option<&Path>,
) -> Result<MetaCpu> {
    let manifest: Manifest = serde_json::from_slice(&std::fs::read(dir.join("manifest.json"))?)
        .context("reading FS2340 manifest.json")?;
    let chain = manifest.chains.get(chain_index)
        .ok_or_else(|| anyhow!("FS2340 chain index {chain_index} out of range (have {})", manifest.chains.len()))?;
    let chain_path = dir.join(&chain.file);
    let chain_bin = std::fs::read(&chain_path)
        .with_context(|| format!("reading decoded chain {}", chain_path.display()))?;
    let cmd_path = dir.join(chain.file.replace(".bin", ".commands.json"));
    let commands: Vec<Cmd> = serde_json::from_slice(&std::fs::read(&cmd_path)?)
        .with_context(|| format!("parsing {}", cmd_path.display()))?;

    let mut memory = Memory::new();
    memory.fs2340 = true;
    add_fs2340_ram(&mut memory);
    let irq = Arc::new(Mutex::new(SystemIrqController::new_fs2340()));
    let flash = match (update_image, flash_dump) {
        (Some(path), None) => {
            let bytes = std::fs::read(path)
                .with_context(|| format!("reading FS2340 update {}", path.display()))?;
            let offset = manifest.payload_offset.context("missing payload offset in FS2340 manifest")?;
            let base = manifest.flash_payload_base.context("missing flash offset in FS2340 manifest")?;
            let declared_offset = bytes.get(4..8).map(|field| {
                u32::from_le_bytes(field.try_into().unwrap()) as usize
            });
            if !bytes.starts_with(&[0x76, 0x11, 0, 0])
                || declared_offset != Some(offset)
                || manifest.size != Some(bytes.len())
            {
                bail!("FS2340 update header or length differs from the extraction manifest");
            }
            let payload = bytes.get(offset..).context("FS2340 payload offset is out of range")?;
            if base > 0x0100_0000 || payload.len() > 0x0100_0000 - base {
                bail!("FS2340 payload exceeds the 24-bit flash address space");
            }
            Some(FlashWindow { base, bytes: payload.to_vec() })
        }
        (None, Some(path)) => {
            let bytes = std::fs::read(path)
                .with_context(|| format!("reading FS2340 flash dump {}", path.display()))?;
            if bytes.is_empty() || bytes.len() > 0x0100_0000 {
                bail!("FS2340 flash dump must fit in the 24-bit flash address space");
            }
            Some(FlashWindow { base: 0, bytes })
        }
        (None, None) => None,
        (Some(_), Some(_)) => bail!("select either an FS2340 update image or a flash dump"),
    };
    let panel_gpio = Arc::new(std::sync::atomic::AtomicU16::new(0));
    let mut flash_serial = Fs2340Serial::new(0x0201_6500, 92, irq.clone(), flash);
    flash_serial.attach_panel(panel_gpio.clone());
    let flash_serial = Arc::new(Mutex::new(flash_serial));
    let aux_serial = Arc::new(Mutex::new(Fs2340Serial::new(0x0201_5e00, 90, irq.clone(), None)));
    let gpio = Arc::new(Mutex::new(Fs2340Gpio::new(irq.clone())));
    let mut wlan_host = DwMmc::new_fs2340(irq.clone(), gpio.clone());
    wlan_host.attach_sdio(Sd8782::new_sd8977());
    let adc = Arc::new(Mutex::new(Fs2340Adc::new(irq.clone())));
    let peripherals: [Arc<Mutex<dyn Peripheral>>; 15] = [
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
    ];
    let audio_regs = Arc::new(Mutex::new(Fs2340AudioRegs::new(irq.clone())));
    let audio_dma = Fs2340AudioDma::new(audio_regs.clone(), irq.clone(), memory.audio.clone());
    let audio = Fs2340AudioPort::all(&audio_regs).into_iter().chain([Arc::new(Mutex::new(audio_dma)) as _]);
    let radio = Fs2340RadioPort::all(irq.clone());
    for peripheral in peripherals.into_iter().chain(audio).chain(radio) {
        let map = peripheral.lock().unwrap();
        let region = MemRegion::mmio(map.base_addr(), map.size(), map.name().to_owned(), peripheral.clone());
        memory.add_region(region);
    }

    let mut startup_words: Option<Vec<u32>> = None;
    let mut setup_writes: Vec<(u32, u32)> = Vec::new();
    let mut setup_delays = 0usize;
    let mut module: Option<String> = None;
    let mut loads = 0usize;
    let mut fills = 0usize;
    let mut loaded_bytes = 0usize;
    let mut module_names: Vec<String> = Vec::new();

    for c in &commands {
        match c.tag {
            16 => {
                module = c.module.clone();
                if let Some(m) = &module { if !module_names.contains(m) { module_names.push(m.clone()); } }
            }
            0 => {
                let address = c.address.ok_or_else(|| anyhow!("load without address"))?;
                let off = c.data_offset.ok_or_else(|| anyhow!("load without data_offset"))? as usize;
                let len = c.data_length.or(c.size.map(|s| s as u64)).ok_or_else(|| anyhow!("load without length"))? as usize;
                let end = off.checked_add(len).ok_or_else(|| anyhow!("load offset overflow"))?;
                let data = chain_bin.get(off..end)
                    .ok_or_else(|| anyhow!("load data out of decoded chain: {off:#x}+{len:#x}"))?;
                write_ram(&mut memory, address, data)?;
                loads += 1;
                loaded_bytes += len;
            }
            4 => {
                let address = c.address.ok_or_else(|| anyhow!("fill without address"))?;
                let size = c.size.ok_or_else(|| anyhow!("fill without size"))?;
                fill_ram(&mut memory, address, size, c.value.unwrap_or(0))?;
                fills += 1;
            }
            5 => {
                if let Some(ops) = &c.ops {
                    for op in ops {
                        match op.op.as_str() {
                            "write32" => {
                                if let (Some(a), Some(v)) = (op.address, op.value) {
                                    setup_writes.push((a, v));
                                }
                            }
                            _ => setup_delays += 1,
                        }
                    }
                }
            }
            3 => {
                if let Some(w) = &c.words {
                    if startup_words.is_none() && w.len() == 8 {
                        startup_words = Some(w.clone());
                    }
                }
            }
            other => bail!("unsupported FS2340 loader command tag {other}"),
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

    println!("[FS2340] chain {} ({}), modules={:?}", chain_index, chain.name, module_names);
    println!("[FS2340] loaded {loads} load(s) ({loaded_bytes} bytes), {fills} fill(s), {} setup write(s), {setup_delays} delay/other op(s)",
        setup_writes.len());
    println!("[FS2340] type-3 words: {:08x?}", words);
    for &(t, entry, stack) in &selected {
        println!("[FS2340] starting T{} entry={:#010x} stack={:#010x}", t, entry, stack);
    }
    Ok(cpu)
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
