//! FS2340 (Venice X) HLE loader.
//!
//! Loads the decoded module/command output produced by
//! `frontier-fs2340/tools/extract_fs2340_modules.py` into a RAM-only machine
//! and starts one of the two startup threads described by the chain-0 type-3
//! record. This skips the unavailable flash bootloader while exercising the
//! real META/MiniM code of the application image.

use crate::cpu::MetaCpu;
use crate::memory::{MemRegion, Memory};
use crate::peripherals::{
    fs2340_adc::Fs2340Adc, fs2340_reset_bank::Fs2340ResetBank, fs2340_startup::Fs2340Startup,
    Peripheral, SystemIrqController,
};
use anyhow::{anyhow, bail, Context, Result};
use serde::Deserialize;
use std::path::Path;
use std::sync::{Arc, Mutex};

#[derive(Debug, Deserialize)]
struct Manifest {
    chains: Vec<ChainInfo>,
}

#[derive(Debug, Deserialize)]
struct ChainInfo {
    name: String,
    file: String,
}

#[derive(Debug, Deserialize)]
struct SetupOp {
    op: String,
    #[serde(default)]
    address: Option<u32>,
    #[serde(default)]
    value: Option<u32>,
}

#[derive(Debug, Deserialize)]
struct Cmd {
    tag: u32,
    #[serde(default)]
    arg: Option<u32>,
    #[serde(default)]
    length: Option<usize>,
    #[serde(default)]
    payload_hex: Option<String>,
    #[serde(default)]
    ops: Option<Vec<SetupOp>>,
    #[serde(default, rename = "u32")]
    words: Option<Vec<u32>>,
    #[serde(default)]
    module: Option<String>,
    #[serde(default)]
    address: Option<u32>,
    #[serde(default)]
    size: Option<u32>,
    #[serde(default)]
    value: Option<u32>,
    #[serde(default)]
    data_offset: Option<u64>,
    #[serde(default)]
    data_length: Option<u64>,
}

/// Add the RAM windows needed by the FS2340 application image.
fn add_fs2340_ram(memory: &mut Memory) {
    const WINDOWS: &[(u32, u32, &str)] = &[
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
    for &(base, size, name) in WINDOWS {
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

    let mut memory = Memory::with_audio_path(crate::audio::AudioPath::Off);
    memory.fs2340 = true;
    add_fs2340_ram(&mut memory);
    let peripherals: [Arc<Mutex<dyn Peripheral>>; 3] = [
        Arc::new(Mutex::new(Fs2340Adc::default())),
        Arc::new(Mutex::new(Fs2340Startup::default())),
        Arc::new(Mutex::new(Fs2340ResetBank::default())),
    ];
    for peripheral in peripherals {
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

    let irq = Arc::new(Mutex::new(SystemIrqController::new()));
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
