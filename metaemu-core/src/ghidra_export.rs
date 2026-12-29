//! Export the decoded FS2340 application image for the Ghidra META module.
//!
//! META has two views of the same memory. Data accesses use storage addresses.
//! Instruction fetches in a MiniM window use execution addresses that advance 4
//! per 16-bit halfword. The two views overlap numerically (for example
//! 0xb3040000 is both T0 data and MiniM code stored at 0x33020000), so the
//! export keeps them in separate address spaces, `code` and `ram`.
//!
//! In the `code` space every 4-byte MiniM slot holds the 32-bit META expansion
//! of the instruction that starts at that halfword. A bitmap marks the slots
//! whose instruction takes two halfwords and therefore 8 bytes of PC space.
//!
//! Output: `fs2340.bin` (all bytes) and `fs2340.map` (one record per line):
//!
//! ```text
//! entry   ADDRESS LABEL                      thread entry point in `code`
//! gp      PREFIX VALUE                       A1GbP while code in blocks PREFIX* runs
//! code    SPACE NAME START LENGTH OFFSET WIDEOFF   WIDEOFF is `-` for plain META
//! data    SPACE NAME START LENGTH OFFSET
//! bss     NAME START LENGTH                  uninitialised RAM
//! io      NAME START LENGTH                  volatile registers
//! alias   NAME START LENGTH TARGET           second address of a `data` or `bss` range
//! ```
//!
//! SPACE is `-` for the resident image or the name of a load overlay. Numbers
//! are hexadecimal without a prefix. WIDEOFF locates one bit per slot, LSB first.

use crate::fs2340::{Cmd, Manifest, RAM_WINDOWS};
use crate::isa::minim;
use anyhow::{Context, Result};
use std::fmt::Write as _;
use std::path::Path;

/// Stored for MiniM instructions that the decoder does not know. Their length
/// is still known, so a disassembler can continue after them. No META
/// instruction uses this word.
const UNKNOWN_WORD: u32 = 0xffff_ff00;

/// Stored in slots that hold erased or no code.
const INVALID_WORD: u32 = 0xffff_ffff;

/// Gaps between loader records up to this size stay inside one block.
const MERGE_GAP: u32 = 0x1000;

/// Selects the uncached alias, which the firmware uses for almost all pointers.
const ALIAS: u32 = 0x8000_0000;

/// Code ranges of V4.5.13 by storage address: chain, name, start, end, MiniM.
/// A text section can be followed by the linker's long jump stubs.
/// The mode follows from counting `MOV PC,D1RtP` in both encodings.
const CODE: &[(usize, &str, u32, u32, bool)] = &[
    (0, "l0_0", 0x3189_5000, 0x3189_9720, false),
    (0, "t0_text", 0x3189_9720, 0x318c_867c, true),
    (0, "lib0_plain", 0x318d_3ac0, 0x318d_4030, false),
    (0, "l0_1", 0x318d_8888, 0x318d_e44c, false),
    (0, "t1_text", 0x3200_0000, 0x321e_f4c8, true),
    (0, "l1_text", 0x3300_0000, 0x3302_e5d0, true),
    (0, "t1_plain", 0x3380_0000, 0x338a_ced8, false),
    (0, "l1_2", 0x33c0_0000, 0x33ce_ed44, false),
    (0, "lib0", 0x8088_0000, 0x8089_0ca4, true),
    (0, "t0_plain", 0x8089_0ca8, 0x8089_4968, false),
    (4, "oly5_text", 0x3701_8798, 0x3702_4614, true),
    (5, "oly6_text", 0x3701_8798, 0x3702_0678, true),
];

/// Global pointer of each thread, by prefix of the code block name. Library
/// code runs on both threads and has none. Set by the startup code of T0 and T1.
const GLOBAL_POINTERS: &[(&str, u32)] =
    &[("t0_", 0xb302_f688), ("l0_", 0xb302_f688), ("t1_", 0xb25d_7fb8), ("l1_", 0xb25d_7fb8)];

const IO: &[(&str, u32, u32)] = &[
    ("io_soc", 0x0200_0000, 0x0002_0000),
    ("io_core", 0x0480_0000, 0x0001_0000),
];

/// First execution address of the MiniM instruction stored at `storage`.
/// Inverse of the METAG_LINPC mapping; `None` if no window reaches it.
fn minim_exec(storage: u32) -> Option<u32> {
    let small = (storage & 0xffe0_0000).wrapping_add((storage & 0x001f_fffe) << 1);
    if storage & 0x001f_ffff < 0x0010_0000 && small & 0x0090_0000 == 0x0090_0000 {
        return Some(small);
    }
    let large = (storage & 0xff80_0000).wrapping_add((storage & 0x007f_fffe) << 1);
    (storage & 0x007f_ffff < 0x0040_0000 && large & 0x0090_0000 != 0x0090_0000).then_some(large)
}

/// Contents of the RAM windows after one loader chain has run.
struct Image {
    windows: Vec<Vec<u8>>,
    /// Loader records: address, size and module.
    records: Vec<(u32, u32, String)>,
    startup: Option<Vec<u32>>,
}

impl Image {
    fn load(dir: &Path, file: &str) -> Result<Self> {
        let bin = std::fs::read(dir.join(file)).with_context(|| format!("reading {file}"))?;
        let commands = std::fs::read(dir.join(file.replace(".bin", ".commands.json")))?;
        let commands: Vec<Cmd> = serde_json::from_slice(&commands)?;
        let windows = RAM_WINDOWS.iter().map(|w| vec![0; w.1 as usize]).collect();
        let mut image = Image { windows, records: Vec::new(), startup: None };
        let mut module = String::new();
        for c in commands {
            match c.tag {
                16 => module = c.module.unwrap_or_default(),
                3 => image.startup = c.words,
                0 | 4 => {
                    let address = c.address.context("loader record without address")?;
                    let size = c.size.context("loader record without size")?;
                    let target = image.slice_mut(address, size)?;
                    if c.tag == 0 {
                        let offset = c.data_offset.context("load without data offset")? as usize;
                        let data = bin.get(offset..offset + size as usize);
                        target.copy_from_slice(data.context("load data outside the chain")?);
                    } else {
                        let pattern = c.value.unwrap_or(0).to_le_bytes();
                        target.iter_mut().enumerate().for_each(|(i, b)| *b = pattern[i % 4]);
                    }
                    image.records.push((address, size, module.clone()));
                }
                _ => {}
            }
        }
        Ok(image)
    }

    fn locate(address: u32, size: u32) -> Result<(usize, std::ops::Range<usize>)> {
        RAM_WINDOWS.iter().enumerate()
            .find(|(_, w)| address >= w.0 && address - w.0 <= w.1 && size <= w.1 - (address - w.0))
            .map(|(n, w)| (n, (address - w.0) as usize..(address - w.0 + size) as usize))
            .with_context(|| format!("{address:#010x}+{size:#x} is outside the RAM windows"))
    }

    fn slice(&self, address: u32, size: u32) -> Result<&[u8]> {
        let (n, range) = Self::locate(address, size)?;
        Ok(&self.windows[n][range])
    }

    fn slice_mut(&mut self, address: u32, size: u32) -> Result<&mut [u8]> {
        let (n, range) = Self::locate(address, size)?;
        Ok(&mut self.windows[n][range])
    }
}

struct Block {
    name: String,
    start: u32,
    end: u32,
}

/// Merge loader records into contiguous blocks, one run per module.
fn merge(records: &[(u32, u32, String)]) -> Vec<Block> {
    let mut sorted: Vec<_> = records.iter().filter(|r| r.1 != 0).collect();
    sorted.sort_by_key(|r| r.0);
    let mut out: Vec<Block> = Vec::new();
    for (start, size, module) in sorted {
        let end = start + size;
        match out.last_mut() {
            Some(b) if *start < b.end => b.end = b.end.max(end),
            Some(b) if b.name == *module && start - b.end <= MERGE_GAP => b.end = end,
            _ => out.push(Block { name: module.clone(), start: *start, end }),
        }
    }
    out
}

fn module_name(module: &str) -> &str {
    module.trim_end_matches(".elf").trim_start_matches("meta_").trim_start_matches('_')
}

/// Append the expansion of the MiniM code in `text`, then its width bitmap.
/// Returns the offset of the bitmap.
fn expand(text: &[u8], bytes: &mut Vec<u8>) -> usize {
    let halfwords: Vec<u16> = text.chunks_exact(2).map(|b| u16::from_le_bytes([b[0], b[1]])).collect();
    let mut wide = vec![0u8; halfwords.len().div_ceil(8)];
    for (slot, &first) in halfwords.iter().enumerate() {
        let second = halfwords.get(slot + 1).copied();
        match minim::decode_htp(first, second) {
            Some((word, halves)) => {
                bytes.extend_from_slice(&word.to_le_bytes());
                if halves == 2 { wide[slot / 8] |= 1 << (slot % 8); }
            }
            None if first == 0xffff => bytes.extend_from_slice(&INVALID_WORD.to_le_bytes()),
            None => {
                bytes.extend_from_slice(&UNKNOWN_WORD.to_le_bytes());
                if minim::instruction_words(first) == 2 { wide[slot / 8] |= 1 << (slot % 8); }
            }
        }
    }
    let offset = bytes.len();
    bytes.extend_from_slice(&wide);
    offset
}

/// Write `fs2340.bin` and `fs2340.map` for `extracted` into `out`.
pub fn export(extracted: &Path, out: &Path) -> Result<()> {
    let manifest: Manifest = serde_json::from_slice(&std::fs::read(extracted.join("manifest.json"))?)?;
    let mut bytes: Vec<u8> = Vec::new();
    let mut map = String::new();
    let mut resident = Vec::new();

    for (index, chain) in manifest.chains.iter().enumerate() {
        let image = Image::load(extracted, &chain.file)?;
        let space = if index == 0 {
            let words = image.startup.as_ref().filter(|w| w.len() == 8).context("no startup record")?;
            writeln!(map, "entry {:x} T0_start", words[6])?;
            writeln!(map, "entry {:x} T1_start", words[2])?;
            for (prefix, value) in GLOBAL_POINTERS { writeln!(map, "gp {prefix} {value:x}")?; }
            "-".to_string()
        } else {
            let first = image.records.first().with_context(|| format!("{} is empty", chain.name))?;
            module_name(&first.2).to_uppercase()
        };

        for &(_, name, start, end, minim) in CODE.iter().filter(|c| c.0 == index) {
            bytes.resize(bytes.len().next_multiple_of(4), 0);
            let offset = bytes.len();
            let text = image.slice(start, end - start)?;
            if minim {
                let exec = minim_exec(start | ALIAS)
                    .with_context(|| format!("{name} is outside the MiniM windows"))?;
                let wide = expand(text, &mut bytes);
                writeln!(map, "code {space} {name} {exec:x} {:x} {offset:x} {wide:x}", wide - offset)?;
            } else {
                bytes.extend_from_slice(text);
                writeln!(map, "code {space} {name} {:x} {:x} {offset:x} -", start | ALIAS, end - start)?;
            }
        }

        for (n, block) in merge(&image.records).iter().enumerate() {
            let length = block.end - block.start;
            let name = module_name(&block.name);
            writeln!(map, "data {space} {name}_{n} {:x} {length:x} {:x}", block.start | ALIAS, bytes.len())?;
            bytes.extend_from_slice(image.slice(block.start, length)?);
            if index == 0 { resident.push((block.start, block.end)); }
        }
    }

    // RAM that the loader leaves untouched: heap, stacks and work buffers.
    for &(base, size, name) in RAM_WINDOWS {
        let mut at = base;
        let window_end = base + size;
        let name = name.trim_start_matches("fs2340_");
        let ends = resident.iter().copied().filter(|r| r.0 >= base && r.0 < window_end);
        for (n, (start, end)) in ends.chain([(window_end, window_end)]).enumerate() {
            if start > at { writeln!(map, "bss {name}_{n} {:x} {:x}", at | ALIAS, start - at)?; }
            at = end;
        }
        if base & ALIAS == 0 {
            writeln!(map, "alias {name}_cached {base:x} {size:x} {:x}", base | ALIAS)?;
        }
    }
    for (name, start, length) in IO { writeln!(map, "io {name} {start:x} {length:x}")?; }

    std::fs::create_dir_all(out)?;
    std::fs::write(out.join("fs2340.bin"), &bytes)?;
    std::fs::write(out.join("fs2340.map"), &map)?;
    println!("[GHIDRA] {} bytes, {} map records -> {}", bytes.len(), map.lines().count(), out.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn storage_maps_to_documented_execution_addresses() {
        assert_eq!(minim_exec(0xb189_9720), Some(0xb193_2e40));
        assert_eq!(minim_exec(0xb200_1000), Some(0xb200_2000));
        assert_eq!(minim_exec(0x8088_0000), Some(0x8090_0000));
        assert_eq!(minim_exec(0xb253_a320), None);
    }

    #[test]
    fn expansion_marks_two_halfword_slots() {
        // MOVT D1RtP,#0x1000 (two halfwords), then LSL D0FrT,D0Ar2,D0.5.
        let text = [0x01, 0xc1, 0x02, 0x0e, 0x74, 0x52];
        let mut bytes = Vec::new();
        let wide = expand(&text, &mut bytes);
        assert_eq!(wide, 12);
        assert_eq!(bytes[..4], 0x0320_8005u32.to_le_bytes());
        assert_eq!(bytes[8..12], 0x5020_ca00u32.to_le_bytes());
        assert_eq!(bytes[12] & 0b101, 0b001);
    }
}
