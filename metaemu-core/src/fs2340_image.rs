//! FS2340 update file (`ir-?ui-FS2340-....isu.bin`): the application image.
//!
//! Does what the flash boot loader does when it reads the application: walks the
//! block table, unpacks the blocks and splits them into loader commands.
//!
//! Layout (little endian):
//!   0x00  0x1176, header length 124, 1
//!   0x0c  version text, 0x2c product name, 0x6c MD5 of everything after the header
//!   0x7c  flash contents from FLASH_BASE on: image name, "enco" at 0xfc, block
//!         table at 0x10c, blocks
//! Table entry: id, flash address, packed size, id of the next block, unpacked
//! size; id 0 ends the table. A block is 0x63, DEFLATE data with the bits of each
//! byte taken from the top, and a CRC-16. Blocks that are linked form a chain:
//! chain 0 is the resident application, the others are overlays.

use crate::isu::{crc16, md5};
use anyhow::{bail, ensure, Context, Result};
use std::collections::{BTreeMap, HashSet};
use std::ops::Range;
use std::path::Path;

const HEADER: usize = 124;
/// Flash address of the first byte after the header.
pub const FLASH_BASE: usize = 0x12000;
const TABLE: usize = HEADER + 0x90;
const MAX_BLOCK: usize = 20480;

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Command {
    /// Tag 16: name of the module that the next records belong to.
    Module(String),
    /// Tag 0: copy these bytes of the chain to an address.
    Load { address: u32, data: Range<usize> },
    /// Tag 4: fill memory with a word.
    Fill { address: u32, size: u32, value: u32 },
    /// Tag 5: register writes of the hardware set-up.
    Setup(Vec<(u32, u32)>),
    /// Tag 3: stacks and entry points.
    Startup(Vec<u32>),
}

#[derive(Clone)]
pub(crate) struct Chain {
    pub(crate) name: String,
    pub(crate) data: Vec<u8>,
    pub(crate) commands: Vec<Command>,
}

/// A checked and unpacked update file.
#[derive(Clone)]
pub struct UpdateImage {
    pub version: String,
    /// For example `ir-mmi-FS2340-0000-0082`.
    pub product: String,
    /// Flash contents from FLASH_BASE on.
    pub(crate) flash: Vec<u8>,
    pub(crate) chains: Vec<Chain>,
}

fn word(bytes: &[u8], at: usize) -> Result<u32> {
    let field = bytes.get(at..at + 4).context("truncated")?;
    Ok(u32::from_le_bytes(field.try_into().unwrap()))
}

fn text(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).trim().to_string()
}

/// Whether `bytes` starts like an FS2340 update (the FS2026 has the same header).
pub fn is_fs2340_update(bytes: &[u8]) -> bool {
    bytes.len() > TABLE && bytes.starts_with(&[0x76, 0x11, 0, 0]) && text(&bytes[0x2c..0x6c]).contains("-FS2340-")
}

/// The same for a file; false if it cannot be read.
pub fn is_fs2340_update_file(path: &Path) -> bool {
    use std::io::Read;
    let mut head = Vec::new();
    std::fs::File::open(path).and_then(|f| f.take(TABLE as u64 + 1).read_to_end(&mut head)).is_ok()
        && is_fs2340_update(&head)
}

impl UpdateImage {
    pub fn open(path: &Path) -> Result<Self> {
        let bytes = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
        Self::parse(&bytes).with_context(|| format!("unpacking {}", path.display()))
    }

    pub fn parse(file: &[u8]) -> Result<Self> {
        ensure!(is_fs2340_update(file), "this is not an FS2340 update file");
        ensure!(word(file, 4)? as usize == HEADER, "unexpected header length");
        ensure!(md5(&file[HEADER..]) == file[HEADER - 16..HEADER], "checksum mismatch, the file is damaged");
        ensure!(&file[HEADER + 0x80..HEADER + 0x84] == b"enco", "no block index");

        // Blocks by id, with the id of the next one; heads in table order.
        let mut blocks: BTreeMap<u32, (Vec<u8>, u32)> = BTreeMap::new();
        let mut order = Vec::new();
        for entry in (TABLE..).step_by(20) {
            let id = word(file, entry)?;
            if id == 0 { break; }
            let (address, packed) = (word(file, entry + 4)? as usize, word(file, entry + 8)? as usize);
            let (next, size) = (word(file, entry + 12)?, word(file, entry + 16)? as usize);
            let block = unpack_block(file, address, packed, size).with_context(|| format!("block {id:#x}"))?;
            ensure!(blocks.insert(id, (block, next)).is_none(), "block {id:#x} is listed twice");
            order.push(id);
        }
        let linked: HashSet<u32> = blocks.values().map(|b| b.1).collect();
        let mut chains = Vec::new();
        for &head in order.iter().filter(|id| !linked.contains(id)) {
            let mut chain = Chain { name: format!("chain{}_id{head:08x}", chains.len()), data: Vec::new(), commands: Vec::new() };
            let mut id = head;
            // Taking the blocks out also ends the walk if two chains merge.
            while let Some((block, next)) = blocks.remove(&id) {
                parse_commands(&block, chain.data.len(), &mut chain.commands).with_context(|| format!("block {id:#x}"))?;
                chain.data.extend_from_slice(&block);
                id = next;
            }
            chains.push(chain);
        }
        ensure!(blocks.is_empty(), "blocks that belong to no chain");
        ensure!(!chains.is_empty(), "no blocks");
        Ok(Self {
            version: text(&file[0x0c..0x2c]),
            product: text(&file[0x2c..0x6c]),
            flash: file[HEADER..].to_vec(),
            chains,
        })
    }
}

fn unpack_block(file: &[u8], address: usize, packed: usize, size: usize) -> Result<Vec<u8>> {
    ensure!(packed > 1 && size > 0 && size <= MAX_BLOCK, "invalid size");
    let start = address.checked_sub(FLASH_BASE).context("invalid address")? + HEADER;
    let block = file.get(start..start + packed + 2).context("outside the file")?;
    ensure!(block[0] == 0x63, "wrong marker");
    let (data, crc) = block[1..].split_at(packed - 1);
    ensure!((!crc16(data)).to_be_bytes() == *crc, "checksum mismatch");
    let out = inflate(data, size)?;
    ensure!(out.len() == size, "unpacks to {} bytes instead of {size}", out.len());
    Ok(out)
}

/// Commands do not cross blocks. `base` is the offset of the block in its chain.
fn parse_commands(block: &[u8], base: usize, out: &mut Vec<Command>) -> Result<()> {
    let mut at = 0;
    while at < block.len() {
        let (tag, arg, third) = (word(block, at)?, word(block, at + 4)?, word(block, at + 8)?);
        match (tag, arg) {
            (0, 4) => {
                let size = word(block, at + 12)? as usize;
                let start = at + 16;
                ensure!(size <= block.len() - start, "a load crosses the block end");
                out.push(Command::Load { address: third, data: base + start..base + start + size });
                at = start + size;
            }
            (4, 8) => {
                out.push(Command::Fill { address: third, size: word(block, at + 12)?, value: word(block, at + 16)? });
                at += 20;
            }
            (3 | 5 | 16, _) => {
                let start = at + 12;
                ensure!(third as usize <= block.len() - start, "a record crosses the block end");
                let payload = &block[start..start + third as usize];
                out.push(match tag {
                    3 => Command::Startup(payload.chunks_exact(4).map(|w| u32::from_le_bytes(w.try_into().unwrap())).collect()),
                    5 => Command::Setup(parse_setup(payload)?),
                    _ => Command::Module(text(payload.get(4..).context("module record without a name")?)),
                });
                at = start + third as usize;
            }
            _ => bail!("unknown loader command {tag}/{arg}"),
        }
    }
    Ok(())
}

/// Set-up script: 2 = write a word, 0 = delay (or similar), which is skipped.
fn parse_setup(payload: &[u8]) -> Result<Vec<(u32, u32)>> {
    let (mut at, mut writes) = (0, Vec::new());
    while at < payload.len() {
        match word(payload, at)? {
            2 => { writes.push((word(payload, at + 4)?, word(payload, at + 8)?)); at += 12; }
            0 => { word(payload, at + 4)?; at += 8; }
            other => bail!("unknown set-up record {other}"),
        }
    }
    Ok(writes)
}

/// Bits of each byte from the top, numbers with the high bit first.
struct Bits<'a> { data: &'a [u8], at: usize }

impl Bits<'_> {
    fn get(&mut self, count: usize) -> Result<usize> {
        let mut value = 0;
        for _ in 0..count {
            let byte = *self.data.get(self.at / 8).context("packed data ends early")?;
            value = value << 1 | (byte >> (7 - self.at % 8) & 1) as usize;
            self.at += 1;
        }
        Ok(value)
    }
}

/// Canonical Huffman code: number of codes per length, and symbols in code order.
struct Huffman { counts: [usize; 16], symbols: Vec<usize> }

impl Huffman {
    fn new(lengths: &[usize]) -> Self {
        let mut counts = [0; 16];
        for &l in lengths { counts[l] += 1; }
        counts[0] = 0;
        let mut symbols: Vec<usize> = (0..lengths.len()).filter(|&s| lengths[s] != 0).collect();
        symbols.sort_by_key(|&s| lengths[s]);
        Self { counts, symbols }
    }

    fn read(&self, bits: &mut Bits) -> Result<usize> {
        let (mut code, mut first, mut index) = (0, 0, 0);
        for count in &self.counts[1..] {
            code = code << 1 | bits.get(1)?;
            if code < first + count { return self.symbols.get(index + code - first).copied().context("bad code"); }
            index += count;
            first = (first + count) << 1;
        }
        bail!("bad code")
    }
}

/// DEFLATE (RFC 1951) except for the bit order.
fn inflate(data: &[u8], limit: usize) -> Result<Vec<u8>> {
    const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
    let mut bits = Bits { data, at: 0 };
    let mut out: Vec<u8> = Vec::with_capacity(limit);
    loop {
        let last = bits.get(1)? == 1;
        let (literals, distances) = match bits.get(2)? {
            0 => {
                bits.at = bits.at.next_multiple_of(8);
                let (count, inverse) = (bits.get(16)?, bits.get(16)?);
                ensure!(count ^ inverse == 0xffff, "bad stored length");
                ensure!(out.len() + count <= limit, "too much data");
                for _ in 0..count { out.push(bits.get(8)? as u8); }
                if last { break; }
                continue;
            }
            1 => {
                let lengths: Vec<usize> = (0..288).map(|s| match s { 0..=143 => 8, 144..=255 => 9, 256..=279 => 7, _ => 8 }).collect();
                (Huffman::new(&lengths), Huffman::new(&[5; 32]))
            }
            2 => {
                let (literals, distances, count) = (bits.get(5)? + 257, bits.get(5)? + 1, bits.get(4)? + 4);
                let mut lengths = [0; 19];
                for &at in &ORDER[..count] { lengths[at] = bits.get(3)?; }
                let code = Huffman::new(&lengths);
                let mut lengths = Vec::new();
                while lengths.len() < literals + distances {
                    let (value, repeat) = match code.read(&mut bits)? {
                        16 => (*lengths.last().context("nothing to repeat")?, bits.get(2)? + 3),
                        17 => (0, bits.get(3)? + 3),
                        18 => (0, bits.get(7)? + 11),
                        length => (length, 1),
                    };
                    lengths.resize(lengths.len() + repeat, value);
                }
                ensure!(lengths.len() == literals + distances, "bad code lengths");
                (Huffman::new(&lengths[..literals]), Huffman::new(&lengths[literals..]))
            }
            _ => bail!("bad block type"),
        };
        loop {
            let symbol = literals.read(&mut bits)?;
            if symbol == 256 { break; }
            if symbol < 256 {
                ensure!(out.len() < limit, "too much data");
                out.push(symbol as u8);
                continue;
            }
            let length = match symbol - 257 {
                n @ 0..=7 => n + 3,
                28 => 258,
                n @ 8..=27 => { let extra = n / 4 - 1; ((4 + n % 4) << extra) + 3 + bits.get(extra)? }
                _ => bail!("bad length"),
            };
            let distance = match distances.read(&mut bits)? {
                n @ 0..=3 => n + 1,
                n @ 4..=29 => { let extra = n / 2 - 1; ((2 + n % 2) << extra) + 1 + bits.get(extra)? }
                _ => bail!("bad distance"),
            };
            ensure!(distance <= out.len(), "distance before the start");
            ensure!(out.len() + length <= limit, "too much data");
            for _ in 0..length { out.push(out[out.len() - distance]); }
        }
        if last { break; }
    }
    ensure!(data.len() - bits.at.div_ceil(8) == 0, "bytes after the packed data");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Packer { bytes: Vec<u8>, used: usize }

    impl Packer {
        fn put(&mut self, value: usize, count: usize) {
            for n in (0..count).rev() {
                if self.used % 8 == 0 { self.bytes.push(0); }
                *self.bytes.last_mut().unwrap() |= ((value >> n & 1) as u8) << (7 - self.used % 8);
                self.used += 1;
            }
        }
        /// Fixed code of a literal below 144.
        fn literal(&mut self, value: u8) { self.put(0x30 + value as usize, 8); }
    }

    fn stored(data: &[u8]) -> Vec<u8> {
        let mut p = Packer::default();
        p.put(0b100, 3);
        p.used = 8;
        p.put(data.len(), 16);
        p.put(data.len() ^ 0xffff, 16);
        for &b in data { p.put(b as usize, 8); }
        p.bytes
    }

    fn words(w: &[u32]) -> Vec<u8> { w.iter().flat_map(|w| w.to_le_bytes()).collect() }

    /// Update file made of (id, next, unpacked contents).
    fn update(blocks: &[(u32, u32, Vec<u8>)]) -> Vec<u8> {
        let mut file = vec![0; TABLE];
        file[..12].copy_from_slice(&words(&[0x1176, HEADER as u32, 1]));
        file[0x0c..0x10].copy_from_slice(b"V1.2");
        file[0x2c..0x43].copy_from_slice(b"ir-mmi-FS2340-0000-0082");
        file[HEADER + 0x80..HEADER + 0x84].copy_from_slice(b"enco");
        let mut address = TABLE + 20 * blocks.len() + 4 - HEADER + FLASH_BASE;
        let mut packed = Vec::new();
        for (id, next, data) in blocks {
            let body = stored(data);
            file.extend(words(&[*id, address as u32, body.len() as u32 + 1, *next, data.len() as u32]));
            packed.push(0x63);
            packed.extend(&body);
            packed.extend((!crc16(&body)).to_be_bytes());
            address += body.len() + 3;
        }
        file.extend([0; 4]);
        file.extend(packed);
        let sum = md5(&file[HEADER..]);
        file[HEADER - 16..HEADER].copy_from_slice(&sum);
        file
    }

    fn sample() -> Vec<u8> {
        let module = [words(&[16, 0, 8, 0]), b"app\0".to_vec()].concat();
        let load = [words(&[0, 4, 0x3200_0000, 4]), b"code".to_vec()].concat();
        let fill = words(&[4, 8, 0x3200_1000, 64, 7]);
        let setup = words(&[5, 0, 20, 2, 0x0201_0000, 9, 0, 100]);
        let startup = words(&[3, 0, 32, 1, 2, 3, 4, 5, 6, 7, 8]);
        update(&[(10, 11, [module, load].concat()), (20, 0, fill), (11, 0, [setup, startup].concat())])
    }

    #[test]
    fn reads_chains_and_commands() {
        let image = UpdateImage::parse(&sample()).unwrap();
        assert_eq!((image.version.as_str(), image.product.as_str()), ("V1.2", "ir-mmi-FS2340-0000-0082"));
        assert_eq!(image.chains.len(), 2);
        let c = &image.chains[0];
        assert_eq!(c.name, "chain0_id0000000a");
        assert_eq!(c.commands[0], Command::Module("app".into()));
        let Command::Load { address: 0x3200_0000, data } = &c.commands[1] else { panic!() };
        assert_eq!(&c.data[data.clone()], b"code");
        assert_eq!(c.commands[2], Command::Setup(vec![(0x0201_0000, 9)]));
        assert_eq!(c.commands[3], Command::Startup(vec![1, 2, 3, 4, 5, 6, 7, 8]));
        assert_eq!(image.chains[1].commands, [Command::Fill { address: 0x3200_1000, size: 64, value: 7 }]);
    }

    #[test]
    fn rejects_damaged_files() {
        let good = sample();
        for at in [HEADER + 0x81, TABLE + 4, good.len() - 5] {
            let mut bad = good.clone();
            bad[at] ^= 1;
            assert!(UpdateImage::parse(&bad).is_err());
        }
        // With a matching MD5 the block checksum still notices.
        let mut bad = good.clone();
        let at = bad.len() - 5;
        bad[at] ^= 1;
        let sum = md5(&bad[HEADER..]);
        bad[HEADER - 16..HEADER].copy_from_slice(&sum);
        assert!(format!("{:#}", UpdateImage::parse(&bad).err().unwrap()).contains("checksum"));
        for end in 0..good.len() { assert!(UpdateImage::parse(&good[..end]).is_err()); }
    }

    #[test]
    fn unpacks_repeats_with_the_fixed_code() {
        let mut p = Packer::default();
        p.put(0b101, 3); // last block, fixed code
        for b in b"abc" { p.literal(*b); }
        p.put(265 - 256, 7); // length 11 or 12, one extra bit
        p.put(1, 1);
        p.put(2, 5); // distance 3
        p.put(0, 7); // end
        assert_eq!(inflate(&p.bytes, 100).unwrap(), b"abcabcabcabcabc");
        assert!(inflate(&p.bytes, 14).is_err());
        assert!(inflate(&p.bytes[..3], 100).is_err());
        p.bytes.push(0);
        assert!(inflate(&p.bytes, 100).is_err());
    }
}
