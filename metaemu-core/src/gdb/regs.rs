//! Register numbering and the target description sent to the client.

use crate::cpu::{MetaCpu, U_A0, U_A1, U_CT, U_D0, U_D1, U_PC, U_TR};
use std::fmt::Write;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Reg { pub name: String, pub unit: u32, pub no: u32 }

const CT: [&str; 32] = [
    "TXENABLE", "TXMODE", "TXSTATUS", "TXRPT", "TXTIMER", "TXL1START", "TXL1END", "TXL1COUNT",
    "TXL2START", "TXL2END", "TXL2COUNT", "TXBPOBITS", "TXMRSIZE", "TXTIMERI", "TXDRCTRL", "TXDRSIZE",
    "TXCATCH0", "TXCATCH1", "TXCATCH2", "TXCATCH3", "TXDEFR", "CT.21", "CT.22", "CT.23",
    "TXAMAREG0", "TXAMAREG1", "TXAMAREG2", "TXAMAREG3", "TXDIVTIME", "TXPRIVEXT", "TXTACTCYC", "TXIDLECYC",
];
const TR: [&str; 8] = ["TXSTAT", "TXMASK", "TXSTATI", "TXMASKI", "TXPOLL", "TXGPIOI", "TXPOLLI", "TXGPIOO"];

/// Registers of the stand-in architecture as META registers, see
/// `Description::I386`. None = no counterpart, reads as zero.
const STAND_IN: [(&str, Option<(u32, u32)>); 16] = [
    ("eax", Some((U_D0, 0))), ("ecx", Some((U_D1, 0))), ("edx", Some((U_D1, 3))), ("ebx", Some((U_D0, 3))),
    ("esp", Some((U_A0, 0))), ("ebp", Some((U_A0, 1))), ("esi", Some((U_D1, 4))), ("edi", Some((U_A1, 0))),
    ("eip", Some((U_PC, 0))), ("eflags", None), ("cs", None), ("ss", None), ("ds", None), ("es", None), ("fs", None), ("gs", None),
];

/// How the target describes itself to GDB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Description {
    /// META registers only, without an architecture name GDB would know.
    Meta,
    /// The same registers as additional registers of an i386 core: a stand-in
    /// for a GDB without META support. Little-endian, 32-bit, and GDB neither
    /// needs to read the instruction at the PC to step or to unwind (compact
    /// code is not readable there) nor simulates single steps with breakpoints.
    I386,
}

pub struct Regs { pub list: Vec<Reg>, description: Description }

impl Regs {
    pub fn new(description: Description) -> Self {
        let mut list = Vec::new();
        let mut add = |name: String, unit, no| list.push(Reg { name, unit, no });
        for (u, unit, count) in [("D0", U_D0, 32), ("D1", U_D1, 32), ("A0", U_A0, 16), ("A1", U_A1, 16)] {
            for n in 0..count { add(format!("{u}.{n}"), unit, n); }
        }
        add("PC".into(), U_PC, 0);
        add("PCX".into(), U_PC, 1);
        for (n, name) in CT.iter().enumerate() { add(name.to_string(), U_CT, n as u32); }
        for (n, name) in TR.iter().enumerate() { add(name.to_string(), U_TR, n as u32); }
        Self { list, description }
    }

    /// Number of registers in a `g` packet.
    pub fn count(&self) -> usize {
        self.list.len() + if self.description == Description::I386 { STAND_IN.len() } else { 0 }
    }

    /// Hex digits of the stand-in's x87 registers, which are only described.
    fn placeholder(&self, n: usize) -> Option<usize> {
        if self.description != Description::I386 { return None; }
        match n.checked_sub(self.count())? { 0..=7 => Some(20), 8..=15 => Some(8), _ => None }
    }

    /// Reply to a `p` packet; 'x' digits mark an unavailable value.
    pub fn read_hex(&self, cpu: &mut MetaCpu, t: usize, n: usize) -> Option<String> {
        self.placeholder(n).map(|len| "x".repeat(len)).or_else(|| self.read(cpu, t, n).map(super::packet::hex_u32))
    }

    /// (unit, number) of protocol register `n`; Some(None) = reads as zero.
    fn locate(&self, n: usize) -> Option<Option<(u32, u32)>> {
        if let Some(r) = self.list.get(n) { return Some(Some((r.unit, r.no))); }
        if n >= self.count() { return None; }
        Some(STAND_IN[n - self.list.len()].1)
    }

    /// Program counters of this description: META's and the stand-in's.
    pub fn pc_indices(&self) -> impl Iterator<Item = usize> {
        let meta = self.list.iter().position(|r| (r.unit, r.no) == (U_PC, 0));
        meta.into_iter().chain((self.description == Description::I386).then(|| self.list.len() + 8))
    }

    pub fn read(&self, cpu: &mut MetaCpu, t: usize, n: usize) -> Option<u32> {
        match self.locate(n)? {
            Some((unit, no)) => cpu.debug_read_reg(t, unit, no),
            None => Some(0),
        }
    }

    pub fn write(&self, cpu: &mut MetaCpu, t: usize, n: usize, v: u32) -> bool {
        match self.locate(n) {
            Some(Some((unit, no))) => cpu.debug_write_reg(t, unit, no, v),
            _ => false,
        }
    }

    pub fn target_xml(&self) -> String {
        let mut x = String::from("<?xml version=\"1.0\"?>\n<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n<target version=\"1.0\">\n");
        if self.description == Description::I386 {
            x += "  <architecture>i386</architecture>\n  <osabi>none</osabi>\n  <feature name=\"org.gnu.gdb.i386.core\">\n";
            for (i, (name, _)) in STAND_IN.iter().enumerate() {
                let ty = match *name { "eip" => "code_ptr", "esp" | "ebp" => "data_ptr", _ => "int32" };
                let _ = writeln!(x, "    <reg name=\"{name}\" bitsize=\"32\" type=\"{ty}\" regnum=\"{}\"/>", self.list.len() + i);
            }
            // GDB insists on the x87 registers. Their values are unavailable.
            for i in 0..8 { let _ = writeln!(x, "    <reg name=\"st{i}\" bitsize=\"80\" type=\"i387_ext\" regnum=\"{}\"/>", self.count() + i); }
            for (i, n) in ["fctrl", "fstat", "ftag", "fiseg", "fioff", "foseg", "fooff", "fop"].iter().enumerate() {
                let _ = writeln!(x, "    <reg name=\"{n}\" bitsize=\"32\" type=\"int\" group=\"float\" regnum=\"{}\"/>", self.count() + 8 + i);
            }
            x += "  </feature>\n";
        }
        x += "  <feature name=\"org.metaemu.meta\">\n";
        for (n, r) in self.list.iter().enumerate() {
            let ty = match (r.unit, r.no) {
                (U_PC, _) => "code_ptr",
                (U_A0 | U_A1, _) => "data_ptr",
                _ => "uint32",
            };
            let group = match r.unit { U_CT | U_TR => "system", _ => "general" };
            let _ = writeln!(x, "    <reg name=\"{}\" bitsize=\"32\" type=\"{ty}\" regnum=\"{n}\" group=\"{group}\"/>", r.name);
        }
        x + "  </feature>\n</target>\n"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbering_is_unique_and_matches_the_description() {
        for d in [Description::Meta, Description::I386] {
            let regs = Regs::new(d);
            let xml = regs.target_xml();
            for (n, r) in regs.list.iter().enumerate() {
                assert!(xml.contains(&format!("<reg name=\"{}\" bitsize=\"32\"", r.name)));
                assert_eq!(xml.matches(&format!("regnum=\"{n}\"")).count(), 1);
                assert_eq!(regs.list.iter().filter(|o| o.name == r.name).count(), 1);
            }
            assert_eq!(xml.contains("<architecture>"), d == Description::I386);
        }
    }

    #[test]
    fn stand_in_registers_alias_the_abi_registers() {
        let regs = Regs::new(Description::I386);
        let base = regs.list.len();
        assert_eq!(regs.count(), base + 16);
        let at = |name: &str| STAND_IN.iter().position(|r| r.0 == name).unwrap() + base;
        assert_eq!(regs.locate(at("esp")), Some(Some((U_A0, 0))));
        assert_eq!(regs.locate(at("eip")), Some(Some((U_PC, 0))));
        assert_eq!(regs.pc_indices().collect::<Vec<_>>(), [96, at("eip")]);
        assert_eq!(regs.locate(at("eflags")), Some(None));
        assert_eq!(regs.locate(regs.count()), None);
        assert_eq!((regs.placeholder(base + 15), regs.placeholder(base + 16), regs.placeholder(base + 24)), (None, Some(20), Some(8)));
        assert_eq!(regs.placeholder(base + 32), None);
        assert_eq!(Regs::new(Description::Meta).pc_indices().collect::<Vec<_>>(), [96]);
    }
}
