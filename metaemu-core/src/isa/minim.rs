//! MiniM (META 2.x compact 16/32-bit instruction) decoder.
//!
//! The 114-entry expansion table and decoding algorithm are ported from
//! Imagination's public QEMU fork `github.com/img-meta/qemu`, branch
//! `meta-v1.3.1` (`target-meta/minim.h` and `target-meta/translate.c`,
//! GPL-2.0-or-later). A MiniM instruction expands to exactly one ordinary
//! 32-bit META core instruction; the existing `isa::OPTAB` decoder then
//! decodes that core word.
//!
//! MiniM storage is a stream of little-endian 16-bit halfwords. A halfword
//! with bits 15..12 == 0xb is a "long" instruction (2 halfwords); a halfword
//! >= 0xc000 is an "extended" instruction (2 halfwords); everything else is a
//! 1-halfword instruction. In PC space a 1-halfword instruction occupies 4
//! bytes and a 2-halfword instruction occupies 8 bytes.

#[derive(Clone, Copy)]
struct MinimDesc {
    prefix: u16,
    core_mask: u32,
    se_msb: i32,
    se_bits: i32,
    se_bit: i32,
    core_val: u32,
    enc_core: u32,
    ext_mask: u32,
    ext_val: u32,
    enc_ext: u32,
    copy_bits: i32,
    copy_src: i32,
    copy_dst: i32,
    dmc: u16,
    dvc: u16,
    dme: u16,
    dve: u16,
    dml: u16,
    dvl: u16,
}

static TABLE: [MinimDesc; 114] = [
    MinimDesc { prefix: 0x0000, core_mask: 0xfec631fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x00000000, enc_core: 0x0339ce04, ext_mask: 0xf6c00000, ext_val: 0x00000000, enc_ext: 0x0c0631fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x0000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x0000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x02000000, enc_core: 0x033800fe, ext_mask: 0xf6c00000, ext_val: 0x02000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x0800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x0000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xf6060000, ext_val: 0x04000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x0000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x0000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xf6060000, ext_val: 0x06000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x0800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x1000, core_mask: 0xfec631fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x10000000, enc_core: 0x0339ce04, ext_mask: 0xf6c00000, ext_val: 0x10000000, enc_ext: 0x0c0631fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x1000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x1000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x12000000, enc_core: 0x033800fe, ext_mask: 0xf6c00000, ext_val: 0x12000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x1800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x1000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xf6060000, ext_val: 0x14000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x1000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x1000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xf6060000, ext_val: 0x16000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x1800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x2000, core_mask: 0xfec631fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x20000000, enc_core: 0x0339ce04, ext_mask: 0xf6c00000, ext_val: 0x20000000, enc_ext: 0x0c0631fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x2000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x2000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x22000000, enc_core: 0x033800fe, ext_mask: 0xf6c00000, ext_val: 0x22000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x2800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x2000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xf6060000, ext_val: 0x24000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x2000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x2000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xf6060000, ext_val: 0x26000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x2800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x3000, core_mask: 0xfec631fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x30000000, enc_core: 0x0339ce04, ext_mask: 0xf6c00000, ext_val: 0x30000000, enc_ext: 0x0c0631fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x3000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x3000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x32000000, enc_core: 0x033800fe, ext_mask: 0xf6c00000, ext_val: 0x32000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x3800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x3000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xf6060000, ext_val: 0x34000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x3000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x3000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xf6060000, ext_val: 0x36000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x3800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x4000, core_mask: 0xfec631fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x40000000, enc_core: 0x0339ce04, ext_mask: 0xf6c00000, ext_val: 0x40000000, enc_ext: 0x0c0631fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x4000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x4000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x42000000, enc_core: 0x033800fe, ext_mask: 0xf6c00000, ext_val: 0x42000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x4800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xf6060000, ext_val: 0x44000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x4000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xf6060000, ext_val: 0x46000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x4800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0xfec7313f, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x50000000, enc_core: 0x0338cec0, ext_mask: 0xf6c00000, ext_val: 0x50000000, enc_ext: 0x0c07313f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0xfec7c13f, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x52000000, enc_core: 0x03383ec0, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 3, copy_src: 19, copy_dst: 14, dmc: 0xf800, dvc: 0x5800, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x03383ec0, ext_mask: 0xf6c00000, ext_val: 0x52000000, enc_ext: 0x0c07c13f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0338cec0, ext_mask: 0xf6060020, ext_val: 0x54000020, enc_ext: 0x0cc1313f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5000, dme: 0xd020, dve: 0xd020, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x03383ec0, ext_mask: 0xf6060020, ext_val: 0x56000020, enc_ext: 0x0cc1c13f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5800, dme: 0xd020, dve: 0xd020, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0338cec0, ext_mask: 0xf6060020, ext_val: 0x54000000, enc_ext: 0x0cc1313f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5000, dme: 0xd020, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x5000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x03383ec0, ext_mask: 0xf6060020, ext_val: 0x56000000, enc_ext: 0x0cc1c13f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x5800, dme: 0xd020, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x6000, core_mask: 0xfec631bf, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x60000000, enc_core: 0x0339ce40, ext_mask: 0xfec00000, ext_val: 0x60000000, enc_ext: 0x0c0631bf, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x6000, dme: 0xf000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x6000, core_mask: 0xfec7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x62000000, enc_core: 0x033800fe, ext_mask: 0xfec00000, ext_val: 0x62000000, enc_ext: 0x0c07ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x6800, dme: 0xf000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x6000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339ce01, ext_mask: 0xfe060000, ext_val: 0x64000000, enc_ext: 0x0cc031fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x6000, dme: 0xf000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x6000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0339c1c1, ext_mask: 0xfe060000, ext_val: 0x66000000, enc_ext: 0x0cc03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf800, dvc: 0x6800, dme: 0xf000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0xf6fe01fe, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x70000000, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000000, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0xf6c7ff07, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x72000000, enc_core: 0x0b3800fa, ext_mask: 0xf6c00000, ext_val: 0x72000000, enc_ext: 0x0407ff05, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7400, dme: 0xe000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6060000, ext_val: 0x74000000, enc_ext: 0x04f801fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe000, dve: 0xe000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b19c1c1, ext_mask: 0xf6060000, ext_val: 0x76000000, enc_ext: 0x04e03e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7400, dme: 0xe000, dve: 0xe000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000004, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc002, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000008, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc004, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000020, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc010, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000024, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc012, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x70000028, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc014, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x7000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b01fe01, ext_mask: 0xf6c001fe, ext_val: 0x7000002c, enc_ext: 0x043e01fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x7000, dme: 0xe0ff, dve: 0xc016, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x8000, core_mask: 0xf6e319fb, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0x80000000, enc_core: 0x0b1ce604, ext_mask: 0xf6c00000, ext_val: 0x80000000, enc_ext: 0x042319fb, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x8000, dme: 0xe000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x8000, core_mask: 0xf6e7ff03, se_msb: 18, se_bits: 11, se_bit: 1, core_val: 0x82000000, enc_core: 0x0b1800fe, ext_mask: 0xf6600000, ext_val: 0x82000000, enc_ext: 0x0487ff01, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x8400, dme: 0xe000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x8000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b1ce601, ext_mask: 0xf6c00000, ext_val: 0x84000000, enc_ext: 0x042319fe, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x8000, dme: 0xe000, dve: 0xe000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x8000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0b1cc1c1, ext_mask: 0xf6c00000, ext_val: 0x86000000, enc_ext: 0x04233e3e, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xf400, dvc: 0x8400, dme: 0xe000, dve: 0xe000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9400, core_mask: 0xffff801f, se_msb: 23, se_bits: 9, se_bit: -1, core_val: 0xa0000000, enc_core: 0x00007fe0, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0x9400, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9000, core_mask: 0xffffffff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa0fffffe, enc_core: 0x000003ff, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffff, dvc: 0x93fe, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9000, core_mask: 0xfffffc01, se_msb: 23, se_bits: 14, se_bit: -1, core_val: 0xa0000000, enc_core: 0x000003ff, ext_mask: 0xff000001, ext_val: 0xa0000000, enc_ext: 0x00fffc00, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc01, dvc: 0x9000, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9000, core_mask: 0xfffffc01, se_msb: 23, se_bits: 14, se_bit: -1, core_val: 0xa0000001, enc_core: 0x000003ff, ext_mask: 0xff000001, ext_val: 0xa0000001, enc_ext: 0x00fffc00, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc01, dvc: 0x9001, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9800, core_mask: 0xffff801f, se_msb: 23, se_bits: 9, se_bit: -1, core_val: 0xab000014, enc_core: 0x00007fe0, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0x9800, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9800, core_mask: 0x00000000, se_msb: 23, se_bits: 9, se_bit: -1, core_val: 0xffffffff, enc_core: 0x00007fe0, ext_mask: 0xff000000, ext_val: 0xab000000, enc_ext: 0x00ff801f, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0x9800, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d00, core_mask: 0xffc73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000460, enc_core: 0x0038cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d01, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d80, core_mask: 0xffc73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000480, enc_core: 0x0038cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d81, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d00, core_mask: 0xffc73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000860, enc_core: 0x0038cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d02, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d80, core_mask: 0xffc73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000880, enc_core: 0x0038cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d82, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d00, core_mask: 0xffe63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000c20, enc_core: 0x0019cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d03, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d80, core_mask: 0xffe63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000c40, enc_core: 0x0019cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d83, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d00, core_mask: 0xffe63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3001020, enc_core: 0x0019cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d00, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9d80, core_mask: 0xffe63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3001040, enc_core: 0x0019cc00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff83, dvc: 0x9d80, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9e80, core_mask: 0xffc63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000440, enc_core: 0x0039c000, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc0, dvc: 0x9e80, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9e40, core_mask: 0xffc63fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000820, enc_core: 0x0039c000, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc0, dvc: 0x9e40, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9e00, core_mask: 0xffe73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000c80, enc_core: 0x0018c840, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9e02, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9e00, core_mask: 0xffe73fff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3001060, enc_core: 0x0018c840, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9e01, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c00, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa30004a0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c01, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c00, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa30008a0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c02, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c00, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000ca0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c03, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c00, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa30010a0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c00, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c80, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0018c000, ext_mask: 0xff00021f, ext_val: 0xa3000000, enc_ext: 0x00e73de0, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfff0, dvc: 0x9c80, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c40, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa30006a0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c41, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c40, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000aa0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c42, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c40, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3000ea0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c43, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9c40, core_mask: 0xffc7bfff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa30012a0, enc_core: 0x00384c00, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc3, dvc: 0x9c40, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9cc0, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0018c000, ext_mask: 0xff00021f, ext_val: 0xa3000200, enc_ext: 0x00e73de0, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfff0, dvc: 0x9cc0, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9ce0, core_mask: 0xffffffff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa37fffff, enc_core: 0x0018c000, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffff, dvc: 0x9cef, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9cf0, core_mask: 0xffffffff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa3ffffff, enc_core: 0x0018c000, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffff, dvc: 0x9cff, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9cf0, core_mask: 0xfffffffc, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xa8000000, enc_core: 0x00180003, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfffc, dvc: 0x9cf0, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9f00, core_mask: 0xffffffff, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xafffffff, enc_core: 0x00c3020e, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffff, dvc: 0x9fff, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9f00, core_mask: 0xff3cfdf1, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xaf000000, enc_core: 0x00c3020e, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff00, dvc: 0x9f00, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x9f00, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00c3020e, ext_mask: 0xff00c000, ext_val: 0xaf000000, enc_ext: 0x003c3df1, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xff00, dvc: 0x9f00, dme: 0xc000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xb6000062, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa001, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xb6000064, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa002, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xb6000066, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa003, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xb6000068, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa000, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c706, ext_mask: 0xfa860000, ext_val: 0xb2000000, enc_ext: 0x074138f9, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xa000, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c166, ext_mask: 0xfa860100, ext_val: 0xb0000000, enc_ext: 0x07413e99, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc10, dvc: 0xa000, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0xffc73c67, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xb9000060, enc_core: 0x0838c398, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xa400, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c398, ext_mask: 0xfe860007, ext_val: 0xb8000000, enc_ext: 0x07413c67, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xa400, dme: 0xf007, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xc6000062, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa801, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xc6000064, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa802, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xc6000066, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa803, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0xffc738ff, se_msb: 13, se_bits: 3, se_bit: -1, core_val: 0xc6000068, enc_core: 0x0838c706, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc03, dvc: 0xa800, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c706, ext_mask: 0xfa860000, ext_val: 0xc2000000, enc_ext: 0x074138f9, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xa800, dme: 0xd000, dve: 0xd000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c166, ext_mask: 0xfa860100, ext_val: 0xc0000000, enc_ext: 0x07413e99, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc10, dvc: 0xa800, dme: 0xd000, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0xffc73c67, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xc9000060, enc_core: 0x0838c398, ext_mask: 0x00000000, ext_val: 0xffffffff, enc_ext: 0x00000000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xac00, dme: 0x0000, dve: 0xffff, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0xa800, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x0838c398, ext_mask: 0xfe860007, ext_val: 0xc8000000, enc_ext: 0x07413c67, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0xac00, dme: 0xf007, dve: 0xc000, dml: 0x0000, dvl: 0xffff },
    MinimDesc { prefix: 0x0000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff000004, ext_val: 0xac000000, enc_ext: 0x03ffc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc004, dvc: 0x0000, dme: 0x0000, dve: 0xffff, dml: 0xfc00, dvl: 0xb000 },
    MinimDesc { prefix: 0x0000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff000004, ext_val: 0xac000004, enc_ext: 0x03ffc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc004, dvc: 0x0004, dme: 0x0000, dve: 0xffff, dml: 0xfc00, dvl: 0xb000 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff063c00, ext_val: 0xa1000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfc00, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb100 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff060181, ext_val: 0xa2000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc181, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb200 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff840201, ext_val: 0xa3000000, enc_ext: 0x0f7bc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc201, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb300 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff843e01, ext_val: 0xa3000001, enc_ext: 0x0f7bc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfe01, dvc: 0x4001, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb300 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff840201, ext_val: 0xa3000200, enc_ext: 0x0f7bc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc201, dvc: 0x4200, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb300 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff060180, ext_val: 0xa4000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc180, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb400 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xffc00000, ext_val: 0xa5000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc000, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb500 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xffc00000, ext_val: 0xa7000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc000, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb700 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xffc00004, ext_val: 0xa9000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc004, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xb900 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff063ff0, ext_val: 0xaa000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfff0, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xba00 },
    MinimDesc { prefix: 0x8000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xf0060000, ext_val: 0xd0000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc000, dvc: 0x8000, dme: 0x0000, dve: 0xffff, dml: 0xf000, dvl: 0xb000 },
    MinimDesc { prefix: 0xc000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xf3c03ff8, ext_val: 0xe0000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xfff8, dvc: 0xc000, dme: 0x0000, dve: 0xffff, dml: 0xf300, dvl: 0xb000 },
    MinimDesc { prefix: 0xc000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xf3c00000, ext_val: 0xe2000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc000, dvc: 0xc000, dme: 0x0000, dve: 0xffff, dml: 0xf300, dvl: 0xb200 },
    MinimDesc { prefix: 0xc000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xf3c03fc0, ext_val: 0xe1000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffc0, dvc: 0xc000, dme: 0x0000, dve: 0xffff, dml: 0xf300, dvl: 0xb100 },
    MinimDesc { prefix: 0xc000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xffc7ffd8, ext_val: 0xe1000040, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xffd8, dvc: 0xc040, dme: 0x0000, dve: 0xffff, dml: 0xff1f, dvl: 0xb100 },
    MinimDesc { prefix: 0xc000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xf3c7c000, ext_val: 0xe3000000, enc_ext: 0x0f3fc000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc000, dvc: 0xc000, dme: 0x0000, dve: 0xffff, dml: 0xf31f, dvl: 0xb300 },
    MinimDesc { prefix: 0x4000, core_mask: 0x00000000, se_msb: 0, se_bits: 0, se_bit: 0, core_val: 0xffffffff, enc_core: 0x00003fff, ext_mask: 0xff060087, ext_val: 0xad000000, enc_ext: 0x0ff9c000, copy_bits: 0, copy_src: 0, copy_dst: 0, dmc: 0xc087, dvc: 0x4000, dme: 0x0000, dve: 0xffff, dml: 0xff00, dvl: 0xbd00 },
 ];

/// Number of 16-bit storage halfwords consumed by the instruction whose first
/// halfword is `first`.
pub fn instruction_words(first: u16) -> usize {
    if (first & 0xf000) == 0xb000 || (first & 0xc000) == 0xc000 { 2 } else { 1 }
}

/// Decode one MiniM instruction from its first halfword and, for a two-halfword
/// instruction, the second halfword. Returns the expanded META core word and
/// the number of halfwords consumed.
pub fn decode(first: u16, second: Option<u16>) -> Option<(u32, usize)> {
    let mut insn_core = first;
    let mut insn_ext: u16 = 0;
    let mut insn_long: u16 = 0;
    let words = instruction_words(first);
    if words == 2 {
        let next = second?;
        if (first & 0xf000) == 0xb000 {
            insn_long = first;
            insn_core = next;
        } else {
            insn_ext = first;
            insn_core = next;
        }
    }

    let mut matched: Option<&MinimDesc> = None;
    for d in TABLE.iter() {
        if (d.dmc & insn_core) != d.dvc { continue; }
        if words == 1 { matched = Some(d); break; }
        if (d.dme & insn_ext) == d.dve { insn_ext &= !0xc000; matched = Some(d); break; }
        if (d.dml & insn_long) == d.dvl { insn_ext = insn_long & !0xf000; matched = Some(d); break; }
    }
    let d = matched?;

    let mut core = insn_core as u32;
    let mut ext = insn_ext as u32;
    let enc_core = d.enc_core;
    let mut enc_ext = d.enc_ext;
    let mut ret: u32;
    if words == 1 {
        ret = d.core_mask & d.core_val & !enc_core;
        enc_ext = 0;
    } else {
        ret = d.ext_mask & d.ext_val & !(enc_core | enc_ext);
    }
    let mut ec = enc_core;
    let mut ee = enc_ext;
    let mut enc = ec | ee;
    let mut bit = 0u32;
    while enc != 0 {
        if ec & 1 != 0 {
            ret |= (core & 1) << bit;
            core >>= 1;
        } else if ee & 1 != 0 {
            ret |= (ext & 1) << bit;
            ext >>= 1;
        }
        enc >>= 1; ec >>= 1; ee >>= 1; bit += 1;
    }

    if words == 1 && d.se_bits != 0 {
        let se_mask = (1u32 << d.se_bits) - 1;
        let se_flag = if d.se_bit < 0 { u32::MAX } else { ret & (1u32 << d.se_bit) };
        let se_lower = ret & (1u32 << (d.se_msb - d.se_bits));
        if se_flag != 0 && se_lower != 0 {
            ret |= se_mask << ((d.se_msb - d.se_bits) + 1);
            if se_flag != u32::MAX { ret |= se_flag; }
        }
    }
    if d.copy_bits != 0 {
        let c = (ret >> d.copy_src) & ((1u32 << d.copy_bits) - 1);
        ret |= c << d.copy_dst;
    }
    Some((ret, words))
}

/// Decode one MiniM instruction including the HTP forms that the QEMU table
/// lacks or matches too broadly.
pub fn decode_htp(first: u16, second: Option<u16>) -> Option<(u32, usize)> {
    second.and_then(|second| {
        let prefix = u32::from(first);
        let core = u32::from(second);
        // Extended ANDcc/ORcc/XORcc with operand replacement (HTP TRM
        // 3.3.13/39/59). Match before the old table's broader logic row.
        if prefix & 0xe000 == 0xe000 && core & 0x0c01 == 0x0401
            && matches!(core >> 12, 2..=4)
        {
            let flags = (prefix & 0x1000) << 15;
            let unit = (core & 0x0200) << 15;
            let dest = ((prefix >> 8) & 15) << 19;
            let source1 = ((prefix >> 5) & 7) << 14;
            let source2 = (prefix & 31) << 9;
            return Some(((core & 0xf000) << 16 | 0x0400_0000 | flags | unit
                | dest | source1 | source2 | (core & 0x01ff), 2));
        }
        if first & 0xff00 == 0xb300 && core & 0xc201 == 0x4201 {
            // Long MOVTT uses the unit-to-unit register fields. Model the
            // register transfer without emitting a hardware trace record.
            let source = u32::from((first >> 4) & 15);
            let dest = u32::from(first & 15);
            return Some((0xa300_0000 | (source << 19) | (dest << 14) | (core & 0x3dfe), 2));
        }
        None
    }).or_else(|| decode(first, second))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trm_vectors() {
        // (first halfword, second halfword, expected META core word)
        let v = [
            (0xc101, Some(0x0e02), 0x03208005), // MOVT D1RtP,#0x1000
            (0xd031, Some(0x2a8e), 0x262803e2), // AND D0.5,D0Re0,#0xf
            (0x5274, None, 0x5020ca00),         // LSL D0FrT,D0Ar2,D0.5
            (0x93fe, None, 0xa0fffffe),         // Bcc NV -> NOP
            (0xf839, Some(0xa205), 0xb72001e3), // SET [base+#n] (first _lib0 insns)
        ];
        for (a, b, want) in v {
            let (got, _) = decode(a, b).unwrap();
            assert_eq!(got, want, "decode {a:04x} {b:04x?}");
        }
    }

    #[test]
    fn first_lib0_instructions() {
        let raw = [0x9d13u16, 0x8081, 0xf839, 0xa205];
        let (w0, n0) = decode(raw[0], None).unwrap();
        assert_eq!((w0, n0), (0xa3010c20, 1));
        let (w1, n1) = decode(raw[1], None).unwrap();
        assert_eq!((w1, n1), (0x80080004, 1));
        let (w2, n2) = decode(raw[2], Some(raw[3])).unwrap();
        assert_eq!((w2, n2), (0xb72001e3, 2));
    }
}
