use std::env;
fn main(){
    let args: Vec<String> = env::args().collect();
    let file = std::fs::read(&args[1]).unwrap();
    let mut off = usize::from_str_radix(args[2].trim_start_matches("0x"),16).unwrap();
    let pc0 = u32::from_str_radix(args[3].trim_start_matches("0x"),16).unwrap();
    let n: usize = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(20);
    let mut pc = pc0;
    for _ in 0..n {
        if off+4 > file.len() { break; }
        let first = u16::from_le_bytes([file[off],file[off+1]]);
        let words = metaemu_core::isa::minim::instruction_words(first);
        let second = if words==2 { Some(u16::from_le_bytes([file[off+2],file[off+3]])) } else { None };
        match metaemu_core::isa::minim::decode_htp(first, second) {
            Some((core,w)) => println!("{:08x}: {:04x} {:?} -> {:08x} width {}", pc, first, second, core, 2*w),
            None => println!("{:08x}: {:04x} {:?} -> ?", pc, first, second),
        }
        pc += 4*words as u32;
        off += 2*words;
    }
}
