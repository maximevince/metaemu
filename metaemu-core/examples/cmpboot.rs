use metaemu_core::{MetaCpu, fs2340, fs2340_image::UpdateImage};
use std::path::Path;
fn main() -> anyhow::Result<()> {
    let isu = Path::new("/home/vinz/Projects/kenwood_st100s/work/flash-dump/extracted/fs2340-0082-v4.6.17.reconstructed.isu.bin");
    let flash = Path::new("/home/vinz/Projects/kenwood_st100s/work/flash-dump/EN25QH64A@SOP8_KENWOOD_CR_ST100S_B.BIN");
    let img = UpdateImage::open(isu)?;
    let hle = fs2340::load_fs2340(&img, 0, 2, Some(flash))?;
    let mut boot = metaemu_core::load_fs2340_boot(flash, 2, None)?;
    let target = 0xb1932e40u32;
    boot.add_breakpoint(target);
    let t0 = std::time::Instant::now();
    let mut last = 0u64;
    loop {
        let r = boot.step()?;
        if boot.instruction_count >= last + 100_000_000 {
            last = boot.instruction_count;
            eprintln!("boot {}M pc T0={:08x} T1={:08x}", last / 1_000_000, boot.threads[0].regs.pc, boot.threads[1].regs.pc);
        }
        if matches!(r, metaemu_core::StopReason::Breakpoint) { break; }
        if boot.instruction_count > 2_000_000_000 { anyhow::bail!("timeout"); }
    }
    eprintln!("boot reached T0 entry at {} insns in {:?}", boot.instruction_count, t0.elapsed());
    // compare app RAM windows
    let wins: &[(u32,u32,&str)] = &[
        (0x3180_0000,0x0010_0000,"318"),(0x3200_0000,0x0100_0000,"320"),
        (0x3300_0000,0x00d6_0000,"330"),(0x3700_0000,0x0008_0000,"370"),
        (0x8088_0000,0x0002_0000,"8088"),(0x8200_0000,0x0002_0000,"8200"),
        (0x8210_0000,0x0001_0000,"8210")];
    for &(base,size,name) in wins {
        let a = hle.memory.get_slice(base,size as usize)?;
        let b = boot.memory.get_slice(base,size as usize)?;
        let mut diffs=0usize; let mut first=vec![];
        for i in 0..a.len() { if a[i]!=b[i] { diffs+=1; if first.len()<12 { first.push((base+i as u32,a[i],b[i])); } } }
        println!("RAM {name} {base:08x} diffs={diffs} first={first:?}");
    }
    let mut keys: Vec<u32> = hle.mmio_regs.keys().chain(boot.mmio_regs.keys()).copied().collect();
    keys.sort(); keys.dedup();
    let mut md=0;
    for k in keys {
        let a=hle.mmio_regs.get(&k).copied(); let b=boot.mmio_regs.get(&k).copied();
        if a!=b { md+=1; println!("MMIO {k:08x} hle={a:08x?} boot={b:08x?}"); }
    }
    println!("mmio diffs {md}");
    // thread regs compare T0/T1
    for t in 0..2 {
        let a=&hle.threads[t].regs; let b=&boot.threads[t].regs;
        println!("T{t} hle pc={:08x} sp={:08x} ct={:08x?} tr={:08x?}",a.pc,a.a0[0],a.ct,a.tr);
        println!("T{t} boot pc={:08x} sp={:08x} ct={:08x?} tr={:08x?}",b.pc,b.a0[0],b.ct,b.tr);
        println!("T{t} d0 hle={:08x?} boot={:08x?}",a.d0,b.d0);
        println!("T{t} d1 hle={:08x?} boot={:08x?}",a.d1,b.d1);
        println!("T{t} a0 hle={:08x?} boot={:08x?}",a.a0,b.a0);
        println!("T{t} a1 hle={:08x?} boot={:08x?}",a.a1,b.a1);
    }
    Ok(())
}
