use std::path::Path;
fn main()->anyhow::Result<()> {
 let img=metaemu_core::fs2340_image::UpdateImage::open(Path::new("/home/vinz/Projects/kenwood_st100s/work/flash-dump/extracted/fs2340-0082-v4.6.17.reconstructed.isu.bin"))?;
 let _cpu=metaemu_core::fs2340::load_fs2340(&img,0,2,None)?;
 let t=metaemu_core::hw::keytable::current().unwrap();
 println!("thresholds1={:?}",t.thresholds);
 println!("thresholds2={:?}",t.thresholds2);
 for k in &t.keys { println!("ch={} idx={} code={:#04x} name={:?}",k.ch,k.idx,k.code,t.key_name(k.code)); }
 Ok(())
}
