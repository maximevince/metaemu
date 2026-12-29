//! Keeps the FS2340 SPI flash in a file, so that settings survive a restart.
//!
//! The file is a raw image of the 24-bit flash address space, the same format
//! that `--flash-dump` takes. Deleting it gives a factory reset.

use crate::cpu::MetaCpu;
use crate::peripherals::fs2340_serial::Fs2340Serial;
use anyhow::{bail, Context, Result};
use std::path::{Path, PathBuf};

/// Save once the firmware has left the flash alone for this long (emulated).
/// A settings record takes several page programs.
const QUIET_US: u64 = 200_000;

pub struct FlashState {
    path: PathBuf,
    /// Write count at the last save, and the last change seen with its time.
    saved: u64,
    seen: (u64, u64),
}

impl FlashState {
    /// Attach `path` to the flash of `cpu`, loading it if it exists.
    pub fn open(cpu: &MetaCpu, path: &Path) -> Result<Self> {
        if path.exists() {
            let bytes = std::fs::read(path)
                .with_context(|| format!("reading FS2340 flash state {}", path.display()))?;
            let code_matches = with_flash(cpu, |serial| serial.replace_flash(&bytes))??;
            if !code_matches {
                eprintln!("[FS2340] {} holds another firmware than the update image; the file is used", path.display());
            }
            println!("[FS2340] flash state loaded from {}", path.display());
        }
        let writes = with_flash(cpu, |serial| serial.flash_writes)?;
        Ok(Self { path: path.to_owned(), saved: writes, seen: (writes, 0) })
    }

    /// Call regularly while running: saves after the firmware wrote something.
    pub fn poll(&mut self, cpu: &MetaCpu) -> Result<()> {
        let (writes, now) = (with_flash(cpu, |serial| serial.flash_writes)?, cpu.emulated_us());
        if writes != self.seen.0 {
            self.seen = (writes, now);
        } else if writes != self.saved && now.wrapping_sub(self.seen.1) >= QUIET_US {
            self.save(cpu)?;
        }
        Ok(())
    }

    /// Save now if there are unsaved writes. Call before exit.
    pub fn save(&mut self, cpu: &MetaCpu) -> Result<()> {
        let (writes, bytes) = with_flash(cpu, |serial| (serial.flash_writes, serial.flash().to_vec()))?;
        if writes == self.saved {
            return Ok(());
        }
        // Replace the old file in one step: a crash must not lose the settings.
        let mut partial = self.path.clone().into_os_string();
        partial.push(".part");
        std::fs::write(&partial, bytes)
            .and_then(|()| std::fs::rename(&partial, &self.path))
            .with_context(|| format!("writing FS2340 flash state {}", self.path.display()))?;
        self.saved = writes;
        Ok(())
    }
}

fn with_flash<T>(cpu: &MetaCpu, f: impl FnOnce(&mut Fs2340Serial) -> T) -> Result<T> {
    let Some(peripheral) = cpu.memory.get_peripheral(0x0201_6500) else {
        bail!("this machine has no FS2340 flash");
    };
    let mut guard = peripheral.lock().unwrap();
    guard.as_any_mut().downcast_mut::<Fs2340Serial>().map(f).context("no FS2340 serial port at 0x02016500")
}
