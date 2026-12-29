//! FS2340 system controller startup handshake at 0x02013158/0x0201315c.

use super::Peripheral;
use std::any::Any;

const CONTROL: u32 = 0x0201_3158;
const STATUS: u32 = CONTROL + 4;

#[derive(Default)]
pub(crate) struct Fs2340Startup {
    control: Option<u32>,
}

impl Peripheral for Fs2340Startup {
    fn read32(&mut self, address: u32) -> Result<u32, String> {
        match address {
            CONTROL => Ok(self.control.unwrap_or(0)),
            STATUS => Ok(self.control.map_or(0, |control| {
                // In the Kenwood startup routine, clearing control bit 0
                // waits for status bit 3. Setting it waits for bit 4.
                if control & 1 == 0 { 1 << 3 } else { 1 << 4 }
            })),
            _ => Err(format!("invalid FS2340 startup address {address:#010x}")),
        }
    }

    fn write32(&mut self, address: u32, value: u32) -> Result<(), String> {
        match address {
            CONTROL => self.control = Some(value),
            STATUS => {},
            _ => return Err(format!("invalid FS2340 startup address {address:#010x}")),
        }
        Ok(())
    }

    fn name(&self) -> &str { "fs2340-startup" }
    fn base_addr(&self) -> u32 { CONTROL }
    fn size(&self) -> u32 { 8 }
    fn as_any(&self) -> &dyn Any { self }
    fn as_any_mut(&mut self) -> &mut dyn Any { self }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn handshake_status_follows_the_last_control_write() {
        let mut startup = Fs2340Startup::default();
        assert_eq!(startup.read32(STATUS).unwrap(), 0);
        startup.write32(CONTROL, 0).unwrap();
        assert_eq!(startup.read32(STATUS).unwrap(), 1 << 3);
        startup.write32(CONTROL, 1).unwrap();
        assert_eq!(startup.read32(STATUS).unwrap(), 1 << 4);
    }
}
