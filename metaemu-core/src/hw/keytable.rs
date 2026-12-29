//! Front-panel key table of the firmware: which ladder position carries which
//! key code, read from the core image itself.
//!
//! Every core with a resistor-ladder panel stores, back to back
//! (`sdk/docs/KEYMAP.md` §5b):
//!
//! ```text
//! <IR remote table>   { u16 nec_cmd, u16 code, u16 t_long, u16 t_repeat } ...
//! <front-panel table> { u16 bit,     u16 code, u16 t_long, u16 t_repeat } ...  bit ascending
//! <16-byte descriptor>
//! <thresholds ch1> <thresholds ch2>      N ascending u16 each, (nearly) equal
//! ```
//!
//! Older and some 2.11/2.14 cores store the panel table without the times, as
//! `{u16 bit, u16 code}` or `{u8 bit, u8 code, u16 0}`.
//!
//! `bit = idx + N * (ch - 1)`. The codes are the MMI's key enum, which shifts
//! from product to product: only the names in [`key_name`] can be told from the
//! code alone, the others need a look at the display (key setup mode of the UI).

use std::sync::RwLock;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Key { pub ch: usize, pub idx: i32, pub code: u16 }

#[derive(Debug, Clone, Default, PartialEq)]
pub struct KeyTable {
    /// Ladder thresholds (ascending ADC counts).
    pub thresholds: Vec<u16>,
    /// Thresholds of the second ladder, when it is calibrated on its own.
    pub thresholds2: Option<Vec<u16>>,
    pub keys: Vec<Key>,
}

impl KeyTable {
    /// Find the table in a decompressed core image.
    pub fn find(d: &[u8]) -> Option<Self> {
        // The two ladders are normally calibrated alike; 0015 has one step
        // that differs (150 / 158), so a near copy is accepted as a last resort.
        Self::search(d, 0).or_else(|| Self::search(d, 16).filter(|t| !t.keys.is_empty()))
    }

    /// `tol`: largest difference between the two copies of a threshold.
    fn search(d: &[u8], tol: u16) -> Option<Self> {
        let w = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        let mut best: Option<Self> = None;
        for off in (0..d.len().saturating_sub(40)).step_by(2) {
            let v0 = w(off);
            if !(20..=1023).contains(&v0) || w(off + 2) <= v0 + 40 { continue; }
            // Length of the ascending run; the second copy starts with v0, so
            // the run ends exactly at the end of the first one.
            let mut n = 1;
            while n < 11 && off + 2 * n + 2 <= d.len() && w(off + 2 * n) > w(off + 2 * n - 2) && w(off + 2 * n) <= 1023 { n += 1; }
            if !(5..=10).contains(&n) || off + 4 * n > d.len() || (0..n).any(|i| w(off + 2 * i).abs_diff(w(off + 2 * (n + i))) > tol) { continue; }
            let t = Self { thresholds: (0..n).map(|i| w(off + 2 * i)).collect(), thresholds2: None, keys: Self::entries(d, off, n) };
            // Nine levels is the usual ladder; otherwise keep the fullest table.
            let rank = |t: &Self| (t.keys.len(), t.thresholds.len() == 9);
            if best.as_ref().map_or(true, |b| rank(&t) > rank(b)) { best = Some(t); }
        }
        best
    }

    /// FS2340 layout: a descriptor `{N, &thresholds1, 0, N, &thresholds2, 0, 0}`,
    /// then the remote-control and front-panel rows, then both threshold lists.
    /// `address` is where `d` is loaded; pointers may use another alias of it.
    pub fn find_fs2340(d: &[u8], address: u32) -> Option<Self> {
        let w16 = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        let w32 = |o: usize| u32::from_le_bytes(d[o..o + 4].try_into().unwrap());
        let at = |p: u32| (p & 0x0fff_ffff).checked_sub(address & 0x0fff_ffff).map(|o| o as usize);
        for off in (0..d.len().saturating_sub(28)).step_by(4) {
            let n = w32(off) as usize;
            if !(5..=10).contains(&n) || w32(off + 12) as usize != n { continue; }
            if [8, 20, 24].iter().any(|&o| w32(off + o) != 0) { continue; }
            let (Some(one), Some(two)) = (at(w32(off + 4)), at(w32(off + 16))) else { continue };
            if one <= off + 28 || two != one + 2 * n || two + 2 * n > d.len() { continue; }
            let list = |o: usize| (0..n).map(|i| w16(o + 2 * i)).collect::<Vec<_>>();
            let (t1, t2) = (list(one), list(two));
            if [&t1, &t2].iter().any(|t| t[n - 1] > 1023 || t.windows(2).any(|p| p[0] >= p[1])) { continue; }
            // Panel rows are the last run of rising bit numbers. Code 0xffff
            // marks a position without a key.
            let rows: Vec<_> = (off + 28..one.saturating_sub(7)).step_by(8)
                .map(|o| (w16(o), w16(o + 2), w16(o + 4), w16(o + 6)))
                .take_while(|r| (100..=10_000).contains(&r.2) && (100..=5_000).contains(&r.3))
                .collect();
            let start = rows.windows(2).rposition(|p| p[0].0 >= p[1].0).map_or(0, |i| i + 1);
            let keys = rows[start..].iter()
                .filter(|r| (r.0 as usize) < 2 * n && r.1 != 0xffff)
                .map(|r| Key { ch: 1 + r.0 as usize / n, idx: (r.0 as usize % n) as i32, code: r.1 })
                .collect();
            return Some(Self { thresholds: t1, thresholds2: Some(t2), keys });
        }
        None
    }

    /// The front-panel entries end 16 bytes before the thresholds, in one of
    /// three layouts: keep the one that yields most keys.
    fn entries(d: &[u8], thr_off: usize, n: usize) -> Vec<Key> {
        let end = thr_off.saturating_sub(16);
        let w = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        // {u16 bit, u16 code, u16 t_long, u16 t_repeat}; a row with bit 0x8000
        // is the second half of a key with an extra action.
        let wide = Self::walk(end, 8, n, |p| {
            let ok = (100..=10_000).contains(&w(p + 4)) && (100..=5_000).contains(&w(p + 6));
            (ok || (p + 16 <= end && w(p + 8) == 0x8000)).then(|| (w(p), w(p + 2)))
        });
        // {u16 bit, u16 code}
        let pair = Self::walk(end, 4, n, |p| Some((w(p), w(p + 2))));
        // {u8 bit, u8 code, u16 0}
        let bytes = Self::walk(end, 4, n, |p| (w(p + 2) == 0).then(|| (d[p] as u16, d[p + 1] as u16)));
        [wide, pair, bytes].into_iter().reduce(|a, b| if b.len() > a.len() { b } else { a }).unwrap()
    }

    /// Read rows backwards from `end` as long as `row` accepts them and the bit
    /// number keeps falling (the remote-control table comes right before).
    fn walk(end: usize, size: usize, n: usize, row: impl Fn(usize) -> Option<(u16, u16)>) -> Vec<Key> {
        let mut keys = Vec::new();
        let (mut p, mut last) = (end, 0x40u16);
        while p >= size {
            p -= size;
            let Some((bit, code)) = row(p) else { break };
            if size == 8 && bit == 0x8000 { continue; }
            if bit >= last || code > 0xFF { break; }
            last = bit;
            // Bits past the two ladders are not ADC keys.
            if (bit as usize) < 2 * n { keys.push(Key { ch: 1 + bit as usize / n, idx: (bit as usize % n) as i32, code }); }
        }
        keys.reverse();
        // A lone row is chance data.
        if keys.len() < 2 { keys.clear(); }
        keys
    }

    pub fn code_at(&self, ch: usize, idx: i32) -> Option<u16> {
        self.keys.iter().find(|k| k.ch == ch && k.idx == idx).map(|k| k.code)
    }

    /// Function name of `code` in this product's enum, and whether it is
    /// certain. `None` = only the display can tell.
    pub fn key_name(&self, code: u16) -> Option<(&'static str, bool)> {
        // 0286/0309/0802 family (Mode = 0x3C), every key verified on 0286.
        let has = |c: u16| self.keys.iter().any(|k| k.code == c);
        if has(0x3C) && has(0x26) {
            return Some((match code {
                0x00 => "Menu", 0x01 => "Select", 0x02 => "Back", 0x03 => "Info", 0x0B => "Mute", 0x0D => "Alarm",
                0x10 => "Standby", 0x12 => "Bluetooth", 0x16 => "Sleep", 0x26 => "Preset", 0x29 => "Prev",
                0x2A => "Next", 0x2B => "Stop", 0x34 => "Play/Pause", 0x3C => "Mode",
                _ => return None,
            }, true));
        }
        // Elsewhere the enum shifts by one or more between products: only Menu
        // and Select hold everywhere they were tried. Standby/Mode/Alarm are
        // 0E/0F/0D (0015, 0037, 0084) or, with a code 0x10, 0F/10/0E (0034, 0035).
        let up = has(0x10) as u16;
        Some(match code {
            0x00 => ("Menu", true),
            0x01 => ("Select", true),
            0x03 => ("Back", !has(0x04)),
            c if c == 0x0D + up => ("Alarm", false),
            c if c == 0x0E + up => ("Standby", false),
            c if c == 0x0F + up => ("Mode", false),
            _ => return None,
        })
    }
}

static CURRENT: RwLock<Option<KeyTable>> = RwLock::new(None);

/// Read the table of the core in a flash image and make it the current one
/// (its thresholds then drive the emulated ladders).
pub fn load_from_flash(flash: &[u8]) {
    let t = crate::hwdetect::extract_core(flash).and_then(|(_, core)| KeyTable::find(&core));
    match &t {
        Some(t) => eprintln!("[KEYS] ladder thresholds {:?}, {} panel keys", t.thresholds, t.keys.len()),
        None => eprintln!("[KEYS] no ladder table in this core: standard thresholds"),
    }
    *CURRENT.write().unwrap() = t;
}

/// Make `table` the current one.
pub fn set_current(table: KeyTable) { *CURRENT.write().unwrap() = Some(table); }

pub fn current() -> Option<KeyTable> { CURRENT.read().unwrap().clone() }

/// Windows per ladder of the current product.
pub fn levels() -> usize { CURRENT.read().unwrap().as_ref().map_or(9, |t| t.thresholds.len()) }

/// ADC sample in the middle of window `idx` of ladder `ch` (1 or 2) of the
/// current product.
pub fn ladder_value(ch: usize, idx: i32) -> u16 {
    const STD: [u16; 9] = [77, 188, 300, 411, 522, 633, 744, 856, 967];
    let g = CURRENT.read().unwrap();
    let t: &[u16] = g.as_ref().map_or(&STD, |t| match &t.thresholds2 {
        Some(second) if ch == 2 => second,
        _ => &t.thresholds,
    });
    let i = idx.max(0) as usize;
    if i >= t.len() { return 1023; }
    let lo = if i == 0 { 0 } else { t[i - 1] };
    (lo + t[i]) / 2
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(thr: &[u16], keys: &[(u16, u16)]) -> Vec<u8> {
        let mut w: Vec<u16> = vec![0xFFFF; 16];
        for &(b, c) in keys { w.extend([b, c, 1050, 1000]); }
        w.extend([0u16; 8]);
        for _ in 0..2 { w.extend(thr); }
        w.extend([0u16; 24]);
        w.iter().flat_map(|x| x.to_le_bytes()).collect()
    }

    #[test]
    fn fs2340_table_has_separate_ladder_calibrations() {
        let base = 0x3200_1000u32;
        let rows: [(u16, u16); 5] = [(0x6f, 0x11), (0x3f, 0x10), (0, 2), (1, 0xffff), (6, 0x15)];
        let one = base + 28 + 8 * rows.len() as u32;
        let alias = |a: u32| a | 0x8000_0000;
        let mut d: Vec<u8> = [5, alias(one), 0, 5, alias(one + 10), 0, 0]
            .iter().flat_map(|x: &u32| x.to_le_bytes()).collect();
        for (bit, code) in rows {
            d.extend([bit, code, 1050, 1000].iter().flat_map(|x| x.to_le_bytes()));
        }
        d.extend([62u16, 169, 272, 384, 491, 62, 170, 280, 398, 513].iter().flat_map(|x| x.to_le_bytes()));
        d.extend([0; 8]);
        let t = KeyTable::find_fs2340(&d, base).unwrap();
        assert_eq!(t.thresholds, [62, 169, 272, 384, 491]);
        assert_eq!(t.thresholds2.as_deref(), Some(&[62, 170, 280, 398, 513][..]));
        assert_eq!(t.keys, [Key { ch: 1, idx: 0, code: 2 }, Key { ch: 2, idx: 1, code: 0x15 }]);
    }

    #[test]
    fn finds_keys_and_thresholds() {
        let thr = [58, 188, 450, 690, 840, 920, 940, 960, 987];
        let t = KeyTable::find(&image(&thr, &[(0, 0x0F), (1, 0), (3, 1), (12, 0x0D)])).unwrap();
        assert_eq!(t.thresholds, thr);
        assert_eq!(t.keys.len(), 4);
        assert_eq!(t.keys[3], Key { ch: 2, idx: 3, code: 0x0D });
        assert_eq!(t.key_name(t.code_at(1, 1).unwrap()), Some(("Menu", true)));
        assert_eq!(t.key_name(0x22), None);
    }

    #[test]
    fn reads_the_layouts_without_times() {
        let thr: [u16; 9] = [58, 188, 450, 690, 840, 920, 940, 960, 987];
        let build = |rows: &[[u8; 4]]| {
            let mut d = vec![0xFFu8; 32];
            for r in rows { d.extend(r); }
            d.extend([0u8; 16]);
            for _ in 0..2 { for t in thr { d.extend(t.to_le_bytes()); } }
            d.extend([0u8; 48]);
            d
        };
        let pair = KeyTable::find(&build(&[[0, 0, 3, 0], [1, 0, 0, 0], [2, 0, 15, 0], [11, 0, 2, 0], [13, 0, 1, 0]])).unwrap();
        assert_eq!(pair.keys.len(), 5);
        assert_eq!((pair.code_at(1, 2), pair.code_at(2, 4)), (Some(0x0F), Some(1)));
        // Bit 0x14 is past the ladders.
        let bytes = KeyTable::find(&build(&[[0, 15, 0, 0], [1, 0, 0, 0], [8, 1, 0, 0], [0x14, 5, 0, 0]])).unwrap();
        assert_eq!(bytes.keys.len(), 3);
        assert_eq!(bytes.code_at(1, 8), Some(1));
    }

    #[test]
    fn standby_and_mode_move_with_the_enum() {
        let thr = [77, 188, 300, 411, 522, 633, 744, 856, 967];
        // 0084, 0034
        let a = KeyTable::find(&image(&thr, &[(0, 3), (2, 0x0F), (4, 0x0E)])).unwrap();
        assert_eq!((a.key_name(0x0E), a.key_name(0x0F)), (Some(("Standby", false)), Some(("Mode", false))));
        let b = KeyTable::find(&image(&thr, &[(0, 0x10), (1, 4), (3, 3), (4, 0x0F)])).unwrap();
        assert_eq!((b.key_name(0x0F), b.key_name(0x10)), (Some(("Standby", false)), Some(("Mode", false))));
    }

    #[test]
    fn ladders_with_different_steps() {
        // 0015
        let mut d = image(&[77, 150, 220, 270, 330, 420, 744, 856, 967], &[(4, 0x0F), (12, 0x27), (13, 1)]);
        let p = d.windows(2).rposition(|w| w == [150, 0]).unwrap();
        d[p] = 158;
        let t = KeyTable::find(&d).unwrap();
        assert_eq!(t.thresholds[1], 150);
        assert_eq!(t.code_at(2, 4), Some(1));
    }

    #[test]
    fn code_two_is_back_only_in_the_0286_family() {
        let thr = [77, 188, 300, 411, 522, 633, 744, 856, 967];
        let a = KeyTable::find(&image(&thr, &[(2, 2), (3, 0x26), (9, 0x3C)])).unwrap();
        assert_eq!(a.key_name(2), Some(("Back", true)));
        let b = KeyTable::find(&image(&thr, &[(2, 2), (3, 3)])).unwrap();
        assert_eq!(b.key_name(2), None);
    }
}
