//! GDB remote serial protocol framing: `$data#checksum`, acknowledgements,
//! escapes and hexadecimal fields.

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Item {
    /// Unescaped payload of a packet with a correct checksum.
    Packet(Vec<u8>),
    BadChecksum,
    Ack,
    Nak,
    /// Ctrl-C byte outside a packet.
    Interrupt,
}

/// Larger packets than this are dropped as garbage.
const MAX_PACKET: usize = 1 << 20;

/// Incremental parser of the byte stream sent by a client.
#[derive(Default)]
pub struct Parser { buf: Vec<u8> }

impl Parser {
    pub fn push(&mut self, bytes: &[u8]) { self.buf.extend_from_slice(bytes); }
    pub fn clear(&mut self) { self.buf.clear(); }

    /// While the machine runs only Ctrl-C and acknowledgements are taken;
    /// packets stay queued until it stops.
    pub fn next_interrupt(&mut self) -> Option<Item> {
        if self.buf.first() == Some(&b'$') { None } else { self.next() }
    }

    /// Next complete item, or None when more bytes are needed.
    pub fn next(&mut self) -> Option<Item> {
        loop {
            match *self.buf.first()? {
                b'+' => { self.buf.remove(0); return Some(Item::Ack); }
                b'-' => { self.buf.remove(0); return Some(Item::Nak); }
                3 => { self.buf.remove(0); return Some(Item::Interrupt); }
                b'$' => {
                    let Some(end) = self.buf.iter().position(|&b| b == b'#') else {
                        if self.buf.len() > MAX_PACKET { self.buf.clear(); }
                        return None;
                    };
                    if self.buf.len() < end + 3 { return None; }
                    let raw: Vec<u8> = self.buf.drain(..end + 3).collect();
                    let sum = std::str::from_utf8(&raw[end + 1..]).ok().and_then(|s| u8::from_str_radix(s, 16).ok());
                    let body = &raw[1..end];
                    return Some(if sum == Some(checksum(body)) { Item::Packet(unescape(body)) } else { Item::BadChecksum });
                }
                // Anything else between packets is noise.
                _ => { self.buf.remove(0); }
            }
        }
    }
}

pub fn checksum(data: &[u8]) -> u8 { data.iter().fold(0, |s, &b| s.wrapping_add(b)) }

/// Escape the bytes that have a meaning in the framing.
pub fn escape(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    for &b in data {
        if matches!(b, b'#' | b'$' | b'}' | b'*') { out.extend([b'}', b ^ 0x20]); } else { out.push(b); }
    }
    out
}

pub fn unescape(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    let mut it = data.iter();
    while let Some(&b) = it.next() {
        if b == b'}' { if let Some(&n) = it.next() { out.push(n ^ 0x20); } } else { out.push(b); }
    }
    out
}

/// Escaped and framed packet, ready to send.
pub fn frame(data: &[u8]) -> Vec<u8> {
    let body = escape(data);
    let mut out = Vec::with_capacity(body.len() + 4);
    out.push(b'$');
    out.extend_from_slice(&body);
    out.extend_from_slice(format!("#{:02x}", checksum(&body)).as_bytes());
    out
}

pub fn hex(data: &[u8]) -> String {
    use std::fmt::Write;
    data.iter().fold(String::with_capacity(data.len() * 2), |mut s, b| { let _ = write!(s, "{b:02x}"); s })
}

pub fn unhex(s: &str) -> Option<Vec<u8>> {
    if s.len() % 2 != 0 || !s.bytes().all(|b| b.is_ascii_hexdigit()) { return None; }
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).ok()).collect()
}

/// Register value in target byte order (little-endian).
pub fn hex_u32(v: u32) -> String { hex(&v.to_le_bytes()) }

pub fn unhex_u32(s: &str) -> Option<u32> {
    Some(u32::from_le_bytes(unhex(s)?.try_into().ok()?))
}

/// Unsigned number in hexadecimal without prefix, as the protocol sends it.
pub fn number(s: &str) -> Option<u32> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_hexdigit()) { return None; }
    u32::from_str_radix(s, 16).ok()
}

/// `addr,length`
pub fn addr_len(s: &str) -> Option<(u32, u32)> {
    let (a, l) = s.split_once(',')?;
    Some((number(a)?, number(l)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn items(bytes: &[u8]) -> Vec<Item> {
        let mut p = Parser::default();
        p.push(bytes);
        std::iter::from_fn(|| p.next()).collect()
    }

    #[test]
    fn frames_carry_the_modulo_256_checksum() {
        assert_eq!(frame(b"OK"), b"$OK#9a");
        assert_eq!(frame(b""), b"$#00");
        assert_eq!(checksum(&[0xff, 0x02]), 0x01);
    }

    #[test]
    fn stream_is_split_into_items() {
        assert_eq!(items(b"+$g#67\x03-junk$?#3f"), [
            Item::Ack, Item::Packet(b"g".to_vec()), Item::Interrupt, Item::Nak, Item::Packet(b"?".to_vec()),
        ]);
    }

    #[test]
    fn packets_may_arrive_byte_by_byte() {
        let mut p = Parser::default();
        let bytes = b"$m1000,4#8e";
        for &b in &bytes[..bytes.len() - 1] { p.push(&[b]); assert_eq!(p.next(), None); }
        p.push(&bytes[bytes.len() - 1..]);
        assert_eq!(p.next(), Some(Item::Packet(b"m1000,4".to_vec())));
        assert_eq!(p.next(), None);
    }

    #[test]
    fn wrong_or_malformed_checksums_are_reported() {
        assert_eq!(items(b"$g#68"), [Item::BadChecksum]);
        assert_eq!(items(b"$g#zz$g#67"), [Item::BadChecksum, Item::Packet(b"g".to_vec())]);
    }

    #[test]
    fn framing_bytes_are_escaped_and_survive_a_round_trip() {
        assert_eq!(escape(b"a#$}*"), b"a}\x03}\x04}\x5d}\x0a");
        let all: Vec<u8> = (0..=255).collect();
        assert_eq!(unescape(&escape(&all)), all);
        assert_eq!(items(&frame(&all)), [Item::Packet(all)]);
    }

    #[test]
    fn numbers_and_registers() {
        assert_eq!(hex_u32(0x8091_2c64), "642c9180");
        assert_eq!(unhex_u32("642c9180"), Some(0x8091_2c64));
        assert_eq!(unhex_u32("642c91"), None);
        assert_eq!(unhex("0g"), None);
        assert_eq!(addr_len("820167b4,4"), Some((0x8201_67b4, 4)));
        assert_eq!(addr_len("+1,4"), None);
        assert_eq!(number("100000000"), None);
    }
}
