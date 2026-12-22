//! `Mappings.dat`: the controls the player rebound in the game's controls menu (controls.md 1.4, 6).
//!
//! Folder: `<My Documents>\ACTIVISION\Transformers\` (`"%s\\%s\\%s\\"` from SHGetFolderPath(CSIDL_PERSONAL),
//! company and title; the start-up tag list passes "ACTIVISION" / "Transformers", tags 0x2e / 0x2f of the
//! parser at 0x5ef070 into 0x5e69b0). Loader 0x5e72d0: u32 magic `VPAM`, u32 version; version 11 reads the
//! rest of the file straight into the binding table (64 records of 0x9c bytes, cleared first by 0x5e73d0).
//! A wrong magic or version leaves the table empty, so the built-in records apply. Lookup 0x5e7d90 matches a
//! record by its device id (+0x40) and scheme (+0x5e) in the live table, then this table, then the built-in
//! database 0x6ec3f0.

pub const MAGIC: u32 = 0x4d41_5056;
pub const VERSION: u32 = 11;
pub const RECORD: usize = 0x9c;
pub const SLOTS: usize = 64;
/// Device id of the keyboard + mouse records (the built-in KeyboardMouse record and sets 0x6be9d8..).
pub const KEYBOARD_MOUSE: u32 = 1;

/// Binding types (name table 0x6ed5b0).
pub mod kind {
    pub const NOTSET: u8 = 0;
    pub const PAD_DIGITAL: u8 = 1;
    pub const PAD_ANALOGUE_POS: u8 = 2;
    pub const PAD_ANALOGUE_NEG: u8 = 3;
    pub const MOUSE_DIGITAL: u8 = 4;
    pub const MOUSE_MOVE_POS: u8 = 5;
    pub const MOUSE_MOVE_NEG: u8 = 6;
    pub const KEY_DIGITAL: u8 = 7;
    pub const KEY_DIGITAL_POS: u8 = 8;
    pub const KEY_DIGITAL_NEG: u8 = 9;
    /// a = the negative key, b = the positive key.
    pub const KEY_ANALOGUE_PAIR: u8 = 10;
    pub const PAD_ANALOGUE_PAIR: u8 = 11;
    pub const FORCED_MOUSE_X: u8 = 12;
    pub const FORCED_MOUSE_Y: u8 = 13;
}

/// One binding: analogue channels use (kind, a, b); digital slots use (kind, a) with b = 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Binding {
    pub kind: u8,
    pub a: u8,
    pub b: u8,
}

/// One device / scheme record (0x9c bytes).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Record {
    pub name: String,
    /// VID | PID << 16 for pads; 1 = KeyboardMouse.
    pub device: u32,
    pub dead_zone: i16,
    pub mouse_sensitivity: i16,
    /// 0 robot, 1 car, 2 air, 3 menu (keyboard + mouse); pads use one record for every scheme.
    pub scheme: i16,
    /// LX, LY, RX, RY, L1, L2, R1, R2 (+0x64, 3 bytes each).
    pub analogue: [Binding; 8],
    /// NU bit order (bit i = slot i; +0x7c, 2 bytes each).
    pub digital: [Binding; 16],
}

impl Record {
    pub fn parse(r: &[u8]) -> Option<Self> {
        if r.len() < RECORD {
            return None;
        }
        let u16_at = |o: usize| i16::from_le_bytes([r[o], r[o + 1]]);
        let name_end = r[..0x40].iter().position(|&c| c == 0).unwrap_or(0x40);
        let mut analogue = [Binding::default(); 8];
        for (i, b) in analogue.iter_mut().enumerate() {
            let o = 0x64 + 3 * i;
            *b = Binding { kind: r[o], a: r[o + 1], b: r[o + 2] };
        }
        let mut digital = [Binding::default(); 16];
        for (i, b) in digital.iter_mut().enumerate() {
            let o = 0x7c + 2 * i;
            *b = Binding { kind: r[o], a: r[o + 1], b: 0 };
        }
        Some(Self {
            name: r[..name_end].iter().map(|&c| char::from(c)).collect(),
            device: u32::from_le_bytes([r[0x40], r[0x41], r[0x42], r[0x43]]),
            dead_zone: u16_at(0x5a),
            mouse_sensitivity: u16_at(0x5c),
            scheme: u16_at(0x5e),
            analogue,
            digital,
        })
    }

    /// The record's bytes (fields this parser does not model are zero).
    pub fn to_bytes(&self) -> [u8; RECORD] {
        let mut r = [0u8; RECORD];
        for (i, c) in self.name.bytes().take(0x3f).enumerate() {
            r[i] = c;
        }
        r[0x40..0x44].copy_from_slice(&self.device.to_le_bytes());
        r[0x5a..0x5c].copy_from_slice(&self.dead_zone.to_le_bytes());
        r[0x5c..0x5e].copy_from_slice(&self.mouse_sensitivity.to_le_bytes());
        r[0x5e..0x60].copy_from_slice(&self.scheme.to_le_bytes());
        for (i, b) in self.analogue.iter().enumerate() {
            r[0x64 + 3 * i..0x67 + 3 * i].copy_from_slice(&[b.kind, b.a, b.b]);
        }
        for (i, b) in self.digital.iter().enumerate() {
            r[0x7c + 2 * i..0x7e + 2 * i].copy_from_slice(&[b.kind, b.a]);
        }
        r
    }
}

/// The binding table of a `Mappings.dat`. Slots that are all zero (device 0, no name) are left out: the
/// lookup never matches them.
pub fn parse(bytes: &[u8]) -> Result<Vec<Record>, String> {
    if bytes.len() < 8 {
        return Err(format!("{} bytes: no header", bytes.len()));
    }
    let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
    if magic != MAGIC {
        return Err(format!("magic {magic:#010x}, not VPAM: the game ignores the file"));
    }
    let version = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
    if version != VERSION {
        return Err(format!("version {version}, not {VERSION}: the game ignores the file"));
    }
    let body = &bytes[8..];
    // Native: fread(size - 8) into a 64-slot buffer; more would overrun it, a partial record stays part-zero.
    if body.len() > SLOTS * RECORD {
        return Err(format!("{} table bytes, more than {SLOTS} records (the game would overrun its table)", body.len()));
    }
    let mut table = body.to_vec();
    table.resize(table.len().div_ceil(RECORD) * RECORD, 0);
    Ok(table.chunks(RECORD).filter_map(Record::parse).filter(|r| r.device != 0 || !r.name.is_empty()).collect())
}

/// A `Mappings.dat` with these records (tests, and a tool that writes one).
pub fn write(records: &[Record]) -> Vec<u8> {
    let mut out = Vec::with_capacity(8 + records.len() * RECORD);
    out.extend_from_slice(&MAGIC.to_le_bytes());
    out.extend_from_slice(&VERSION.to_le_bytes());
    for r in records {
        out.extend_from_slice(&r.to_bytes());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kbm(scheme: i16) -> Record {
        let mut digital = [Binding::default(); 16];
        digital[0] = Binding { kind: kind::KEY_DIGITAL, a: 0x2a, b: 0 };
        digital[1] = Binding { kind: kind::MOUSE_DIGITAL, a: 0, b: 0 };
        let mut analogue = [Binding::default(); 8];
        analogue[0] = Binding { kind: kind::KEY_ANALOGUE_PAIR, a: 0x1e, b: 0x20 };
        analogue[2] = Binding { kind: kind::MOUSE_MOVE_POS, a: 0, b: 0 };
        Record { name: "KeyboardMouse".into(), device: KEYBOARD_MOUSE, dead_zone: 0, mouse_sensitivity: 5, scheme, analogue, digital }
    }

    #[test]
    fn round_trip() {
        let records = vec![kbm(0), kbm(1)];
        let bytes = write(&records);
        assert_eq!(bytes.len(), 8 + 2 * RECORD);
        assert_eq!(&bytes[..4], b"VPAM");
        assert_eq!(parse(&bytes).unwrap(), records);
    }

    #[test]
    fn header_checks() {
        let mut bytes = write(&[kbm(0)]);
        bytes[4] = 10;
        assert!(parse(&bytes).unwrap_err().contains("version 10"));
        bytes[0] = b'X';
        assert!(parse(&bytes).unwrap_err().contains("not VPAM"));
        assert!(parse(&[0; 4]).is_err());
        let big = write(&vec![kbm(0); SLOTS + 1]);
        assert!(parse(&big).unwrap_err().contains("more than 64"));
    }

    #[test]
    fn empty_slots_and_partial_record() {
        let mut bytes = write(&[kbm(2)]);
        bytes.extend_from_slice(&[0; RECORD]);
        assert_eq!(parse(&bytes).unwrap().len(), 1);
        // A partial trailing record is read part-zero, like the native fread into the cleared table.
        let mut part = write(&[kbm(3)]);
        part.truncate(8 + 0x60);
        let r = parse(&part).unwrap();
        assert_eq!((r[0].device, r[0].scheme, r[0].analogue[0]), (KEYBOARD_MOUSE, 3, Binding::default()));
    }
}
