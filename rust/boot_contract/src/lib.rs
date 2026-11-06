#![no_std]
//! Shared, allocation-free H7BL and runtime maintenance contracts.
pub mod runtime;
pub const SECTOR_BYTES: u32 = 0x20000;
pub const MAX_PAYLOAD: usize = 256;
pub const MAX_FRAME: usize = 280;
pub const DATA_BYTES: usize = 224;
pub const MANIFEST_BYTES: u32 = 32;
pub const MANIFEST_MAGIC: u32 = 0x314d3748;
pub const INFO: u8 = 1;
pub const BEGIN: u8 = 2;
pub const DATA: u8 = 3;
pub const COMMIT: u8 = 4;
pub const RUN: u8 = 5;
pub const ABORT: u8 = 6;
pub const START_FAILED: u8 = 0xf0;
pub const RETRY: u8 = 0xfe;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Slot {
    A = 1,
    B = 2,
}
impl Slot {
    pub const fn from_byte(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::A),
            2 => Some(Self::B),
            _ => None,
        }
    }
    pub const fn origin(self) -> u32 {
        match self {
            Self::A => 0x08020000,
            Self::B => 0x081c0000,
        }
    }
    pub const fn bytes(self) -> u32 {
        match self {
            Self::A => 0x1a0000,
            Self::B => 0x40000,
        }
    }
    pub const fn capacity(self) -> u32 {
        self.bytes() - MANIFEST_BYTES
    }
    pub const fn manifest(self) -> u32 {
        self.origin() + self.capacity()
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    Ok = 0,
    Frame = 1,
    Session = 2,
    Sequence = 3,
    Slot = 4,
    Length = 5,
    State = 6,
    Range = 7,
    Flash = 8,
    Crc = 9,
    Vector = 10,
    Image = 11,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packet {
    pub opcode: u8,
    pub slot: u8,
    pub status: u8,
    pub sequence: u32,
    pub session: u32,
    pub length: u16,
    pub payload: [u8; MAX_PAYLOAD],
}
impl Packet {
    pub const fn new(opcode: u8) -> Self {
        Self {
            opcode,
            slot: 0,
            status: 0,
            sequence: 0,
            session: 0,
            length: 0,
            payload: [0; MAX_PAYLOAD],
        }
    }
    pub fn encode(&self, out: &mut [u8; MAX_FRAME]) -> Option<usize> {
        let n = self.length as usize;
        if n > MAX_PAYLOAD {
            return None;
        }
        out[..20].fill(0);
        out[..4].copy_from_slice(b"H7BL");
        out[4] = 1;
        out[5] = self.opcode;
        out[6] = self.slot;
        out[7] = self.status;
        put(&mut out[8..], self.sequence);
        out[12..14].copy_from_slice(&self.length.to_le_bytes());
        put(&mut out[16..], self.session);
        out[20..20 + n].copy_from_slice(&self.payload[..n]);
        let crc = crc32c(&out[..20 + n]);
        put(&mut out[20 + n..], crc);
        Some(24 + n)
    }
}
pub fn get(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
pub fn put(p: &mut [u8], v: u32) {
    p[..4].copy_from_slice(&v.to_le_bytes())
}
fn crc_update(mut crc: u32, p: &[u8]) -> u32 {
    for b in p {
        crc ^= *b as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ 0x82f63b78u32.wrapping_mul(crc & 1)
        }
    }
    crc
}
pub fn crc32c(p: &[u8]) -> u32 {
    !crc_update(u32::MAX, p)
}
// Inline packet storage keeps the parser allocation-free on the MCU.
#[allow(clippy::large_enum_variant)]
pub enum Parse {
    None,
    Packet(Packet),
    BadCrc,
}
pub struct Parser {
    bytes: [u8; MAX_FRAME],
    used: usize,
    total: usize,
}
impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}
impl Parser {
    pub const fn new() -> Self {
        Self {
            bytes: [0; MAX_FRAME],
            used: 0,
            total: 0,
        }
    }
    pub fn reset(&mut self) {
        self.used = 0;
        self.total = 0;
    }
    pub fn feed(&mut self, b: u8) -> Parse {
        if self.used < 4 && b != b"H7BL"[self.used] {
            self.used = usize::from(b == b'H');
            self.bytes[0] = b;
            return Parse::None;
        }
        self.bytes[self.used] = b;
        self.used += 1;
        if self.used == 20 {
            let n = u16::from_le_bytes([self.bytes[12], self.bytes[13]]) as usize;
            if self.bytes[4] != 1 || self.bytes[14] != 0 || self.bytes[15] != 0 || n > MAX_PAYLOAD {
                self.reset();
                return Parse::None;
            }
            self.total = 24 + n;
        }
        if self.total == 0 || self.used != self.total {
            return Parse::None;
        }
        let n = self.total - 4;
        self.reset();
        if crc32c(&self.bytes[..n]) != get(&self.bytes[n..]) {
            return Parse::BadCrc;
        }
        let mut p = Packet::new(self.bytes[5]);
        p.slot = self.bytes[6];
        p.status = self.bytes[7];
        p.sequence = get(&self.bytes[8..]);
        p.session = get(&self.bytes[16..]);
        p.length = (n - 20) as u16;
        p.payload[..n - 20].copy_from_slice(&self.bytes[20..n]);
        Parse::Packet(p)
    }
}
/// Implementations must reject addresses outside APP_A/B and honor H7 ECC words.
// Backends intentionally expose only success/failure; the wire maps failure to FLASH.
#[allow(clippy::result_unit_err)]
pub trait Flash {
    fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()>;
    fn erase_sector(&mut self, address: u32) -> Result<(), ()>;
    fn program_word(&mut self, address: u32, data: &[u8; 32]) -> Result<(), ()>;
}
/// The boot runtime has one owner of UART and flash. UART success means physical TC.
pub trait Hardware: Flash {
    fn now_ms(&mut self) -> u32;
    fn uart_read(&mut self) -> Option<Result<u8, ()>>;
    fn uart_write(&mut self, bytes: &[u8]) -> bool;
    fn uart_try_write(&mut self, byte: u8) -> bool;
    fn uart_tx_complete(&mut self) -> bool;
    fn watchdog_feed(&mut self);
    fn layout_supported(&self) -> bool;
    fn session(&mut self) -> Option<u32>;
    fn boot_requested(&mut self) -> bool;
    fn jump(&mut self, slot: Slot) -> !;
    fn reset_to_boot(&mut self) -> !;
    fn idle(&mut self);
}
pub fn vector_valid(origin: u32, length: u32, sp: u32, reset: u32) -> bool {
    let ram = [
        (0x20000000, 0x20020000),
        (0x24000000, 0x24080000),
        (0x30000000, 0x30048000),
        (0x38000000, 0x38010000),
    ];
    let Some(end) = origin.checked_add(length) else {
        return false;
    };
    let pc = reset & !1;
    length >= 8
        && sp & 7 == 0
        && ram.iter().any(|&(lo, hi)| sp > lo && sp <= hi)
        && reset & 1 != 0
        && pc >= origin + 8
        && pc < end
}
fn vector(f: &mut impl Flash, slot: Slot, length: u32) -> bool {
    let mut p = [0; 8];
    f.read(slot.origin(), &mut p).is_ok()
        && vector_valid(slot.origin(), length, get(&p), get(&p[4..]))
}
fn image_crc(f: &mut impl Flash, slot: Slot, length: u32) -> Result<u32, ()> {
    let mut p = [0; 128];
    let mut off = 0;
    let mut crc = u32::MAX;
    while off < length {
        let n = (length - off).min(128) as usize;
        f.read(slot.origin() + off, &mut p[..n])?;
        crc = crc_update(crc, &p[..n]);
        off += n as u32;
    }
    Ok(!crc)
}
pub fn image_valid(f: &mut impl Flash, slot: Slot) -> bool {
    let mut m = [0; 32];
    if f.read(slot.manifest(), &mut m).is_err() {
        return false;
    }
    let n = get(&m[16..]);
    get(&m) == MANIFEST_MAGIC
        && get(&m[4..]) == 1
        && get(&m[8..]) == slot as u32
        && get(&m[12..]) == slot.origin()
        && n >= 8
        && n <= slot.capacity()
        && get(&m[24..]) == !n
        && get(&m[28..]) == crc32c(&m[..28])
        && vector(f, slot, n)
        && image_crc(f, slot, n) == Ok(get(&m[20..]))
}
#[derive(Clone, Copy)]
enum Transfer {
    Idle,
    Receiving {
        slot: Slot,
        length: u32,
        crc: u32,
        offset: u32,
    },
    Committed {
        slot: Slot,
        offset: u32,
    },
    Faulted {
        slot: Option<Slot>,
        offset: u32,
        receiving: bool,
    },
}
pub struct Core {
    pub session: u32,
    pub next_sequence: u32,
    pub claimed: bool,
    state: Transfer,
    last: Option<(u32, u32, Packet)>,
    run: Option<Slot>,
}
impl Core {
    pub fn new(session: u32) -> Self {
        Self {
            session: session.max(1),
            next_sequence: 1,
            claimed: false,
            state: Transfer::Idle,
            last: None,
            run: None,
        }
    }
    pub fn selected(&self) -> Option<Slot> {
        match self.state {
            Transfer::Idle => None,
            Transfer::Receiving { slot, .. } | Transfer::Committed { slot, .. } => Some(slot),
            Transfer::Faulted { slot, .. } => slot,
        }
    }
    pub fn offset(&self) -> u32 {
        match self.state {
            Transfer::Receiving { offset, .. }
            | Transfer::Committed { offset, .. }
            | Transfer::Faulted { offset, .. } => offset,
            _ => 0,
        }
    }
    pub fn faulted(&self) -> bool {
        matches!(self.state, Transfer::Faulted { .. })
    }
    pub fn receiving(&self) -> bool {
        matches!(
            self.state,
            Transfer::Receiving { .. }
                | Transfer::Faulted {
                    receiving: true,
                    ..
                }
        )
    }
    fn fault(&mut self) {
        self.state = Transfer::Faulted {
            slot: self.selected(),
            offset: self.offset(),
            receiving: self.receiving(),
        };
    }
    pub fn default_due(&self, requested: bool, entered: u32, last: u32, now: u32) -> bool {
        let age = now.wrapping_sub(if self.claimed { last } else { entered });
        self.selected().is_none()
            && age < 0x80000000
            && age
                >= if requested || self.claimed {
                    30000
                } else {
                    1500
                }
    }
    pub fn default_rejected(&mut self) {
        if self.selected().is_none() {
            self.claimed = false
        }
    }
    pub fn retry(&self) -> Packet {
        let mut p = Packet::new(RETRY);
        p.slot = self.selected().map_or(0, |x| x as u8);
        p.status = Status::Crc as u8;
        p.sequence = self.next_sequence;
        p.session = self.session;
        p.length = 8;
        put(&mut p.payload, self.next_sequence);
        put(&mut p.payload[4..], self.offset());
        p
    }
    pub fn handle(&mut self, f: &mut impl Flash, q: &Packet) -> Packet {
        let mut r = Packet::new(q.opcode | 0x80);
        r.slot = q.slot;
        r.sequence = q.sequence;
        r.session = self.session;
        let early = if q.status != 0 || q.length as usize > MAX_PAYLOAD || q.opcode & 0x80 != 0 {
            Some(Status::Frame)
        } else {
            None
        };
        if let Some(s) = early {
            r.status = s as u8;
            return r;
        }
        if q.opcode == INFO {
            if q.slot != 0 || q.session != 0 || q.length != 0 {
                r.status = Status::Frame as u8;
                return r;
            }
            self.claimed = true;
            r.length = 44;
            let flags = u32::from(self.receiving())
                | (u32::from(self.faulted()) * 2)
                | (u32::from(self.run.is_some()) * 4);
            let values = [
                1,
                self.session,
                Slot::A.origin(),
                Slot::A.capacity(),
                Slot::B.origin(),
                Slot::B.capacity(),
                DATA_BYTES as u32,
                self.next_sequence,
                flags,
                self.selected().map_or(0, |s| s as u32),
                self.offset(),
            ];
            for (i, v) in values.iter().enumerate() {
                put(&mut r.payload[4 * i..], *v)
            }
            return r;
        }
        if q.session != self.session {
            r.status = Status::Session as u8;
            return r;
        }
        let mut encoded = [0; MAX_FRAME];
        let n = q.encode(&mut encoded).unwrap();
        let fp = crc32c(&encoded[..n - 4]);
        if let Some((seq, old, cached)) = &self.last {
            if q.sequence == *seq {
                if fp == *old {
                    return cached.clone();
                }
                r.status = Status::Sequence as u8;
                return r;
            }
        }
        if q.sequence == 0 || q.sequence != self.next_sequence {
            r.status = Status::Sequence as u8;
            return r;
        }
        r.status = self.dispatch(f, q) as u8;
        self.last = Some((q.sequence, fp, r.clone()));
        if self.next_sequence == u32::MAX {
            self.fault()
        } else {
            self.next_sequence += 1
        }
        r
    }
    fn dispatch(&mut self, f: &mut impl Flash, q: &Packet) -> Status {
        match q.opcode {
            BEGIN => {
                let Some(slot) = Slot::from_byte(q.slot) else {
                    return Status::Slot;
                };
                if q.length != 8 {
                    return Status::Length;
                }
                let n = get(&q.payload);
                if n < 8 || n > slot.capacity() {
                    return Status::Range;
                }
                if self.receiving() || self.faulted() {
                    return Status::State;
                }
                self.claimed = true;
                self.run = None;
                self.state = Transfer::Committed { slot, offset: 0 };
                let last = slot.origin() + slot.bytes() - SECTOR_BYTES;
                if f.erase_sector(last).is_err() {
                    self.fault();
                    return Status::Flash;
                }
                let mut a = slot.origin();
                while a < last {
                    if f.erase_sector(a).is_err() {
                        self.fault();
                        return Status::Flash;
                    }
                    a += SECTOR_BYTES
                }
                self.state = Transfer::Receiving {
                    slot,
                    length: n,
                    crc: get(&q.payload[4..]),
                    offset: 0,
                };
                Status::Ok
            }
            DATA => {
                let Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset,
                } = self.state
                else {
                    return Status::State;
                };
                if q.slot != slot as u8 {
                    return Status::State;
                }
                if q.length <= 4 || q.length as usize > 4 + DATA_BYTES {
                    return Status::Length;
                }
                let off = get(&q.payload);
                let n = q.length as u32 - 4;
                if off != offset
                    || off & 31 != 0
                    || n > length - offset
                    || (n & 31 != 0 && off + n != length)
                {
                    return Status::Range;
                }
                let mut i = 0;
                while i < n {
                    let mut word = [0xff; 32];
                    let part = (n - i).min(32) as usize;
                    word[..part].copy_from_slice(&q.payload[4 + i as usize..4 + i as usize + part]);
                    let a = slot.origin() + off + i;
                    let mut actual = [0; 32];
                    if f.program_word(a, &word).is_err()
                        || f.read(a, &mut actual).is_err()
                        || actual != word
                    {
                        self.fault();
                        return Status::Flash;
                    }
                    i += 32;
                }
                self.state = Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset: offset + n,
                };
                Status::Ok
            }
            COMMIT => {
                if q.length != 0 {
                    return Status::Length;
                }
                let Transfer::Receiving {
                    slot,
                    length,
                    crc,
                    offset,
                } = self.state
                else {
                    return Status::State;
                };
                if q.slot != slot as u8 || offset != length {
                    return Status::State;
                }
                if image_crc(f, slot, length) != Ok(crc) {
                    self.fault();
                    return Status::Crc;
                }
                if !vector(f, slot, length) {
                    self.fault();
                    return Status::Vector;
                }
                let mut m = [0; 32];
                for (i, v) in [
                    MANIFEST_MAGIC,
                    1,
                    slot as u32,
                    slot.origin(),
                    length,
                    crc,
                    !length,
                ]
                .iter()
                .enumerate()
                {
                    put(&mut m[4 * i..], *v)
                }
                let check = crc32c(&m[..28]);
                put(&mut m[28..], check);
                if f.program_word(slot.manifest(), &m).is_err() || !image_valid(f, slot) {
                    self.fault();
                    return Status::Flash;
                }
                self.state = Transfer::Committed {
                    slot,
                    offset: length,
                };
                self.run = None;
                Status::Ok
            }
            RUN => {
                if q.length != 0 {
                    return Status::Length;
                }
                let Some(slot) = Slot::from_byte(q.slot) else {
                    return Status::Slot;
                };
                if self.receiving() || self.faulted() {
                    return Status::State;
                }
                if !image_valid(f, slot) {
                    return Status::Image;
                }
                self.claimed = true;
                self.run = Some(slot);
                Status::Ok
            }
            ABORT => {
                if q.length != 0 {
                    return Status::Length;
                }
                if q.slot != 0 {
                    return Status::Slot;
                }
                self.state = Transfer::Idle;
                self.run = None;
                self.claimed = true;
                Status::Ok
            }
            _ => Status::Frame,
        }
    }
    pub fn run_after_tc(&self, q: &Packet, r: &Packet, tc: bool) -> Option<Slot> {
        let slot = self.run?;
        let (seq, _, cached) = self.last.as_ref()?;
        if tc
            && q.opcode == RUN
            && q.status == 0
            && q.length == 0
            && r.opcode == RUN | 0x80
            && r.status == 0
            && r.length == 0
            && q.slot == slot as u8
            && r.slot == q.slot
            && q.session == self.session
            && r.session == self.session
            && q.sequence == *seq
            && r.sequence == q.sequence
            && cached == r
        {
            Some(slot)
        } else {
            None
        }
    }
}
/// APP_B keeps RX and TX independently progressing while experiments are bounded.
pub trait AppHardware {
    fn now_us(&mut self) -> u64;
    fn uart_read(&mut self) -> Option<Result<u8, ()>>;
    fn uart_try_write(&mut self, byte: u8) -> bool;
    fn uart_tx_complete(&mut self) -> bool;
    fn watchdog_feed(&mut self);
    fn boot_nonce(&mut self) -> Option<[u8; 16]>;
    fn device_uid(&self) -> [u8; 12];
    fn reset_to_boot(&mut self) -> !;
    fn idle(&mut self);
}

#[cfg(test)]
extern crate std;
#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;
    struct Memory {
        data: Vec<u8>,
        erases: Vec<u32>,
        programs: usize,
        fail_erase: Option<usize>,
        fail_program: Option<usize>,
    }
    impl Memory {
        fn new() -> Self {
            Self {
                data: vec![0xff; 0x200000],
                erases: Vec::new(),
                programs: 0,
                fail_erase: None,
                fail_program: None,
            }
        }
        fn range(a: u32, n: usize) -> Result<core::ops::Range<usize>, ()> {
            let start = a.checked_sub(0x08000000).ok_or(())? as usize;
            let end = start.checked_add(n).ok_or(())?;
            if start < 0x20000 || end > 0x200000 {
                return Err(());
            }
            Ok(start..end)
        }
    }
    impl Flash for Memory {
        fn read(&mut self, a: u32, p: &mut [u8]) -> Result<(), ()> {
            p.copy_from_slice(&self.data[Self::range(a, p.len())?]);
            Ok(())
        }
        fn erase_sector(&mut self, a: u32) -> Result<(), ()> {
            if a & (SECTOR_BYTES - 1) != 0 {
                return Err(());
            }
            self.erases.push(a);
            if self.fail_erase == Some(self.erases.len()) {
                return Err(());
            }
            self.data[Self::range(a, SECTOR_BYTES as usize)?].fill(0xff);
            Ok(())
        }
        fn program_word(&mut self, a: u32, p: &[u8; 32]) -> Result<(), ()> {
            if a & 31 != 0 {
                return Err(());
            }
            let r = Self::range(a, 32)?;
            if self.data[r.clone()].iter().any(|&v| v != 0xff) {
                return Err(());
            }
            self.programs += 1;
            if self.fail_program == Some(self.programs) {
                self.data[r.start..r.start + 16].copy_from_slice(&p[..16]);
                return Err(());
            }
            self.data[r].copy_from_slice(p);
            Ok(())
        }
    }
    fn image(slot: Slot) -> [u8; 65] {
        let mut p = [0x42; 65];
        put(&mut p, 0x24080000);
        put(&mut p[4..], slot.origin() + 9);
        p
    }
    fn req(op: u8, slot: u8, seq: u32) -> Packet {
        let mut p = Packet::new(op);
        p.slot = slot;
        p.sequence = seq;
        p.session = 0x12345678;
        p
    }
    fn begin(c: &mut Core, f: &mut Memory, slot: Slot, img: &[u8]) -> Packet {
        let mut p = req(BEGIN, slot as u8, c.next_sequence);
        p.length = 8;
        put(&mut p.payload, img.len() as u32);
        put(&mut p.payload[4..], crc32c(img));
        c.handle(f, &p)
    }
    fn upload(c: &mut Core, f: &mut Memory, slot: Slot) {
        let img = image(slot);
        assert_eq!(begin(c, f, slot, &img).status, 0);
        let mut p = req(DATA, slot as u8, c.next_sequence);
        p.length = (4 + img.len()) as u16;
        put(&mut p.payload, 0);
        p.payload[4..4 + img.len()].copy_from_slice(&img);
        assert_eq!(c.handle(f, &p).status, 0);
        let p = req(COMMIT, slot as u8, c.next_sequence);
        assert_eq!(c.handle(f, &p).status, 0);
    }
    #[test]
    fn golden_frame_crc_parser() {
        assert_eq!(crc32c(b"123456789"), 0xe3069283);
        let mut p = Packet::new(START_FAILED);
        p.slot = 1;
        p.status = 11;
        let mut b = [0; MAX_FRAME];
        let n = p.encode(&mut b).unwrap();
        assert_eq!(
            &b[..n],
            &[
                0x48, 0x37, 0x42, 0x4c, 1, 0xf0, 1, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xbb,
                0xaa, 0x84, 0x83
            ]
        );
        let mut s = Parser::new();
        for byte in b"wrongHH" {
            let _ = s.feed(*byte);
        }
        for byte in &b[..n - 1] {
            assert!(matches!(s.feed(*byte), Parse::None))
        }
        assert!(matches!(s.feed(b[n - 1]), Parse::Packet(_)));
        b[9] ^= 1;
        for byte in &b[..n - 1] {
            let _ = s.feed(*byte);
        }
        assert!(matches!(s.feed(b[n - 1]), Parse::BadCrc));
    }
    #[test]
    fn info_44_and_retry() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        let p = Packet::new(INFO);
        let r = c.handle(&mut f, &p);
        assert_eq!(r.length, 44);
        assert_eq!(get(&r.payload[8..]), Slot::A.origin());
        assert_eq!(get(&r.payload[12..]), Slot::A.capacity());
        assert_eq!(get(&r.payload[24..]), 224);
        assert_eq!(c.next_sequence, 1);
        let r = c.retry();
        assert_eq!(r.opcode, RETRY);
        assert_eq!(get(&r.payload), 1);
    }
    #[test]
    fn commit_last_and_retry_idempotent() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        let img = image(Slot::B);
        assert_eq!(begin(&mut c, &mut f, Slot::B, &img).status, 0);
        assert_eq!(f.erases, &[0x081e0000, 0x081c0000]);
        assert!(!image_valid(&mut f, Slot::B));
        let mut q = req(DATA, 2, c.next_sequence);
        q.length = 69;
        q.payload[4..69].copy_from_slice(&img);
        let r = c.handle(&mut f, &q);
        assert_eq!(r.status, 0);
        let programs = f.programs;
        assert_eq!(c.handle(&mut f, &q), r);
        assert_eq!(f.programs, programs);
        q.payload[10] ^= 1;
        assert_eq!(c.handle(&mut f, &q).status, Status::Sequence as u8);
        assert!(!image_valid(&mut f, Slot::B));
        let q = req(COMMIT, 2, c.next_sequence);
        assert_eq!(c.handle(&mut f, &q).status, 0);
        assert!(image_valid(&mut f, Slot::B));
        assert_eq!(c.offset(), 65);
    }
    #[test]
    fn only_matching_tc_authorizes_run_and_default_stays_a() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        upload(&mut c, &mut f, Slot::B);
        let q = req(RUN, 2, c.next_sequence);
        let r = c.handle(&mut f, &q);
        assert_eq!(r.status, 0);
        assert_eq!(c.run_after_tc(&q, &r, false), None);
        assert_eq!(c.run_after_tc(&q, &r, true), Some(Slot::B));
        let mut wrong = r.clone();
        wrong.sequence += 1;
        assert_eq!(c.run_after_tc(&q, &wrong, true), None);
        let reset = Core::new(5);
        assert!(!reset.default_due(false, 0, 0, 1499));
        assert!(reset.default_due(false, 0, 0, 1500));
        assert!(!reset.default_due(true, 0, 0, 29999));
        assert!(!image_valid(&mut f, Slot::A));
    }
    #[test]
    fn tear_manifest_and_payload_never_valid() {
        for failure in 1..=4 {
            let mut c = Core::new(0x12345678);
            let mut f = Memory::new();
            let img = image(Slot::B);
            begin(&mut c, &mut f, Slot::B, &img);
            f.fail_program = Some(failure);
            let mut q = req(DATA, 2, c.next_sequence);
            q.length = 69;
            q.payload[4..69].copy_from_slice(&img);
            let _ = c.handle(&mut f, &q);
            let q = req(COMMIT, 2, c.next_sequence);
            let _ = c.handle(&mut f, &q);
            assert!(!image_valid(&mut f, Slot::B));
        }
    }
    #[test]
    fn reflash_erases_manifest_before_any_payload() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        upload(&mut c, &mut f, Slot::A);
        assert!(image_valid(&mut f, Slot::A));
        let q = req(ABORT, 0, c.next_sequence);
        assert_eq!(c.handle(&mut f, &q).status, 0);
        f.fail_erase = Some(f.erases.len() + 2);
        assert_eq!(
            begin(&mut c, &mut f, Slot::A, &image(Slot::A)).status,
            Status::Flash as u8
        );
        assert!(!image_valid(&mut f, Slot::A));
    }
    #[test]
    fn failed_commit_retains_offset_and_receiving_diagnostic_until_abort() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        let img = image(Slot::B);
        let mut q = req(BEGIN, 2, 1);
        q.length = 8;
        put(&mut q.payload, img.len() as u32);
        put(&mut q.payload[4..], crc32c(&img) ^ 1);
        assert_eq!(c.handle(&mut f, &q).status, 0);
        let mut q = req(DATA, 2, 2);
        q.length = 69;
        q.payload[4..69].copy_from_slice(&img);
        assert_eq!(c.handle(&mut f, &q).status, 0);
        let q = req(COMMIT, 2, 3);
        assert_eq!(c.handle(&mut f, &q).status, Status::Crc as u8);
        let r = c.handle(&mut f, &Packet::new(INFO));
        assert_eq!(get(&r.payload[32..]), 3);
        assert_eq!(get(&r.payload[40..]), 65);
        assert!(!image_valid(&mut f, Slot::B));
        let q = req(ABORT, 0, 4);
        assert_eq!(c.handle(&mut f, &q).status, 0);
        assert_eq!(c.offset(), 0);
        assert!(!c.faulted());
    }
    #[test]
    fn sequence_exhaustion_never_wraps_or_repeats_flash_operations() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        c.next_sequence = u32::MAX;
        let q = req(ABORT, 0, u32::MAX);
        let r = c.handle(&mut f, &q);
        assert_eq!(r.status, 0);
        assert_eq!(c.next_sequence, u32::MAX);
        assert!(c.faulted());
        assert_eq!(c.handle(&mut f, &q), r);
        let q = req(BEGIN, 1, 0);
        assert_eq!(c.handle(&mut f, &q).status, Status::Sequence as u8);
        assert!(f.erases.is_empty());
    }
    #[test]
    fn range_session_sequence_and_vector_boundaries() {
        let mut c = Core::new(0x12345678);
        let mut f = Memory::new();
        let mut q = req(BEGIN, 1, 1);
        q.session = 99;
        assert_eq!(c.handle(&mut f, &q).status, 2);
        assert_eq!(c.next_sequence, 1);
        q.session = c.session;
        q.length = 8;
        put(&mut q.payload, Slot::A.capacity() + 1);
        assert_eq!(c.handle(&mut f, &q).status, 7);
        assert!(f.erases.is_empty());
        assert_eq!(c.next_sequence, 2);
        assert!(vector_valid(
            Slot::A.origin(),
            9,
            0x24080000,
            Slot::A.origin() + 9
        ));
        assert!(!vector_valid(
            Slot::A.origin(),
            8,
            0x24080000,
            Slot::A.origin() + 9
        ));
        assert!(!vector_valid(
            Slot::A.origin(),
            32,
            0x24000000,
            Slot::A.origin() + 9
        ));
        assert!(!vector_valid(
            Slot::A.origin(),
            32,
            0x24080001,
            Slot::A.origin() + 9
        ));
    }
}
