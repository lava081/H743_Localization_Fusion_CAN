//! A small proto2 scalar codec. Required fields and domains are validated once,
//! when constructing an encoded message or admitting an inbound message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Capacity,
    Truncated,
    Varint,
    WireType,
    Field,
    Required,
    Domain,
    Duplicate,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bytes<const N: usize> {
    data: [u8; N],
    len: usize,
}
impl<const N: usize> Default for Bytes<N> {
    fn default() -> Self {
        Self {
            data: [0; N],
            len: 0,
        }
    }
}
impl<const N: usize> Bytes<N> {
    pub fn new(bytes: &[u8]) -> Result<Self, Error> {
        if bytes.len() > N {
            return Err(Error::Capacity);
        }
        let mut value = Self::default();
        value.data[..bytes.len()].copy_from_slice(bytes);
        value.len = bytes.len();
        Ok(value)
    }
    pub fn as_slice(&self) -> &[u8] {
        &self.data[..self.len]
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}
pub trait Message: Sized {
    fn validate(&self) -> Result<(), Error>;
    fn encode(&self, output: &mut [u8]) -> Result<usize, Error>;
    fn decode(input: &[u8]) -> Result<Self, Error>;
}
pub trait WireMessage: Message {
    const KIND: u8;
}
pub struct Writer<'a> {
    bytes: &'a mut [u8],
    used: usize,
}
impl<'a> Writer<'a> {
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self { bytes, used: 0 }
    }
    pub fn len(&self) -> usize {
        self.used
    }
    pub fn is_empty(&self) -> bool {
        self.used == 0
    }
    fn byte(&mut self, byte: u8) -> Result<(), Error> {
        let dst = self.bytes.get_mut(self.used).ok_or(Error::Capacity)?;
        *dst = byte;
        self.used += 1;
        Ok(())
    }
    fn raw(&mut self, data: &[u8]) -> Result<(), Error> {
        let end = self.used.checked_add(data.len()).ok_or(Error::Capacity)?;
        self.bytes
            .get_mut(self.used..end)
            .ok_or(Error::Capacity)?
            .copy_from_slice(data);
        self.used = end;
        Ok(())
    }
    fn varint(&mut self, mut v: u64) -> Result<(), Error> {
        while v >= 128 {
            self.byte((v as u8) | 128)?;
            v >>= 7;
        }
        self.byte(v as u8)
    }
    pub fn uint(&mut self, tag: u32, v: u64) -> Result<(), Error> {
        self.varint((tag as u64) << 3)?;
        self.varint(v)
    }
    pub fn sint(&mut self, tag: u32, v: i64) -> Result<(), Error> {
        self.uint(tag, ((v as u64) << 1) ^ ((v >> 63) as u64))
    }
    pub fn fixed32(&mut self, tag: u32, v: u32) -> Result<(), Error> {
        self.varint(((tag as u64) << 3) | 5)?;
        self.raw(&v.to_le_bytes())
    }
    pub fn fixed64(&mut self, tag: u32, v: u64) -> Result<(), Error> {
        self.varint(((tag as u64) << 3) | 1)?;
        self.raw(&v.to_le_bytes())
    }
    pub fn bytes(&mut self, tag: u32, v: &[u8]) -> Result<(), Error> {
        self.varint(((tag as u64) << 3) | 2)?;
        self.varint(v.len() as u64)?;
        self.raw(v)
    }
    pub fn nested<M: Message>(&mut self, tag: u32, v: &M) -> Result<(), Error> {
        let mut tmp = [0u8; 512];
        let n = v.encode(&mut tmp)?;
        self.bytes(tag, &tmp[..n])
    }
}
pub struct Reader<'a> {
    bytes: &'a [u8],
    used: usize,
}
impl<'a> Reader<'a> {
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, used: 0 }
    }
    fn byte(&mut self) -> Result<u8, Error> {
        let byte = *self.bytes.get(self.used).ok_or(Error::Truncated)?;
        self.used += 1;
        Ok(byte)
    }
    fn raw(&mut self, len: usize) -> Result<&'a [u8], Error> {
        let end = self.used.checked_add(len).ok_or(Error::Truncated)?;
        let bytes = self.bytes.get(self.used..end).ok_or(Error::Truncated)?;
        self.used = end;
        Ok(bytes)
    }
    pub fn varint(&mut self) -> Result<u64, Error> {
        let mut n = 0u64;
        for i in 0..10 {
            let b = self.byte()?;
            if i == 9 && b > 1 {
                return Err(Error::Varint);
            }
            n |= ((b & 127) as u64) << (i * 7);
            if b < 128 {
                return Ok(n);
            }
        }
        Err(Error::Varint)
    }
    pub fn next_field(&mut self) -> Result<Option<(u32, u8)>, Error> {
        if self.used == self.bytes.len() {
            return Ok(None);
        }
        let tag = self.varint()?;
        if tag >> 3 == 0 || tag >> 3 > 0x1fffffff {
            return Err(Error::Field);
        }
        Ok(Some(((tag >> 3) as u32, (tag & 7) as u8)))
    }
    pub fn uint(&mut self, wire: u8) -> Result<u64, Error> {
        if wire != 0 {
            return Err(Error::WireType);
        }
        self.varint()
    }
    pub fn sint(&mut self, wire: u8) -> Result<i64, Error> {
        let n = self.uint(wire)?;
        Ok(((n >> 1) as i64) ^ -((n & 1) as i64))
    }
    pub fn fixed32(&mut self, wire: u8) -> Result<u32, Error> {
        if wire != 5 {
            return Err(Error::WireType);
        }
        let b = self.raw(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    pub fn fixed64(&mut self, wire: u8) -> Result<u64, Error> {
        if wire != 1 {
            return Err(Error::WireType);
        }
        let b = self.raw(8)?;
        Ok(u64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    pub fn bytes(&mut self, wire: u8) -> Result<&'a [u8], Error> {
        if wire != 2 {
            return Err(Error::WireType);
        }
        let n = self.varint()?;
        let n = usize::try_from(n).map_err(|_| Error::Capacity)?;
        self.raw(n)
    }
    pub fn skip(&mut self, wire: u8) -> Result<(), Error> {
        match wire {
            0 => {
                self.varint()?;
            }
            1 => {
                self.raw(8)?;
            }
            2 => {
                self.bytes(2)?;
            }
            5 => {
                self.raw(4)?;
            }
            _ => return Err(Error::WireType),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn overflow_is_rejected() {
        assert_eq!(Reader::new(&[255; 10]).varint(), Err(Error::Varint));
    }
    #[test]
    fn signed_roundtrip() {
        for n in [i64::MIN, -42, 0, 42, i64::MAX] {
            let mut b = [0; 16];
            let mut w = Writer::new(&mut b);
            w.sint(1, n).unwrap();
            let l = w.len();
            let mut r = Reader::new(&b[..l]);
            assert_eq!(r.next_field(), Ok(Some((1, 0))));
            assert_eq!(r.sint(0), Ok(n));
        }
    }
}
