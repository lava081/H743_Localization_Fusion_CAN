//! Frozen independently compiled deployed-C wire traces; no legacy source needed.
use h743_boot_contract::*;
struct Memory(Vec<u8>);
impl Flash for Memory {
    fn read(&mut self, a: u32, p: &mut [u8]) -> Result<(), ()> {
        let o = (a - 0x08000000) as usize;
        p.copy_from_slice(&self.0[o..o + p.len()]);
        Ok(())
    }
    fn erase_sector(&mut self, a: u32) -> Result<(), ()> {
        let o = (a - 0x08000000) as usize;
        self.0[o..o + 0x20000].fill(255);
        Ok(())
    }
    fn program_word(&mut self, a: u32, p: &[u8; 32]) -> Result<(), ()> {
        let o = (a - 0x08000000) as usize;
        if self.0[o..o + 32].iter().any(|v| *v != 255) {
            return Err(());
        }
        self.0[o..o + 32].copy_from_slice(p);
        Ok(())
    }
}

fn frames(mut stream: &[u8]) -> Vec<&[u8]> {
    let mut out = Vec::new();
    while !stream.is_empty() {
        assert!(stream.len() >= 2);
        let n = u16::from_le_bytes([stream[0], stream[1]]) as usize;
        stream = &stream[2..];
        assert!((24..=MAX_FRAME).contains(&n));
        assert!(stream.len() >= n);
        out.push(&stream[..n]);
        stream = &stream[n..];
    }
    out
}
fn packet(frame: &[u8]) -> Packet {
    let mut parser = Parser::new();
    let mut decoded = None;
    for (i, byte) in frame.iter().enumerate() {
        match parser.feed(*byte) {
            Parse::Packet(p) => {
                assert_eq!(i, frame.len() - 1);
                decoded = Some(p)
            }
            Parse::None => {}
            Parse::BadCrc => panic!("frozen frame CRC invalid"),
        }
    }
    decoded.expect("complete packet")
}
#[test]
fn frozen_deployed_c_replies_remain_byte_compatible() {
    let requests = frames(include_bytes!("fixtures/h7bl_requests.trace"));
    let replies = frames(include_bytes!("fixtures/h7bl_responses.trace"));
    assert_eq!(requests.len(), 141);
    assert_eq!(requests.len(), replies.len());
    let mut core = Core::new(0x12345678);
    let mut flash = Memory(vec![255; 0x200000]);
    for (index, (request, expected)) in requests.iter().zip(replies).enumerate() {
        let q = packet(request);
        let actual = core.handle(&mut flash, &q);
        let mut bytes = [0; MAX_FRAME];
        let n = actual.encode(&mut bytes).unwrap();
        assert_eq!(
            &bytes[..n],
            expected,
            "frozen C wire reply differs at request {index}"
        );
    }
    assert!(image_valid(&mut flash, Slot::A));
    assert!(image_valid(&mut flash, Slot::B));
}
