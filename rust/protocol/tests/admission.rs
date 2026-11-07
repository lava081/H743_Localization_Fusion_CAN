use h743_protocol::{BootEnterReq, Error, Message, RawImu};

#[test]
fn required_bounded_nonce_and_unknown_fields() {
    assert_eq!(BootEnterReq::decode(&[]), Err(Error::Required));
    assert_eq!(BootEnterReq::decode(&[10, 16, 1]), Err(Error::Truncated));
    let mut short = [7; 17];
    short[..2].copy_from_slice(&[10, 15]);
    assert_eq!(BootEnterReq::decode(&short), Err(Error::Domain));
    let request = BootEnterReq {
        request_nonce: [7; 16],
    };
    let mut output = [0u8; 40];
    let size = request.encode(&mut output).unwrap();
    output[size..size + 3].copy_from_slice(&[0xf8, 0x07, 0x01]);
    assert_eq!(BootEnterReq::decode(&output[..size + 3]), Err(Error::Field));
    let mut duplicate = [0; 40];
    duplicate[..size].copy_from_slice(&output[..size]);
    duplicate[size..2 * size].copy_from_slice(&output[..size]);
    assert_eq!(
        BootEnterReq::decode(&duplicate[..2 * size]),
        Err(Error::Duplicate)
    );
}

#[test]
fn source_domains_and_nonfinite_measurements_are_independent() {
    let mut message = RawImu {
        source_id: 20,
        accel_x_mps2: f32::NAN,
        ..RawImu::default()
    };
    let mut output = [0u8; 128];
    assert!(message.encode(&mut output).is_ok());
    message.accel_x_mps2 = f32::INFINITY;
    assert_eq!(message.encode(&mut output), Err(Error::Domain));
    message.accel_x_mps2 = 1.0;
    message.source_id = 11;
    assert_eq!(message.encode(&mut output), Err(Error::Domain));
    message.source_id = 20;
    let n = message.encode(&mut output).unwrap();
    // raw_valid is required field13, and a boolean must be exactly0/1.
    let at = output[..n].windows(2).position(|b| b == [0x68, 0]).unwrap();
    output[at + 1] = 2;
    assert_eq!(RawImu::decode(&output[..n]), Err(Error::Domain));
}
