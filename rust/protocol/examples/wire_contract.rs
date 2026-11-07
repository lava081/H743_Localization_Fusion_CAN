//! Host-only interoperability adapter using the actual firmware protobuf/envelope.
use h743_protocol::{
    envelope::{self, Header},
    *,
};
fn unhex(text: &str) -> Vec<u8> {
    assert!(text.len().is_multiple_of(2));
    (0..text.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&text[i..i + 2], 16).unwrap())
        .collect()
}
fn roundtrip<T: Message>(input: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    T::decode(input)?.encode(out)
}
fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    assert_eq!(args.len(), 5);
    let kind: u8 = args[0].parse().unwrap();
    let boot: [u8; 16] = unhex(&args[1]).try_into().unwrap();
    let payload = unhex(&args[4]);
    let mut protobuf = [0; 734];
    let result = match kind {
        1 => roundtrip::<Hello>(&payload, &mut protobuf),
        2 => roundtrip::<Localization>(&payload, &mut protobuf),
        3 => roundtrip::<HeadingFusion>(&payload, &mut protobuf),
        4 => roundtrip::<Wheel>(&payload, &mut protobuf),
        5 => roundtrip::<NavDiag>(&payload, &mut protobuf),
        6 => roundtrip::<RuntimeDiag>(&payload, &mut protobuf),
        7 => roundtrip::<F9PDiag>(&payload, &mut protobuf),
        8 => roundtrip::<RtkDiag>(&payload, &mut protobuf),
        9 => roundtrip::<DualGnss>(&payload, &mut protobuf),
        10 => roundtrip::<TimeDiag>(&payload, &mut protobuf),
        11 => roundtrip::<Pose>(&payload, &mut protobuf),
        12 => roundtrip::<ClockRef>(&payload, &mut protobuf),
        13 => roundtrip::<TimedState>(&payload, &mut protobuf),
        14 => roundtrip::<GnssConfigAudit>(&payload, &mut protobuf),
        15 => roundtrip::<HeadingDiag>(&payload, &mut protobuf),
        240 => roundtrip::<ProbeReq>(&payload, &mut protobuf),
        241 => roundtrip::<ProbeReply>(&payload, &mut protobuf),
        242 => roundtrip::<CoarseUtcSeed>(&payload, &mut protobuf),
        243 => roundtrip::<GnssRelayOpen>(&payload, &mut protobuf),
        244 => roundtrip::<GnssRtcmFragment>(&payload, &mut protobuf),
        245 => roundtrip::<GnssRelayAck>(&payload, &mut protobuf),
        246 => roundtrip::<GnssGga>(&payload, &mut protobuf),
        247 => roundtrip::<GnssRelayStatus>(&payload, &mut protobuf),
        248 => roundtrip::<GnssRelayClose>(&payload, &mut protobuf),
        16 => roundtrip::<GnssPvt>(&payload, &mut protobuf),
        17 => roundtrip::<RawImu>(&payload, &mut protobuf),
        18 => roundtrip::<RawWheel>(&payload, &mut protobuf),
        19 => roundtrip::<RawMag>(&payload, &mut protobuf),
        249 => roundtrip::<BootEnterReq>(&payload, &mut protobuf),
        250 => roundtrip::<BootEnterAck>(&payload, &mut protobuf),
        _ => Err(Error::Domain),
    };
    let Ok(size) = result else { std::process::exit(2) };
    let mut wire = [0; 774];
    let n = envelope::encode(
        Header {
            kind,
            boot_id: boot,
            attempt_sequence: args[2].parse().unwrap(),
            clock_us: args[3].parse().unwrap(),
        },
        &protobuf[..size],
        &mut wire,
    )
    .unwrap();
    for b in &protobuf[..size] {
        print!("{b:02x}");
    }
    print!(" ");
    for b in &wire[..n] {
        print!("{b:02x}");
    }
    println!();
}
