//! Build-only vehicle geometry binding. Private profile contents never enter firmware.
use std::{
    env, fs,
    io::Write,
    path::Path,
    process::{Command, Stdio},
};
fn sha256(bytes: &[u8]) -> String {
    let mut child = Command::new("sha256sum")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("wheel geometry binding requires sha256sum");
    child
        .stdin
        .take()
        .unwrap()
        .write_all(bytes)
        .expect("cannot hash wheel geometry bytes");
    let result = child.wait_with_output().expect("cannot finish SHA256");
    assert!(result.status.success(), "cannot hash wheel geometry input");
    let text = String::from_utf8(result.stdout).expect("sha256sum output must be UTF-8");
    let digest = text.split_whitespace().next().expect("missing SHA256");
    assert!(
        digest.len() == 64 && digest.bytes().all(|b| b.is_ascii_hexdigit()),
        "invalid SHA256 output"
    );
    digest.to_owned()
}
fn main() {
    println!("cargo:rerun-if-env-changed=WHEEL_PROFILE");
    println!("cargo:rerun-if-env-changed=WHEEL_PROFILE_SHA256");
    println!("cargo:rerun-if-env-changed=WHEEL_PROFILE_HOST_DEFAULT");
    assert!(
        env::var("PROFILE").as_deref() != Ok("release")
            || env::var_os("WHEEL_PROFILE_HOST_DEFAULT").is_none(),
        "release cannot use the host-only default profile; select WHEEL_PROFILE explicitly"
    );
    let selected = env::var_os("WHEEL_PROFILE").expect(
        "set WHEEL_PROFILE explicitly; cargo.sh binds a public profile for non-release checks only",
    );
    let path =
        fs::canonicalize(selected).expect("WHEEL_PROFILE must name a readable selected profile");
    println!("cargo:rerun-if-changed={}", path.display());
    let bytes = fs::read(&path).expect("cannot read selected wheel profile");
    let digest = sha256(&bytes);
    let expected = env::var("WHEEL_PROFILE_SHA256").ok();
    assert!(
        env::var("PROFILE").as_deref() != Ok("release") || expected.is_some(),
        "release requires WHEEL_PROFILE_SHA256 to bind the selected profile"
    );
    if let Some(expected) = expected {
        assert_eq!(
            digest,
            expected.to_ascii_lowercase(),
            "selected wheel profile SHA256 differs"
        );
    }
    let profile: serde_json::Value =
        serde_json::from_slice(&bytes).expect("selected wheel profile is not valid JSON");
    let geometry = profile
        .get("vehicle_geometry")
        .expect("profile lacks vehicle_geometry");
    assert_eq!(
        geometry.pointer("/units/length").and_then(|v| v.as_str()),
        Some("m"),
        "wheel geometry must explicitly use metres"
    );
    let radius = geometry
        .get("wheel_radius_m")
        .and_then(|v| v.as_f64())
        .expect("wheel_radius_m must be numeric");
    let diameter = radius * 2.0;
    let diameter_f32 = diameter as f32;
    assert!(
        radius.is_finite() && radius > 0.0 && diameter_f32.is_finite() && diameter_f32 > 0.0,
        "wheel radius must produce a finite positive f32 diameter"
    );
    let length = geometry
        .get("length_m")
        .and_then(|v| v.as_f64())
        .expect("length_m must be numeric");
    let length_mm = (length * 1000.0 + 0.5).floor();
    assert!(
        length.is_finite()
            && length > 0.0
            && length_mm.is_finite()
            && length_mm >= 2.0
            && length_mm <= i32::MAX as f64,
        "vehicle length must round to positive int32 millimetres with a positive half-length"
    );
    let length_mm = length_mm as i64;
    let baseline_min_mm = length_mm / 2;
    let baseline_max_mm = length_mm + (length_mm + 1) / 2;
    assert!(
        baseline_max_mm <= i32::MAX as i64,
        "vehicle-length baseline envelope must fit positive int32 millimetres"
    );
    let out = env::var_os("OUT_DIR").expect("Cargo provides OUT_DIR");
    let out = Path::new(&out);
    let header = format!(
        "// Generated at build time from a SHA256-bound vehicle profile.\n\
         // Profile SHA256: {digest}\n\
         pub const WHEEL_RADIUS_M: f64 = f64::from_bits(0x{:016x});\n\
         pub const WHEEL_DIAMETER_M: f32 = f32::from_bits(0x{:08x});\n\
         pub const VEHICLE_LENGTH_MM: i32 = {length_mm};\n\
         pub const GNSS_BASELINE_MIN_MM: i32 = {baseline_min_mm};\n\
         pub const GNSS_BASELINE_MAX_MM: i32 = {baseline_max_mm};\n",
        radius.to_bits(),
        diameter_f32.to_bits()
    );
    let header_path = out.join("wheel_geometry.rs");
    fs::write(&header_path, &header).expect("cannot write wheel constants");
    let receipt = serde_json::json!({"schema":"h743-wheel-geometry-build-v1","profile_path":path,"profile_sha256":digest,"vehicle_geometry":geometry,"vehicle_length_m":length,"vehicle_length_mm":length_mm,"gnss_baseline_min_mm":baseline_min_mm,"gnss_baseline_max_mm":baseline_max_mm,"gnss_baseline_policy":"closed interval [floor(L_mm/2), ceil(3*L_mm/2)]; L_mm=floor(length_m*1000+0.5)","wheel_radius_m":radius,"wheel_diameter_m":diameter,"wheel_diameter_f32_bits":format!("0x{:08x}",diameter_f32.to_bits()),"meters_per_pulse_f32_bits":format!("0x{:08x}",(std::f32::consts::PI*diameter_f32/160.0).to_bits()),"generated_file":"wheel_geometry.rs","generated_sha256":sha256(header.as_bytes()),"firmware_expression":"core::f32::consts::PI * geometry::WHEEL_DIAMETER_M / 160.0","runtime_profile_io":false});
    fs::write(
        out.join("wheel_geometry_receipt.json"),
        serde_json::to_vec_pretty(&receipt).unwrap(),
    )
    .expect("cannot save wheel geometry binding receipt");
}
