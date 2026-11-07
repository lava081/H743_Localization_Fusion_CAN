// @generated independent oracle using Google protobuf; tools/golden.py --check
use h743_protocol::*;
#[test]
fn google_hello_0() {
    let expected: &[u8] = &[8, 0, 18, 12, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 26, 19, 98, 117, 105, 108, 100, 45, 112, 114, 111, 100, 117, 99, 116, 105, 111, 110, 45, 118, 53, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0];
    let message = Hello::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_hello_1() {
    let expected: &[u8] = &[8, 1, 18, 12, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 26, 63, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 15, 48, 255, 255, 255, 255, 15, 56, 255, 1, 64, 255, 1];
    let message = Hello::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_localization_0() {
    let expected: &[u8] = &[8, 0, 17, 0, 0, 0, 0, 0, 0, 0, 128, 25, 0, 0, 0, 0, 0, 0, 0, 128, 37, 0, 0, 0, 128, 45, 0, 0, 0, 128, 53, 0, 0, 0, 128, 61, 0, 0, 0, 128, 69, 0, 0, 0, 128, 77, 0, 0, 0, 128, 80, 0, 88, 0, 101, 0, 0, 0, 128, 104, 0, 117, 0, 0, 0, 128, 120, 0, 128, 1, 0, 136, 1, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0, 168, 1, 0, 176, 1, 0, 184, 1, 0];
    let message = Localization::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_localization_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 17, 0, 0, 0, 0, 0, 0, 244, 191, 25, 0, 0, 0, 0, 0, 0, 244, 191, 37, 0, 0, 160, 191, 45, 0, 0, 160, 191, 53, 0, 0, 160, 191, 61, 0, 0, 160, 191, 69, 0, 0, 160, 191, 77, 0, 0, 160, 191, 80, 7, 88, 1, 101, 0, 0, 160, 191, 104, 1, 117, 0, 0, 160, 191, 120, 1, 128, 1, 1, 136, 1, 1, 144, 1, 1, 152, 1, 2, 160, 1, 1, 168, 1, 1, 176, 1, 1, 184, 1, 255, 1];
    let message = Localization::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_heading_fusion_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 29, 0, 0, 0, 128, 37, 0, 0, 0, 128, 40, 0, 48, 0, 56, 0, 69, 0, 0, 0, 128, 77, 0, 0, 0, 128, 80, 0];
    let message = HeadingFusion::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_heading_fusion_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 29, 0, 0, 160, 191, 37, 0, 0, 160, 191, 40, 1, 48, 255, 1, 56, 255, 255, 255, 255, 15, 69, 0, 0, 160, 191, 77, 0, 0, 160, 191, 80, 9];
    let message = HeadingFusion::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_wheel_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 53, 0, 0, 0, 128, 61, 0, 0, 0, 128, 64, 0, 72, 0, 85, 0, 0, 0, 128, 93, 0, 0, 0, 128, 96, 0, 109, 0, 0, 0, 128, 112, 0, 125, 0, 0, 0, 128, 128, 1, 0, 136, 1, 0, 149, 1, 0, 0, 0, 128, 157, 1, 0, 0, 0, 128, 160, 1, 0, 173, 1, 0, 0, 0, 128, 176, 1, 0, 184, 1, 0, 192, 1, 0];
    let message = Wheel::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_wheel_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 15, 40, 1, 53, 0, 0, 160, 191, 61, 0, 0, 160, 191, 64, 1, 72, 1, 85, 0, 0, 160, 191, 93, 0, 0, 160, 191, 96, 1, 109, 0, 0, 160, 191, 112, 1, 125, 0, 0, 160, 191, 128, 1, 2, 136, 1, 1, 149, 1, 0, 0, 160, 191, 157, 1, 0, 0, 160, 191, 160, 1, 1, 173, 1, 0, 0, 160, 191, 176, 1, 1, 184, 1, 1, 192, 1, 255, 1];
    let message = Wheel::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_nav_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 121, 0, 0, 0, 0, 0, 0, 0, 128, 129, 1, 0, 0, 0, 0, 0, 0, 0, 128, 136, 1, 0, 144, 1, 0, 157, 1, 0, 0, 0, 128, 160, 1, 0, 168, 1, 0, 176, 1, 0, 184, 1, 0, 192, 1, 0, 200, 1, 0, 208, 1, 0, 216, 1, 0, 224, 1, 0, 232, 1, 0, 240, 1, 0, 253, 1, 0, 0, 0, 128, 128, 2, 0, 136, 2, 0, 144, 2, 0, 152, 2, 0, 160, 2, 0, 168, 2, 0, 176, 2, 0, 184, 2, 0, 192, 2, 0, 200, 2, 0, 208, 2, 0, 216, 2, 0, 224, 2, 0, 232, 2, 0, 245, 2, 0, 0, 0, 128, 253, 2, 0, 0, 0, 128, 133, 3, 0, 0, 0, 128];
    let message = NavDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_nav_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 1, 24, 1, 32, 1, 40, 1, 48, 255, 1, 56, 255, 1, 64, 1, 72, 1, 80, 1, 88, 1, 96, 1, 104, 255, 1, 112, 1, 121, 0, 0, 0, 0, 0, 0, 244, 191, 129, 1, 0, 0, 0, 0, 0, 0, 244, 191, 136, 1, 255, 255, 255, 255, 15, 144, 1, 255, 255, 255, 255, 15, 157, 1, 0, 0, 160, 191, 160, 1, 1, 168, 1, 255, 1, 176, 1, 255, 255, 255, 255, 15, 184, 1, 255, 255, 255, 255, 15, 192, 1, 255, 255, 255, 255, 15, 200, 1, 255, 255, 255, 255, 15, 208, 1, 255, 255, 255, 255, 15, 216, 1, 255, 255, 255, 255, 15, 224, 1, 255, 255, 255, 255, 15, 232, 1, 255, 255, 255, 255, 15, 240, 1, 255, 255, 255, 255, 15, 253, 1, 0, 0, 160, 191, 128, 2, 255, 1, 136, 2, 255, 1, 144, 2, 255, 1, 152, 2, 255, 255, 255, 255, 15, 160, 2, 255, 255, 255, 255, 15, 168, 2, 255, 255, 255, 255, 15, 176, 2, 1, 184, 2, 1, 192, 2, 1, 200, 2, 255, 255, 255, 255, 15, 208, 2, 255, 255, 255, 255, 15, 216, 2, 255, 255, 255, 255, 15, 224, 2, 255, 255, 255, 255, 15, 232, 2, 255, 1, 245, 2, 0, 0, 160, 191, 253, 2, 0, 0, 160, 191, 133, 3, 0, 0, 160, 191];
    let message = NavDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_runtime_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 26, 19, 98, 117, 105, 108, 100, 45, 112, 114, 111, 100, 117, 99, 116, 105, 111, 110, 45, 118, 53, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 136, 1, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0];
    let message = RuntimeDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_runtime_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 1, 26, 63, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 15, 48, 255, 255, 255, 255, 15, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 15, 72, 255, 255, 255, 255, 15, 80, 255, 255, 255, 255, 15, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 15, 104, 255, 255, 255, 255, 15, 112, 255, 255, 255, 255, 15, 120, 255, 255, 255, 255, 15, 128, 1, 255, 255, 255, 255, 15, 136, 1, 255, 255, 255, 255, 15, 144, 1, 255, 255, 255, 255, 15, 152, 1, 255, 255, 255, 255, 15, 160, 1, 1];
    let message = RuntimeDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_f9p_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 109, 0, 0, 0, 128, 117, 0, 0, 0, 128, 120, 0, 128, 1, 0];
    let message = F9PDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_f9p_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 15, 48, 255, 255, 255, 255, 15, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 15, 72, 255, 255, 255, 255, 15, 80, 255, 255, 255, 255, 15, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 15, 109, 0, 0, 160, 191, 117, 0, 0, 160, 191, 120, 255, 1, 128, 1, 255, 1];
    let message = F9PDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_rtk_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0];
    let message = RtkDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_rtk_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 1, 24, 1, 32, 1, 40, 255, 1, 48, 3, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 15, 72, 255, 1, 80, 1, 88, 1, 96, 255, 1, 104, 3, 112, 255, 255, 255, 255, 15];
    let message = RtkDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_dual_gnss_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 136, 1, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0];
    let message = DualGnss::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_dual_gnss_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 1, 32, 1, 40, 1, 48, 255, 1, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 15, 72, 255, 255, 255, 255, 15, 80, 255, 1, 88, 255, 255, 255, 255, 15, 96, 1, 104, 255, 255, 255, 255, 15, 112, 255, 255, 255, 255, 15, 120, 255, 255, 255, 255, 15, 128, 1, 255, 255, 255, 255, 15, 136, 1, 255, 255, 255, 255, 15, 144, 1, 255, 255, 255, 255, 15, 152, 1, 255, 255, 255, 255, 15, 160, 1, 255, 255, 255, 255, 15];
    let message = DualGnss::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_time_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 136, 1, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0, 168, 1, 0];
    let message = TimeDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_time_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 15, 48, 1, 56, 1, 64, 1, 72, 1, 80, 255, 1, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 15, 104, 255, 255, 255, 255, 15, 112, 255, 255, 255, 255, 15, 120, 1, 128, 1, 1, 136, 1, 255, 255, 255, 255, 15, 144, 1, 255, 255, 255, 255, 15, 152, 1, 1, 160, 1, 255, 255, 255, 255, 15, 168, 1, 255, 255, 255, 255, 15];
    let message = TimeDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_pose_0() {
    let expected: &[u8] = &[8, 0, 21, 0, 0, 0, 128, 29, 0, 0, 0, 128, 37, 0, 0, 0, 128, 45, 0, 0, 0, 128, 53, 0, 0, 0, 128, 56, 0, 64, 0];
    let message = Pose::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_pose_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 21, 0, 0, 160, 191, 29, 0, 0, 160, 191, 37, 0, 0, 160, 191, 45, 0, 0, 160, 191, 53, 0, 0, 160, 191, 56, 1, 64, 1];
    let message = Pose::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_clock_ref_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 57, 0, 0, 0, 0, 0, 0, 0, 0, 64, 192, 132, 61, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 136, 1, 1, 144, 1, 0, 152, 1, 0, 160, 1, 0, 168, 1, 0, 176, 1, 0, 184, 1, 0, 192, 1, 0, 200, 1, 0, 208, 1, 0, 216, 1, 0, 224, 1, 0, 232, 1, 0, 240, 1, 0];
    let message = ClockRef::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_clock_ref_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 3, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 57, 0, 0, 0, 0, 0, 0, 0, 128, 64, 192, 132, 61, 72, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 80, 1, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 104, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 112, 1, 120, 1, 128, 1, 255, 255, 255, 255, 15, 136, 1, 4, 144, 1, 1, 152, 1, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 160, 1, 3, 168, 1, 4, 176, 1, 255, 255, 255, 255, 15, 184, 1, 255, 255, 255, 255, 15, 192, 1, 255, 1, 200, 1, 255, 255, 255, 255, 15, 208, 1, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 216, 1, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 224, 1, 255, 255, 255, 255, 15, 232, 1, 1, 240, 1, 1];
    let message = ClockRef::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_timed_state_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 65, 0, 0, 0, 0, 0, 0, 0, 128, 73, 0, 0, 0, 0, 0, 0, 0, 128, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 137, 1, 0, 0, 0, 0, 0, 0, 0, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0, 168, 1, 0, 178, 1, 24, 8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 186, 1, 24, 8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 194, 1, 24, 8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 202, 1, 24, 8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0];
    let message = TimedState::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_timed_state_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 32, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 40, 255, 255, 255, 255, 15, 48, 255, 255, 255, 255, 15, 56, 1, 65, 0, 0, 0, 0, 0, 0, 244, 191, 73, 0, 0, 0, 0, 0, 0, 244, 191, 80, 1, 88, 1, 96, 255, 1, 104, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 112, 255, 255, 255, 255, 15, 120, 255, 255, 255, 255, 15, 128, 1, 1, 137, 1, 0, 0, 0, 0, 0, 0, 0, 128, 144, 1, 1, 152, 1, 1, 160, 1, 1, 168, 1, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 178, 1, 86, 8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 32, 10, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 56, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 1, 80, 1, 88, 1, 96, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 186, 1, 86, 8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 32, 10, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 56, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 1, 80, 1, 88, 1, 96, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 194, 1, 86, 8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 32, 10, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 56, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 1, 80, 1, 88, 1, 96, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 202, 1, 86, 8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 32, 10, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 56, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 1, 80, 1, 88, 1, 96, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1];
    let message = TimedState::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_config_audit_0() {
    let expected: &[u8] = &[8, 10, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0];
    let message = GnssConfigAudit::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_config_audit_1() {
    let expected: &[u8] = &[8, 11, 16, 255, 255, 255, 255, 15, 24, 7, 32, 5, 40, 255, 255, 255, 255, 15, 48, 63, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 15, 72, 255, 255, 255, 255, 15, 80, 255, 255, 255, 255, 15, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 15];
    let message = GnssConfigAudit::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_heading_diag_0() {
    let expected: &[u8] = &[8, 0, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 109, 0, 0, 0, 128, 117, 0, 0, 0, 128, 125, 0, 0, 0, 128, 133, 1, 0, 0, 0, 128, 141, 1, 0, 0, 0, 128, 149, 1, 0, 0, 0, 128, 157, 1, 0, 0, 0, 128, 165, 1, 0, 0, 0, 128, 169, 1, 0, 0, 0, 0, 0, 0, 0, 128, 177, 1, 0, 0, 0, 0, 0, 0, 0, 128, 189, 1, 0, 0, 0, 128, 197, 1, 0, 0, 0, 128, 200, 1, 0, 208, 1, 0, 216, 1, 0, 224, 1, 0];
    let message = HeadingDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_heading_diag_1() {
    let expected: &[u8] = &[8, 255, 255, 255, 255, 15, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 15, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 15, 56, 255, 255, 255, 255, 15, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 80, 255, 255, 255, 255, 15, 88, 255, 255, 255, 255, 15, 96, 255, 255, 3, 109, 0, 0, 160, 191, 117, 0, 0, 160, 191, 125, 0, 0, 160, 191, 133, 1, 0, 0, 160, 191, 141, 1, 0, 0, 160, 191, 149, 1, 0, 0, 160, 191, 157, 1, 0, 0, 160, 191, 165, 1, 0, 0, 160, 191, 169, 1, 0, 0, 0, 0, 0, 0, 244, 191, 177, 1, 0, 0, 0, 0, 0, 0, 244, 191, 189, 1, 0, 0, 160, 191, 197, 1, 0, 0, 160, 191, 200, 1, 255, 255, 255, 255, 15, 208, 1, 255, 255, 255, 255, 15, 216, 1, 255, 1, 224, 1, 255, 1];
    let message = HeadingDiag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_probe_req_0() {
    let expected: &[u8] = &[];
    let message = ProbeReq::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_probe_req_1() {
    let expected: &[u8] = &[];
    let message = ProbeReq::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_probe_reply_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 17, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0];
    let message = ProbeReply::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_probe_reply_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 255, 255, 255, 255, 255, 255, 255, 255, 24, 192, 154, 12];
    assert_eq!(ProbeReply::decode(expected), Err(Error::Domain));
}
#[test]
fn google_probe_reply_valid_boundary() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 191, 242, 252, 255, 255, 255, 255, 255, 24, 192, 154, 12];
    let message = ProbeReply::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_coarse_utc_seed_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 17, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0];
    let message = CoarseUtcSeed::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_coarse_utc_seed_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 0, 0, 0, 0, 0, 0, 0, 128, 24, 255, 147, 235, 220, 3];
    assert_eq!(CoarseUtcSeed::decode(expected), Err(Error::Domain));
}
#[test]
fn google_coarse_utc_seed_valid_boundary() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 0, 40, 13, 205, 255, 255, 255, 127, 24, 255, 175, 203, 151, 3];
    let message = CoarseUtcSeed::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_open_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 18, 5, 0, 17, 34, 51, 68, 24, 0];
    let message = GnssRelayOpen::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_open_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 18, 5, 1, 18, 35, 52, 69, 24, 255, 255, 255, 255, 15];
    let message = GnssRelayOpen::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_rtcm_fragment_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 0, 24, 0, 32, 6, 40, 1, 50, 1, 0];
    let message = GnssRtcmFragment::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_rtcm_fragment_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 16, 255, 255, 255, 255, 15, 24, 132, 8, 32, 133, 8, 40, 232, 7, 50, 64, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 33, 50, 67, 84, 101, 118, 135, 152, 169, 186, 203, 220, 237, 254, 15, 32, 49, 66, 83, 100, 117, 134, 151, 168, 185, 202, 219, 236, 253, 14, 31, 48];
    assert_eq!(GnssRtcmFragment::decode(expected), Err(Error::Domain));
}
#[test]
fn google_gnss_rtcm_fragment_valid_boundary() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 16, 255, 255, 255, 255, 15, 24, 197, 7, 32, 133, 8, 40, 232, 7, 50, 64, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 33, 50, 67, 84, 101, 118, 135, 152, 169, 186, 203, 220, 237, 254, 15, 32, 49, 66, 83, 100, 117, 134, 151, 168, 185, 202, 219, 236, 253, 14, 31, 48];
    let message = GnssRtcmFragment::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_ack_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0];
    let message = GnssRelayAck::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_ack_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 16, 255, 255, 255, 255, 15, 24, 133, 8, 32, 64, 40, 6, 48, 13];
    let message = GnssRelayAck::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_gga_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 0, 24, 10, 34, 5, 0, 17, 34, 51, 68, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 90, 0];
    let message = GnssGga::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_gga_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 16, 255, 255, 255, 255, 15, 24, 11, 34, 5, 1, 18, 35, 52, 69, 40, 255, 255, 255, 255, 15, 48, 255, 255, 255, 255, 15, 56, 255, 135, 178, 160, 2, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 72, 220, 11, 80, 1, 90, 128, 1, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 33, 50, 67, 84, 101, 118, 135, 152, 169, 186, 203, 220, 237, 254, 15, 32, 49, 66, 83, 100, 117, 134, 151, 168, 185, 202, 219, 236, 253, 14, 31, 48, 65, 82, 99, 116, 133, 150, 167, 184, 201, 218, 235, 252, 13, 30, 47, 64, 81, 98, 115, 132, 149, 166, 183, 200, 217, 234, 251, 12, 29, 46, 63, 80, 97, 114, 131, 148, 165, 182, 199, 216, 233, 250, 11, 28, 45, 62, 79, 96, 113, 130, 147, 164, 181, 198, 215, 232, 249, 10, 27, 44, 61, 78, 95, 112];
    let message = GnssGga::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_status_0() {
    let expected: &[u8] = &[8, 10, 16, 0, 24, 0, 34, 5, 0, 17, 34, 51, 68, 40, 0, 48, 0, 56, 0, 64, 0, 72, 0, 80, 0, 88, 0, 96, 0, 104, 0, 112, 0];
    let message = GnssRelayStatus::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_status_1() {
    let expected: &[u8] = &[8, 11, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 34, 5, 1, 18, 35, 52, 69, 40, 2, 48, 255, 255, 255, 255, 15, 56, 255, 1, 64, 255, 1, 72, 255, 255, 255, 255, 15, 80, 255, 255, 255, 255, 15, 88, 2, 96, 13, 104, 255, 255, 255, 255, 15, 112, 255, 255, 255, 255, 15];
    let message = GnssRelayStatus::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_close_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255];
    let message = GnssRelayClose::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_relay_close_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0];
    let message = GnssRelayClose::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_pvt_0() {
    let expected: &[u8] = &[8, 10, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 65, 0, 0, 0, 0, 0, 0, 0, 128, 73, 0, 0, 0, 0, 0, 0, 0, 128, 81, 0, 0, 0, 0, 0, 0, 0, 128, 93, 0, 0, 0, 128, 101, 0, 0, 0, 128, 109, 0, 0, 0, 128, 117, 0, 0, 0, 128, 125, 0, 0, 0, 128, 133, 1, 0, 0, 0, 128, 136, 1, 0, 144, 1, 0, 152, 1, 0, 160, 1, 0, 168, 1, 0, 176, 1, 0, 184, 1, 0, 192, 1, 0];
    let message = GnssPvt::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_gnss_pvt_1() {
    let expected: &[u8] = &[8, 11, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 40, 255, 135, 178, 160, 2, 48, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 56, 255, 255, 255, 255, 15, 65, 0, 0, 0, 0, 0, 0, 244, 191, 73, 0, 0, 0, 0, 0, 0, 244, 191, 81, 0, 0, 0, 0, 0, 0, 244, 191, 93, 0, 0, 160, 191, 101, 0, 0, 160, 191, 109, 0, 0, 160, 191, 117, 0, 0, 160, 191, 125, 0, 0, 160, 191, 133, 1, 0, 0, 160, 191, 136, 1, 255, 1, 144, 1, 3, 152, 1, 255, 1, 160, 1, 1, 168, 1, 1, 176, 1, 1, 184, 1, 1, 192, 1, 1];
    let message = GnssPvt::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_imu_0() {
    let expected: &[u8] = &[8, 20, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 61, 0, 0, 0, 128, 69, 0, 0, 0, 128, 77, 0, 0, 0, 128, 85, 0, 0, 0, 128, 93, 0, 0, 0, 128, 101, 0, 0, 0, 128, 104, 0, 112, 0];
    let message = RawImu::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_imu_1() {
    let expected: &[u8] = &[8, 20, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 15, 61, 0, 0, 160, 191, 69, 0, 0, 160, 191, 77, 0, 0, 160, 191, 85, 0, 0, 160, 191, 93, 0, 0, 160, 191, 101, 0, 0, 160, 191, 104, 1, 112, 1];
    let message = RawImu::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_wheel_0() {
    let expected: &[u8] = &[8, 30, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 56, 0, 64, 0, 77, 0, 0, 0, 128, 85, 0, 0, 0, 128, 88, 0, 96, 0, 104, 0, 112, 0, 120, 0, 128, 1, 0, 136, 1, 0, 144, 1, 0, 152, 1, 0];
    let message = RawWheel::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_wheel_1() {
    let expected: &[u8] = &[8, 30, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 15, 56, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 64, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 77, 0, 0, 160, 191, 85, 0, 0, 160, 191, 88, 255, 255, 255, 255, 15, 96, 255, 255, 255, 255, 15, 104, 255, 255, 255, 255, 15, 112, 255, 255, 255, 255, 15, 120, 1, 128, 1, 1, 136, 1, 1, 144, 1, 1, 152, 1, 1];
    let message = RawWheel::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_mag_0() {
    let expected: &[u8] = &[8, 20, 16, 0, 24, 0, 32, 0, 40, 0, 48, 0, 61, 0, 0, 0, 128, 69, 0, 0, 0, 128, 77, 0, 0, 0, 128, 80, 0, 88, 0];
    let message = RawMag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_raw_mag_1() {
    let expected: &[u8] = &[8, 20, 16, 255, 255, 255, 255, 15, 24, 255, 255, 255, 255, 15, 32, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 40, 255, 255, 255, 255, 255, 255, 255, 255, 255, 1, 48, 255, 255, 255, 255, 15, 61, 0, 0, 160, 191, 69, 0, 0, 160, 191, 77, 0, 0, 160, 191, 80, 1, 88, 1];
    let message = RawMag::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_boot_enter_req_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255];
    let message = BootEnterReq::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_boot_enter_req_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0];
    let message = BootEnterReq::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_boot_enter_ack_0() {
    let expected: &[u8] = &[10, 16, 0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255, 16, 0];
    let message = BootEnterAck::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
#[test]
fn google_boot_enter_ack_1() {
    let expected: &[u8] = &[10, 16, 1, 18, 35, 52, 69, 86, 103, 120, 137, 154, 171, 188, 205, 222, 239, 0, 16, 0];
    let message = BootEnterAck::decode(expected).unwrap();
    let mut output = [0u8; 734];
    let length = message.encode(&mut output).unwrap();
    assert_eq!(&output[..length], expected);
}
