#![allow(clippy::approx_constant)] // Frozen sensor readings are measurements, not mathematical constants.
                                   // Oracle zed_f9p.c SHA256: 502775aca5522e77729640f6871900b9f0203c74518940a7dac01d97b0de406e
                                   // Oracle yb_mra02.c SHA256: 23d7e6172baebb11cbd5f03ce3afa3c0f3ee8e376208c0f3dbe1b61e8e44de2f
                                   // Frozen against production C drivers before their removal. No C build dependency.
use h743_collector::{
    gnss::{Gnss, Receiver},
    imu::Imu,
};
#[test]
fn yb_original_c_axis_and_checksum_trace() {
    let mut d = Imu::new();
    for b in [
        126, 35, 23, 4, 109, 17, 210, 148, 45, 140, 193, 73, 69, 89, 239, 47, 254, 252, 240, 31,
        23, 3, 66,
    ] {
        d.feed(b, 10000);
    }
    let s = d.snapshot(1, 10000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 1, 10000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            21.361719131469727,
            -131.3882293701172,
            -141.9852752685547,
            20.11387062072754,
            24.345232009887695,
            13.072257995605469,
            -18.799402236938477,
            199.61546325683594,
            19.31211280822754
        ]
    );
    for b in [
        126, 35, 23, 4, 117, 11, 208, 175, 50, 166, 221, 17, 89, 193, 91, 20, 16, 163, 101, 100,
        166, 113, 157,
    ] {
        d.feed(b, 20000);
    }
    let s = d.snapshot(1, 20000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 2, 20000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            14.044816017150879,
            -98.29934692382812,
            -110.08875274658203,
            4.871603012084961,
            -17.0862979888916,
            5.551262378692627,
            -580.8770751953125,
            627.4849853515625,
            710.3244018554688
        ]
    );
    for b in [
        126, 35, 23, 4, 103, 245, 29, 161, 198, 221, 101, 95, 99, 17, 243, 54, 250, 131, 243, 116,
        77, 96, 107,
    ] {
        d.feed(b, 30000);
    }
    let s = d.snapshot(1, 30000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 3, 30000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -12.991334915161133,
            -116.31866455078125,
            -41.957271575927734,
            26.01561737060547,
            4.741636753082275,
            14.9855318069458,
            -775.170166015625,
            730.9548950195312,
            601.8982543945312
        ]
    );
    for b in [
        126, 35, 23, 4, 250, 189, 202, 207, 15, 92, 75, 135, 30, 180, 249, 124, 255, 141, 249, 49,
        79, 57, 206,
    ] {
        d.feed(b, 40000);
    }
    let s = d.snapshot(1, 40000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 4, 40000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -80.93606567382812,
            -59.10028076171875,
            112.85174560546875,
            -32.91874313354492,
            -20.6944580078125,
            34.0820426940918,
            -712.546142578125,
            312.338623046875,
            358.18963623046875
        ]
    );
    for b in [
        126, 35, 23, 4, 143, 165, 117, 154, 34, 36, 17, 132, 199, 165, 96, 198, 249, 165, 104, 252,
        24, 50, 184,
    ] {
        d.feed(b, 50000);
    }
    let s = d.snapshot(1, 50000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 5, 50000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -110.86929321289062,
            -124.47834014892578,
            44.29408264160156,
            -33.798675537109375,
            -24.605161666870117,
            -15.71526050567627,
            -562.6880493164062,
            -22.46162223815918,
            313.0954895019531
        ]
    );
    for b in [
        126, 35, 23, 4, 136, 80, 212, 218, 238, 33, 45, 176, 237, 103, 236, 33, 129, 249, 122, 38,
        131, 154, 198,
    ] {
        d.feed(b, 60000);
    }
    let s = d.snapshot(1, 60000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 6, 60000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            98.72073364257812,
            -45.56783676147461,
            41.59333801269531,
            -21.76934242248535,
            28.342226028442383,
            9.251038551330566,
            -40.60182571411133,
            240.48585510253906,
            -634.3211059570312
        ]
    );
    for b in [
        126, 35, 23, 4, 25, 134, 146, 54, 165, 134, 83, 14, 218, 99, 98, 130, 24, 133, 46, 250,
        215, 7, 115,
    ] {
        d.feed(b, 70000);
    }
    let s = d.snapshot(1, 70000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 7, 70000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -149.43626403808594,
            66.89604187011719,
            -148.765869140625,
            3.9064440727233887,
            27.231121063232422,
            -34.25782012939453,
            -768.1875,
            -36.3780632019043,
            49.000518798828125
        ]
    );
    for b in [
        126, 35, 23, 4, 86, 241, 155, 45, 136, 108, 227, 44, 112, 244, 165, 51, 70, 189, 121, 246,
        152, 148, 168,
    ] {
        d.feed(b, 80000);
    }
    let s = d.snapshot(1, 80000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 8, 80000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -17.976215362548828,
            55.906314849853516,
            133.04505920410156,
            12.241327285766602,
            -3.1532788276672363,
            14.084290504455566,
            -417.0537414550781,
            -59.54771423339844,
            -671.3095703125
        ]
    );
    for b in [
        126, 35, 23, 4, 133, 179, 47, 8, 74, 17, 139, 192, 89, 206, 90, 221, 220, 34, 24, 122, 158,
        81, 175,
    ] {
        d.feed(b, 90000);
    }
    let s = d.snapshot(1, 90000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 8, 80000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -17.976215362548828,
            55.906314849853516,
            133.04505920410156,
            12.241327285766602,
            -3.1532788276672363,
            14.084290504455566,
            -417.0537414550781,
            -59.54771423339844,
            -671.3095703125
        ]
    );
    for b in [
        126, 35, 23, 4, 9, 223, 143, 111, 227, 145, 254, 255, 92, 249, 182, 148, 202, 129, 153, 90,
        246, 9, 239,
    ] {
        d.feed(b, 100000);
    }
    let s = d.snapshot(1, 100000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 9, 100000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -40.41057205200195,
            136.7561798095703,
            -134.9844207763672,
            -0.0021305938716977835,
            -1.8110047578811646,
            -29.259445190429688,
            -788.8424072265625,
            566.2526245117188,
            62.25775909423828
        ]
    );
    for b in [
        126, 35, 23, 4, 78, 255, 10, 82, 246, 91, 106, 184, 64, 112, 77, 47, 6, 182, 165, 93, 133,
        83, 154,
    ] {
        d.feed(b, 110000);
    }
    let s = d.snapshot(1, 110000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 10, 110000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -0.852361798286438,
            100.5691146850586,
            112.7320327758789,
            -19.522632598876953,
            30.61237144470215,
            12.899681091308594,
            -462.36761474609375,
            585.2962036132812,
            522.0130004882812
        ]
    );
    for b in [
        126, 35, 23, 4, 34, 248, 44, 154, 85, 229, 87, 153, 197, 136, 81, 204, 185, 248, 120, 14,
        116, 203, 166,
    ] {
        d.feed(b, 120000);
    }
    let s = d.snapshot(1, 120000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 11, 120000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -9.644139289855957,
            -124.8279037475586,
            -32.691429138183594,
            -27.997068405151367,
            -32.51605987548828,
            -14.09494400024414,
            -45.48478698730469,
            90.43244934082031,
            -328.427978515625
        ]
    );
    for b in [
        126, 35, 23, 4, 207, 88, 218, 181, 139, 94, 13, 249, 108, 162, 195, 175, 39, 233, 24, 53,
        189, 243, 238,
    ] {
        d.feed(b, 130000);
    }
    let s = d.snapshot(1, 130000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 12, 130000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            108.86766815185547,
            -90.89624786376953,
            115.89726257324219,
            -1.8951631784439087,
            -25.520254135131836,
            -21.88226318359375,
            -142.80221557617188,
            331.8460693359375,
            -76.6380844116211
        ]
    );
    for b in [
        126, 35, 23, 4, 197, 102, 224, 6, 215, 119, 112, 133, 247, 252, 144, 203, 171, 72, 55, 65,
        19, 124, 88,
    ] {
        d.feed(b, 140000);
    }
    let s = d.snapshot(1, 140000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 13, 140000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            125.98194885253906,
            8.427846908569336,
            146.9079132080078,
            -33.42475891113281,
            -0.8277357220649719,
            -14.300546646118164,
            454.18865966796875,
            407.605224609375,
            775.487548828125
        ]
    );
    for b in [
        126, 35, 23, 4, 240, 38, 88, 169, 51, 24, 55, 26, 213, 0, 248, 55, 182, 121, 74, 73, 149,
        231, 177,
    ] {
        d.feed(b, 150000);
    }
    let s = d.snapshot(1, 150000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 14, 150000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            47.73226547241211,
            -106.22918701171875,
            29.665063858032227,
            7.149208068847656,
            0.22690825164318085,
            15.263574600219727,
            760.716552734375,
            458.07061767578125,
            -152.61695861816406
        ]
    );
    for b in [
        126, 35, 23, 4, 46, 60, 56, 206, 75, 178, 237, 101, 249, 172, 234, 198, 65, 181, 201, 9,
        11, 248, 155,
    ] {
        d.feed(b, 160000);
    }
    let s = d.snapshot(1, 160000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 15, 160000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            73.77239227294922,
            -61.025272369384766,
            -95.25862121582031,
            27.79679298400879,
            -22.642885208129883,
            -15.568249702453613,
            -467.1773376464844,
            61.15909194946289,
            -49.73296356201172
        ]
    );
    for b in [
        126, 35, 23, 4, 217, 44, 198, 198, 197, 33, 36, 57, 206, 45, 163, 154, 201, 18, 168, 124,
        232, 6, 181,
    ] {
        d.feed(b, 170000);
    }
    let s = d.snapshot(1, 170000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 16, 170000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            54.97733688354492,
            -70.15225219726562,
            41.397010803222656,
            15.583163261413574,
            12.49167251586914,
            -27.643390655517578,
            117.41081237792969,
            779.1253662109375,
            43.16537857055664
        ]
    );
    for b in [
        126, 35, 23, 4, 189, 144, 176, 18, 164, 211, 224, 29, 11, 134, 184, 37, 17, 164, 11, 3, 44,
        13, 168,
    ] {
        d.feed(b, 180000);
    }
    let s = d.snapshot(1, 180000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 16, 170000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            54.97733688354492,
            -70.15225219726562,
            41.397010803222656,
            15.583163261413574,
            12.49167251586914,
            -27.643390655517578,
            117.41081237792969,
            779.1253662109375,
            43.16537857055664
        ]
    );
    for b in [
        126, 35, 23, 4, 87, 218, 147, 11, 62, 7, 190, 17, 87, 187, 215, 190, 54, 91, 52, 218, 183,
        106, 6,
    ] {
        d.feed(b, 190000);
    }
    let s = d.snapshot(1, 190000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 17, 190000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -46.166404724121094,
            14.188471794128418,
            8.877970695495605,
            4.838578701019287,
            -18.72472381591797,
            -17.770217895507812,
            570.0857543945312,
            -236.2376708984375,
            666.9880981445312
        ]
    );
    for b in [
        126, 35, 23, 4, 24, 196, 19, 97, 137, 128, 203, 35, 209, 194, 236, 79, 70, 18, 165, 208,
        74, 144, 120,
    ] {
        d.feed(b, 200000);
    }
    let s = d.snapshot(1, 200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 18, 200000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -73.43719482421875,
            119.000244140625,
            -156.25515747070312,
            9.761316299438477,
            -16.685745239257812,
            21.795974731445312,
            114.21247100830078,
            -295.980712890625,
            -698.2146606445312
        ]
    );
    for b in [
        126, 35, 23, 4, 126, 100, 50, 229, 173, 57, 7, 4, 202, 10, 95, 117, 81, 183, 173, 148, 177,
        83, 155,
    ] {
        d.feed(b, 210000);
    }
    let s = d.snapshot(1, 210000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 19, 210000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            123.19022369384766,
            -32.85902786254883,
            70.70293426513672,
            1.0983210802078247,
            2.942350149154663,
            32.008975982666016,
            -454.28631591796875,
            -670.7968139648438,
            523.0872802734375
        ]
    );
    for b in [
        126, 35, 23, 4, 109, 108, 249, 43, 225, 36, 254, 204, 48, 81, 99, 83, 154, 2, 128, 206,
        180, 145, 238,
    ] {
        d.feed(b, 220000);
    }
    let s = d.snapshot(1, 220000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 20, 220000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            132.915771484375,
            53.904701232910156,
            45.20869445800781,
            -13.910646438598633,
            22.141130447387695,
            22.740894317626953,
            16.26026153564453,
            -309.3844299316406,
            -689.3765258789062
        ]
    );
    for b in [
        126, 35, 23, 4, 26, 76, 141, 209, 196, 215, 176, 239, 140, 23, 212, 142, 180, 29, 144, 116,
        195, 211, 42,
    ] {
        d.feed(b, 230000);
    }
    let s = d.snapshot(1, 230000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 21, 230000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            93.29051971435547,
            -56.940643310546875,
            -49.322059631347656,
            -4.4486799240112305,
            6.421609878540039,
            -30.86378288269043,
            185.6501922607422,
            728.537841796875,
            -276.4976806640625
        ]
    );
    for b in [
        126, 35, 23, 4, 140, 155, 69, 107, 229, 191, 114, 127, 227, 11, 118, 177, 9, 58, 145, 205,
        241, 187, 138,
    ] {
        d.feed(b, 240000);
    }
    let s = d.snapshot(1, 240000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 22, 240000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -123.14234161376953,
            131.49835205078125,
            -78.58488464355469,
            34.756378173828125,
            3.2416985034942627,
            -21.418861389160156,
            362.7308044433594,
            -315.2195739746094,
            -425.3791809082031
        ]
    );
    for b in [
        126, 35, 23, 4, 28, 101, 10, 155, 41, 242, 221, 8, 59, 145, 61, 19, 64, 78, 65, 207, 148,
        224, 16,
    ] {
        d.feed(b, 250000);
    }
    let s = d.snapshot(1, 250000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 23, 250000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            123.94681549072266,
            -123.76485443115234,
            -16.965831756591797,
            2.417158842086792,
            -30.20862579345703,
            5.246587753295898,
            489.0774230957031,
            -304.6723937988281,
            -196.39271545410156
        ]
    );
    for b in [
        126, 35, 23, 4, 83, 157, 134, 54, 176, 250, 234, 243, 43, 89, 90, 86, 54, 84, 98, 67, 233,
        246, 49,
    ] {
        d.feed(b, 260000);
    }
    let s = d.snapshot(1, 260000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 24, 260000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -120.96355438232422,
            66.83857727050781,
            -6.51242733001709,
            -3.2960288524627686,
            24.31753158569336,
            23.549453735351562,
            526.3344116210938,
            421.1554260253906,
            -56.813255310058594
        ]
    );
    for b in [
        126, 35, 23, 4, 188, 246, 150, 94, 231, 122, 121, 131, 1, 95, 127, 109, 125, 134, 189, 183,
        169, 132, 174,
    ] {
        d.feed(b, 270000);
    }
    let s = d.snapshot(1, 270000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 24, 260000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -120.96355438232422,
            66.83857727050781,
            -6.51242733001709,
            -3.2960288524627686,
            24.31753158569336,
            23.549453735351562,
            526.3344116210938,
            421.1554260253906,
            -56.813255310058594
        ]
    );
    for b in [
        126, 35, 23, 4, 65, 176, 253, 219, 209, 237, 115, 128, 88, 101, 114, 150, 208, 218, 105,
        149, 2, 241, 150,
    ] {
        d.feed(b, 280000);
    }
    let s = d.snapshot(1, 280000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 25, 280000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -97.75823974609375,
            -44.14563751220703,
            -22.290699005126953,
            -34.78514099121094,
            27.638063430786133,
            -28.786453247070312,
            -232.42897033691406,
            -666.2068481445312,
            -93.70403289794922
        ]
    );
    for b in [
        126, 35, 23, 4, 65, 50, 118, 110, 100, 208, 221, 10, 83, 245, 11, 131, 21, 68, 40, 76, 213,
        91, 1,
    ] {
        d.feed(b, 290000);
    }
    let s = d.snapshot(1, 290000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 26, 290000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            61.60469055175781,
            135.4105987548828,
            -58.36284255981445,
            2.9625906944274902,
            -2.91145658493042,
            -34.077781677246094,
            425.52569580078125,
            475.9910888671875,
            573.9677124023438
        ]
    );
    for b in [
        126, 35, 23, 4, 201, 170, 196, 134, 254, 222, 254, 63, 246, 146, 191, 3, 82, 110, 156, 241,
        188, 20, 249,
    ] {
        d.feed(b, 300000);
    }
    let s = d.snapshot(1, 300000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 27, 300000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -104.46221160888672,
            -148.61741638183594,
            -40.46324157714844,
            17.45169448852539,
            -29.736698150634766,
            1.0216197967529297,
            689.5230102539062,
            -89.94415283203125,
            129.5937957763672
        ]
    );
    for b in [
        126, 35, 23, 4, 87, 97, 112, 63, 65, 242, 194, 55, 203, 197, 20, 9, 69, 182, 82, 184, 29,
        30, 60,
    ] {
        d.feed(b, 310000);
    }
    let s = d.snapshot(1, 310000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 28, 310000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            119.32585906982422,
            77.76604461669922,
            -16.850906372070312,
            15.206048965454102,
            -15.873990058898926,
            2.475750207901001,
            -460.8294982910156,
            -448.01171875,
            188.2137451171875
        ]
    );
    for b in [
        126, 35, 23, 4, 45, 131, 150, 141, 235, 71, 168, 249, 228, 209, 112, 231, 194, 150, 190,
        154, 239, 77, 90,
    ] {
        d.feed(b, 320000);
    }
    let s = d.snapshot(1, 320000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 29, 320000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -153.01809692382812,
            -140.25662231445312,
            88.1619873046875,
            -1.7300422191619873,
            -12.5747652053833,
            -6.698587417602539,
            -657.7837524414062,
            -632.880615234375,
            487.0998229980469
        ]
    );
    for b in [
        126, 35, 23, 4, 94, 35, 139, 185, 187, 164, 116, 91, 67, 151, 178, 75, 104, 222, 164, 222,
        39, 198, 59,
    ] {
        d.feed(b, 330000);
    }
    let s = d.snapshot(1, 330000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 30, 330000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            43.355525970458984,
            -86.3710708618164,
            -111.88446044921875,
            24.940731048583984,
            -28.563806533813477,
            20.64332389831543,
            -209.96734619140625,
            -208.50245666503906,
            -361.55889892578125
        ]
    );
    for b in [
        126, 35, 23, 4, 184, 62, 232, 5, 144, 114, 39, 163, 112, 250, 118, 14, 210, 5, 129, 32,
        176, 230, 103,
    ] {
        d.feed(b, 340000);
    }
    let s = d.snapshot(1, 340000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 31, 340000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            76.88494873046875,
            7.240286827087402,
            140.43858337402344,
            -25.321043014526367,
            -1.516982913017273,
            3.9437294006347656,
            36.3780632019043,
            203.15560913085938,
            -158.20794677734375
        ]
    );
    for b in [
        126, 35, 23, 4, 253, 121, 8, 67, 130, 249, 52, 36, 13, 219, 247, 163, 103, 153, 238, 104,
        211, 22, 17,
    ] {
        d.feed(b, 350000);
    }
    let s = d.snapshot(1, 350000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 32, 350000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            149.54161071777344,
            82.1715087890625,
            -7.958569526672363,
            9.87317180633545,
            -10.076643943786621,
            -25.099462509155273,
            -641.2549438476562,
            655.83056640625,
            142.6557159423828
        ]
    );
    for b in [
        126, 35, 23, 4, 107, 61, 16, 151, 106, 33, 94, 102, 159, 245, 70, 111, 111, 40, 92, 114,
        167, 70, 244,
    ] {
        d.feed(b, 360000);
    }
    let s = d.snapshot(1, 360000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 32, 350000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            149.54161071777344,
            82.1715087890625,
            -7.958569526672363,
            9.87317180633545,
            -10.076643943786621,
            -25.099462509155273,
            -641.2549438476562,
            655.83056640625,
            142.6557159423828
        ]
    );
    for b in [
        126, 35, 23, 4, 238, 90, 237, 245, 141, 16, 180, 183, 19, 217, 193, 136, 204, 2, 190, 71,
        49, 90, 129,
    ] {
        d.feed(b, 370000);
    }
    let s = d.snapshot(1, 370000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 33, 370000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            111.46785736083984,
            -12.349668502807617,
            20.289085388183594,
            -19.716514587402344,
            -10.615683555603027,
            -32.520320892333984,
            17.481002807617188,
            448.40234375,
            563.7135009765625
        ]
    );
    for b in [
        126, 35, 23, 4, 179, 145, 219, 173, 237, 254, 68, 127, 125, 43, 87, 128, 33, 106, 186, 168,
        91, 72, 69,
    ] {
        d.feed(b, 380000);
    }
    let s = d.snapshot(1, 380000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 34, 380000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -135.21426391601562,
            -100.69841003417969,
            -1.3168511390686035,
            34.707374572753906,
            11.85995101928711,
            -34.81496810913086,
            663.325927734375,
            -545.4756469726562,
            452.2354736328125
        ]
    );
    for b in [
        126, 35, 23, 4, 44, 99, 211, 62, 143, 85, 100, 76, 117, 225, 235, 47, 99, 149, 229, 161,
        78, 146, 190,
    ] {
        d.feed(b, 390000);
    }
    let s = d.snapshot(1, 390000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 35, 390000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            121.57170104980469,
            77.01424407958984,
            104.88359832763672,
            20.83294677734375,
            -8.329556465148926,
            13.067996978759766,
            -666.3533325195312,
            -588.1771240234375,
            -685.6166381835938
        ]
    );
    for b in [
        126, 35, 23, 4, 142, 1, 175, 221, 99, 80, 108, 172, 7, 105, 111, 229, 214, 173, 66, 11,
        114, 71, 239,
    ] {
        d.feed(b, 400000);
    }
    let s = d.snapshot(1, 400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 36, 400000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            1.905842661857605,
            -42.06740951538086,
            98.54356384277344,
            -22.793092727661133,
            28.642637252807617,
            -7.245084285736084,
            -513.5410766601562,
            70.36347198486328,
            446.5468444824219
        ]
    );
    for b in [
        126, 35, 23, 4, 79, 166, 9, 147, 9, 211, 125, 231, 15, 214, 203, 253, 127, 226, 164, 159,
        55, 253, 18,
    ] {
        d.feed(b, 410000);
    }
    let s = d.snapshot(1, 410000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 37, 410000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -109.94989013671875,
            -133.5765838623047,
            -55.120994567871094,
            -6.6847381591796875,
            -11.438093185424805,
            -0.6018927693367004,
            -184.40504455566406,
            -602.2644653320312,
            -17.407758712768555
        ]
    );
    for b in [
        126, 35, 23, 4, 209, 180, 241, 242, 211, 140, 93, 0, 207, 100, 10, 238, 237, 137, 181, 61,
        227, 143, 229,
    ] {
        d.feed(b, 420000);
    }
    let s = d.snapshot(1, 420000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 38, 420000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -92.16521453857422,
            -16.008121490478516,
            -141.1903839111328,
            0.09907261282205582,
            27.49211883544922,
            -4.898235321044922,
            -737.9863891601562,
            385.68072509765625,
            -700.7293701171875
        ]
    );
    for b in [
        126, 35, 23, 4, 213, 131, 111, 190, 70, 193, 95, 91, 190, 174, 49, 171, 147, 57, 63, 176,
        100, 238, 87,
    ] {
        d.feed(b, 430000);
    }
    let s = d.snapshot(1, 430000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 39, 430000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -152.213623046875,
            -80.37580108642578,
            -76.89453125,
            24.91836166381836,
            -22.160306930541992,
            -23.128662109375,
            359.849853515625,
            -498.47711181640625,
            -110.06195068359375
        ]
    );
    for b in [
        126, 35, 23, 4, 35, 131, 227, 0, 227, 190, 229, 246, 149, 100, 255, 237, 1, 36, 229, 98,
        125, 231, 118,
    ] {
        d.feed(b, 440000);
    }
    let s = d.snapshot(1, 440000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 40, 440000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -153.06597900390625,
            1.0870007276535034,
            -79.82032775878906,
            -2.4832072257995605,
            27.430330276489258,
            -4.909953594207764,
            225.03128051757812,
            618.1096801757812,
            -153.20291137695312
        ]
    );
    for b in [
        126, 35, 23, 4, 18, 144, 219, 142, 131, 116, 1, 29, 134, 239, 160, 9, 121, 167, 154, 34,
        227, 147, 77,
    ] {
        d.feed(b, 450000);
    }
    let s = d.snapshot(1, 450000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 40, 440000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -153.06597900390625,
            1.0870007276535034,
            -79.82032775878906,
            -2.4832072257995605,
            27.430330276489258,
            -4.909953594207764,
            225.03128051757812,
            618.1096801757812,
            -153.20291137695312
        ]
    );
    for b in [
        126, 35, 23, 4, 141, 183, 90, 130, 44, 103, 2, 157, 10, 150, 71, 199, 86, 205, 228, 4, 29,
        194, 166,
    ] {
        d.feed(b, 460000);
    }
    let s = d.snapshot(1, 460000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 41, 460000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -88.813232421875,
            -154.0284881591797,
            126.47517395019531,
            -26.996755599975586,
            -28.897245407104492,
            -15.469176292419434,
            -316.6600646972656,
            30.567338943481445,
            -386.8038024902344
        ]
    );
    for b in [
        126, 35, 23, 4, 69, 35, 110, 208, 125, 99, 30, 81, 164, 127, 224, 213, 223, 201, 12, 179,
        103, 108, 195,
    ] {
        d.feed(b, 470000);
    }
    let s = d.snapshot(1, 470000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 42, 470000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            43.23581314086914,
            -58.31495666503906,
            121.9595718383789,
            22.12195587158203,
            34.80964279174805,
            -11.48816204071045,
            -338.31597900390625,
            -480.9717102050781,
            677.5353393554688
        ]
    );
    for b in [
        126, 35, 23, 4, 125, 94, 192, 27, 225, 90, 23, 1, 194, 158, 143, 173, 215, 32, 117, 76,
        252, 187, 208,
    ] {
        d.feed(b, 480000);
    }
    let s = d.snapshot(1, 480000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 43, 480000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            115.8302230834961,
            34.01785659790039,
            111.40560913085938,
            0.29721781611442566,
            -26.519502639770508,
            -22.483091354370117,
            205.25527954101562,
            477.87103271484375,
            -425.1106262207031
        ]
    );
    for b in [
        126, 35, 23, 4, 169, 204, 53, 164, 230, 121, 47, 50, 59, 45, 95, 68, 64, 18, 245, 187, 209,
        206, 118,
    ] {
        d.feed(b, 490000);
    }
    let s = d.snapshot(1, 490000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 44, 490000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -62.935909271240234,
            -112.526123046875,
            149.43148803710938,
            13.685869216918945,
            12.33507251739502,
            18.645891189575195,
            114.06597900390625,
            -425.2815246582031,
            -307.4068298339844
        ]
    );
    for b in [
        126, 35, 23, 4, 85, 52, 194, 7, 112, 37, 168, 225, 214, 58, 71, 248, 211, 72, 11, 181, 253,
        197, 24,
    ] {
        d.feed(b, 500000);
    }
    let s = d.snapshot(1, 500000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 45, 500000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            64.1521987915039,
            9.510059356689453,
            45.89345932006836,
            -8.275226593017578,
            16.045503616333008,
            -2.1060919761657715,
            455.1652526855469,
            -468.4957275390625,
            -362.5843200683594
        ]
    );
    for b in [
        126, 35, 23, 4, 0, 54, 93, 19, 81, 198, 239, 175, 98, 148, 124, 40, 71, 196, 72, 70, 201,
        132, 151,
    ] {
        d.feed(b, 510000);
    }
    let s = d.snapshot(1, 510000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 46, 510000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            66.19690704345703,
            23.736841201782227,
            -70.71250915527344,
            -21.835391998291016,
            -29.34893035888672,
            11.04073715209961,
            -373.2779846191406,
            439.2712097167969,
            -770.1162719726562
        ]
    );
    for b in [
        126, 35, 23, 4, 25, 92, 247, 219, 13, 111, 141, 221, 208, 225, 103, 59, 99, 127, 159, 106,
        46, 46, 131,
    ] {
        d.feed(b, 520000);
    }
    let s = d.snapshot(1, 520000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 47, 520000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            112.89962768554688,
            -44.17436981201172,
            136.1336669921875,
            -9.394853591918945,
            -8.232614517211914,
            16.199970245361328,
            796.1912841796875,
            666.4021606445312,
            288.6318664550781
        ]
    );
    for b in [
        126, 35, 23, 4, 169, 69, 248, 174, 122, 23, 226, 25, 138, 182, 112, 74, 212, 47, 172, 247,
        115, 13, 252,
    ] {
        d.feed(b, 530000);
    }
    let s = d.snapshot(1, 530000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 48, 530000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            85.39421081542969,
            -99.33367156982422,
            28.779184341430664,
            7.058657169342041,
            -20.033973693847656,
            20.3002986907959,
            298.9349060058594,
            -52.0523681640625,
            84.0601806640625
        ]
    );
    for b in [
        126, 35, 23, 4, 151, 137, 219, 192, 47, 69, 170, 156, 220, 240, 137, 168, 65, 2, 124, 32,
        170, 23, 207,
    ] {
        d.feed(b, 540000);
    }
    let s = d.snapshot(1, 540000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 48, 530000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            85.39421081542969,
            -99.33367156982422,
            28.779184341430664,
            7.058657169342041,
            -20.033973693847656,
            20.3002986907959,
            298.9349060058594,
            -52.0523681640625,
            84.0601806640625
        ]
    );
    for b in [
        126, 35, 23, 4, 142, 55, 235, 42, 122, 64, 129, 127, 31, 179, 53, 117, 164, 22, 189, 216,
        214, 181, 166,
    ] {
        d.feed(b, 550000);
    }
    let s = d.snapshot(1, 550000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 49, 550000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            68.10275268554688,
            52.611793518066406,
            79.03980255126953,
            34.77235794067383,
            -20.966108322143555,
            31.964235305786133,
            141.5082244873047,
            -245.3932342529297,
            -463.53955078125
        ]
    );
    for b in [
        126, 35, 23, 4, 182, 218, 54, 149, 25, 201, 133, 166, 215, 169, 94, 131, 213, 75, 47, 162,
        246, 21, 129,
    ] {
        d.feed(b, 560000);
    }
    let s = d.snapshot(1, 560000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 50, 560000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -45.711490631103516,
            -130.90936279296875,
            -67.30306243896484,
            -24.40275764465332,
            -23.497255325317383,
            -33.98936462402344,
            473.96466064453125,
            -586.3704223632812,
            137.2600555419922
        ]
    );
    for b in [
        126, 35, 23, 4, 136, 170, 216, 46, 127, 175, 225, 90, 6, 138, 56, 240, 77, 88, 146, 113,
        91, 115, 139,
    ] {
        d.feed(b, 570000);
    }
    let s = d.snapshot(1, 570000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 51, 570000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -104.77346801757812,
            57.424285888671875,
            -98.68721771240234,
            24.784133911132812,
            -32.17409896850586,
            -4.303799629211426,
            551.896728515625,
            709.8361206054688,
            720.99365234375
        ]
    );
    for b in [
        126, 35, 23, 4, 62, 105, 48, 148, 105, 66, 54, 179, 157, 11, 173, 205, 191, 123, 255, 179,
        119, 198, 6,
    ] {
        d.feed(b, 580000);
    }
    let s = d.snapshot(1, 580000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 52, 580000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            129.0131072998047,
            -132.16397094726562,
            81.4101333618164,
            -20.941606521606445,
            3.167127847671509,
            -13.724220275878906,
            773.4367065429688,
            -475.0389099121094,
            -359.605712890625
        ]
    );
    for b in [
        126, 35, 23, 4, 51, 155, 116, 104, 219, 79, 205, 89, 248, 25, 64, 27, 239, 74, 209, 106,
        169, 64, 127,
    ] {
        d.feed(b, 590000);
    }
    let s = d.snapshot(1, 590000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 53, 590000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -123.56851959228516,
            128.0458221435547,
            97.8923110961914,
            24.4901123046875,
            7.082094192504883,
            7.431511402130127,
            468.3492431640625,
            667.6229248046875,
            404.1383056640625
        ]
    );
    for b in [
        126, 35, 23, 4, 176, 187, 169, 43, 131, 247, 66, 58, 213, 75, 200, 22, 119, 82, 235, 49,
        233, 237, 170,
    ] {
        d.feed(b, 600000);
    }
    let s = d.snapshot(1, 600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 54, 600000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -83.74214935302734,
            53.5216178894043,
            -10.405518531799316,
            15.887838363647461,
            20.68060874938965,
            6.2128119468688965,
            515.4210205078125,
            311.996826171875,
            -113.06497192382812
        ]
    );
    for b in [
        126, 35, 23, 4, 213, 66, 183, 91, 67, 157, 214, 248, 113, 225, 128, 16, 217, 134, 116, 249,
        230, 98, 137,
    ] {
        d.feed(b, 610000);
    }
    let s = d.snapshot(1, 610000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 55, 610000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            81.92729187011719,
            112.43035888671875,
            -121.04016876220703,
            -1.9537546634674072,
            -8.333817481994629,
            4.499814510345459,
            -757.2252807617188,
            -40.91921615600586,
            618.1340942382812
        ]
    );
    for b in [
        126, 35, 23, 4, 3, 241, 124, 108, 152, 240, 159, 96, 112, 51, 40, 20, 126, 66, 152, 234,
        144, 230, 182,
    ] {
        d.feed(b, 620000);
    }
    let s = d.snapshot(1, 620000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 56, 620000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -18.37366485595703,
            132.9875946044922,
            -18.88603973388672,
            26.35011863708496,
            14.027830123901367,
            5.496932029724121,
            415.5888671875,
            -133.79315185546875,
            -158.98922729492188
        ]
    );
    for b in [
        126, 35, 23, 4, 36, 53, 246, 52, 29, 97, 63, 206, 188, 20, 94, 150, 178, 113, 202, 242,
        110, 47, 11,
    ] {
        d.feed(b, 630000);
    }
    let s = d.snapshot(1, 630000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 56, 620000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -18.37366485595703,
            132.9875946044922,
            -18.88603973388672,
            26.35011863708496,
            14.027830123901367,
            5.496932029724121,
            415.5888671875,
            -133.79315185546875,
            -158.98922729492188
        ]
    );
    for b in [
        126, 35, 23, 4, 231, 77, 182, 48, 200, 55, 114, 26, 77, 140, 128, 211, 245, 161, 88, 37,
        151, 31, 86,
    ] {
        d.feed(b, 640000);
    }
    let s = d.snapshot(1, 640000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 57, 640000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            95.498046875,
            59.71321487426758,
            68.38048553466797,
            7.21205997467041,
            -31.553030014038086,
            -12.135863304138184,
            -587.7864990234375,
            233.4055633544922,
            197.4425506591797
        ]
    );
    for b in [
        126, 35, 23, 4, 69, 216, 150, 200, 120, 165, 212, 136, 182, 116, 205, 126, 127, 171, 183,
        21, 219, 121, 111,
    ] {
        d.feed(b, 650000);
    }
    let s = d.snapshot(1, 650000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 58, 650000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -48.70433807373047,
            -67.93035888671875,
            -110.97942352294922,
            -32.50008010864258,
            31.828941345214844,
            34.580604553222656,
            -528.16552734375,
            135.72190856933594,
            761.6199340820312
        ]
    );
    for b in [
        126, 35, 23, 4, 166, 20, 190, 244, 181, 25, 119, 205, 18, 72, 83, 155, 70, 64, 29, 49, 154,
        85, 69,
    ] {
        d.feed(b, 660000);
    }
    let s = d.snapshot(1, 660000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 59, 660000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            25.312271118164062,
            -13.800599098205566,
            31.513442993164062,
            -13.781746864318848,
            19.65472984313965,
            -27.45589828491211,
            401.72125244140625,
            306.9673767089844,
            535.026123046875
        ]
    );
    for b in [
        126, 35, 23, 4, 8, 237, 172, 208, 58, 214, 64, 101, 42, 250, 182, 30, 30, 57, 198, 184,
        255, 136, 54,
    ] {
        d.feed(b, 670000);
    }
    let s = d.snapshot(1, 670000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 60, 670000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -23.253198623657227,
            -58.01806640625,
            -51.20874786376953,
            27.612497329711914,
            -1.5915536880493164,
            8.375364303588867,
            356.9933166503906,
            -445.1795959472656,
            -743.797119140625
        ]
    );
    for b in [
        126, 35, 23, 4, 221, 139, 136, 79, 193, 105, 136, 99, 158, 65, 230, 30, 21, 175, 252, 206,
        67, 45, 241,
    ] {
        d.feed(b, 680000);
    }
    let s = d.snapshot(1, 680000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 61, 680000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -142.36837768554688,
            97.49486541748047,
            129.64039611816406,
            27.143766403198242,
            17.89485740661621,
            8.426498413085938,
            -505.75274658203125,
            -306.35699462890625,
            282.8943786621094
        ]
    );
    for b in [
        126, 35, 23, 4, 153, 0, 25, 136, 13, 7, 163, 126, 60, 89, 118, 171, 215, 114, 183, 109,
        121, 3, 202,
    ] {
        d.feed(b, 690000);
    }
    let s = d.snapshot(1, 690000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 62, 690000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            0.7326480746269226,
            -146.98452758789062,
            8.643331527709961,
            34.53586196899414,
            24.335643768310547,
            -23.055156707763672,
            717.7709350585938,
            685.7387084960938,
            21.704763412475586
        ]
    );
    for b in [
        126, 35, 23, 4, 247, 108, 83, 38, 207, 128, 238, 10, 140, 148, 120, 216, 255, 109, 27, 103,
        148, 155, 108,
    ] {
        d.feed(b, 700000);
    }
    let s = d.snapshot(1, 700000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 63, 700000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            133.5765838623047,
            46.98046112060547,
            -155.9199676513672,
            2.980700969696045,
            -29.304187774658203,
            -10.780805587768555,
            687.49658203125,
            644.4288330078125,
            -627.6558837890625
        ]
    );
    for b in [
        126, 35, 23, 4, 214, 148, 162, 192, 111, 102, 216, 58, 205, 102, 25, 77, 96, 68, 24, 27,
        33, 18, 18,
    ] {
        d.feed(b, 710000);
    }
    let s = d.snapshot(1, 710000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 64, 710000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -131.3690643310547,
            -77.67984771728516,
            125.57013702392578,
            16.04763412475586,
            28.03542137145996,
            21.02576446533203,
            427.3567810058594,
            169.3411102294922,
            113.30912017822266
        ]
    );
    for b in [
        126, 35, 23, 4, 204, 226, 72, 229, 189, 111, 177, 66, 144, 10, 73, 153, 202, 225, 153, 172,
        229, 230, 236,
    ] {
        d.feed(b, 720000);
    }
    let s = d.snapshot(1, 720000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 64, 710000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -131.3690643310547,
            -77.67984771728516,
            125.57013702392578,
            16.04763412475586,
            28.03542137145996,
            21.02576446533203,
            427.3567810058594,
            169.3411102294922,
            113.30912017822266
        ]
    );
    for b in [
        126, 35, 23, 4, 82, 248, 123, 190, 67, 140, 29, 102, 22, 66, 152, 65, 125, 13, 202, 97,
        192, 158, 213,
    ] {
        d.feed(b, 730000);
    }
    let s = d.snapshot(1, 730000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 65, 730000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -9.414288520812988,
            -80.31834411621094,
            -141.8799285888672,
            27.84792709350586,
            18.022693634033203,
            17.888465881347656,
            84.30432891845703,
            611.2003173828125,
            -607.8310546875
        ]
    );
    for b in [
        126, 35, 23, 4, 127, 55, 121, 168, 131, 45, 183, 238, 207, 184, 130, 65, 91, 182, 2, 100,
        215, 181, 53,
    ] {
        d.feed(b, 740000);
    }
    let s = d.snapshot(1, 740000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 66, 740000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            68.03092193603516,
            -107.29702758789062,
            55.79138946533203,
            -4.7139387130737305,
            -19.415037155151367,
            17.86503028869629,
            -460.2923583984375,
            625.0679321289062,
            -463.51513671875
        ]
    );
    for b in [
        126, 35, 23, 4, 43, 52, 171, 189, 174, 52, 68, 123, 135, 46, 180, 55, 192, 53, 197, 209,
        170, 99, 92,
    ] {
        d.feed(b, 750000);
    }
    let s = d.snapshot(1, 750000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 67, 750000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            63.95107650756836,
            -81.3143539428711,
            64.57837677001953,
            33.616512298583984,
            12.688751220703125,
            15.191134452819824,
            335.94775390625,
            -288.9492492675781,
            622.9193725585938
        ]
    );
    for b in [
        126, 35, 23, 4, 162, 68, 37, 211, 90, 198, 1, 88, 47, 171, 237, 151, 193, 132, 5, 82, 234,
        41, 32,
    ] {
        d.feed(b, 760000);
    }
    let s = d.snapshot(1, 760000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 68, 760000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            84.13481903076172,
            -54.986915588378906,
            -70.6694107055664,
            24.00007438659668,
            -23.13079261779785,
            -28.382707595825195,
            -770.3115844726562,
            512.6376953125,
            261.97088623046875
        ]
    );
    for b in [
        126, 35, 23, 4, 80, 214, 197, 71, 135, 49, 84, 162, 57, 8, 137, 117, 241, 24, 3, 245, 178,
        205, 91,
    ] {
        d.feed(b, 770000);
    }
    let s = d.snapshot(1, 770000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 69, 770000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -51.10340118408203,
            87.98001861572266,
            60.714019775390625,
            -25.545820236206055,
            2.242449998855591,
            32.05371856689453,
            155.8885498046875,
            -68.6788558959961,
            -314.41387939453125
        ]
    );
    for b in [
        126, 35, 23, 4, 80, 7, 158, 106, 155, 111, 69, 31, 204, 101, 188, 120, 184, 94, 216, 190,
        58, 52, 8,
    ] {
        d.feed(b, 780000);
    }
    let s = d.snapshot(1, 780000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 70, 780000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            8.964164733886719,
            130.69866943359375,
            136.8136444091797,
            8.527702331542969,
            27.761638641357422,
            32.92619705200195,
            592.01025390625,
            -407.2389831542969,
            326.42596435546875
        ]
    );
    for b in [
        126, 35, 23, 4, 38, 224, 103, 241, 143, 11, 103, 151, 124, 223, 247, 157, 127, 11, 178,
        183, 169, 106, 167,
    ] {
        d.feed(b, 790000);
    }
    let s = d.snapshot(1, 790000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 71, 790000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -39.045833587646484,
            -17.89480972290039,
            14.169318199157715,
            -28.52545738220215,
            -8.867531776428223,
            -26.73575782775879,
            71.85277557373047,
            -451.9180908203125,
            666.6463012695312
        ]
    );
    for b in [
        126, 35, 23, 4, 236, 253, 77, 130, 211, 36, 55, 186, 146, 87, 23, 251, 25, 192, 217, 4, 25,
        165, 203,
    ] {
        d.feed(b, 800000);
    }
    let s = d.snapshot(1, 800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 72, 800000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -2.5475082397460938,
            -154.0907440185547,
            45.141658782958984,
            -19.031530380249023,
            23.881826400756836,
            -1.3390783071517944,
            -399.4018249511719,
            30.298776626586914,
            -568.156982421875
        ]
    );
    for b in [
        126, 35, 23, 4, 146, 136, 4, 39, 124, 137, 70, 203, 81, 49, 29, 100, 152, 26, 85, 151, 93,
        213, 235,
    ] {
        d.feed(b, 810000);
    }
    let s = d.snapshot(1, 810000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 72, 800000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -2.5475082397460938,
            -154.0907440185547,
            45.141658782958984,
            -19.031530380249023,
            23.881826400756836,
            -1.3390783071517944,
            -399.4018249511719,
            30.298776626586914,
            -568.156982421875
        ]
    );
    for b in [
        126, 35, 23, 4, 216, 209, 18, 3, 99, 100, 231, 110, 1, 192, 171, 20, 115, 8, 235, 113, 17,
        48, 46,
    ] {
        d.feed(b, 820000);
    }
    let s = d.snapshot(1, 820000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 73, 820000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -56.58150100708008,
            3.7637999057769775,
            123.0609359741211,
            30.244844436645508,
            -17.452760696411133,
            5.636486053466797,
            52.809226989746094,
            712.009033203125,
            300.4241943359375
        ]
    );
    for b in [
        126, 35, 23, 4, 228, 228, 37, 187, 253, 8, 156, 167, 74, 255, 244, 162, 249, 18, 6, 86, 38,
        22, 46,
    ] {
        d.feed(b, 830000);
    }
    let s = d.snapshot(1, 830000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 74, 830000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -33.2325325012207,
            -84.40776062011719,
            11.018452644348145,
            -24.105539321899414,
            -0.19388402998447418,
            -25.3753719329834,
            118.58271789550781,
            537.6629028320312,
            138.4319610595703
        ]
    );
    for b in [
        126, 35, 23, 4, 71, 44, 121, 97, 114, 142, 54, 213, 249, 206, 176, 40, 238, 242, 123, 197,
        184, 160, 43,
    ] {
        d.feed(b, 840000);
    }
    let s = d.snapshot(1, 840000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 75, 840000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            54.2782096862793,
            119.48867797851562,
            -139.20314025878906,
            -11.669261932373047,
            -13.3705415725708,
            11.0961332321167,
            -81.69194793701172,
            -365.75823974609375,
            -595.5260009765625
        ]
    );
    for b in [
        126, 35, 23, 4, 30, 214, 114, 1, 59, 15, 112, 15, 43, 122, 206, 75, 9, 191, 192, 24, 118,
        86, 22,
    ] {
        d.feed(b, 850000);
    }
    let s = d.snapshot(1, 850000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 76, 850000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -51.34282684326172,
            1.7717633247375488,
            18.670555114746094,
            4.210053443908691,
            33.317161560058594,
            20.673152923583984,
            -406.04266357421875,
            154.6922149658203,
            540.3973388671875
        ]
    );
    for b in [
        126, 35, 23, 4, 56, 235, 132, 124, 252, 60, 168, 189, 216, 37, 163, 205, 100, 33, 106, 143,
        102, 160, 109,
    ] {
        d.feed(b, 860000);
    }
    let s = d.snapshot(1, 860000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 77, 860000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -25.475082397460938,
            152.63980102539062,
            74.75883483886719,
            -18.093002319335938,
            10.320596694946289,
            -13.734872817993164,
            208.69776916503906,
            -703.68359375,
            -597.5280151367188
        ]
    );
    for b in [
        126, 35, 23, 4, 6, 47, 159, 144, 120, 216, 47, 75, 76, 107, 28, 214, 146, 96, 78, 147, 124,
        149, 119,
    ] {
        d.feed(b, 870000);
    }
    let s = d.snapshot(1, 870000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 78, 870000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            57.64455795288086,
            -136.53591918945312,
            -48.460121154785156,
            20.50377082824707,
            29.26157569885254,
            -11.424243927001953,
            603.5828857421875,
            -679.366455078125,
            -665.7429809570312
        ]
    );
    for b in [
        126, 35, 23, 4, 144, 96, 45, 26, 22, 167, 13, 69, 145, 255, 217, 128, 155, 238, 0, 46, 201,
        249, 100,
    ] {
        d.feed(b, 880000);
    }
    let s = d.snapshot(1, 880000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 79, 880000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            118.37294006347656,
            32.088069915771484,
            -108.9969711303711,
            18.831254959106445,
            -0.11824796348810196,
            -34.676483154296875,
            -108.7191390991211,
            287.5087890625,
            -38.84395980834961
        ]
    );
    for b in [
        126, 35, 23, 4, 46, 129, 158, 11, 208, 197, 224, 219, 90, 60, 102, 167, 21, 193, 255, 165,
        137, 58, 68,
    ] {
        d.feed(b, 890000);
    }
    let s = d.snapshot(1, 890000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 80, 890000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -155.4650421142578,
            14.2411470413208,
            -71.33023834228516,
            -9.851865768432617,
            16.458837509155273,
            -24.16306495666504,
            -393.2492980957031,
            -562.5415649414062,
            365.85589599609375
        ]
    );
    for b in [
        126, 35, 23, 4, 72, 105, 195, 1, 2, 243, 109, 47, 83, 236, 37, 5, 54, 31, 124, 3, 20, 221,
        241,
    ] {
        d.feed(b, 900000);
    }
    let s = d.snapshot(1, 900000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 80, 890000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -155.4650421142578,
            14.2411470413208,
            -71.33023834228516,
            -9.851865768432617,
            16.458837509155273,
            -24.16306495666504,
            -393.2492980957031,
            -562.5415649414062,
            365.85589599609375
        ]
    );
    for b in [
        126, 35, 23, 4, 208, 126, 174, 214, 221, 137, 6, 210, 21, 130, 125, 218, 76, 171, 82, 210,
        240, 60, 1,
    ] {
        d.feed(b, 910000);
    }
    let s = d.snapshot(1, 910000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 81, 910000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            155.45547485351562,
            -50.65327835083008,
            -144.8201141357422,
            -12.538544654846191,
            -34.339847564697266,
            -10.230046272277832,
            -529.4107055664062,
            -285.5067443847656,
            380.8710021972656
        ]
    );
    for b in [
        126, 35, 23, 4, 30, 34, 88, 227, 231, 171, 80, 110, 228, 228, 241, 25, 222, 249, 225, 31,
        220, 188, 200,
    ] {
        d.feed(b, 920000);
    }
    let s = d.snapshot(1, 920000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 82, 920000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            41.82319259643555,
            -35.12879943847656,
            -103.09268188476562,
            30.083986282348633,
            -7.393160820007324,
            7.074636936187744,
            -38.33124923706055,
            199.24923706054688,
            -419.6417236328125
        ]
    );
    for b in [
        126, 35, 23, 4, 61, 229, 93, 177, 163, 68, 152, 76, 112, 105, 245, 164, 138, 78, 107, 172,
        242, 106, 116,
    ] {
        d.feed(b, 930000);
    }
    let s = d.snapshot(1, 930000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 83, 930000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -32.80635070800781,
            -96.3982925415039,
            84.13961029052734,
            20.888341903686523,
            28.75449562072754,
            -24.828876495361328,
            490.8841247558594,
            -522.4036254882812,
            668.4285888671875
        ]
    );
    for b in [
        126, 35, 23, 4, 53, 72, 152, 80, 61, 135, 149, 4, 86, 235, 26, 210, 121, 202, 129, 106,
        107, 3, 71,
    ] {
        d.feed(b, 940000);
    }
    let s = d.snapshot(1, 940000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 84, 940000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            88.51634216308594,
            98.79734802246094,
            -148.0380096435547,
            1.2495932579040527,
            -5.635420799255371,
            -12.517239570617676,
            -334.5561218261719,
            665.6697387695312,
            21.362957000732422
        ]
    );
    for b in [
        126, 35, 23, 4, 32, 126, 79, 170, 117, 243, 238, 96, 165, 158, 142, 224, 21, 252, 51, 154,
        15, 240, 151,
    ] {
        d.feed(b, 950000);
    }
    let s = d.snapshot(1, 950000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 85, 950000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            154.61268615722656,
            -105.0464096069336,
            -15.376031875610352,
            26.43427848815918,
            -26.55039405822754,
            -8.575639724731445,
            -24.488052368164062,
            -636.2742919921875,
            -99.63683319091797
        ]
    );
    for b in [
        126, 35, 23, 4, 198, 218, 227, 51, 22, 252, 74, 85, 224, 252, 40, 231, 68, 67, 135, 209,
        172, 156, 53,
    ] {
        d.feed(b, 960000);
    }
    let s = d.snapshot(1, 960000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 86, 960000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -45.6348762512207,
            63.60630416870117,
            -4.798126697540283,
            23.259693145751953,
            -0.8522375822067261,
            -6.7752885818481445,
            420.4229736328125,
            -290.46295166015625,
            -620.8197021484375
        ]
    );
    for b in [
        126, 35, 23, 4, 153, 172, 226, 245, 212, 209, 40, 58, 228, 35, 89, 6, 231, 152, 45, 23,
        243, 65, 60,
    ] {
        d.feed(b, 970000);
    }
    let s = d.snapshot(1, 970000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 87, 970000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -102.24032592773438,
            -12.40234375,
            -56.60065460205078,
            15.860140800476074,
            9.787947654724121,
            1.7311075925827026,
            -644.3800048828125,
            144.85305786132812,
            412.1951904296875
        ]
    );
    for b in [
        126, 35, 23, 4, 209, 236, 199, 157, 207, 221, 47, 249, 158, 19, 251, 170, 245, 52, 27, 90,
        164, 248, 65,
    ] {
        d.feed(b, 980000);
    }
    let s = d.snapshot(1, 980000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 88, 980000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -23.51656723022461,
            -120.4080810546875,
            -41.91417694091797,
            -1.8589431047439575,
            5.349921703338623,
            -23.186187744140625,
            330.9915466308594,
            563.1763916015625,
            -45.99749755859375
        ]
    );
    for b in [
        126, 35, 23, 4, 235, 167, 123, 135, 33, 95, 99, 90, 30, 16, 90, 240, 37, 7, 170, 194, 202,
        157, 5,
    ] {
        d.feed(b, 990000);
    }
    let s = d.snapshot(1, 990000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 88, 980000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -23.51656723022461,
            -120.4080810546875,
            -41.91417694091797,
            -1.8589431047439575,
            5.349921703338623,
            -23.186187744140625,
            330.9915466308594,
            563.1763916015625,
            -45.99749755859375
        ]
    );
    for b in [
        126, 35, 23, 4, 224, 237, 177, 225, 248, 123, 157, 79, 68, 89, 174, 198, 148, 142, 196,
        160, 54, 167, 238,
    ] {
        d.feed(b, 1000000);
    }
    let s = d.snapshot(1, 1000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.raw_valid as u64
        ],
        [1, 89, 1000000, 1]
    );
    let m = d.magnetic_ut();
    assert_eq!(
        [
            s.accel_x_mps2 as f64,
            s.accel_y_mps2 as f64,
            s.accel_z_mps2 as f64,
            s.gyro_x_rps as f64,
            s.gyro_y_rps as f64,
            s.gyro_z_rps as f64,
            m[0] as f64,
            m[1] as f64,
            m[2] as f64
        ],
        [
            -22.218870162963867,
            -37.154354095458984,
            151.9694061279297,
            21.711816787719727,
            24.344165802001953,
            -15.63216781616211,
            -708.9083251953125,
            -595.2330322265625,
            -554.9485473632812
        ]
    );
}
#[test]
fn gnss_original_c_fix_loss_duplicate_and_checksum_trace() {
    let mut d = Gnss::new(Receiver::A);
    for b in [
        181, 98, 1, 7, 92, 0, 200, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 200, 145, 0, 176, 80, 57, 15, 42, 96, 31, 1, 0, 0, 0, 0, 0, 212, 24, 0, 0, 10, 0, 0,
        0, 66, 64, 255, 255, 143, 84, 255, 255, 147, 82, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 125,
        8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 62, 228,
    ] {
        d.feed(b, 200000);
    }
    let s = d.snapshot(1, 200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 1, 200000, 1, 1, 1, 200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            70.5640784,
            -134.21399599999998,
            73.568,
            -43.88900375366211,
            -49.086002349853516,
            44.397003173828125,
            6.3560004234313965,
            0.010000000707805157,
            2.1730000972747803
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 144, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 72, 229, 231, 203, 84, 161, 60, 254, 192, 68, 255, 255, 0, 0, 0, 0, 7, 7, 0, 0, 88,
        7, 0, 0, 136, 47, 0, 0, 22, 117, 255, 255, 202, 221, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        227, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 132, 228,
    ] {
        d.feed(b, 400000);
    }
    let s = d.snapshot(1, 400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 2, 400000, 1, 1, 2, 400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -2.9580971999999996,
            -87.3994936,
            -47.936,
            -35.5620002746582,
            12.168000221252441,
            8.758000373840332,
            1.7990001440048218,
            1.880000114440918,
            0.7390000224113464
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 88, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 130, 196, 117, 99, 53, 35, 174, 245, 102, 150, 254, 255, 0, 0, 0, 0, 153, 12, 0, 0,
        204, 22, 0, 0, 73, 27, 0, 0, 155, 176, 255, 255, 241, 101, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 190, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 159, 99,
    ] {
        d.feed(b, 600000);
    }
    let s = d.snapshot(1, 600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 3, 600000, 1, 1, 3, 600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -17.3137099,
            166.8662402,
            -92.57000000000001,
            -20.325000762939453,
            6.985000133514404,
            39.439002990722656,
            3.2250001430511475,
            5.836000442504883,
            0.44600000977516174
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 32, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3, 0,
        16, 225, 136, 201, 246, 44, 199, 102, 26, 191, 192, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 70, 17,
        0, 0, 213, 193, 0, 0, 86, 64, 255, 255, 157, 122, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 253, 32,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 95, 34,
    ] {
        d.feed(b, 800000);
    }
    let s = d.snapshot(1, 800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 4, 800000, 1, 1, 1, 800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            44.294327599999995,
            -15.456438299999999,
            49.343,
            -49.066001892089844,
            49.621002197265625,
            -31.389001846313477,
            0.25600001215934753,
            4.422000408172607,
            8.445000648498535
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 232, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 71, 191, 31, 20, 119, 201, 89, 207, 209, 99, 0, 0, 0, 0, 0, 0, 128, 7, 0, 0, 123,
        22, 0, 0, 116, 239, 255, 255, 9, 45, 0, 0, 40, 205, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 9,
        5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 28, 134,
    ] {
        d.feed(b, 1000000);
    }
    let s = d.snapshot(1, 1000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 5, 1000000, 1, 1, 2, 1000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -81.6199305,
            33.762490299999996,
            25.553,
            11.529000282287598,
            -4.236000061035156,
            13.016000747680664,
            1.9200000762939453,
            5.755000114440918,
            1.2890000343322754
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 176, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 12, 131, 129, 229, 208, 193, 86, 219, 123, 128, 0, 0, 0, 0, 0, 0, 59, 8, 0, 0, 125,
        32, 0, 0, 124, 186, 0, 0, 106, 238, 255, 255, 192, 133, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        112, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 123, 148,
    ] {
        d.feed(b, 1200000);
    }
    let s = d.snapshot(1, 1200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 6, 1200000, 1, 1, 3, 1200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -61.507127999999994,
            -44.449714,
            32.891,
            -4.502000331878662,
            47.7400016784668,
            -34.2400016784668,
            2.1070001125335693,
            8.317000389099121,
            2.1600000858306885
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 176, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 12, 131, 129, 229, 208, 193, 86, 219, 123, 128, 0, 0, 0, 0, 0, 0, 59, 8, 0, 0, 125,
        32, 0, 0, 124, 186, 0, 0, 106, 238, 255, 255, 192, 133, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        112, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 123, 148,
    ] {
        d.feed(b, 1400000);
    }
    let s = d.snapshot(1, 1400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 6, 1200000, 1, 1, 3, 1200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -61.507127999999994,
            -44.449714,
            32.891,
            -4.502000331878662,
            47.7400016784668,
            -34.2400016784668,
            2.1070001125335693,
            8.317000389099121,
            2.1600000858306885
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 64, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 139, 168, 61, 193, 34, 63, 189, 52, 229, 246, 254, 255, 0, 0, 0, 0, 248, 0, 0, 0,
        230, 26, 0, 0, 3, 144, 255, 255, 103, 168, 255, 255, 68, 66, 0, 0, 232, 3, 0, 0, 0, 0, 0,
        0, 63, 12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 180, 77,
    ] {
        d.feed(b, 1600000);
    }
    let s = d.snapshot(1, 1600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 7, 1600000, 1, 1, 2, 1600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            88.4817698,
            -105.29237649999999,
            -67.867,
            -22.42500114440918,
            -28.66900062561035,
            -16.964000701904297,
            0.24800001084804535,
            6.886000156402588,
            3.135000228881836
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 8, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 124, 142, 2, 23, 164, 199, 107, 208, 252, 20, 255, 255, 0, 0, 0, 0, 72, 36, 0, 0,
        89, 4, 0, 0, 17, 81, 255, 255, 240, 72, 255, 255, 176, 24, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        64, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 62, 100,
    ] {
        d.feed(b, 1800000);
    }
    let s = d.snapshot(1, 1800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 8, 1800000, 1, 1, 3, 1800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -79.8242908,
            38.6043516,
            -60.164,
            -46.8640022277832,
            -44.78300094604492,
            -6.320000171661377,
            9.288000106811523,
            1.1130000352859497,
            1.3440001010894775
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 208, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 48, 56, 150, 84, 165, 195, 23, 227, 79, 229, 254, 255, 0, 0, 0, 0, 204, 11, 0, 0,
        214, 20, 0, 0, 53, 137, 0, 0, 127, 145, 0, 0, 27, 88, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 214,
        14, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 14, 28,
    ] {
        d.feed(b, 2000000);
    }
    let s = d.snapshot(1, 2000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 9, 2000000, 1, 1, 1, 2000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -48.4981851,
            141.9130928,
            -72.369,
            37.24700164794922,
            35.125,
            -22.55500030517578,
            3.0200002193450928,
            5.334000110626221,
            3.7980000972747803
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 152, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 112, 16, 168, 199, 47, 45, 139, 39, 3, 7, 1, 0, 0, 0, 0, 0, 171, 14, 0, 0, 37, 24,
        0, 0, 12, 230, 255, 255, 241, 91, 0, 0, 157, 107, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 71, 3, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 149, 115,
    ] {
        d.feed(b, 2200000);
    }
    let s = d.snapshot(1, 2200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 10, 2200000, 0, 0, 0, 2200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            66.3432495,
            -94.5287056,
            67.331,
            37.24700164794922,
            35.125,
            -22.55500030517578,
            3.755000114440918,
            6.181000232696533,
            3.7980000972747803
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 96, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 233, 234, 39, 255, 158, 247, 192, 253, 57, 74, 255, 255, 0, 0, 0, 0, 202, 23, 0, 0,
        184, 4, 0, 0, 156, 249, 255, 255, 176, 177, 0, 0, 20, 26, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        155, 18, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 141, 161,
    ] {
        d.feed(b, 2400000);
    }
    let s = d.snapshot(1, 2400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 11, 2400000, 1, 1, 3, 2400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -3.7685345999999997,
            -1.4161175,
            -46.535000000000004,
            45.48800277709961,
            -1.6360000371932983,
            -6.676000118255615,
            6.090000152587891,
            1.2080000638961792,
            4.763000011444092
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 40, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 75, 195, 210, 22, 249, 90, 90, 28, 183, 98, 1, 0, 0, 0, 0, 0, 175, 16, 0, 0, 45, 12,
        0, 0, 187, 222, 255, 255, 202, 53, 0, 0, 138, 227, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 23,
        21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 156, 217,
    ] {
        d.feed(b, 2600000);
    }
    let s = d.snapshot(1, 2600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 11, 2400000, 1, 1, 3, 2400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -3.7685345999999997,
            -1.4161175,
            -46.535000000000004,
            45.48800277709961,
            -1.6360000371932983,
            -6.676000118255615,
            6.090000152587891,
            1.2080000638961792,
            4.763000011444092
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 40, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 75, 195, 210, 22, 249, 90, 90, 28, 183, 98, 1, 0, 0, 0, 0, 0, 175, 16, 0, 0, 45, 12,
        0, 0, 187, 222, 255, 255, 202, 53, 0, 0, 138, 227, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 23,
        21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 156, 216,
    ] {
        d.feed(b, 2800000);
    }
    let s = d.snapshot(1, 2800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 12, 2800000, 1, 1, 1, 2600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            47.5683577,
            38.2911307,
            90.807,
            13.770000457763672,
            -8.517000198364258,
            7.2860002517700195,
            4.271000385284424,
            3.117000102996826,
            5.39900016784668
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 184, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 39, 207, 57, 101, 166, 112, 7, 7, 243, 78, 1, 0, 0, 0, 0, 0, 110, 0, 0, 0, 83,
        10, 0, 0, 161, 15, 0, 0, 238, 151, 255, 255, 249, 67, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        154, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 134, 124,
    ] {
        d.feed(b, 3000000);
    }
    let s = d.snapshot(1, 3000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 13, 3000000, 1, 1, 3, 3000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.7928102,
            169.8287399,
            85.747,
            -26.64200210571289,
            4.00100040435791,
            48.13500213623047,
            0.11000000685453415,
            2.6430001258850098,
            2.9700000286102295
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 128, 12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 77, 138, 123, 218, 83, 230, 245, 33, 153, 92, 0, 0, 0, 0, 0, 0, 97, 2, 0, 0, 237, 4,
        0, 0, 140, 121, 0, 0, 51, 229, 255, 255, 37, 90, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 123,
        8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 215, 141,
    ] {
        d.feed(b, 3200000);
    }
    let s = d.snapshot(1, 3200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 14, 3200000, 1, 1, 1, 3200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            56.9763411,
            -62.9437875,
            23.705000000000002,
            -6.8610005378723145,
            31.11600112915039,
            42.45900344848633,
            0.609000027179718,
            1.2610000371932983,
            2.1710000038146973
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 72, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 46, 58, 210, 85, 217, 50, 27, 237, 198, 172, 0, 0, 0, 0, 0, 0, 109, 19, 0, 0, 44,
        32, 0, 0, 236, 22, 0, 0, 195, 247, 255, 255, 213, 148, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 255,
        10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 13, 104,
    ] {
        d.feed(b, 3400000);
    }
    let s = d.snapshot(1, 3400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 15, 3400000, 1, 1, 2, 3400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -31.698461499999997,
            143.98408139999998,
            44.230000000000004,
            -2.1090002059936523,
            5.868000507354736,
            -38.10100173950195,
            4.9730000495910645,
            8.236000061035156,
            2.815000057220459
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 16, 14, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 59, 139, 110, 50, 113, 30, 254, 4, 114, 60, 0, 0, 0, 0, 0, 0, 209, 9, 0, 0, 103, 32,
        0, 0, 1, 103, 255, 255, 254, 88, 255, 255, 218, 181, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 160,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 249, 22,
    ] {
        d.feed(b, 3600000);
    }
    let s = d.snapshot(1, 3600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 16, 3600000, 1, 1, 3, 3600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            8.376280099999999,
            84.6105403,
            15.474,
            -42.75400161743164,
            -39.1670036315918,
            -46.55400085449219,
            2.513000011444092,
            8.295000076293945,
            0.1600000113248825
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 216, 14, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 1, 8, 3, 220, 251, 186, 38, 24, 4, 83, 255, 255, 0, 0, 0, 0, 84, 36, 0, 0, 177, 18,
        0, 0, 176, 169, 0, 0, 158, 166, 255, 255, 229, 153, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 159,
        37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 154, 96,
    ] {
        d.feed(b, 3800000);
    }
    let s = d.snapshot(1, 3800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 17, 3800000, 1, 1, 1, 3800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            40.5191419,
            -60.3781119,
            -44.284,
            -22.882001876831055,
            43.44000244140625,
            -39.397003173828125,
            9.300000190734863,
            4.785000324249268,
            9.631000518798828
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 160, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 31, 122, 102, 235, 106, 107, 166, 1, 2, 250, 255, 255, 0, 0, 0, 0, 81, 26, 0, 0, 47,
        13, 0, 0, 148, 90, 255, 255, 243, 142, 0, 0, 67, 151, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 100,
        22, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 35, 6,
    ] {
        d.feed(b, 4000000);
    }
    let s = d.snapshot(1, 4000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 18, 4000000, 1, 1, 2, 4000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            2.768369,
            -34.5605601,
            -1.534,
            36.595001220703125,
            -42.34800338745117,
            -38.72300338745117,
            6.737000465393066,
            3.375000238418579,
            5.732000350952148
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 160, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 31, 122, 102, 235, 106, 107, 166, 1, 2, 250, 255, 255, 0, 0, 0, 0, 81, 26, 0, 0, 47,
        13, 0, 0, 148, 90, 255, 255, 243, 142, 0, 0, 67, 151, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 100,
        22, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 35, 6,
    ] {
        d.feed(b, 4200000);
    }
    let s = d.snapshot(1, 4200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 18, 4000000, 1, 1, 2, 4000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            2.768369,
            -34.5605601,
            -1.534,
            36.595001220703125,
            -42.34800338745117,
            -38.72300338745117,
            6.737000465393066,
            3.375000238418579,
            5.732000350952148
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 48, 17, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 94, 14, 59, 41, 58, 100, 150, 38, 85, 233, 255, 255, 0, 0, 0, 0, 228, 23, 0, 0, 40,
        32, 0, 0, 108, 6, 0, 0, 187, 139, 255, 255, 62, 206, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        33, 29, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 81, 246,
    ] {
        d.feed(b, 4400000);
    }
    let s = d.snapshot(1, 4400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 19, 4400000, 0, 0, 0, 4400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            64.7390266,
            69.1736158,
            -5.803,
            36.595001220703125,
            -42.34800338745117,
            -38.72300338745117,
            6.116000175476074,
            8.232000350952148,
            5.732000350952148
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 248, 17, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 65, 73, 180, 8, 203, 106, 208, 203, 100, 164, 255, 255, 0, 0, 0, 0, 147, 38, 0, 0,
        78, 33, 0, 0, 24, 214, 255, 255, 88, 99, 255, 255, 212, 2, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        0, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 136, 178,
    ] {
        d.feed(b, 4600000);
    }
    let s = d.snapshot(1, 4600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 20, 4600000, 1, 1, 2, 4600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -87.5533621,
            14.6032961,
            -23.452,
            -40.104000091552734,
            -10.72800064086914,
            -0.7240000367164612,
            9.875,
            8.526000022888184,
            5.12000036239624
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 192, 18, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 23, 225, 131, 196, 198, 210, 24, 30, 32, 99, 255, 255, 0, 0, 0, 0, 89, 3, 0, 0,
        98, 8, 0, 0, 203, 9, 0, 0, 111, 3, 0, 0, 138, 176, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 141, 29,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 60, 199,
    ] {
        d.feed(b, 4800000);
    }
    let s = d.snapshot(1, 4800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 21, 4800000, 1, 1, 3, 4800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            50.4943302,
            -99.7990121,
            -40.160000000000004,
            0.8790000677108765,
            2.507000207901001,
            -45.194000244140625,
            0.8570000529289246,
            2.1460001468658447,
            7.565000534057617
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 136, 19, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 190, 142, 168, 168, 222, 106, 34, 205, 3, 189, 254, 255, 0, 0, 0, 0, 126, 18, 0, 0,
        22, 19, 0, 0, 34, 16, 0, 0, 26, 162, 0, 0, 89, 218, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 59,
        21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 191, 89,
    ] {
        d.feed(b, 5000000);
    }
    let s = d.snapshot(1, 5000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 22, 5000000, 1, 1, 1, 5000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -85.3382434,
            -146.53484179999998,
            -82.685,
            41.49800109863281,
            4.130000114440918,
            9.63900089263916,
            4.734000205993652,
            4.886000156402588,
            5.435000419616699
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 80, 20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 62, 248, 49, 192, 108, 116, 104, 24, 12, 72, 255, 255, 0, 0, 0, 0, 177, 19, 0, 0,
        174, 10, 0, 0, 88, 62, 0, 0, 216, 0, 0, 0, 248, 130, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        210, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 42, 213,
    ] {
        d.feed(b, 5200000);
    }
    let s = d.snapshot(1, 5200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 22, 5000000, 1, 1, 1, 5000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -85.3382434,
            -146.53484179999998,
            -82.685,
            41.49800109863281,
            4.130000114440918,
            9.63900089263916,
            4.734000205993652,
            4.886000156402588,
            5.435000419616699
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 24, 21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 204, 248, 73, 45, 58, 53, 240, 44, 187, 227, 254, 255, 0, 0, 0, 0, 124, 1, 0, 0,
        184, 1, 0, 0, 169, 194, 255, 255, 212, 167, 255, 255, 117, 222, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 91, 23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 84, 170,
    ] {
        d.feed(b, 5400000);
    }
    let s = d.snapshot(1, 5400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 23, 5400000, 1, 1, 3, 5400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            75.39397699999999,
            75.982254,
            -72.773,
            -22.57200050354004,
            -15.703001022338867,
            8.587000846862793,
            0.3800000250339508,
            0.4400000274181366,
            5.979000091552734
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 24, 21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 204, 248, 73, 45, 58, 53, 240, 44, 187, 227, 254, 255, 0, 0, 0, 0, 124, 1, 0, 0,
        184, 1, 0, 0, 169, 194, 255, 255, 212, 167, 255, 255, 117, 222, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 91, 23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 84, 170,
    ] {
        d.feed(b, 5600000);
    }
    let s = d.snapshot(1, 5600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 23, 5400000, 1, 1, 3, 5400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            75.39397699999999,
            75.982254,
            -72.773,
            -22.57200050354004,
            -15.703001022338867,
            8.587000846862793,
            0.3800000250339508,
            0.4400000274181366,
            5.979000091552734
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 168, 22, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 205, 30, 48, 30, 204, 55, 124, 33, 30, 122, 0, 0, 0, 0, 0, 0, 68, 2, 0, 0, 172, 17,
        0, 0, 14, 218, 255, 255, 205, 189, 0, 0, 180, 138, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 183, 32,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 99, 117,
    ] {
        d.feed(b, 5800000);
    }
    let s = d.snapshot(1, 5800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 24, 5800000, 1, 1, 2, 5800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            56.178887599999996,
            50.6470093,
            31.262,
            48.5890007019043,
            -9.714000701904297,
            -35.50800323486328,
            0.5800000429153442,
            4.52400016784668,
            8.375
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 112, 23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 225, 4, 23, 78, 133, 174, 24, 18, 23, 184, 0, 0, 0, 0, 0, 0, 183, 17, 0, 0,
        205, 20, 0, 0, 165, 150, 255, 255, 78, 141, 0, 0, 154, 144, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        141, 18, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 111, 130,
    ] {
        d.feed(b, 6000000);
    }
    let s = d.snapshot(1, 6000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 25, 6000000, 1, 1, 3, 6000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            30.360742899999998,
            131.0131425,
            47.127,
            36.17400360107422,
            -26.97100067138672,
            -37.018001556396484,
            4.535000324249268,
            5.325000286102295,
            4.749000072479248
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 56, 24, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 34, 221, 229, 217, 198, 35, 0, 7, 209, 58, 255, 255, 0, 0, 0, 0, 173, 17, 0, 0, 9,
        23, 0, 0, 129, 80, 255, 255, 117, 133, 0, 0, 6, 166, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        99, 27, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 65, 235,
    ] {
        d.feed(b, 6200000);
    }
    let s = d.snapshot(1, 6200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 26, 6200000, 1, 1, 1, 6200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.744966999999999,
            -63.924707,
            -50.479,
            34.165000915527344,
            -44.927001953125,
            23.034000396728516,
            4.525000095367432,
            5.897000312805176,
            7.011000156402588
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 0, 25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 81, 185, 145, 87, 174, 200, 211, 17, 37, 182, 0, 0, 0, 0, 0, 0, 90, 35, 0, 0, 184,
        24, 0, 0, 180, 114, 0, 0, 40, 97, 0, 0, 210, 125, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 115,
        23, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 191, 85,
    ] {
        d.feed(b, 6400000);
    }
    let s = d.snapshot(1, 6400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 27, 6400000, 1, 1, 2, 6400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            29.909214199999997,
            146.9167953,
            46.629,
            24.87200164794922,
            29.364002227783203,
            33.32600021362305,
            9.050000190734863,
            6.328000068664551,
            6.003000259399414
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 200, 25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 197, 140, 195, 247, 164, 77, 147, 50, 202, 78, 0, 0, 0, 0, 0, 0, 204, 1, 0, 0, 74,
        38, 0, 0, 209, 94, 255, 255, 33, 95, 255, 255, 241, 251, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 253, 16, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 78,
    ] {
        d.feed(b, 6600000);
    }
    let s = d.snapshot(1, 6600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 28, 6600000, 0, 0, 0, 6600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            84.85144679999999,
            -13.8179387,
            20.17,
            24.87200164794922,
            29.364002227783203,
            33.32600021362305,
            0.46000000834465027,
            9.802000045776367,
            6.003000259399414
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 144, 26, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 42, 106, 80, 174, 242, 18, 136, 208, 149, 104, 255, 255, 0, 0, 0, 0, 241, 16, 0, 0,
        34, 9, 0, 0, 214, 206, 255, 255, 213, 140, 0, 0, 240, 142, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 157, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 80, 39,
    ] {
        d.feed(b, 6800000);
    }
    let s = d.snapshot(1, 6800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 29, 6800000, 1, 1, 1, 6800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -79.63886219999999,
            -137.0461654,
            -38.763,
            36.053001403808594,
            -12.586000442504883,
            28.944002151489258,
            4.337000370025635,
            2.3380000591278076,
            2.4610002040863037
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 144, 26, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 42, 106, 80, 174, 242, 18, 136, 208, 149, 104, 255, 255, 0, 0, 0, 0, 241, 16, 0, 0,
        34, 9, 0, 0, 214, 206, 255, 255, 213, 140, 0, 0, 240, 142, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 157, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 80, 39,
    ] {
        d.feed(b, 7000000);
    }
    let s = d.snapshot(1, 7000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 29, 6800000, 1, 1, 1, 6800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -79.63886219999999,
            -137.0461654,
            -38.763,
            36.053001403808594,
            -12.586000442504883,
            28.944002151489258,
            4.337000370025635,
            2.3380000591278076,
            2.4610002040863037
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 32, 28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 116, 177, 184, 99, 9, 52, 186, 33, 42, 98, 0, 0, 0, 0, 0, 0, 93, 11, 0, 0, 219, 27,
        0, 0, 177, 68, 0, 0, 213, 87, 0, 0, 129, 68, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 220, 15, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 59, 67,
    ] {
        d.feed(b, 7200000);
    }
    let s = d.snapshot(1, 7200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 30, 7200000, 1, 1, 3, 7200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            56.585114499999996,
            167.3048436,
            25.13,
            22.485000610351562,
            17.58500099182129,
            -17.53700065612793,
            2.9090001583099365,
            7.131000518798828,
            4.060000419616699
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 232, 28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 90, 159, 138, 42, 28, 194, 224, 204, 200, 129, 1, 0, 0, 0, 0, 0, 59, 17, 0, 0, 58,
        34, 0, 0, 170, 116, 0, 0, 179, 89, 255, 255, 85, 160, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 240,
        2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 168, 199,
    ] {
        d.feed(b, 7400000);
    }
    let s = d.snapshot(1, 7400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 31, 7400000, 1, 1, 1, 7400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -85.76854759999999,
            71.3727834,
            98.76,
            -42.573001861572266,
            29.86600112915039,
            -41.04500198364258,
            4.4110002517700195,
            8.76200008392334,
            0.7520000338554382
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 176, 29, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 151, 180, 128, 223, 156, 88, 200, 205, 32, 74, 255, 255, 0, 0, 0, 0, 102, 30, 0, 0,
        61, 35, 0, 0, 228, 148, 255, 255, 188, 104, 255, 255, 71, 179, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 186, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 77, 88,
    ] {
        d.feed(b, 7600000);
    }
    let s = d.snapshot(1, 7600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 32, 7600000, 1, 1, 2, 7600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -84.2508132,
            -54.5213289,
            -46.56,
            -38.724002838134766,
            -27.420001983642578,
            19.641000747680664,
            7.782000541687012,
            9.021000862121582,
            3.002000093460083
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 120, 30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 22, 98, 162, 65, 227, 174, 249, 39, 113, 139, 0, 0, 0, 0, 0, 0, 250, 24, 0, 0,
        55, 19, 0, 0, 253, 89, 255, 255, 46, 115, 255, 255, 52, 18, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        170, 16, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 217, 25,
    ] {
        d.feed(b, 7800000);
    }
    let s = d.snapshot(1, 7800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 32, 7600000, 1, 1, 2, 7600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -84.2508132,
            -54.5213289,
            -46.56,
            -38.724002838134766,
            -27.420001983642578,
            19.641000747680664,
            7.782000541687012,
            9.021000862121582,
            3.002000093460083
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 64, 31, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 70, 131, 227, 80, 67, 198, 45, 19, 255, 248, 255, 255, 0, 0, 0, 0, 25, 34, 0, 0, 65,
        27, 0, 0, 240, 206, 255, 255, 207, 81, 0, 0, 232, 247, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        181, 26, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 36, 19,
    ] {
        d.feed(b, 8000000);
    }
    let s = d.snapshot(1, 8000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 33, 8000000, 1, 1, 1, 8000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            32.1766979,
            135.7087558,
            -1.793,
            20.94300079345703,
            -12.5600004196167,
            2.072000026702881,
            8.729000091552734,
            6.9770002365112305,
            6.837000370025635
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 8, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 93, 52, 9, 241, 23, 93, 35, 45, 214, 31, 1, 0, 0, 0, 0, 0, 190, 8, 0, 0, 124, 35, 0,
        0, 159, 132, 255, 255, 105, 25, 0, 0, 118, 101, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 241,
        15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 250, 216,
    ] {
        d.feed(b, 8200000);
    }
    let s = d.snapshot(1, 8200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 34, 8200000, 1, 1, 2, 8200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            75.72923109999999,
            -25.105501099999998,
            73.686,
            6.505000114440918,
            -31.58500099182129,
            39.5620002746582,
            2.2380001544952393,
            9.084000587463379,
            4.081000328063965
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 8, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 93, 52, 9, 241, 23, 93, 35, 45, 214, 31, 1, 0, 0, 0, 0, 0, 190, 8, 0, 0, 124, 35, 0,
        0, 159, 132, 255, 255, 105, 25, 0, 0, 118, 101, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 241,
        15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 250, 216,
    ] {
        d.feed(b, 8400000);
    }
    let s = d.snapshot(1, 8400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 34, 8200000, 1, 1, 2, 8200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            75.72923109999999,
            -25.105501099999998,
            73.686,
            6.505000114440918,
            -31.58500099182129,
            39.5620002746582,
            2.2380001544952393,
            9.084000587463379,
            4.081000328063965
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 152, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 159, 185, 106, 7, 34, 198, 167, 203, 142, 250, 255, 255, 0, 0, 0, 0, 25, 37, 0, 0,
        221, 6, 0, 0, 219, 212, 255, 255, 11, 107, 0, 0, 155, 166, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        75, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 160, 144,
    ] {
        d.feed(b, 8600000);
    }
    let s = d.snapshot(1, 8600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 35, 8600000, 1, 1, 1, 8600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -87.81972139999999,
            12.443484699999999,
            -1.3940000000000001,
            27.40300178527832,
            -11.045000076293945,
            -42.6510009765625,
            9.497000694274902,
            1.7570000886917114,
            0.5870000123977661
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 96, 34, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 28, 204, 37, 48, 165, 142, 22, 3, 201, 50, 0, 0, 0, 0, 0, 0, 105, 7, 0, 0, 24, 32,
        0, 0, 48, 155, 255, 255, 96, 208, 255, 255, 124, 2, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 233,
        19, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 136, 55,
    ] {
        d.feed(b, 8800000);
    }
    let s = d.snapshot(1, 8800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 36, 8800000, 0, 0, 0, 8800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            5.1809956999999995,
            80.77834519999999,
            13.001,
            27.40300178527832,
            -11.045000076293945,
            -42.6510009765625,
            1.8970000743865967,
            8.2160005569458,
            0.5870000123977661
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 40, 35, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 254, 128, 170, 186, 105, 186, 47, 52, 103, 244, 254, 255, 0, 0, 0, 0, 51, 4, 0, 0,
        157, 31, 0, 0, 152, 242, 255, 255, 74, 141, 255, 255, 88, 238, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 49, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 221,
        218,
    ] {
        d.feed(b, 9000000);
    }
    let s = d.snapshot(1, 9000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 37, 9000000, 1, 1, 3, 9000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            87.55431449999999,
            -116.3230978,
            -68.505,
            -29.36600112915039,
            -3.432000160217285,
            4.519999980926514,
            1.0750000476837158,
            8.093000411987305,
            8.497000694274902
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 240, 35, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 70, 169, 76, 211, 119, 253, 91, 239, 52, 74, 255, 255, 0, 0, 0, 0, 238, 14, 0, 0,
        38, 16, 0, 0, 23, 11, 0, 0, 35, 8, 0, 0, 118, 103, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 214,
        12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 9,
    ] {
        d.feed(b, 9200000);
    }
    let s = d.snapshot(1, 9200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 38, 9200000, 1, 1, 1, 9200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -27.918400899999998,
            -74.995065,
            -46.54,
            2.0830001831054688,
            2.8390002250671387,
            39.05000305175781,
            3.82200026512146,
            4.134000301361084,
            3.2860002517700195
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 184, 36, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 95, 62, 95, 19, 8, 109, 77, 242, 168, 220, 255, 255, 0, 0, 0, 0, 33, 12, 0, 0, 236,
        38, 0, 0, 90, 11, 0, 0, 106, 235, 255, 255, 15, 246, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        191, 28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 162, 37,
    ] {
        d.feed(b, 9400000);
    }
    let s = d.snapshot(1, 9400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 39, 9400000, 1, 1, 2, 9400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -22.980684,
            32.5008991,
            -9.048,
            -5.270000457763672,
            2.9060001373291016,
            2.5450000762939453,
            3.1050002574920654,
            9.964000701904297,
            7.359000205993652
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 128, 37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 195, 60, 216, 85, 120, 201, 124, 25, 88, 106, 255, 255, 0, 0, 0, 0, 30, 7, 0,
        0, 213, 25, 0, 0, 164, 70, 0, 0, 5, 255, 255, 255, 94, 160, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 211, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 65, 150,
    ] {
        d.feed(b, 9600000);
    }
    let s = d.snapshot(1, 9600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 40, 9600000, 1, 1, 3, 9600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            42.760844,
            144.0234691,
            -38.312,
            -0.2510000169277191,
            18.084001541137695,
            24.48200035095215,
            1.8220001459121704,
            6.613000392913818,
            8.403000831604004
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 128, 37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 195, 60, 216, 85, 120, 201, 124, 25, 88, 106, 255, 255, 0, 0, 0, 0, 30, 7, 0,
        0, 213, 25, 0, 0, 164, 70, 0, 0, 5, 255, 255, 255, 94, 160, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 211, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 65, 150,
    ] {
        d.feed(b, 9800000);
    }
    let s = d.snapshot(1, 9800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 40, 9600000, 1, 1, 3, 9600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            42.760844,
            144.0234691,
            -38.312,
            -0.2510000169277191,
            18.084001541137695,
            24.48200035095215,
            1.8220001459121704,
            6.613000392913818,
            8.403000831604004
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 16, 39, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 177, 190, 49, 225, 132, 153, 11, 35, 132, 94, 1, 0, 0, 0, 0, 0, 140, 14, 0, 0, 145,
        36, 0, 0, 60, 214, 255, 255, 200, 150, 255, 255, 243, 146, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 195, 34, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 181, 165,
    ] {
        d.feed(b, 10000000);
    }
    let s = d.snapshot(1, 10000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 41, 10000000, 1, 1, 2, 10000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            58.796275599999994,
            -51.6833615,
            89.732,
            -26.93600082397461,
            -10.692000389099121,
            27.917001724243164,
            3.7240002155303955,
            9.361000061035156,
            8.89900016784668
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 216, 39, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 73, 22, 152, 51, 175, 16, 138, 46, 163, 180, 254, 255, 0, 0, 0, 0, 229, 27, 0,
        0, 106, 8, 0, 0, 92, 212, 255, 255, 58, 182, 0, 0, 38, 169, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        159, 37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 123,
    ] {
        d.feed(b, 10200000);
    }
    let s = d.snapshot(1, 10200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 42, 10200000, 1, 1, 3, 10200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            78.0800175,
            86.5605193,
            -84.82900000000001,
            46.650001525878906,
            -11.172000885009766,
            -43.302001953125,
            7.141000270843506,
            2.1540000438690186,
            9.631000518798828
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 160, 40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 217, 33, 196, 176, 208, 93, 251, 212, 59, 192, 255, 255, 0, 0, 0, 0, 19, 8, 0, 0,
        187, 35, 0, 0, 93, 195, 255, 255, 225, 215, 255, 255, 165, 116, 0, 0, 232, 3, 0, 0, 0, 0,
        0, 0, 111, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 239, 16,
    ] {
        d.feed(b, 10400000);
    }
    let s = d.snapshot(1, 10400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 42, 10200000, 1, 1, 3, 10200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            78.0800175,
            86.5605193,
            -84.82900000000001,
            46.650001525878906,
            -11.172000885009766,
            -43.302001953125,
            7.141000270843506,
            2.1540000438690186,
            9.631000518798828
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 104, 41, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 199, 157, 22, 54, 80, 157, 231, 214, 15, 161, 254, 255, 0, 0, 0, 0, 51, 18, 0, 0,
        204, 36, 0, 0, 29, 190, 255, 255, 74, 36, 0, 0, 198, 197, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 108, 12, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 193, 4,
    ] {
        d.feed(b, 10600000);
    }
    let s = d.snapshot(1, 10600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 43, 10600000, 1, 1, 2, 10600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -68.94639839999999,
            90.7451847,
            -89.84100000000001,
            9.290000915527344,
            -16.867000579833984,
            14.906001091003418,
            4.659000396728516,
            9.420000076293945,
            3.180000066757202
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 48, 42, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 219, 57, 148, 21, 22, 12, 226, 246, 118, 231, 0, 0, 0, 0, 0, 0, 226, 9, 0, 0, 211,
        37, 0, 0, 237, 229, 255, 255, 222, 47, 0, 0, 187, 74, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 240,
        20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 35, 196,
    ] {
        d.feed(b, 10800000);
    }
    let s = d.snapshot(1, 10800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 44, 10800000, 1, 1, 3, 10800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -15.295793,
            36.2035675,
            59.254,
            12.254000663757324,
            -6.675000190734863,
            -19.131000518798828,
            2.5300002098083496,
            9.683000564575195,
            5.360000133514404
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 248, 42, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 198, 50, 28, 197, 195, 139, 5, 6, 224, 107, 1, 0, 0, 0, 0, 0, 111, 7, 0, 0, 145, 10,
        0, 0, 40, 183, 0, 0, 31, 220, 255, 255, 76, 71, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 195,
        28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 98, 5,
    ] {
        d.feed(b, 11000000);
    }
    let s = d.snapshot(1, 11000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 45, 11000000, 0, 0, 0, 11000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            10.1026755,
            -98.8007738,
            93.152,
            12.254000663757324,
            -6.675000190734863,
            -19.131000518798828,
            1.9030001163482666,
            2.705000162124634,
            5.360000133514404
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 248, 42, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 198, 50, 28, 197, 195, 139, 5, 6, 224, 107, 1, 0, 0, 0, 0, 0, 111, 7, 0, 0, 145, 10,
        0, 0, 40, 183, 0, 0, 31, 220, 255, 255, 76, 71, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 195,
        28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 98, 5,
    ] {
        d.feed(b, 11200000);
    }
    let s = d.snapshot(1, 11200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 45, 11000000, 0, 0, 0, 11000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            10.1026755,
            -98.8007738,
            93.152,
            12.254000663757324,
            -6.675000190734863,
            -19.131000518798828,
            1.9030001163482666,
            2.705000162124634,
            5.360000133514404
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 136, 44, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 15, 223, 54, 40, 212, 160, 122, 33, 243, 132, 1, 0, 0, 0, 0, 0, 72, 28, 0, 0,
        232, 33, 0, 0, 51, 211, 255, 255, 157, 150, 0, 0, 198, 242, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 88, 30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 67, 202,
    ] {
        d.feed(b, 11400000);
    }
    let s = d.snapshot(1, 11400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 46, 11400000, 1, 1, 3, 11400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            56.1684692,
            67.4684687,
            99.571,
            38.557003021240234,
            -11.469000816345215,
            3.386000156402588,
            7.240000247955322,
            8.680000305175781,
            7.768000602722168
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 80, 45, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 236, 76, 226, 204, 128, 139, 189, 6, 187, 243, 255, 255, 0, 0, 0, 0, 13, 7, 0, 0,
        248, 33, 0, 0, 47, 49, 0, 0, 107, 179, 255, 255, 184, 162, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 129, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 211, 172,
    ] {
        d.feed(b, 11600000);
    }
    let s = d.snapshot(1, 11600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 47, 11600000, 1, 1, 1, 11600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.3085312,
            -85.7584404,
            -3.141,
            -19.60500144958496,
            12.5910005569458,
            23.880001068115234,
            1.8050000667572021,
            8.696000099182129,
            2.177000045776367
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 24, 46, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 239, 103, 227, 95, 209, 14, 228, 6, 104, 185, 255, 255, 0, 0, 0, 0, 246, 7, 0, 0,
        130, 33, 0, 0, 126, 171, 255, 255, 214, 181, 255, 255, 153, 80, 0, 0, 232, 3, 0, 0, 0, 0,
        0, 0, 115, 33, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 63, 207,
    ] {
        d.feed(b, 11800000);
    }
    let s = d.snapshot(1, 11800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 48, 11800000, 1, 1, 2, 11800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.560929699999999,
            160.8738799,
            -18.072,
            -18.986000061035156,
            -21.634000778198242,
            -20.63300132751465,
            2.0380001068115234,
            8.57800006866455,
            8.563000679016113
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 224, 46, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 44, 25, 142, 251, 10, 185, 7, 227, 205, 124, 0, 0, 0, 0, 0, 0, 38, 33, 0, 0,
        200, 13, 0, 0, 66, 91, 0, 0, 255, 52, 0, 0, 13, 135, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 233,
        22, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 61, 92,
    ] {
        d.feed(b, 12000000);
    }
    let s = d.snapshot(1, 12000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 49, 12000000, 1, 1, 3, 12000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -48.6033142,
            -7.4573523999999995,
            31.949,
            13.567000389099121,
            23.362001419067383,
            -34.573001861572266,
            8.486000061035156,
            3.5280001163482666,
            5.865000247955322
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 168, 47, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 150, 9, 67, 101, 237, 76, 210, 249, 230, 250, 254, 255, 0, 0, 0, 0, 95, 29, 0, 0,
        207, 29, 0, 0, 68, 190, 0, 0, 157, 90, 0, 0, 212, 97, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        225, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 229, 236,
    ] {
        d.feed(b, 12200000);
    }
    let s = d.snapshot(1, 12200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 50, 12200000, 1, 1, 1, 12200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -10.365825899999999,
            169.8892182,
            -66.842,
            23.19700050354004,
            48.708003997802734,
            40.492000579833984,
            7.51900053024292,
            7.631000518798828,
            1.505000114440918
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 112, 48, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 138, 24, 31, 253, 162, 112, 50, 42, 225, 33, 0, 0, 0, 0, 0, 0, 246, 30, 0, 0, 158,
        26, 0, 0, 51, 105, 255, 255, 2, 180, 0, 0, 183, 93, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        182, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 107, 165,
    ] {
        d.feed(b, 12400000);
    }
    let s = d.snapshot(1, 12400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 51, 12400000, 1, 1, 2, 12400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            70.7948706,
            -4.829375,
            8.673,
            46.082000732421875,
            -38.605003356933594,
            41.54500198364258,
            7.926000595092773,
            6.814000129699707,
            3.510000228881836
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 112, 48, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 138, 24, 31, 253, 162, 112, 50, 42, 225, 33, 0, 0, 0, 0, 0, 0, 246, 30, 0, 0, 158,
        26, 0, 0, 51, 105, 255, 255, 2, 180, 0, 0, 183, 93, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        182, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 107, 165,
    ] {
        d.feed(b, 12600000);
    }
    let s = d.snapshot(1, 12600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 51, 12400000, 1, 1, 2, 12400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            70.7948706,
            -4.829375,
            8.673,
            46.082000732421875,
            -38.605003356933594,
            41.54500198364258,
            7.926000595092773,
            6.814000129699707,
            3.510000228881836
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 0, 50, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3, 0,
        16, 208, 29, 72, 106, 56, 64, 22, 41, 247, 205, 255, 255, 0, 0, 0, 0, 167, 37, 0, 0, 42, 1,
        0, 0, 146, 90, 0, 0, 155, 229, 255, 255, 7, 74, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 21, 8,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 131, 217,
    ] {
        d.feed(b, 12800000);
    }
    let s = d.snapshot(1, 12800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 52, 12800000, 1, 1, 1, 12800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            68.93240879999999,
            178.31111199999998,
            -12.809000000000001,
            -6.75700044631958,
            23.18600082397461,
            46.58500289916992,
            9.63900089263916,
            0.2980000078678131,
            2.069000005722046
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 200, 50, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 119, 60, 163, 233, 204, 211, 212, 245, 31, 68, 255, 255, 0, 0, 0, 0, 29, 26, 0, 0,
        251, 23, 0, 0, 39, 209, 255, 255, 200, 184, 0, 0, 186, 208, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 156, 38, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 183, 217,
    ] {
        d.feed(b, 13000000);
    }
    let s = d.snapshot(1, 13000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 52, 12800000, 1, 1, 1, 12800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            68.93240879999999,
            178.31111199999998,
            -12.809000000000001,
            -6.75700044631958,
            23.18600082397461,
            46.58500289916992,
            9.63900089263916,
            0.2980000078678131,
            2.069000005722046
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 144, 51, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0,
        0, 16, 229, 108, 12, 183, 88, 201, 50, 229, 35, 172, 0, 0, 0, 0, 0, 0, 105, 10, 0, 0, 148,
        38, 0, 0, 111, 86, 0, 0, 105, 154, 255, 255, 192, 104, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        75, 37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 208, 118,
    ] {
        d.feed(b, 13200000);
    }
    let s = d.snapshot(1, 13200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 53, 13200000, 0, 0, 0, 13200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -44.9656488,
            -122.39224589999999,
            44.067,
            -6.75700044631958,
            23.18600082397461,
            46.58500289916992,
            2.6650002002716064,
            9.87600040435791,
            2.069000005722046
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 88, 52, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 62, 100, 126, 219, 89, 33, 238, 233, 28, 105, 1, 0, 0, 0, 0, 0, 16, 7, 0, 0, 102, 7,
        0, 0, 52, 152, 0, 0, 233, 68, 255, 255, 102, 74, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 111,
        15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 113, 161,
    ] {
        d.feed(b, 13400000);
    }
    let s = d.snapshot(1, 13400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 54, 13400000, 1, 1, 1, 13400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -37.0269863,
            -61.2473794,
            92.444,
            -47.89500045776367,
            38.9640007019043,
            46.4900016784668,
            1.808000087738037,
            1.8940000534057617,
            3.951000213623047
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 32, 53, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 215, 197, 212, 171, 51, 146, 163, 48, 54, 35, 1, 0, 0, 0, 0, 0, 14, 35, 0, 0, 73,
        17, 0, 0, 229, 104, 0, 0, 158, 102, 255, 255, 39, 121, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 29,
        32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 197, 180,
    ] {
        d.feed(b, 13600000);
    }
    let s = d.snapshot(1, 13600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 55, 13600000, 1, 1, 2, 13600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            81.6026163,
            -141.2119081,
            74.55,
            -39.2660026550293,
            26.85300064086914,
            -31.01500129699707,
            8.973999977111816,
            4.425000190734863,
            8.221000671386719
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 232, 53, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 139, 37, 1, 205, 85, 159, 240, 6, 154, 123, 0, 0, 0, 0, 0, 0, 254, 21, 0, 0,
        230, 20, 0, 0, 151, 115, 255, 255, 177, 79, 255, 255, 118, 235, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 163, 21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 176,
        223,
    ] {
        d.feed(b, 13800000);
    }
    let s = d.snapshot(1, 13800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 56, 13800000, 1, 1, 3, 13800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.6432725,
            -85.55628689999999,
            31.642,
            -45.13500213623047,
            -35.945003509521484,
            5.258000373840332,
            5.630000114440918,
            5.350000381469727,
            5.539000034332275
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 232, 53, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 139, 37, 1, 205, 85, 159, 240, 6, 154, 123, 0, 0, 0, 0, 0, 0, 254, 21, 0, 0,
        230, 20, 0, 0, 151, 115, 255, 255, 177, 79, 255, 255, 118, 235, 255, 255, 232, 3, 0, 0, 0,
        0, 0, 0, 163, 21, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 176,
        223,
    ] {
        d.feed(b, 14000000);
    }
    let s = d.snapshot(1, 14000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 56, 13800000, 1, 1, 3, 13800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            11.6432725,
            -85.55628689999999,
            31.642,
            -45.13500213623047,
            -35.945003509521484,
            5.258000373840332,
            5.630000114440918,
            5.350000381469727,
            5.539000034332275
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 120, 55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 112, 78, 188, 28, 126, 53, 2, 8, 241, 66, 0, 0, 0, 0, 0, 0, 91, 33, 0, 0, 17, 20, 0,
        0, 224, 205, 255, 255, 163, 220, 255, 255, 10, 234, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        137, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 38, 104,
    ] {
        d.feed(b, 14200000);
    }
    let s = d.snapshot(1, 14200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 57, 14200000, 1, 1, 2, 14200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            13.4362494,
            48.210289599999996,
            17.137,
            -9.053000450134277,
            -12.832000732421875,
            5.622000217437744,
            8.539000511169434,
            5.13700008392334,
            0.3930000066757202
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 64, 56, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 131,
        0, 16, 170, 39, 70, 25, 142, 91, 251, 217, 17, 1, 0, 0, 0, 0, 0, 0, 68, 37, 0, 0, 199, 16,
        0, 0, 76, 137, 0, 0, 237, 3, 0, 0, 76, 61, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0, 198, 30, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 211, 28,
    ] {
        d.feed(b, 14400000);
    }
    let s = d.snapshot(1, 14400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 58, 14400000, 1, 1, 3, 14400]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -63.783845,
            42.4028074,
            0.273,
            1.0049999952316284,
            35.14800262451172,
            49.84400177001953,
            9.540000915527344,
            4.295000076293945,
            7.878000259399414
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 8, 57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3, 0,
        16, 178, 108, 162, 31, 202, 120, 134, 14, 191, 14, 255, 255, 0, 0, 0, 0, 231, 8, 0, 0, 218,
        34, 0, 0, 60, 39, 0, 0, 32, 152, 255, 255, 43, 249, 255, 255, 232, 3, 0, 0, 0, 0, 0, 0,
        249, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 82, 19,
    ] {
        d.feed(b, 14600000);
    }
    let s = d.snapshot(1, 14600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 59, 14600000, 1, 1, 1, 14600]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            24.369377,
            53.0738354,
            -61.761,
            -26.59200096130371,
            10.044000625610352,
            1.749000072479248,
            2.2790000438690186,
            8.922000885009766,
            1.7850000858306885
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 208, 57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 23, 149, 166, 36, 216, 240, 132, 24, 212, 128, 255, 255, 0, 0, 0, 0, 12, 34, 0, 0,
        31, 26, 0, 0, 101, 133, 255, 255, 90, 29, 0, 0, 28, 30, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0,
        224, 35, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 228, 115,
    ] {
        d.feed(b, 14800000);
    }
    let s = d.snapshot(1, 14800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 60, 14800000, 1, 1, 2, 14800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            41.1365592,
            61.4896919,
            -32.556,
            7.514000415802002,
            -31.387001037597656,
            -7.708000183105469,
            8.7160005569458,
            6.687000274658203,
            9.184000015258789
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 152, 58, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 7, 211, 133, 229, 22, 171, 71, 48, 98, 102, 0, 0, 0, 0, 0, 0, 99, 37, 0, 0,
        170, 7, 0, 0, 127, 121, 0, 0, 205, 108, 255, 255, 69, 203, 255, 255, 232, 3, 0, 0, 0, 0, 0,
        0, 194, 37, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 95, 246,
    ] {
        d.feed(b, 15000000);
    }
    let s = d.snapshot(1, 15000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 61, 15000000, 1, 1, 3, 15000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            81.0003222,
            -44.421452099999996,
            26.21,
            -37.68300247192383,
            31.10300064086914,
            13.499000549316406,
            9.571000099182129,
            1.9620001316070557,
            9.666000366210938
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 96, 59, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 250, 144, 180, 183, 74, 250, 105, 1, 186, 255, 255, 255, 0, 0, 0, 0, 105, 1, 0, 0,
        99, 27, 0, 0, 106, 125, 255, 255, 214, 192, 0, 0, 246, 107, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 221, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 194,
    ] {
        d.feed(b, 15200000);
    }
    let s = d.snapshot(1, 15200000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 62, 15200000, 1, 1, 1, 15200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            2.372257,
            -121.29031739999999,
            -0.07,
            49.36600112915039,
            -33.43000030517578,
            37.89800262451172,
            0.36100003123283386,
            7.011000156402588,
            0.47700002789497375
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 96, 59, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 250, 144, 180, 183, 74, 250, 105, 1, 186, 255, 255, 255, 0, 0, 0, 0, 105, 1, 0, 0,
        99, 27, 0, 0, 106, 125, 255, 255, 214, 192, 0, 0, 246, 107, 255, 255, 232, 3, 0, 0, 0, 0,
        0, 0, 221, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 194,
    ] {
        d.feed(b, 15400000);
    }
    let s = d.snapshot(1, 15400000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 62, 15200000, 1, 1, 1, 15200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            2.372257,
            -121.29031739999999,
            -0.07,
            49.36600112915039,
            -33.43000030517578,
            37.89800262451172,
            0.36100003123283386,
            7.011000156402588,
            0.47700002789497375
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 240, 60, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3,
        131, 0, 16, 102, 148, 118, 167, 105, 26, 167, 243, 116, 37, 255, 255, 0, 0, 0, 0, 150, 34,
        0, 0, 176, 4, 0, 0, 11, 184, 255, 255, 110, 38, 0, 0, 0, 69, 0, 0, 232, 3, 0, 0, 0, 0, 0,
        0, 83, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 73, 30,
    ] {
        d.feed(b, 15600000);
    }
    let s = d.snapshot(1, 15600000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 62, 15200000, 1, 1, 1, 15200]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            2.372257,
            -121.29031739999999,
            -0.07,
            49.36600112915039,
            -33.43000030517578,
            37.89800262451172,
            0.36100003123283386,
            7.011000156402588,
            0.47700002789497375
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 184, 61, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 3,
        0, 16, 65, 195, 95, 203, 222, 183, 78, 249, 195, 170, 0, 0, 0, 0, 0, 0, 19, 38, 0, 0, 166,
        15, 0, 0, 216, 4, 0, 0, 53, 251, 255, 255, 55, 156, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 180,
        10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 97, 70,
    ] {
        d.feed(b, 15800000);
    }
    let s = d.snapshot(1, 15800000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 63, 15800000, 1, 1, 1, 15800]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            -11.2281634,
            -88.29165429999999,
            43.715,
            -1.227000117301941,
            1.2400000095367432,
            -39.99100112915039,
            9.747000694274902,
            4.00600004196167,
            2.7400002479553223
        ]
    );
    for b in [
        181, 98, 1, 7, 92, 0, 128, 62, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 3, 67,
        0, 16, 224, 242, 192, 97, 97, 187, 110, 0, 145, 234, 0, 0, 0, 0, 0, 0, 126, 0, 0, 0, 24,
        35, 0, 0, 67, 48, 0, 0, 33, 192, 255, 255, 45, 166, 0, 0, 232, 3, 0, 0, 0, 0, 0, 0, 105,
        11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 180, 247,
    ] {
        d.feed(b, 16000000);
    }
    let s = d.snapshot(1, 16000000);
    assert_eq!(
        [
            s.source_epoch as u64,
            s.source_sequence,
            s.received_tick_us,
            s.position_valid as u64,
            s.velocity_valid as u64,
            s.rtk_status as u64,
            s.itow_ms as u64
        ],
        [1, 64, 16000000, 1, 1, 2, 16000]
    );
    assert_eq!(
        [
            s.latitude_deg,
            s.longitude_deg,
            s.ellipsoid_height_m,
            s.velocity_east_mps as f64,
            s.velocity_north_mps as f64,
            s.velocity_up_mps as f64,
            s.horizontal_accuracy_m as f64,
            s.vertical_accuracy_m as f64,
            s.speed_accuracy_mps as f64
        ],
        [
            0.7256929,
            164.003504,
            60.049,
            -16.35099983215332,
            12.355000495910645,
            -42.54100036621094,
            0.12600000202655792,
            8.984000205993652,
            2.9210002422332764
        ]
    );
}
