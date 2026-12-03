//! One ST-Link session for the reviewed initial H743 factory installation.
//!
//! Only the Python factory publisher may authorize this helper. No default
//! invocation, help, or description command enumerates probes or opens USB.
#![forbid(unsafe_code)]

use anyhow::{Context, Result, bail, ensure};
use probe_rs::{
    CoreStatus, MemoryInterface, Permissions, RegisterId, Session,
    config::{MemoryRegion, Registry, Target},
    flashing::{DownloadOptions, FlashProgress, erase},
    probe::{ProbeFactory, WireProtocol, stlink::StLinkFactory},
};
use serde_json::{Map, Value, json};
use sha2::{Digest, Sha256};
use std::{
    io::{self, BufRead, Read, Write},
    mem::ManuallyDrop,
    sync::{Arc, atomic::AtomicBool},
    thread,
    time::{Duration, Instant},
};

const CHIP: &str = "STM32H743ZITx";
const ALGORITHM: &str = "stm32h7x_2048";
const ALGORITHM_SHA256: &str = "201e81782125ed58f6058147dbd04d12d1c955758a9edd1e45b28abee03647bc";
const BASE: u64 = 0x0800_0000;
const FLASH_BYTES: usize = 0x20_0000;
const BOOT_BYTES: usize = 0x2_0000;
const FREEZE: u64 = 0x5c00_1054;
const IWDG_STOP: u32 = 1 << 18;
const MAX_LINE: u64 = 5 * 1024 * 1024;
const OPTIONS: [u64; 8] = [
    0x5200_2018,
    0x5200_201c,
    0x5200_2028,
    0x5200_2030,
    0x5200_2038,
    0x5200_2128,
    0x5200_2130,
    0x5200_2138,
];
const DIAGNOSTIC_MMIO: [(&str, u64); 25] = [
    ("ICSR", 0xe000_ed04),
    ("VTOR", 0xe000_ed08),
    ("CCR", 0xe000_ed14),
    ("SHCSR", 0xe000_ed24),
    ("CFSR", 0xe000_ed28),
    ("HFSR", 0xe000_ed2c),
    ("DFSR", 0xe000_ed30),
    ("MMFAR", 0xe000_ed34),
    ("BFAR", 0xe000_ed38),
    ("AFSR", 0xe000_ed3c),
    ("CPACR", 0xe000_ed88),
    ("MPU_CTRL", 0xe000_ed94),
    ("FPCCR", 0xe000_ef34),
    ("FPCAR", 0xe000_ef38),
    ("DTCMCR", 0xe000_ef94),
    ("ABFSR", 0xe000_efa8),
    ("OPTSR", 0x5200_201c),
    ("IWDG_PR", 0x5800_4804),
    ("IWDG_RLR", 0x5800_4808),
    ("IWDG_SR", 0x5800_480c),
    ("DBGMCU_APB4FZ1", FREEZE),
    ("RCC_RSR", 0x5802_44d0),
    ("FLASH_SR1", 0x5200_2010),
    ("FLASH_SR2", 0x5200_2110),
    ("DHCSR", 0xe000_edf0),
];

fn reviewed_target() -> Result<Target> {
    let mut target = Registry::from_builtin_families().get_target_by_name(CHIP)?;
    ensure!(
        [CHIP, "STM32H743ZI"].contains(&target.name.as_str()),
        "unexpected built-in target: {}",
        target.name
    );
    ensure!(target.cores.len() == 1, "one Cortex-M7 core required");
    // Built-in descriptions also contain alias regions for external Flash
    // algorithms. Exclude them explicitly so they cannot enter the closure.
    target
        .memory_map
        .retain(|r| !matches!(r, MemoryRegion::Nvm(nvm) if nvm.is_alias));
    target.flash_algorithms.retain(|a| a.name == ALGORITHM);
    ensure!(
        target.flash_algorithms.len() == 1,
        "one user Flash algorithm required"
    );
    let algo = &target.flash_algorithms[0];
    ensure!(
        hex::encode(Sha256::digest(&algo.instructions)) == ALGORITHM_SHA256,
        "built-in H743 algorithm bytes differ from reviewed probe-rs 0.31.0"
    );
    ensure!(
        algo.load_address == Some(0x2400_0020)
            && algo.data_load_address.is_none()
            && algo.pc_init == Some(0x7)
            && algo.pc_uninit == Some(0x65)
            && algo.pc_program_page == 0x263
            && algo.data_section_offset == 0x3dc,
        "reviewed H743 RAM algorithm entry layout differs"
    );
    let properties = &algo.flash_properties;
    ensure!(
        properties.address_range == (BASE..BASE + FLASH_BYTES as u64),
        "algorithm Flash range differs"
    );
    ensure!(
        properties.page_size == 1024 && properties.erased_byte_value == 255,
        "Flash page differs"
    );
    ensure!(
        algo.pc_erase_sector == 0x157,
        "Boot sector erase entry differs"
    );
    ensure!(
        properties.sectors.len() == 1
            && properties.sectors[0].size == 0x20000
            && properties.sectors[0].address == 0,
        "Flash sector geometry differs"
    );
    let regions: Vec<_> = target
        .memory_map
        .iter()
        .filter_map(MemoryRegion::as_nvm_region)
        .collect();
    ensure!(
        regions.len() == 2
            && regions[0].range == (BASE..BASE + 0x10_0000)
            && regions[1].range == (BASE + 0x10_0000..BASE + FLASH_BYTES as u64),
        "two-bank user Flash map differs"
    );
    Ok(target)
}

fn describe(target: &Target) -> Value {
    let algo = &target.flash_algorithms[0];
    json!({
        "schema": "h743-probe-rs-backend-v1",
        "probe_rs_version": "0.31.0",
        "chip": CHIP,
        "target_name": target.name,
        "flash_regions": target.memory_map.iter().filter_map(MemoryRegion::as_nvm_region)
            .map(|r| json!({"start":r.range.start,"length":r.range.end-r.range.start,"sector_size":0x20000})).collect::<Vec<_>>(),
        "algorithm_name": algo.name,
        "algorithm_sha256": hex::encode(Sha256::digest(&algo.instructions)),
        "algorithm_descriptor_sha256": hex::encode(Sha256::digest(serde_json::to_vec(algo).expect("algorithm serialization"))),
        "erase_all_supported": false,
        "erase_policy": "boot_sector_only",
        "erase_sector_count_per_operation": 1,
        "program_scope": {"base": BASE, "bytes": BOOT_BYTES},
        "protocol": "SWD",
        "requested_speed_khz": 500,
        "reset": "SYSRESETREQ",
        "flash_primask": 0,
        "resume_on_disconnect": false,
        "attach_may_halt_briefly": true
    })
}

fn number(request: &Value, name: &str) -> Result<u64> {
    request[name]
        .as_u64()
        .with_context(|| format!("unsigned {name} required"))
}

struct Backend {
    // Session::drop disables STM32H7 debug components. Deliberately retain the
    // connection until process exit so USB closure cannot resume/reset the CPU
    // or remove a verified failure halt/freeze state. Kernel exit releases USB.
    session: ManuallyDrop<Session>,
    probe_uid: String,
    probe_speed_khz: u32,
    erase_attempted: bool,
    erased: bool,
    program_attempted: bool,
    programmed: bool,
    reset_complete: bool,
    phase: &'static str,
}

impl Backend {
    fn open(probe_uid: String, target: Target) -> Result<Self> {
        ensure!(!probe_uid.is_empty(), "explicit ST-Link serial required");
        let probes: Vec<_> = StLinkFactory
            .list_probes()
            .into_iter()
            .filter(|p| {
                p.is_probe_type::<StLinkFactory>() && p.serial_number.as_deref() == Some(&probe_uid)
            })
            .collect();
        ensure!(probes.len() == 1, "exactly one matching ST-Link required");
        let mut probe = probes[0].open()?;
        probe.select_protocol(WireProtocol::Swd)?;
        let actual_speed = probe.set_speed(500)?;
        ensure!(
            (1..=500).contains(&actual_speed),
            "SWD speed must not exceed 500kHz"
        );
        eprintln!("ST-Link SWD effective speed: {actual_speed}kHz (requested maximum 500kHz)");
        // Normal attach only, with no permission for automatic protection
        // removal. The explicit erase op uses the audited user-Flash algorithm.
        let session = ManuallyDrop::new(probe.attach(target, Permissions::default())?);
        ensure!(
            !session.has_sequence_erase_all(),
            "unexpected target mass-erase sequence"
        );
        Ok(Self {
            session,
            probe_uid,
            probe_speed_khz: actual_speed,
            erase_attempted: false,
            erased: false,
            program_attempted: false,
            programmed: false,
            reset_complete: false,
            phase: "attached",
        })
    }

    fn read32(&mut self, address: u64) -> Result<u32> {
        Ok(self.session.core(0)?.read_word_32(address)?)
    }

    fn freeze(&mut self, enabled: bool) -> Result<u32> {
        let mut core = self.session.core(0)?;
        let before = core.read_word_32(FREEZE)?;
        let after = if enabled {
            before | IWDG_STOP
        } else {
            before & !IWDG_STOP
        };
        if after != before {
            core.write_word_32(FREEZE, after)?;
        }
        ensure!(
            core.read_word_32(FREEZE)? == after,
            "watchdog freeze bit-only RMW readback differs"
        );
        Ok(after)
    }

    fn diagnostics(&mut self) -> Value {
        let mut row = json!({"phase": self.phase, "registers":{},"mmio":{},"read_errors":{},
            "erase_attempted":self.erase_attempted,"erase_complete":self.erased,
            "program_attempted":self.program_attempted,"program_complete":self.programmed,
            "notes":"Raw evidence; sticky fault/reset flags alone do not establish fault cause."});
        match self.session.core(0) {
            Ok(mut core) => {
                // Core::status clears DFSR for a halted core. Preserve raw fault
                // evidence by reading DHCSR directly before all status handling.
                let halted = match core.read_word_32(0xe000_edf0) {
                    Ok(dhcsr) => {
                        row["dhcsr"] = json!(dhcsr);
                        row["state"] = json!(if dhcsr & (1 << 17) != 0 {
                            "HALTED"
                        } else if dhcsr & (1 << 19) != 0 {
                            "LOCKED_UP"
                        } else if dhcsr & (1 << 18) != 0 {
                            "SLEEPING"
                        } else {
                            "RUNNING"
                        });
                        dhcsr & (1 << 17) != 0
                    }
                    Err(e) => {
                        row["read_errors"]["state"] = json!(e.to_string());
                        false
                    }
                };
                if halted {
                    for (name, id) in [
                        ("pc", 15),
                        ("lr", 14),
                        ("sp", 13),
                        ("msp", 17),
                        ("psp", 18),
                        ("xpsr", 16),
                        ("extra", 20),
                    ] {
                        match core.read_core_reg::<u32>(RegisterId(id)) {
                            Ok(v) => {
                                row["registers"][name] = json!(v);
                            }
                            Err(e) => {
                                row["read_errors"][name] = json!(e.to_string());
                            }
                        }
                    }
                }
                for (name, address) in DIAGNOSTIC_MMIO {
                    match core.read_word_32(address) {
                        Ok(v) => {
                            row["mmio"][name] = json!(v);
                        }
                        Err(e) => {
                            row["read_errors"][name] = json!(e.to_string());
                        }
                    }
                }
            }
            Err(e) => {
                row["read_errors"]["core"] = json!(e.to_string());
            }
        }
        row
    }

    fn prepare_flash(&mut self) -> Result<()> {
        self.phase = "prepare.freeze";
        self.freeze(true)?;
        self.phase = "prepare.halt";
        self.session.core(0)?.halt(Duration::from_secs(2))?;
        self.phase = "prepare.sysresetreq";
        self.session
            .core(0)?
            .reset_and_halt(Duration::from_secs(2))?;
        self.freeze(true)?;
        self.phase = "prepare.validate";
        let mut core = self.session.core(0)?;
        ensure!(core.core_halted()?, "HALTED reset baseline required");
        let extra: u32 = core.read_core_reg(RegisterId(20))?;
        let xpsr: u32 = core.read_core_reg(RegisterId(16))?;
        ensure!(
            extra == 0 && xpsr & 0x0100_01ff == 0x0100_0000,
            "privileged Thread/MSP PRIMASK0 reset baseline required"
        );
        ensure!(
            core.read_word_32(0xe000_e010)? & 1 == 0,
            "SysTick must be disabled after reset"
        );
        for index in 0..8 {
            ensure!(
                core.read_word_32(0xe000_e100 + index * 4)? == 0,
                "NVIC interrupts enabled after reset"
            );
        }
        ensure!(
            core.read_word_32(0xe000_ed14)? & ((1 << 16) | (1 << 17)) == 0
                && core.read_word_32(0xe000_ed94)? & 1 == 0
                && core.read_word_32(0xe000_ef34)? & 1 == 0
                && core.read_word_32(0xe000_ef94)? & 1 != 0,
            "reset cache/MPU/FPU-lazy/DTCM baseline differs"
        );
        ensure!(
            [0, BASE as u32].contains(&core.read_word_32(0xe000_ed08)?)
                && core.read_word_32(0x5200_201c)? & (1 << 4) != 0,
            "reset vector/software-watchdog baseline differs"
        );
        Ok(())
    }

    fn dispatch(&mut self, r: &Value) -> Result<Value> {
        let op = r["op"].as_str().context("op required")?;
        match op {
            "describe" => Ok(describe(self.session.target())),
            "identity" => {
                let mut uid = [0; 12];
                self.session.core(0)?.read_8(0x1ff1_e800, &mut uid)?;
                let size = self.session.core(0)?.read_word_16(0x1ff1_e880)?;
                let device = self.read32(0x5c00_1000)?;
                let option = self.read32(0x5200_201c)?;
                Ok(
                    json!({"probe_uid":self.probe_uid,"probe_speed_khz":self.probe_speed_khz,"mcu_uid":hex::encode(uid),
                    "device_id":format!("0x{device:x}"),"flash_size_kib":size,
                    "rdp":format!("0x{:x}",(option>>8)&255),"swap_bank":option & (1<<31)!=0}),
                )
            }
            "options" | "boot_options" => {
                let mut values = Map::new();
                let addresses: &[u64] = if op == "options" {
                    &OPTIONS
                } else {
                    &[0x5200_2040]
                };
                for &address in addresses {
                    values.insert(
                        format!("0x{address:x}"),
                        json!(format!("0x{:x}", self.read32(address)?)),
                    );
                }
                Ok(Value::Object(values))
            }
            "read32" => {
                let address = number(r, "address")?;
                ensure!(
                    DIAGNOSTIC_MMIO.iter().any(|(_, a)| *a == address)
                        || OPTIONS.contains(&address)
                        || [0x5200_2040, 0x5c00_1000].contains(&address),
                    "read32 outside status whitelist"
                );
                Ok(json!(self.read32(address)?))
            }
            "freeze" => Ok(json!(
                self.freeze(r["enabled"].as_bool().context("enabled boolean required")?)?
            )),
            "running" => Ok(json!(matches!(
                self.session.core(0)?.status()?,
                CoreStatus::Running | CoreStatus::Sleeping
            ))),
            "halt" => {
                self.session.core(0)?.halt(Duration::from_secs(2))?;
                ensure!(self.session.core(0)?.core_halted()?, "HALTED not confirmed");
                Ok(Value::Null)
            }
            "erase" => {
                ensure!(
                    !self.erase_attempted,
                    "erase was already attempted; no retry permitted"
                );
                self.erase_attempted = true;
                self.prepare_flash()?;
                self.phase = "erase.boot_sector";
                // The range API chooses only sectors wholly inside this range.
                // The restricted target contains exactly one internal algorithm,
                // whose first and only selected sector is Boot [BASE,BASE+128KiB).
                erase(
                    &mut self.session,
                    &mut FlashProgress::empty(),
                    BASE,
                    BASE + BOOT_BYTES as u64,
                    false,
                )?;
                self.erased = true;
                self.phase = "erase.complete";
                Ok(json!({"erase_sector_calls":1,"erase_chip_calls":0}))
            }
            "program" => {
                ensure!(
                    self.erased && !self.program_attempted,
                    "one program after completed erase required"
                );
                let encoded = r["hex"]
                    .as_str()
                    .context("padded Boot sector hex required")?;
                ensure!(
                    encoded.len() == BOOT_BYTES * 2,
                    "exactly 128KiB Boot sector required"
                );
                let data = hex::decode(encoded).context("invalid Boot sector hex")?;
                self.program_attempted = true;
                self.phase = "program.boot_sector";
                let mut loader = self.session.target().flash_loader();
                loader.add_data(BASE, &data)?;
                let mut options = DownloadOptions::default();
                options.skip_erase = true;
                options.do_chip_erase = false;
                options.keep_unwritten_bytes = false;
                options.preverify = false;
                options.verify = false; // The publisher verifies all 128KiB after reset.
                options.disable_double_buffering = true;
                options.preferred_algos = vec![ALGORITHM.into()];
                loader.commit(&mut self.session, options)?;
                self.programmed = true;
                self.phase = "program.complete";
                Ok(Value::Null)
            }
            "reset_run" => {
                ensure!(
                    self.programmed && !self.reset_complete,
                    "one reset after completed program required"
                );
                self.phase = "postprogram.sysresetreq";
                self.session.core(0)?.reset()?;
                let end = Instant::now() + Duration::from_secs(5);
                while !matches!(
                    self.session.core(0)?.status()?,
                    CoreStatus::Running | CoreStatus::Sleeping
                ) {
                    ensure!(
                        Instant::now() < end,
                        "RUNNING not observed after SYSRESETREQ"
                    );
                    thread::sleep(Duration::from_millis(10));
                }
                self.reset_complete = true;
                self.phase = "postreset.running";
                Ok(Value::Null)
            }
            "read_flash" => {
                ensure!(
                    self.reset_complete,
                    "Flash readback only after completed program/reset"
                );
                let offset = number(r, "offset")?;
                let length = number(r, "bytes")?;
                ensure!(
                    (1..=4096).contains(&length)
                        && offset
                            .checked_add(length)
                            .is_some_and(|end| end <= BOOT_BYTES as u64),
                    "bounded Boot sector read required"
                );
                let mut data = vec![0; length as usize];
                self.session.core(0)?.read_8(BASE + offset, &mut data)?;
                Ok(json!({"hex":hex::encode(data)}))
            }
            "diagnostics" => Ok(self.diagnostics()),
            "close" => Ok(Value::Null),
            _ => bail!("unsupported factory operation"),
        }
    }
}

fn serve(mut backend: Backend) -> Result<()> {
    // Python records cancellation and only stops at a completed safe boundary.
    // Never interrupt an erase/program inside the library with SIGINT/SIGTERM.
    let ignored = Arc::new(AtomicBool::new(false));
    signal_hook::flag::register(signal_hook::consts::SIGINT, Arc::clone(&ignored))?;
    signal_hook::flag::register(signal_hook::consts::SIGTERM, ignored)?;
    let mut input = io::stdin().lock();
    let mut output = io::stdout().lock();
    loop {
        let mut line = Vec::new();
        let count = input
            .by_ref()
            .take(MAX_LINE + 1)
            .read_until(b'\n', &mut line)?;
        if count == 0 {
            return Ok(());
        }
        ensure!(
            count as u64 <= MAX_LINE && line.last() == Some(&b'\n'),
            "oversized or unterminated request"
        );
        let request: Value = serde_json::from_slice(&line).context("invalid request JSON")?;
        ensure!(request["id"].is_u64(), "unsigned request id required");
        let reply = match backend.dispatch(&request) {
            Ok(result) => json!({"id":request["id"],"ok":true,"result":result}),
            Err(e) => {
                json!({"id":request["id"],"ok":false,"error":format!("{e:#}"),"diagnostics":backend.diagnostics()})
            }
        };
        serde_json::to_writer(&mut output, &reply)?;
        output.write_all(b"\n")?;
        output.flush()?;
        if request["op"] == "close" {
            return Ok(());
        }
    }
}

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.as_slice() {
        [] => {
            println!(
                "h743-probe-rs --describe | --probe <exact-ST-Link-serial>\nUse h743_flash_factory.py for reviewed factory installation."
            );
            Ok(())
        }
        [flag] if flag == "--help" || flag == "-h" => {
            println!(
                "h743-probe-rs --describe | --probe <exact-ST-Link-serial>\n--describe is offline; --probe serves JSON only for the reviewed publisher."
            );
            Ok(())
        }
        [flag] if flag == "--describe" => {
            println!("{}", describe(&reviewed_target()?));
            Ok(())
        }
        [flag, serial] if flag == "--probe" => {
            serve(Backend::open(serial.clone(), reviewed_target()?)?)
        }
        _ => bail!("use --describe, --help, or --probe <exact-ST-Link-serial>"),
    }
}
