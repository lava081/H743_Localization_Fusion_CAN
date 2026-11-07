//! Host-only PTY adapter for the real Rust Boot core. Never accesses a device.
use h743_boot_contract::*;
use std::{
    cell::Cell,
    env, fs,
    io::{self, Read, Write},
    path::PathBuf,
};

const BASE: u32 = 0x0800_0000;
struct Memory {
    bytes: Vec<u8>,
    erases: [u32; 3],
    programs: [u32; 3],
    failure: String,
    a_crc_cache: Cell<Option<u32>>,
}
fn slot(address: u32) -> usize {
    if (Slot::A.origin()..Slot::B.origin()).contains(&address) {
        1
    } else if (Slot::B.origin()..BASE + 0x20_0000).contains(&address) {
        2
    } else {
        0
    }
}
impl Memory {
    fn range(address: u32, n: usize) -> Result<std::ops::Range<usize>, ()> {
        let begin = address.checked_sub(BASE).ok_or(())? as usize;
        let end = begin.checked_add(n).ok_or(())?;
        if begin < 0x2_0000 || end > 0x20_0000 {
            return Err(());
        }
        Ok(begin..end)
    }
    fn seed_a(&mut self) {
        let start = (Slot::A.origin() - BASE) as usize;
        self.bytes[start..start + 64].fill(0x5a);
        put(&mut self.bytes[start..], 0x2408_0000);
        put(&mut self.bytes[start + 4..], Slot::A.origin() + 9);
        let image_crc = crc32c(&self.bytes[start..start + 64]);
        let at = (Slot::A.manifest() - BASE) as usize;
        for (i, value) in [
            MANIFEST_MAGIC,
            1,
            1,
            Slot::A.origin(),
            64,
            image_crc,
            !64u32,
        ]
        .into_iter()
        .enumerate()
        {
            put(&mut self.bytes[at + i * 4..], value);
        }
        let commit_crc = crc32c(&self.bytes[at..at + 28]);
        put(&mut self.bytes[at + 28..], commit_crc);
        if self.failure == "a-invalid" {
            self.bytes[at] = 0;
        }
    }
    fn a_crc(&self) -> u32 {
        let at = (Slot::A.origin() - BASE) as usize;
        if let Some(value) = self.a_crc_cache.get() {
            return value;
        }
        let value = crc32c(&self.bytes[at..at + Slot::A.bytes() as usize]);
        self.a_crc_cache.set(Some(value));
        value
    }
}
impl Flash for Memory {
    fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
        out.copy_from_slice(&self.bytes[Self::range(address, out.len())?]);
        Ok(())
    }
    fn erase_sector(&mut self, address: u32) -> Result<(), ()> {
        let index = slot(address);
        if index == 0 || address & (SECTOR_BYTES - 1) != 0 || self.failure == "erase" {
            return Err(());
        }
        let range = Self::range(address, SECTOR_BYTES as usize)?;
        self.bytes[range].fill(0xff);
        if index == 1 {
            self.a_crc_cache.set(None);
        }
        self.erases[index] += 1;
        Ok(())
    }
    fn program_word(&mut self, address: u32, word: &[u8; 32]) -> Result<(), ()> {
        let index = slot(address);
        if index == 0 || address & 31 != 0 || self.failure == "program" {
            return Err(());
        }
        let range = Self::range(address, 32)?;
        if self.bytes[range.clone()].iter().any(|v| *v != 0xff) {
            return Err(());
        }
        self.bytes[range].copy_from_slice(word);
        if index == 1 {
            self.a_crc_cache.set(None);
        }
        self.programs[index] += 1;
        Ok(())
    }
}
struct Report {
    path: PathBuf,
    before: u32,
    commands: [u32; 7],
    crc_rejects: u32,
    executed_slot: u8,
    last_run_slot: u8,
}
impl Report {
    fn save(&self, core: &mut Core, memory: &mut Memory) -> io::Result<()> {
        // INFO is the public diagnostic view; never expose a private core field.
        let info = core.handle(memory, &Packet::new(INFO));
        let selected = core.selected().map_or(0, |s| s as u8);
        let run = if get(&info.payload[32..]) & 4 != 0 {
            self.last_run_slot
        } else {
            0
        };
        let a_valid = image_valid(memory, Slot::A);
        let b_valid = image_valid(memory, Slot::B);
        let json = format!(
            concat!(
                "{{\"a_before\":{},\"a_after\":{},\"a_valid\":{},\"b_valid\":{},",
                "\"erase_a\":{},\"erase_b\":{},\"program_a\":{},\"program_b\":{},",
                "\"begin\":{},\"data\":{},\"commit\":{},\"run_slot\":{},\"faulted\":{},\"crc_rejects\":{},",
                "\"abort\":{},\"next_sequence\":{},\"receiving\":{},\"selected\":{},\"offset\":{},\"executed_slot\":{}}}\n"
            ),
            self.before,
            memory.a_crc(),
            a_valid,
            b_valid,
            memory.erases[1],
            memory.erases[2],
            memory.programs[1],
            memory.programs[2],
            self.commands[BEGIN as usize],
            self.commands[DATA as usize],
            self.commands[COMMIT as usize],
            run,
            core.faulted(),
            self.crc_rejects,
            self.commands[ABORT as usize],
            core.next_sequence,
            core.receiving(),
            selected,
            core.offset(),
            self.executed_slot
        );
        let temporary = self.path.with_extension("tmp");
        fs::write(&temporary, json)?;
        fs::rename(temporary, &self.path)
    }
}
fn main() -> io::Result<()> {
    let mut args = env::args_os().skip(1);
    let path = PathBuf::from(args.next().expect("report path required"));
    let failure = args
        .next()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    assert!(args.next().is_none());
    let mut memory = Memory {
        bytes: vec![0xff; 0x20_0000],
        erases: [0; 3],
        programs: [0; 3],
        failure: failure.clone(),
        a_crc_cache: Cell::new(None),
    };
    memory.seed_a();
    let mut report = Report {
        path,
        before: memory.a_crc(),
        commands: [0; 7],
        crc_rejects: 0,
        executed_slot: 0,
        last_run_slot: 0,
    };
    let mut core = Core::new(0x6b12_3456);
    let mut parser = Parser::new();
    let mut failed_once = false;
    report.save(&mut core, &mut memory)?;
    let mut input = [0; 64];
    let mut stdin = io::stdin().lock();
    let mut stdout = io::stdout().lock();
    loop {
        let n = match stdin.read(&mut input) {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            result => result?,
        };
        if n == 0 {
            return Ok(());
        }
        for byte in &input[..n] {
            let request = match parser.feed(*byte) {
                Parse::None => continue,
                Parse::BadCrc => {
                    report.crc_rejects += 1;
                    report.save(&mut core, &mut memory)?;
                    let mut bytes = [0; MAX_FRAME];
                    let size = core.retry().encode(&mut bytes).unwrap();
                    stdout.write_all(&bytes[..size])?;
                    stdout.flush()?;
                    continue;
                }
                Parse::Packet(p) => p,
            };
            if let Some(count) = report.commands.get_mut(request.opcode as usize) {
                *count += 1;
            }
            if failure == "silent-info" && request.opcode == INFO {
                report.save(&mut core, &mut memory)?;
                continue;
            }
            if failure == "readback" && request.opcode == COMMIT {
                let at = (Slot::from_byte(request.slot).unwrap().origin() - BASE) as usize;
                memory.bytes[at + 16] ^= 1;
                if request.slot == 1 {
                    memory.a_crc_cache.set(None);
                }
            }
            let response = core.handle(&mut memory, &request);
            if request.opcode == RUN && response.status == 0 {
                report.last_run_slot = request.slot;
            }
            report.save(&mut core, &mut memory)?;
            if matches!(failure.as_str(), "boot-fail" | "a-invalid") && request.opcode == INFO {
                let mut event = Packet::new(START_FAILED);
                event.slot = 1;
                event.status = Status::Image as u8;
                let mut bytes = [0; MAX_FRAME];
                let size = event.encode(&mut bytes).unwrap();
                stdout.write_all(&bytes[..size])?;
            }
            if failure == "timeout" && request.opcode == DATA {
                continue;
            }
            let drop_kind = match failure.as_str() {
                "drop-once" => DATA,
                "begin-drop-once" => BEGIN,
                "commit-drop-once" => COMMIT,
                "abort-drop-once" => ABORT,
                _ => 0,
            };
            if !failed_once && drop_kind != 0 && request.opcode == drop_kind {
                failed_once = true;
                continue;
            }
            let mut bytes = [0; MAX_FRAME];
            let size = response.encode(&mut bytes).unwrap();
            if request.opcode == DATA
                && (failure == "crc" || (failure == "crc-once" && !failed_once))
            {
                failed_once = true;
                bytes[size - 1] ^= 1;
            }
            stdout.write_all(&bytes[..size])?;
            stdout.flush()?;
            let tc = !(failure == "run-tc-fail" && request.opcode == RUN);
            if let Some(executed) = core.run_after_tc(&request, &response, tc) {
                report.executed_slot = executed as u8;
                report.save(&mut core, &mut memory)?;
            }
            if failure == "duplicate" && request.opcode == DATA {
                stdout.write_all(&bytes[..size])?;
                stdout.flush()?;
            }
        }
    }
}
