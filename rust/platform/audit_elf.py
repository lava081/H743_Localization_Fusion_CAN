#!/usr/bin/env python3
"""Read-only audits of actual linked ARM images; never contacts a device."""
import argparse
import hashlib
import json
import pathlib
import re
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--toolbin", type=pathlib.Path, required=True)
parser.add_argument("--images", type=pathlib.Path, required=True)
parser.add_argument("--output", type=pathlib.Path, required=True)
parser.add_argument("--image", action="append", choices=("boot", "app-a", "app-b"),
                    help="audit only selected images; default: boot, app-a and app-b")
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=True)
slots = {"boot": (0x08000000, 128 * 1024), "app-a": (0x08020000, 1664 * 1024 - 32), "app-b": (0x081C0000, 256 * 1024 - 32)}
reports = {}
for name in dict.fromkeys(args.image or slots):
    origin, capacity = slots[name]
    elf = args.images / f"h743-{name}"
    sections = subprocess.check_output([str(args.toolbin / "arm-none-eabi-objdump"), "-h", str(elf)], text=True)
    parsed = {m[1]: tuple(int(m[i], 16) for i in (2, 3, 4)) for m in re.finditer(r"^\s*\d+\s+(\S+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)", sections, re.M)}
    assert parsed[".vector_table"][1] == origin
    flash_end = origin
    for section in (".vector_table", ".text", ".rodata", ".data"):
        size, vma, lma = parsed[section]
        if size:
            assert origin <= lma and lma + size <= origin + capacity, (name, section)
            flash_end = max(flash_end, lma + size)
    nm = subprocess.check_output([str(args.toolbin / "arm-none-eabi-nm"), "-n", str(elf)], text=True)
    symbols = {parts[2]: int(parts[0],16) for line in nm.splitlines() if len(parts:=line.split())==3 and re.fullmatch(r"[0-9a-fA-F]+",parts[0])}
    expected_bounds={"__sbss":parsed[".bss"][1],"__ebss":parsed[".bss"][1]+parsed[".bss"][0],"__sdata":parsed[".data"][1],"__edata":parsed[".data"][1]+parsed[".data"][0],"__suninit":parsed[".uninit"][1],"__euninit":parsed[".uninit"][1]+parsed[".uninit"][0],"__sheap":parsed[".uninit"][1]+parsed[".uninit"][0],"_stack_end":parsed[".uninit"][1]+parsed[".uninit"][0],"_stack_start":0x24080000}
    for symbol,address in expected_bounds.items():
        assert symbols[symbol]==address,(name,symbol,hex(symbols[symbol]),hex(address))
        assert 0x24000000<=address<=0x24080000,(name,symbol,"startup boundary outside AXI SRAM")
    assert symbols["__edata"]<=symbols["__sbss"]<=symbols["__ebss"]<=symbols["__suninit"]<=symbols["__euninit"]<symbols["_stack_start"]
    dma_size, dma_vma, _ = parsed[".dma"]
    assert dma_vma == 0x30000000 and dma_size <= 128 * 1024 and dma_size % 32 == 0
    assert symbols["__sdma"]==dma_vma and symbols["__edma"]==dma_vma+dma_size
    assert 0x30000000<=symbols["__sdma"]<=symbols["__edma"]<=0x30020000
    expected_bounds.update(__sdma=symbols["__sdma"],__edma=symbols["__edma"])
    ram_disasm = subprocess.check_output([str(args.toolbin / "arm-none-eabi-objdump"), "-d", "-j", ".data", str(elf)], text=True)
    # RAM flash operations must not call any helper back in a busy Flash bank.
    calls = [int(m[1], 16) for m in re.finditer(r"\bblx?(?:\.[nw])?\s+([0-9a-f]+)", ram_disasm)]
    assert all(0x24000000 <= address < 0x24080000 for address in calls), calls
    if name == "boot":
        assert parsed[".data"][0] > 0 and "flash_operation" in subprocess.check_output([str(args.toolbin / "arm-none-eabi-nm"), "-C", str(elf)], text=True)
    (args.output / f"{name}-sections.txt").write_text(sections)
    (args.output / f"{name}-ram-disassembly.txt").write_text(ram_disasm)
    reports[name] = {"elf_sha256": hashlib.sha256(elf.read_bytes()).hexdigest(), "flash_image_bytes": flash_end - origin, "slot_link_capacity": capacity, "initialized_ram_bytes": parsed[".data"][0], "bss_bytes": parsed[".bss"][0], "dma_bytes": dma_size, "ram_flash_external_calls": calls, "startup_symbols":{k:hex(v) for k,v in expected_bounds.items()}}
result = {"schema": "h743-rust-elf-platform-audit-v1", "toolchain": "1.94.0", "hal": "embassy-stm32=0.6.0", "target_cpu": "cortex-m7", "hardware_access": False, "images": reports}
(args.output / "elf-audit.json").write_text(json.dumps(result, indent=2) + "\n")
print(json.dumps(result, indent=2))
