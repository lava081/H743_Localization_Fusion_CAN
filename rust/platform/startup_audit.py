#!/usr/bin/env python3
"""Emulate actual ELF Reset on a bounded H743 memory map, stopping before main.

Requires pyelftools and Unicorn (build-time audit only). No probe/serial/device API.
A valid reset must zero exactly AXI BSS, copy DATA, enable FPU, reach main and leave
D2 NOLOAD bytes untouched for the runtime's explicit DMA initialization.
"""
import argparse,hashlib,json,struct
from pathlib import Path
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UcError,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS,UC_HOOK_CODE,UC_HOOK_MEM_INVALID
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_XPSR,UC_ARM_REG_PC
p=argparse.ArgumentParser();p.add_argument('--images',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--image',action='append',choices=('boot','app-a','app-b'));p.add_argument('--expect-failure',action='store_true');args=p.parse_args();records={}
for name in dict.fromkeys(args.image or ['boot','app-a','app-b']):
 path=args.images/f'h743-{name}';
 if not path.exists():path=path.with_suffix('.elf')
 with path.open('rb')as file:
  elf=ELFFile(file);symbols={s.name:s.entry.st_value for s in elf.get_section_by_name('.symtab').iter_symbols()};sections={s.name:(s["sh_addr"],s["sh_size"],s.data()if s["sh_type"]!='SHT_NOBITS'else b'')for s in elf.iter_sections()}
  vectors=sections['.vector_table'][2];sp,reset=struct.unpack_from('<II',vectors);machine=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
  for address,size in [(0x08000000,0x200000),(0x24000000,0x80000),(0x30000000,0x20000),(0xe000e000,0x1000)]:machine.mem_map(address,size)
  machine.mem_write(0x24000000,b'\xa5'*0x80000);machine.mem_write(0x30000000,b'\xa5'*0x20000)
  for segment in elf.iter_segments():
   if segment["p_type"]=='PT_LOAD'and segment["p_filesz"]:machine.mem_write(segment["p_paddr"],segment.data())
  machine.reg_write(UC_ARM_REG_SP,sp);machine.reg_write(UC_ARM_REG_XPSR,1<<24);state={'reached_main':False,'invalid_access':None,'instructions':0}
  def code(uc,address,size,_):
   state['instructions']+=1
   if address==symbols['main']&~1:state['reached_main']=True;uc.emu_stop()
  def invalid(uc,access,address,size,value,_):state['invalid_access']={'access':access,'address':hex(address),'size':size,'pc':hex(uc.reg_read(UC_ARM_REG_PC))};return False
  machine.hook_add(UC_HOOK_CODE,code);machine.hook_add(UC_HOOK_MEM_INVALID,invalid)
  try:machine.emu_start(reset,0,count=2_000_000)
  except UcError as error:state['emulator_error']=str(error)
  state['cpacr']=hex(struct.unpack('<I',machine.mem_read(0xe000ed88,4))[0]);state['elf_sha256']=hashlib.sha256(path.read_bytes()).hexdigest();state['startup_symbols']={k:hex(symbols[k])for k in ['__sbss','__ebss','__sdata','__edata']}
  good=state['reached_main']and state['invalid_access']is None
  if good:
   bss_start,bss_size,_=sections['.bss'];data_start,data_size,data=sections['.data'];state['bss_zero_exact']=machine.mem_read(bss_start,bss_size)==b'\0'*bss_size;state['data_copied']=machine.mem_read(data_start,data_size)==data;state['d2_noload_untouched']=machine.mem_read(0x30000000,0x20000)==b'\xa5'*0x20000;good=all(state[x]for x in ['bss_zero_exact','data_copied','d2_noload_untouched'])and state['cpacr']=='0xf00000'
  state['passed']=good;records[name]=state
args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps({'schema':'h743-actual-elf-reset-emulation-v1','hardware_access':False,'expected_failure':args.expect_failure,'images':records},indent=2)+'\n');print(json.dumps(records,indent=2));assert all(v['passed']!=args.expect_failure for v in records.values())
