#!/usr/bin/env python3
"""Compile actual main-owned DMA snapshot/copy adapters with host MMIO mocks."""
import pathlib,sys,re
src=pathlib.Path(sys.argv[1]).read_text();out=pathlib.Path(sys.argv[2]);out.parent.mkdir(parents=True,exist_ok=True)
def extract(name):
 m=re.search(r'^static (?:uint32_t|uint16_t|int) '+name+r'\(',src,re.M);assert m,name
 a=src.index('{',m.start());depth=1;b=a+1
 while depth:
  depth+=(src[b]=='{')-(src[b]=='}');b+=1
 return src[m.start():b]+'\n'
out.write_text('\n'.join(extract(n) for n in ['UART_Produced','UART_CopyChunk','Probe_Produced','Probe_Read']))
