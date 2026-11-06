#!/usr/bin/env python3
"""Compile the target's exact UART mux macro and B Enable/clock functions."""
import argparse
import hashlib
import json
from pathlib import Path
import re


def function(source, name):
    clean = re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: ' ' * len(m.group()), source, flags=re.S)
    match = re.search(r'(?m)^(?:static\s+)?(?:uint32_t|int)\s+' + re.escape(name) + r'\s*\([^;]*?\)\s*\{', clean)
    assert match, name
    start = match.start()
    pos = clean.index('{', start)
    depth, end = 1, pos + 1
    while depth:
        depth += (clean[end] == '{') - (clean[end] == '}')
        end += 1
    return source[start:end] + '\n'


p = argparse.ArgumentParser()
for name in ('main', 'uart', 'uart_ex', 'rcc_ex', 'output'):
    p.add_argument('--' + name.replace('_', '-'), type=Path, required=True)
a = p.parse_args()
a.output.mkdir(parents=True, exist_ok=True)
main, uart, ex, rcc = (getattr(a, n).read_text() for n in ('main', 'uart', 'uart_ex', 'rcc_ex'))
starts = list(re.finditer(r'(?m)^#define UART_GETCLOCKSOURCE\(', ex))
assert len(starts) == 2
# H743 defines neither UART9 nor USART10, therefore uses this exact else macro.
lines = ex[starts[1].start():].splitlines(True)
macro_lines = []
for line in lines:
    macro_lines.append(line)
    if not line.rstrip().endswith('\\'):
        break
macro = ''.join(macro_lines)
assert macro.rstrip().endswith('while(0U)')
enum = re.findall(r'(UART_CLOCKSOURCE_\w+)\s*=\s*(0x[0-9a-fA-F]+)U',
                  (a.uart.parent.parent / 'Inc/stm32h7xx_hal_uart.h').read_text())
assert len(enum) == 9
suffixes = dict(D2PCLK1=0, D2PCLK2=0, D3PCLK1=0, PLL2=1, PLL3=2, HSI=3, CSI=4, LSE=5)
boundary = ['/* Hardware boundary only; actual selection macro follows verbatim. */\n']
for token in sorted(set(re.findall(r'RCC_\w+CLKSOURCE_\w+', macro))):
    boundary.append('#define ' + token + ' ' + str(suffixes[token.rsplit('_', 1)[1]]) + 'U\n')
for getter in sorted(set(re.findall(r'__HAL_RCC_GET_\w+_SOURCE', macro))):
    boundary.append('#define ' + getter + '() clock_mux\n')
boundary.append('enum {' + ','.join(k + '=' + v for k, v in enum) + '};\n')
(a.output / 'production_uart_clock_macro.inc').write_text(''.join(boundary) + macro)
chunks = [function(main, n) for n in ('Gnss_B_KernelClock', 'Gnss_B_Baud_Enable')]
(a.output / 'production_b_uart_clock.inc').write_text('\n'.join(chunks))
query = function(rcc, 'HAL_RCCEx_GetPeriphCLKFreq')
assert 'USART' not in query and re.search(r'else\s*\{\s*frequency = 0;\s*\}\s*return frequency;', query)
manifest = {
    'main_sha256': hashlib.sha256(a.main.read_bytes()).hexdigest(),
    'uart_source_sha256': hashlib.sha256(a.uart.read_bytes()).hexdigest(),
    'uart_macro_source_sha256': hashlib.sha256(a.uart_ex.read_bytes()).hexdigest(),
    'uart_macro_sha256': hashlib.sha256(macro.encode()).hexdigest(),
    'functions_sha256': {n: hashlib.sha256(s.encode()).hexdigest() for n, s in zip(
        ('Gnss_B_KernelClock', 'Gnss_B_Baud_Enable'), chunks)},
    'old_rcc_api': {'source_sha256': hashlib.sha256(a.rcc_ex.read_bytes()).hexdigest(),
                   'function_sha256': hashlib.sha256(query.encode()).hexdigest(),
                   'has_usart_branch': False, 'unsupported_selector_returns_zero': True},
    'hardware_boundary': 'RCC mux getter values, clock-frequency registers/functions only',
}
(a.output / 'production-clock-extraction.json').write_text(json.dumps(manifest, indent=2) + '\n')
