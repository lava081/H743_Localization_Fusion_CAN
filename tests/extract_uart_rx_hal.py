#!/usr/bin/env python3
"""Extract exact production functions for host tests; no replacement HAL logic.
Only the hardware/DMA boundary is mocked by test_uart_rx_recovery.c.
"""
import argparse, hashlib, json, pathlib, re

def function(source, name):
    clean = re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: ' ' * len(m.group()), source, flags=re.S)
    pattern = r'(?m)^(?:static\s+)?(?:HAL_StatusTypeDef|void|int|UART_HandleTypeDef\s*\*)\s*' + re.escape(name) + r'\s*\([^;]*?\)\s*\{'
    found = list(re.finditer(pattern, clean))
    assert len(found) == 1, (name, len(found))
    start = found[0].start(); pos = clean.index('{', start); depth = 1; end = pos + 1
    while depth:
        depth += (clean[end] == '{') - (clean[end] == '}'); end += 1
    return source[start:end] + '\n'

p = argparse.ArgumentParser(); p.add_argument('--uart', type=pathlib.Path, required=True)
p.add_argument('--main', type=pathlib.Path, required=True); p.add_argument('--output', type=pathlib.Path, required=True)
a = p.parse_args(); a.output.mkdir(parents=True, exist_ok=True); manifest = {}
for source, names, output in [
    (a.uart, ['UART_EndTxTransfer','UART_EndRxTransfer','UART_DMARxOnlyAbortCallback','UART_DMAAbortOnError',
              'HAL_UART_DMAStop','HAL_UART_AbortReceive_IT','UART_Start_Receive_DMA','HAL_UART_Receive_DMA'], 'production_uart_rx.inc'),
    (a.main, ['Sensor_UART','Sensor_Rx_DmaAbortComplete','Sensor_Rx_Abort','Sensor_Rx_AbortPoll','Sensor_Rx_Ready','HAL_UART_AbortReceiveCpltCallback','HAL_UART_ErrorCallback'], 'production_rx_adapter.inc')]:
    text = source.read_text(); chunks = [function(text, name) for name in names]
    (a.output/output).write_text('\n'.join(chunks))
    manifest[str(source.resolve())] = {'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
      'functions': {name: hashlib.sha256(chunk.encode()).hexdigest() for name, chunk in zip(names, chunks)}}
(a.output/'production-extraction.json').write_text(json.dumps(manifest, indent=2)+'\n')
