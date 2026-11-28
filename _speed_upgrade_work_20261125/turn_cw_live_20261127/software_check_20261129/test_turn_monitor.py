from pathlib import Path
import binascii
import importlib.util
import json
import tempfile

script = Path(__file__).with_name('summarize_turn_monitor.py')
spec = importlib.util.spec_from_file_location('turn_monitor', script)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

def packet(prefix):
    crc = binascii.crc_hqx(prefix.encode('ascii') + b',', 0xFFFF)
    return f'{prefix},{crc:04X}\r\n'.encode('ascii')

with tempfile.TemporaryDirectory() as tmp:
    raw = Path(tmp) / 'monitor.raw'
    raw.write_bytes(packet('KEY1,4294967040,1,21,4294967040,2000,0,1,100,90,95,8,0,0,0,0,1,7') +
                    packet('TURN1,4294967040,494'))
    result = module.parse_records(raw.read_bytes())
    assert result['key_events'][0]['event'] == 1
    assert result['key_events'][0]['p_milli'] == 2000
    assert result['turns'][0]['elapsed_ms'] == 750
    assert result['turns'][0]['meets_750ms_target'] is True
print('PASS passive TURN1 CRC and wrap-safe 750 ms decode')
