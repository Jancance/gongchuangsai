from pathlib import Path
import difflib
import hashlib
import json
import subprocess

out = Path(__file__).resolve().parent
root = out.parents[1]
prior = root / 'validation/20261217-scan-middle'
manifest = json.loads((prior / 'source_manifest.json').read_text('utf-8'))
sha = lambda data: hashlib.sha256(data).hexdigest()
status = subprocess.run(['git', '-c', 'core.quotepath=false', 'status', '--short', '-uno'], cwd=root, capture_output=True, check=True).stdout
(out / 'status-before.txt').write_bytes(status)
audit = {}
for name, entry in manifest.items():
    data = (root / name).read_bytes()
    assert sha(data) == entry.get('after', entry.get('preserved')), name
    audit[name] = {'input_sha256': sha(data)}

# Reverse only the four changed blocks of PrepareQr; do not replace the file.
name = 'CHASSIS/USER/zone2_nav_path.c'
path = root / name
current = path.read_bytes()
before = (prior / 'before' / name).read_bytes()
old_lines, new_lines = current.splitlines(keepends=True), before.splitlines(keepends=True)
blocks = [(b''.join(old_lines[i:j]), b''.join(new_lines[k:l]))
          for tag, i, j, k, l in difflib.SequenceMatcher(None, old_lines, new_lines).get_opcodes()
          if tag != 'equal']
assert len(blocks) == 4, len(blocks)
for old, new in blocks:
    assert old and current.count(old) == 1
    current = current.replace(old, new, 1)
assert current == before
path.write_bytes(current)
audit[name]['reversed_blocks'] = len(blocks)

name = 'CHASSIS/USER/zone2_nav_path.h'
path = root / name
current = path.read_bytes()
for old, new in [(b'#include "vehicle_tuning.h"\r\n', b''),
                 (b'#define ZONE2_QR_Y_MM FIELD_SCAN_Y_MM', b'#define ZONE2_QR_Y_MM 350.0f')]:
    assert current.count(old) == 1
    current = current.replace(old, new, 1)
before = (prior / 'before' / name).read_bytes()
assert current == before.replace(b'#define ZONE2_QR_Y_MM 300.0f', b'#define ZONE2_QR_Y_MM 350.0f')
path.write_bytes(current)

name = 'CHASSIS/USER/vehicle_tuning.h'
path = root / name
current = path.read_bytes()
old = (b'#define FIELD_SCAN_X_MM 1200.0f\r\n'
       b'#define FIELD_SCAN_Y_MM 350.0f\r\n'
       b'#define VEHICLE_STAGE1_FORWARD_CM ((FIELD_SCAN_Y_MM-FIELD_START1_Y_MM)/10.0f)')
new = (b'#define VEHICLE_STAGE1_FORWARD_CM 20.0f\r\n'
       b'#define FIELD_SCAN_X_MM ((FIELD_START1_X_MM+FIELD_START2_X_MM)*0.5f)\r\n'
       b'#define FIELD_SCAN_Y_MM (FIELD_START1_Y_MM+VEHICLE_STAGE1_FORWARD_CM*10.0f)')
assert current.count(old) == 1
current = current.replace(old, new, 1)
before = (prior / 'before' / name).read_bytes()
expected = before
for old, new in [(b'15cm', b'20cm'), (b'150mm', b'200mm'),
                 (b'(1200,300)', b'(1200,350)'),
                 (b'VEHICLE_STAGE1_FORWARD_CM 15.0f', b'VEHICLE_STAGE1_FORWARD_CM 20.0f'),
                 (b'Y=300', b'Y=350'), (b'158.5mm', b'208.5mm')]:
    expected = expected.replace(old, new)
assert current == expected
path.write_bytes(current)

diff = []
for name, entry in manifest.items():
    data = (root / name).read_bytes()
    audit[name]['output_sha256'] = sha(data)
    if name in ('CHASSIS/USER/stage3_cycle.inc', 'CHASSIS/USER/integration10_complete.inc', 'gongxun-f407.uvprojx'):
        assert audit[name]['input_sha256'] == audit[name]['output_sha256']
    else:
        baseline = (prior / 'before' / name).read_bytes()
        diff.extend(difflib.unified_diff(baseline.decode('gbk', errors='replace').splitlines(True), data.decode('gbk', errors='replace').splitlines(True), fromfile='before/' + name, tofile='current/' + name))
(out / 'baseline-navigation.diff').write_text(''.join(diff), 'utf-8')
(out / 'audit.json').write_text(json.dumps(audit, indent=2) + '\n', 'utf-8')
print(json.dumps(audit, indent=2))
