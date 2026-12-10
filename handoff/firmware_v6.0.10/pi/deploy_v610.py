"""Atomically deploy only the approved V6.0.10 Orange Pi files."""
import ast
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import time

stage = Path(sys.argv[1]).resolve()
root = Path('/home/orangepi/vision_tools/fullmap60_stablegui_20261121')
unit = 'full-map-vision.service'
vision_code = Path('/home/orangepi/p2-source-observer-20261106/vision_app/code')
manifest = json.loads((stage / 'manifest.json').read_text(encoding='utf-8'))
names = ('source_processing_1280.py', 'source_fast_cycle_view_20261115.py')


def status():
    keys = ('MainPID', 'ActiveState', 'SubState', 'NRestarts', 'WorkingDirectory')
    return dict(line.split('=', 1) for line in subprocess.check_output(
        ['systemctl', 'show', unit, *[f'--property={key}' for key in keys]],
        text=True).splitlines())


def live_log(pid):
    args = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
    directory = Path(os.fsdecode(args[args.index(b'--session-dir') + 1]))
    return root / directory / 'observations.jsonl'


def latest(path):
    with path.open('rb') as stream:
        size = path.stat().st_size
        stream.seek(max(0, size - 262144))
        for line in reversed(stream.read().splitlines()):
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if 'region' in row:
                return size, row
    return 0, {}


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def replace_file(source, target):
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
        pending = Path(stream.name)
        stream.write(source.read_bytes())
        stream.flush()
        os.fsync(stream.fileno())
    shutil.copymode(source, pending)
    os.replace(pending, target)


def restart():
    subprocess.run(['/usr/bin/sudo', '-n', '/usr/bin/systemctl', 'restart', unit],
                   check=True)


assert socket.gethostname() == 'robot-opi5pro'
assert manifest['deployment_authorized'] is True
assert vision_code.is_dir(), 'deployed shared vision code directory is missing'
before = status()
assert before['WorkingDirectory'] == str(root)
assert before['ActiveState'] == 'active' and before['SubState'] == 'running'
assert before['NRestarts'] == '0', 'service has restarted since the previous verification'
before_log = live_log(before['MainPID'])
_, before_row = latest(before_log)
assert before_row.get('region') == 'transit', 'robot is outside transit idle state'
mcu = before_row.get('mcu_status')
assert mcu is None or mcu.get('state') == 0, 'MCU vision state is active'

for name in names:
    assert digest(root / name) == manifest['before'][name], f'live file changed: {name}'
    assert digest(stage / name) == manifest['after'][name]
    ast.parse((stage / name).read_bytes())

preserve_paths = [path for path in root.rglob('*')
                  if path.is_file() and 'captures' not in path.parts
                  and '__pycache__' not in path.parts
                  and path.relative_to(root).as_posix() not in names]
config_root = Path.home() / '.config/full-map-vision'
preserve_paths.extend(path for path in config_root.glob('*.json') if path.is_file())
preserved_hashes = {str(path): digest(path) for path in preserve_paths}

env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
for entry in Path(f'/proc/{before["MainPID"]}/environ').read_bytes().split(b'\0'):
    if entry.startswith((b'VISION_APP_CODE=', b'PYTHONPATH=')):
        key, value = os.fsdecode(entry).split('=', 1)
        env[key] = value
env['PYTHONPATH'] = os.pathsep.join(
    (str(stage), str(root), str(root / 'stage3_candidate'), str(vision_code),
     env.get('PYTHONPATH', '')))
subprocess.run(['/usr/bin/python3', '-B', '-c', '''
import json
from pathlib import Path
from source_processing_1280 import SourceProcessing, SourceRim1280
root = Path("/home/orangepi/vision_tools/fullmap60_stablegui_20261121")
profile = json.loads((root / "body-profile.json").read_text())
SourceProcessing()
rim = SourceRim1280(profile, root / "rim-detector.json")
assert rim.detector.config.window_frames == 5
'''], check=True, cwd=stage, env=env)

backup_root = Path.home() / '.local/state/full-map-vision/backups'
backup_root.mkdir(parents=True, exist_ok=True)
backup = Path(tempfile.mkdtemp(prefix='v6.0.10-rim-stable-', dir=backup_root))
for name in names:
    shutil.copy2(root / name, backup / name)

changed = []
try:
    if latest(live_log(before['MainPID']))[1].get('region') != 'transit':
        raise RuntimeError('robot left transit idle state before replacement')
    for name in names:
        replace_file(stage / name, root / name)
        changed.append(name)
    restart()

    last_size = 0
    growth_checks = 0
    for _ in range(45):
        after = status()
        if (after['MainPID'] in ('0', before['MainPID']) or
                after['ActiveState'] != 'active' or after['SubState'] != 'running'):
            time.sleep(1)
            continue
        try:
            capture = live_log(after['MainPID'])
            size, row = latest(capture)
        except (FileNotFoundError, ValueError):
            time.sleep(1)
            continue
        if size > last_size:
            growth_checks += 1
            last_size = size
        if growth_checks >= 3 and after['NRestarts'] == '0':
            if row.get('region') != 'transit':
                raise RuntimeError(f'vision restarted outside transit: {row.get("region")}')
            actual = {name: digest(root / name) for name in names}
            if actual != manifest['after']:
                raise RuntimeError('deployed source hashes do not match candidate')
            current_preserved = {path: digest(Path(path)) for path in preserved_hashes}
            if current_preserved != preserved_hashes:
                raise RuntimeError('an unrelated runtime or configuration file changed')
            print(json.dumps(dict(host=socket.gethostname(), before=before, after=after,
                                  backup=str(backup), capture=str(capture), capture_bytes=size,
                                  consecutive_growth_checks=growth_checks,
                                  latest_region=row.get('region'), installed=actual,
                                  preserved_files=len(preserved_hashes),
                                  mcu_status=row.get('mcu_status'))), flush=True)
            break
        time.sleep(1)
    else:
        raise RuntimeError('service/capture failed to stabilize with unchanged restart count')
except BaseException:
    for name in changed:
        replace_file(backup / name, root / name)
    if changed:
        restart()
    raise

