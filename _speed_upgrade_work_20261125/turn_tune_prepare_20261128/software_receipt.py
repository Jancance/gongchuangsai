"""Prepare isolated source copies or collect build evidence. Never invokes Keil/serial."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

OUT = Path(__file__).resolve().parent
REPO = OUT.parents[1]
MAIN = REPO / '3.stm32f407工程'
NAME = MAIN.name
CANDIDATE = OUT / 'build_candidate' / NAME
DEFAULT = OUT / 'build_default' / NAME
RECEIPT = OUT / 'software_receipt.json'
TARGETS = ('Vehicle_Integrated', 'Vehicle_Offline')
FILES = ['CHASSIS/USER/' + n for n in (
    'main.c', 'app_input_runtime.c', 'app_config.h', 'app_entry.c', 'app_heading_runtime.c', 'app_motion_runtime.c',
    'app_serial_internal.h', 'app_serial_runtime.c', 'app_chassis_service.c',
    'heading_session.c', 'heading_session.h', 'turn_brake.h', 'turn_debug_link_support.c',
    'integration10_complete.inc', 'pzq_commit_overlap.inc', 'source_mcu_cycle.inc')]
PARAMS = ('USER/vehicle_parameters.h', 'CHASSIS/USER/vehicle_tuning.h')


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(data):
    RECEIPT.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def replace_macro(raw, name, value):
    pattern = rb'(?m)^(#define\s+' + name.encode() + rb'\s+)[^\r\n]+'
    changed, count = re.subn(pattern, lambda m: m[1] + value.encode(), raw)
    assert count == 1, name
    return changed


def config_snapshot(tree):
    return {n: sha(tree/n) for n in PARAMS}


def main_axfs():
    return {t: sha(MAIN/'Objects'/t/(t+'.axf')) for t in TARGETS}


def prepare(include_default):
    data = json.loads(RECEIPT.read_text('utf-8')) if RECEIPT.exists() else {}
    data.setdefault('main_axf_before', main_axfs())
    data['prepared_at_unix'] = time.time()
    data['source_head'] = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip()
    assert CANDIDATE.is_dir()
    for n in FILES:
        shutil.copy2(MAIN/n, CANDIDATE/n)
    # Refresh shared source, then apply only explicit candidate parameter overrides.
    overrides = {'USER/vehicle_parameters.h': {
        'VEHICLE_FIELD_MODE': 'VEHICLE_FIELD_MODE_TURN_DEBUG',
        'VEHICLE_TURN_TUNE_ENABLE': '1U', 'VEHICLE_INTEGRATED_ENABLE': '0U'},
        'CHASSIS/USER/vehicle_tuning.h': {'VEHICLE_STAGE1_ENABLE': '0U'}}
    for n, values in overrides.items():
        raw = (MAIN/n).read_bytes()
        for key, value in values.items(): raw = replace_macro(raw, key, value)
        (CANDIDATE/n).write_bytes(raw)
    # Preserve the existing isolated project and verify its zone-disabling defines.
    required = ('APP_ZONE2_NAV_ENABLE', 'APP_ZONE2_NAV_MOTION_ENABLE',
                'APP_ZONE2_MISSION_ENABLE', 'APP_ZONE2_UNVERIFIED_TRIAL_ENABLE',
                'APP_ZONE2_POSE_TRACE_ENABLE', 'APP_CONTINUOUS_MAP_ENABLE')
    targets = ET.parse(CANDIDATE/'gongxun-f407.uvprojx').getroot().findall('./Targets/Target')
    defines = {}
    for target in targets:
        text = target.findtext('./TargetOption/TargetArmAds/Cads/VariousControls/Define')
        values = text.split(',')
        for key in required: assert len([x for x in values if x.startswith(key+'=')]) == 1, (target.findtext('TargetName'), key)
        defines[target.findtext('TargetName')] = values
    data['candidate_overrides'] = overrides
    data['candidate_target_defines'] = defines
    data['candidate_profile_note'] = 'Zone2/Nav/Mission defines retain isolated project compile-dependency values; runtime tune branch uses no Zone2 motion scheduling and no mission/arm service.'
    data['source_hashes'] = {n: {'main': sha(MAIN/n), 'candidate': sha(CANDIDATE/n)} for n in FILES}
    data['candidate_project_sha256'] = sha(CANDIDATE/'gongxun-f407.uvprojx')
    data['candidate_parameter_sha256'] = config_snapshot(CANDIDATE)
    if include_default:
        if DEFAULT.exists():
            assert (OUT/'default_copy_prepared.json').exists(), 'Existing default copy is not owned by this script'
        else:
            shutil.copytree(MAIN, DEFAULT, ignore=shutil.ignore_patterns(
                'Objects', 'Listings', '*.uvoptx', '*.uvguix*', 'backup*', 'validation'))
        for n in FILES + list(PARAMS) + ['gongxun-f407.uvprojx']:
            shutil.copy2(MAIN/n, DEFAULT/n)
        (OUT/'default_copy_prepared.json').write_text(json.dumps({'path': str(DEFAULT), 'no_parameter_overrides': True}), 'utf-8')
        data['default_copy'] = {'path': str(DEFAULT), 'no_parameter_overrides': True,
            'parameters': config_snapshot(DEFAULT), 'project_sha256': sha(DEFAULT/'gongxun-f407.uvprojx'),
            'built': False}
    data['hardware_accessed'] = False
    data['keil_invoked_by_script'] = False
    data['candidate_axf_before_build'] = {t: (sha(CANDIDATE/'Objects'/t/(t+'.axf')) if (CANDIDATE/'Objects'/t/(t+'.axf')).exists() else None) for t in TARGETS}
    data['candidate_manifest_note'] = 'build_candidate/candidate_manifest.json predates final synchronization; this receipt owns current hashes.'
    data['historical_logs_note'] = 'Root directory candidate_*build.log and before_* logs contain historical failed attempts. Final builds must be read from Objects/<target>/<target>.build_log.htm and checked for freshness.'
    data['main_axf_after_prepare'] = main_axfs()
    assert data['main_axf_after_prepare'] == data['main_axf_before']
    save(data)
    print('PASS prepared candidate source and overrides; main AXFs unchanged; default copy='+str(include_default))


def collect():
    data = json.loads(RECEIPT.read_text('utf-8'))
    data['candidate_source_still_synced'] = all(sha(MAIN/n)==v['main'] and sha(CANDIDATE/n)==v['candidate'] for n,v in data['source_hashes'].items())
    data['candidate_config_still_synced'] = (config_snapshot(CANDIDATE)==data['candidate_parameter_sha256'] and
        sha(CANDIDATE/'gongxun-f407.uvprojx')==data['candidate_project_sha256'])
    data['builds'] = []
    for label, tree in [('candidate', CANDIDATE), ('default', DEFAULT)]:
        for target in TARGETS:
            base = tree/'Objects'/target
            htm = base/(target+'.build_log.htm')
            axf = base/(target+'.axf')
            item = {'profile': label, 'target': target, 'log': str(htm), 'built': False}
            if htm.exists():
                raw=htm.read_bytes()
                content=raw.decode('utf-8',errors='replace')
                match=re.search(r'(\d+) Error\(s\),\s*(\d+) Warning\(s\)',content)
                item.update(log_sha256=sha(htm), log_mtime=htm.stat().st_mtime,
                    fresh=htm.stat().st_mtime >= data['prepared_at_unix'],
                    errors=int(match[1]) if match else None, warnings=int(match[2]) if match else None)
                if axf.exists(): item.update(axf_sha256=sha(axf),axf_mtime=axf.stat().st_mtime)
                item['built']=bool(match and int(match[1])==0 and item['fresh'] and axf.exists() and
                    axf.stat().st_mtime>=data['prepared_at_unix'])
            data['builds'].append(item)
    env={**os.environ,'PYTHONIOENCODING':'utf-8'}
    test=subprocess.run([sys.executable,'-m','unittest','工创赛/scripts/p1_offline_tests/test_turn_tune_dryrun.py'],
        cwd=REPO,env=env,capture_output=True,text=True)
    log=OUT/'host_tests.log';log.write_text(test.stdout+test.stderr,'utf-8')
    data['host_tests']={'exit_code':test.returncode,'log_sha256':sha(log),
        'script_sha256':sha(REPO/'工创赛/scripts/p1_turn_tune_dryrun.py'),
        'test_sha256':sha(REPO/'工创赛/scripts/p1_offline_tests/test_turn_tune_dryrun.py')}
    data['main_axf_after_collect']=main_axfs()
    data['main_axf_unchanged']=data['main_axf_before']==data['main_axf_after_collect']
    save(data)
    print(json.dumps({'builds':data['builds'],'host_tests_exit':test.returncode,'main_axf_unchanged':data['main_axf_unchanged']},ensure_ascii=False))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('phase',choices=('prepare','collect'))
    ap.add_argument('--prepare-default',action='store_true')
    args=ap.parse_args()
    if args.phase=='prepare': prepare(args.prepare_default)
    else: collect()
