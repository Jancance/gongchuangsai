"""Local-only ARM source replay and isolated Keil builds; never downloads firmware."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import re
import shutil
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
FW = ROOT / '3.stm32f407工程'
ARM = Path(r'D:\Keil_v5\ARM\arm5_compiler\Bin')
UV = Path(r'D:\Keil_v5\UV4\UV4.exe')
HIDDEN = subprocess.CREATE_NO_WINDOW


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def main_axfs():
    return {str(p.relative_to(FW)): sha(p) for p in (FW / 'Objects').rglob('*.axf')}


def run(cmd, cwd, log, accepted=(0,)):
    p = subprocess.run([str(x) for x in cmd], cwd=cwd, capture_output=True,
                       creationflags=HIDDEN, timeout=600)
    log.write_bytes(p.stdout + p.stderr)
    if p.returncode not in accepted:
        raise RuntimeError(f'command failed ({p.returncode}): {log}')


def replay(out):
    sys.path.insert(0, str(ROOT / '工创赛/tmp/position_alignment_deps'))
    import unicorn as uc
    from unicorn import arm_const as ar
    traces = json.loads((HERE / 'traces.json').read_text(encoding='utf-8'))
    reports = []
    for macro in (0, 1, 2):
        slope = 20 if macro == 2 else 10
        selected = [t for t in traces if re.search(rf'_slew_{slope}(?:_|$)', t['name'])]
        assert selected, f'no traces for slew {slope}'
        vectors = []
        expected = []
        for trace in selected:
            for i, row in enumerate(trace['samples']):
                vectors.append([int(i == 0), int(row[0]), float(row[1]), float(row[2])])
                expected.append([row[3], row[4], row[6]])
        d = out / f'arm_macro{macro}'
        d.mkdir()
        rows = ',\n'.join('{%dU,%dU,%.9ef,%.9ef}' % tuple(v) for v in vectors)
        unit = '''#include "heading_controller.h"
#include <string.h>
#include <math.h>
typedef struct {unsigned reset,tick;float yaw,rate;} Vector;
static const Vector vectors[] = {ROWS};
volatile float results[COUNT][3];
volatile unsigned checks, failures, first_failure;
#define CK(x) do {checks++;if(!(x)){failures++;if(!first_failure)first_failure=checks;}}while(0)
void test_entry(void) {
 HeadingHoldController h={0},before; float q,e; unsigned i,ok;
 for(i=0;i<COUNT;i++) {
  if(vectors[i].reset) memset(&h,0,sizeof(h));
  ok=HeadingController_HoldStepRoute(&h,0,vectors[i].yaw,vectors[i].rate,vectors[i].tick,2.75f,.25f,20,&q,&e);
  CK(ok==1U); results[i][0]=h.command_rpm; results[i][1]=q; results[i][2]=h.filtered_rate_dps;
 }
 memset(&h,0,sizeof(h));
 CK(HeadingController_HoldStepRoute(&h,0,-4,0,99999,2.75f,.25f,20,&q,&e));
 CK(fabsf(h.command_rpm-STARTSTEP)<.00001f);
 before=h;
 CK(HeadingController_HoldStepRoute(&h,0,-4,100,99999,2.75f,.25f,20,&q,&e));
 CK(memcmp(&h,&before,sizeof(h))==0);
 CK(!HeadingController_HoldStepRoute(&h,0,-4,0,100099,2.75f,.25f,20,&q,&e));
 CK(memcmp(&h,&before,sizeof(h))==0);
 h.tick=0xfffffff6U; before=h;
 CK(HeadingController_HoldStepRoute(&h,0,-4,0,10,2.75f,.25f,20,&q,&e));
 CK(fabsf(h.command_rpm-before.command_rpm-STARTSTEP)<.00001f);
 before=h;
 CK(!HeadingController_HoldStepRoute(&h,0,-10.01f,0,30,2.75f,.25f,20,&q,&e));
 CK(memcmp(&h,&before,sizeof(h))==0);
 CK(!HeadingController_HoldStepRoute(&h,0,0,2001,30,2.75f,.25f,20,&q,&e));
 CK(memcmp(&h,&before,sizeof(h))==0);
 CK(!HeadingController_HoldStepRoute(&h,0,0,0,30,2.75f,.25f,NAN,&q,&e));
 CK(!HeadingController_HoldStepRoute(&h,0,0,0,30,2.75f,.25f,INFINITY,&q,&e));
 memset(&h,0,sizeof(h));
 CK(HeadingController_HoldStepRoute(&h,179,-179,0,0,2.75f,.25f,20,&q,&e)); CK(q<0);
 memset(&h,0,sizeof(h));
 CK(HeadingController_HoldStepRoute(&h,0,-.3f,.3f,0,2.75f,.25f,20,&q,&e)); CK(q==0);
 memset(&h,0,sizeof(h)); h.initialized=1U; h.tick=1000U;
 CK(HeadingController_HoldStepRoute(&h,0,-4,0,1099,2.75f,.25f,20,&q,&e));
 CK(fabsf(h.command_rpm-STEP99)<.00001f);
}
'''.replace('ROWS', rows).replace('COUNT', str(len(vectors))).replace('STARTSTEP', '.4f' if macro == 2 else '.2f').replace('STEP99', '1.98f' if macro == 2 else '.99f')
        (d / 'unit.c').write_text(unit, encoding='ascii')
        for source, obj in [(d / 'unit.c', 'unit.o'), (FW / 'CHASSIS/USER/heading_controller.c', 'heading.o')]:
            run([ARM / 'armcc.exe', '--cpu', 'Cortex-M4', '--c99', '--split_sections', '-O1',
                 f'-DAPP_FORWARD_RESPONSE_TRIAL={macro}', '-I', FW / 'CHASSIS/USER',
                 '-c', source, '-o', obj], d, d / (obj + '.log'))
        (d / 'unit.sct').write_text('LR_ROM 0x08000000 0x00100000 { ER_ROM 0x08000000 0x00100000 { unit.o (i.test_entry, +First) *(+RO) } RW_RAM 0x20000000 0x00020000 { *(+RW,+ZI) } }', encoding='ascii')
        run([ARM / 'armlink.exe', '--entry', 'test_entry', '--scatter', 'unit.sct', 'unit.o', 'heading.o', '--library_type=microlib', '-o', 'unit.axf'], d, d / 'link.log')
        run([ARM / 'fromelf.exe', '--text', '-s', 'unit.axf'], d, d / 'symbols.txt')
        symbols = (d / 'symbols.txt').read_text(errors='replace')
        def addr(name):
            return int(re.search(r'\b' + name + r'\s+(0x[0-9a-fA-F]+)', symbols)[1], 16)
        blob = (d / 'unit.axf').read_bytes()
        h = struct.unpack_from('<16sHHIIIIIHHHHHH', blob)
        m = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
        m.mem_map(0x08000000, 0x100000)
        m.mem_map(0x20000000, 0x20000)
        for i in range(h[10]):
            typ, off, address, _, size, _, _, _ = struct.unpack_from('<IIIIIIII', blob, h[5] + i * h[9])
            if typ == 1 and size:
                m.mem_write(address, blob[off:off + size])
        stop = 0x080ff000
        m.reg_write(ar.UC_ARM_REG_SP, 0x2001fff0)
        m.reg_write(ar.UC_ARM_REG_LR, stop | 1)
        m.emu_start(addr('test_entry') | 1, stop, count=200000000)
        assert m.reg_read(ar.UC_ARM_REG_PC) == stop
        read_u32 = lambda name: struct.unpack('<I', m.mem_read(addr(name), 4))[0]
        got = struct.unpack('<' + 'f' * (len(vectors) * 3), m.mem_read(addr('results'), len(vectors) * 12))
        errors = [max(abs(got[i * 3 + j] - expected[i][j]) for i in range(len(vectors))) for j in range(3)]
        report = dict(macro=macro, slope=slope, traces=len(selected), vectors=len(vectors),
                      checks=read_u32('checks'), failures=read_u32('failures'), first_failure=read_u32('first_failure'),
                      max_abs_error_internal_quantized_filtered=errors, unit_axf_sha256=sha(d / 'unit.axf'))
        save(d / 'result.json', report)
        save(d / 'actual.json', [list(got[i * 3:i * 3 + 3]) for i in range(len(vectors))])
        assert report['failures'] == 0, report
        assert max(errors) < 0.0001, report
        reports.append(report)
    return reports


def build(out):
    reports = []
    for name, macro, field2, target in [('default_integrated', 0, False, 'Vehicle_Integrated'),
            ('default_offline', 0, False, 'Vehicle_Offline'), ('reference10', 1, True, 'Vehicle_Integrated'),
            ('candidate20', 2, True, 'Vehicle_Integrated')]:
        d = out / name
        project = d / 'project'
        project.mkdir(parents=True)
        # Copy only active source trees; excluded evidence/frozen trees are never traversed.
        roots = ('CHASSIS', 'CORE', 'FreeRTOS', 'HARDWARE', 'StdPeriph_Driver', 'SYSTEM', 'USER')
        patterns = shutil.ignore_patterns('Objects*', 'Listings*', 'validation', 'GitHub最新交接', '*.uvguix*', '*.uvoptx', '__pycache__', '*.o', '*.crf', '*.d', '*.axf', '*.hex', '*.bin', '*.log')
        def excluded(directory, names):
            omit = set(patterns(directory, names))
            if Path(directory).name == 'portable':
                omit.update(n for n in names if n not in ('RVDS', 'MemMang'))
            return omit
        for dirname in roots:
            shutil.copytree(FW / dirname, project / dirname, ignore=excluded)
        for filename in ('gongxun-f407.uvprojx', 'heading_session.c', 'heading_session.h', 'EventRecorderStub.scvd'):
            shutil.copy2(FW / filename, project / filename)
        if field2:
            params = project / 'USER/vehicle_parameters.h'
            data = params.read_bytes()
            for key, value in [('VEHICLE_FIELD_MODE', 'VEHICLE_FIELD_MODE_STRAIGHT_DEBUG'),
                               ('VEHICLE_INTEGRATED_ENABLE', '0U'),
                               ('VEHICLE_SPEED_TRIAL160_MODE', '2U'), ('VEHICLE_SPEED_TRIAL160_DIRECTION', '0U'),
                               ('VEHICLE_SPEED_TRIAL160_VM_SETUP_ONLY', '0U')]:
                data, n = re.subn(rb'(?m)^(#define ' + key.encode() + rb')[ \t]+[^\r\n]+', rb'\g<1> ' + value.encode(), data)
                assert n == 1, (key, n)
            params.write_bytes(data)
            tuning = project / 'CHASSIS/USER/vehicle_tuning.h'
            data, n = re.subn(rb'(?m)^(#define VEHICLE_STAGE1_ENABLE)[ \t]+[^\r\n]+',
                              rb'\g<1> 0U', tuning.read_bytes())
            assert n == 1
            tuning.write_bytes(data)
        proj = project / 'gongxun-f407.uvprojx'
        text = proj.read_text(encoding='utf-8')
        def modify_target(match):
            block = match[0]
            return re.sub(r'(<Cads>.*?<Define>)(.*?)(</Define>)', lambda m: m[1] + m[2] + f',APP_FORWARD_RESPONSE_TRIAL={macro}' + m[3], block, count=1, flags=re.S)
        text, n = re.subn(r'<Target>.*?</Target>', modify_target, text, flags=re.S)
        assert n == 2
        proj.write_text(text, encoding='utf-8', newline='\n')
        tree = ET.parse(proj)
        selected = next(t for t in tree.findall('./Targets/Target') if t.findtext('TargetName') == target)
        definitions = selected.findtext('./TargetOption/TargetArmAds/Cads/VariousControls/Define')
        assert f'APP_FORWARD_RESPONSE_TRIAL={macro}' in definitions
        source_hashes = {str(p.relative_to(project)): sha(p) for p in project.rglob('*') if p.is_file()}
        save(d / 'source_manifest.json', source_hashes)
        log = d / 'build.log'
        run([UV, '-r', proj, '-t', target, '-o', log], project, d / 'process.log', accepted=(0, 1))
        logtext = log.read_text(encoding='utf-8', errors='replace')
        counts = re.search(r'0 Error\(s\), (\d+) Warning\(s\)', logtext)
        assert counts, str(log)
        warnings = int(counts[1])
        warning_lines = [line.strip() for line in logtext.splitlines() if 'warning:' in line]
        known_single = {'CHASSIS\\USER\\source_prepare.inc(229): warning:  #111-D: statement is unreachable'}
        known_field2 = {
            'CHASSIS\\USER\\source_prepare.inc(229): warning:  #111-D: statement is unreachable',
            'CHASSIS\\USER\\lift_ruler_adapter.c(124): warning:  #111-D: statement is unreachable',
            'CHASSIS\\USER\\lift_ruler_adapter.c(136): warning:  #111-D: statement is unreachable',
            'CHASSIS\\USER\\lift_ruler_adapter.c(184): warning:  #111-D: statement is unreachable',
        }
        assert (warnings == 0 and not warning_lines) or (warnings == 1 and set(warning_lines) == known_single) or (
            warnings == 4 and set(warning_lines) == known_field2), (str(log), warning_lines)
        common = selected.find('./TargetOption/TargetCommonOption')
        axf = project / common.findtext('OutputDirectory').replace('\\', '/') / (common.findtext('OutputName') + '.axf')
        assert axf.is_file(), axf
        assert all(sha(project / p) == value for p, value in source_hashes.items()), 'source changed during build'
        warning_detail = (['source_prepare.inc(229): existing unreachable path'] if warnings == 1 else
                          ['source_prepare.inc(229): existing unreachable path',
                           'lift_ruler_adapter.c(124): configuration-excluded unreachable path',
                           'lift_ruler_adapter.c(136): configuration-excluded unreachable path',
                           'lift_ruler_adapter.c(184): configuration-excluded unreachable path'] if warnings == 4 else [])
        report = dict(name=name, target=target, macro=macro, field2=field2, axf=str(axf.relative_to(out)), sha256=sha(axf),
                      definitions=definitions, build_log=str(log.relative_to(out)), errors=0, warnings=warnings,
                      warning_detail=warning_detail)
        save(d / 'build_result.json', report)
        if field2:
            run([ARM / 'fromelf.exe', '--text', '-s', axf], project, d / 'axf_symbols.txt')
            run([ARM / 'fromelf.exe', '--text', '-c', axf], project, d / 'axf_disassembly.txt')
            symbols = (d / 'axf_symbols.txt').read_text(errors='replace')
            required_symbols = ('s_trial_heading_hold', 'SpeedTrial_Step')
            assert all(re.search(r'\b' + symbol + r'\b', symbols) for symbol in required_symbols), 'trial not linked into AXF'
            assert b'T160_CTRL' in axf.read_bytes(), 'CTRL identity absent from AXF'
            report['linked_trial_symbols'] = list(required_symbols)
            report['ctrl_identity_in_axf'] = True
            delivery = out / 'delivery'
            delivery.mkdir(exist_ok=True)
            shutil.copy2(axf, delivery / (name + '.axf'))
            save(d / 'build_result.json', report)
        reports.append(report)
    return reports


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay', action='store_true')
    parser.add_argument('--build', action='store_true')
    args = parser.parse_args()
    assert args.replay or args.build, 'choose --replay and/or --build after source release'
    result = json.loads((HERE / 'result.json').read_text(encoding='utf-8'))
    assert result['checks_passed'] == 234 and result['matlab_version'].startswith('9.8'), result
    # The caller must independently authorize product source release; MATLAB precedes this script.
    out = HERE / ('verification_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    out.mkdir()
    before = main_axfs()
    product_sources = ('CHASSIS/SYSTEM/CAN/can.c', 'CHASSIS/SYSTEM/CAN/can.h',
                       'CHASSIS/USER/app_chassis_service.c', 'CHASSIS/USER/app_chassis_service.h',
                       'CHASSIS/USER/app_config.h', 'CHASSIS/USER/app_input_runtime.c',
                       'CHASSIS/USER/app_speed_trial160.inc', 'CHASSIS/USER/heading_controller.c',
                       'CHASSIS/USER/main.c', 'CHASSIS/USER/turn_debug_link_support.c')
    report = dict(hardware_accessed=False, matlab_result_sha256=sha(HERE / 'result.json'),
                  matlab_traces_sha256=sha(HERE / 'traces.json'), main_axfs_before=before,
                  matlab_model_sha256=sha(HERE / 'check_route_shadow.m'),
                  final_product_sources={name: sha(FW / name) for name in product_sources},
                  heading_source_sha256=sha(FW / 'CHASSIS/USER/heading_controller.c'))
    try:
        if args.replay:
            report['replay'] = replay(out)
        if args.build:
            report['builds'] = build(out)
    finally:
        report['main_axfs_after'] = main_axfs()
        report['main_axfs_unchanged'] = before == report['main_axfs_after']
        save(out / 'manifest.json', report)
        assert report['main_axfs_unchanged'], 'main AXF changed outside isolated build'
    print(out)
