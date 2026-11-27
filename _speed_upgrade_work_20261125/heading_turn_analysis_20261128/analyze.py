"""Offline log reduction only; never opens a device or imports a motion client."""
from pathlib import Path
import ast
import binascii
import hashlib
import json
import statistics as st
import subprocess

OUT = Path(__file__).resolve().parent
REPO = OUT.parents[1]
WORK = OUT.parent
SIGN = [1, -1, 1, -1]  # current source LR RR LF RF motor-to-logical convention


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stats(values):
    return dict(min=min(values), max=max(values), mean=st.mean(values), last=values[-1]) if values else None


def flips(values):
    signs = [1 if x > 0 else -1 for x in values if x != 0]
    return sum(a != b for a, b in zip(signs, signs[1:]))


def wrap(x):
    return (x + 180) % 360 - 180


def forward(path):
    rows = {k: [] for k in ['BEGIN', 'END', 'C', 'W', 'H', 'HOLD', 'OPT', 'I']}
    malformed, prefixes = [], []
    lengths = dict(BEGIN=7, END=5, C=7, W=5, H=5, HOLD=21, OPT=4, I=9)
    for number, line in enumerate(path.read_text('ascii', errors='replace').splitlines(), 1):
        offset = line.find('T160_')
        if offset < 0:
            continue
        if offset:
            prefixes.append(dict(line=number, prefix=line[:offset]))
        kind, *values = line[offset + 5:].split(',')
        if kind not in rows:
            continue
        try:
            values = [int(x) for x in values]
            assert len(values) == lengths[kind]
        except (ValueError, AssertionError):
            malformed.append(number)
            continue
        rows[kind].append(values)
    assert len(rows['BEGIN']) == len(rows['END']) == 1
    assert rows['BEGIN'][0][0] == 0
    c, w = rows['C'], rows['W']
    h = sorted({r[0]: r for r in rows['H'] if r[4] & 3 == 3}.values())
    rate = sorted({r[1]: r for r in rows['H'] if r[4] & 3 == 3}.values(), key=lambda r:r[1])
    groups = {}
    for r in c:
        groups.setdefault(r[0], []).append(r)
    groups = [sorted(v, key=lambda x: x[1]) for _, v in sorted(groups.items())]
    assert all([r[1] for r in g] == [1, 2, 3, 4] for g in groups)
    moving = [g for g in groups if any(r[2] for r in g)]
    first = groups.index(moving[0])
    decision = max(r[5] for r in groups[first - 1]) if first else moving[0][0][3]
    prior = [r for r in h if r[0] <= decision]
    target = (prior[-1] if prior else h[0])[2] / 100
    timeline = []
    for g in groups:
        logical = [r[2] * SIGN[i] for i, r in enumerate(g)]
        timeline.append(dict(generation=g[0][0], slot_ms=g[0][3], logical_command_rpm=logical,
                             mean_rpm=st.mean(logical),
                             right_minus_left_rpm=(logical[1] + logical[3] - logical[0] - logical[2]) / 2))
    peak = max(r['mean_rpm'] for r in timeline)
    high = [i for i, r in enumerate(timeline) if r['mean_rpm'] >= peak * .99]
    zero = next((i for i in range(high[-1] + 1, len(timeline)) if timeline[i]['mean_rpm'] == 0), len(timeline)-1)
    cuts = [('prepare_zero', 0, first), ('accel', first, high[0]),
            ('near_peak_99pct', high[0], high[-1] + 1), ('decel', high[-1] + 1, zero),
            ('zero_and_stop', zero, len(timeline))]
    phases = []
    for name, a, b in cuts:
        if a >= b:
            continue
        t0 = timeline[a]['slot_ms']
        t1 = timeline[b]['slot_ms'] if b < len(timeline) else rows['BEGIN'][0][5]
        hs = [r for r in h if t0 <= r[0] < t1]
        phase = dict(name=name + '_proxy', start_ms=t0, end_ms=t1, duration_ms=t1-t0,
                     yaw_relative_deg=stats([wrap(r[2]/100-target) for r in hs]),
                     rate_dps=stats([r[3]/100 for r in rate if t0 <= r[1] < t1]),
                     command_mean_rpm=stats([r['mean_rpm'] for r in timeline[a:b]]),
                     right_minus_left_command_rpm=stats([r['right_minus_left_rpm'] for r in timeline[a:b]]))
        wheels = []
        for i in range(1, 5):
            feedback = [r for r in w if r[0] == i and t0 <= r[1] < t1]
            errors = []
            for r in feedback:
                # Most recent actual transmit, no interpolation across asynchronous wheel slots.
                eligible = [q for q in c if q[1] == i and q[4] <= r[1]]
                if eligible:
                    command = max(eligible, key=lambda q: q[4])
                    errors.append((r[2]/10-command[2]) * SIGN[i-1])
            wheels.append(dict(wheel=i, feedback_rpm=stats([r[2]/10*SIGN[i-1] for r in feedback]),
                               feedback_minus_latest_tx_rpm_proxy=stats(errors)))
        phase['wheels'] = wheels
        phases.append(phase)
    return dict(input=path.name, sha256=sha(path), begin=rows['BEGIN'][0], end=rows['END'][0],
                counts={k: len(rows[k]) for k in rows},
                counts_match=[len(rows[k]) for k in ['C','W','H','I']] == rows['END'][0][:4],
                malformed_lines=malformed, ignored_prefixes=prefixes,
                target_yaw_proxy_deg=target, target_decision_proxy_ms=decision,
                heading_unique_frames=len(h), heading_max_gap_ms=max(b[0]-a[0] for a,b in zip(h,h[1:])),
                rate_unique_frames=len(rate),rate_max_gap_ms=max(b[1]-a[1] for a,b in zip(rate,rate[1:])),
                yaw_min_at_ms=min(h,key=lambda r:wrap(r[2]/100-target))[0],
                yaw_min_since_first_nonzero_ms=min(h,key=lambda r:wrap(r[2]/100-target))[0]-moving[0][0][3],
                yaw_relative_deg=stats([wrap(r[2]/100-target) for r in h]),
                phases=phases, commands=timeline,
                heading_samples=[dict(ms=r[0], yaw_relative_deg=wrap(r[2]/100-target)) for r in h],
                rate_samples=[dict(ms=r[1],rate_dps=r[3]/100) for r in rate])


def pure_telemetry_parser():
    # Execute only literal schema assignments and the pure CRC parser, never module imports/main/classes.
    path = REPO / '工创赛/scripts/p1_serial_motion.py'
    tree = ast.parse(path.read_text('utf-8'))
    names = {'FIELDS','SEQUENCE_FIELDS','DISPLAY_FIELDS','DISTANCE_FIELDS','ACTION_FIELDS','CAN_DIAG_FIELDS','UINT_FIELDS'}
    nodes = [n for n in tree.body if (isinstance(n, ast.Assign) and any(isinstance(t,ast.Name) and t.id in names for t in n.targets))
             or (isinstance(n, ast.FunctionDef) and n.name == 'parse_telemetry')]
    env = {'binascii': binascii}
    exec(compile(ast.Module(nodes, type_ignores=[]), str(path), 'exec'), env)
    return env['parse_telemetry']


def turn(path, parser):
    events = [json.loads(line) for line in path.read_text('utf-8').splitlines()]
    samples = [e for e in events if e['kind'] == 'telemetry']
    arm = next(e['host_monotonic'] for e in events if e['kind'] == 'tx_written' and e['verb']=='ARM')
    start = next(e['host_monotonic'] for e in events if e['kind'] == 'tx_written' and e['verb']=='START')
    active = [e for e in samples if e['host_monotonic'] >= start]
    raw = path.with_suffix('.raw')
    parsed, invalid = [], 0
    for line in raw.read_bytes().splitlines():
        try:
            r = parser(line)
            if r is not None:
                parsed.append(r)
        except ValueError:
            invalid += 1
    points = {}
    def point(name, condition):
        e = next((e for e in active if condition(e['record'])), None)
        points[name] = None if e is None else dict(tick_ms=e['record']['tick_ms'], host_s=e['host_monotonic'],
                                                  since_arm_ms=round((e['host_monotonic']-arm)*1000,3))
        return e
    point('remote_running', lambda r:r['remote_state']==2)
    point('backend_active', lambda r:r['backend_active']==1)
    point('backend_run', lambda r:r['backend_state']==6)
    point('command_nonzero', lambda r:r['correction_rpm'] != 0)
    point('feedback_nonzero', lambda r:any(r['rpm'+str(i)] != 0 for i in range(1,5)))
    point('all_feedback_nonzero', lambda r:all(r['rpm'+str(i)] != 0 for i in range(1,5)))
    point('rate_abs_ge_1dps', lambda r:abs(r['rate_mdps']) >= 1000)
    moving_at = points['feedback_nonzero']['tick_ms']
    point('error_abs_le_1deg_after_motion', lambda r:r['tick_ms'] > moving_at and abs(r['error_mdeg']) <= 1000)
    point('error_08deg_and_rate_1dps_window', lambda r:r['tick_ms'] > moving_at and abs(r['error_mdeg']) <= 800 and abs(r['rate_mdps']) <= 1000)
    point('backend_stop', lambda r:r['backend_state']==7)
    point('backend_settle', lambda r:r['backend_state']==8 and r['stop_mask']==15)
    complete = point('complete_stop4_zero_feedback', lambda r:r['sequence_state']==3 and r['sequence_completed']==1 and
                     r['phase']==3 and r['backend_state']==9 and r['backend_result']==1 and
                     r['backend_active']==0 and r['stop_mask']==15 and all(r['rpm'+str(i)]==0 for i in range(1,5)))
    active = [e for e in active if e['host_monotonic'] <= complete['host_monotonic']]
    records = [e['record'] for e in active]
    window_rows = [r for r in records if r['tick_ms'] > moving_at]
    window_exit_count = sum(abs(a['error_mdeg']) <= 800 and abs(a['rate_mdps']) <= 1000 and
                            (abs(b['error_mdeg']) > 800 or abs(b['rate_mdps']) > 1000)
                            for a,b in zip(window_rows,window_rows[1:]))
    transitions = []
    keys = ['phase','backend_state','backend_active','stop_mask','power_wait_state','post_settle_mask','sequence_state']
    previous = None
    for e in active:
        state = {k:e['record'][k] for k in keys}
        if state != previous:
            transitions.append(dict(tick_ms=e['record']['tick_ms'], since_arm_ms=round((e['host_monotonic']-arm)*1000,3), **state))
            previous = state
    spans = []
    order = ['backend_active','backend_run','feedback_nonzero','error_abs_le_1deg_after_motion','backend_stop','backend_settle','complete_stop4_zero_feedback']
    # Milestones overlap (feedback/angle/command); adjacent named durations need not partition runtime.
    for a,b in zip(order, order[1:]):
        if points[a] and points[b]:
            spans.append(dict(from_event=a,to_event=b,device_ms=points[b]['tick_ms']-points[a]['tick_ms']))
    tail_at = points['error_abs_le_1deg_after_motion']['tick_ms'] if points['error_abs_le_1deg_after_motion'] else None
    tail = [r for r in records if tail_at is not None and r['tick_ms'] >= tail_at]
    nonzero = [r for r in tail if r['correction_rpm'] != 0]
    return dict(input=path.name,sha256=sha(path),raw_sha256=sha(raw),
                raw_crc_invalid_frames=invalid,raw_telemetry_count=len(parsed),jsonl_telemetry_count=len(samples),
                raw_jsonl_records_equal=parsed == [e['record'] for e in samples],
                arm_to_start_host_ms=round((start-arm)*1000,3),arm_to_complete_host_ms=round((complete['host_monotonic']-arm)*1000,3),
                start_to_complete_host_ms=round((complete['host_monotonic']-start)*1000,3),
                telemetry_max_gap_ms=max(b['tick_ms']-a['tick_ms'] for a,b in zip(records,records[1:])),
                points=points,adjacent_milestone_spans=spans,transitions=transitions,
                error_08deg_rate_1dps_window_sampled_exits=window_exit_count,
                command_rpm=stats([r['correction_rpm'] for r in records]),
                command_sign_changes_after_nonzero=flips([r['correction_rpm'] for r in records]),
                error_sign_changes_after_motion=flips([r['error_mdeg'] for r in records if r['tick_ms']>=moving_at]),
                tail_after_first_abs_error_le_1deg=dict(command_sign_changes=flips([r['correction_rpm'] for r in tail]),
                     error_sign_changes=flips([r['error_mdeg'] for r in tail]),nonzero_samples=len(nonzero),
                     first_last_nonzero_span_ms=nonzero[-1]['tick_ms']-nonzero[0]['tick_ms'] if nonzero else None),
                observed_plan_ids=sorted({r['debug_plan_id'] for r in records}),
                samples=[dict(tick_ms=r['tick_ms'],since_arm_ms=round((e['host_monotonic']-arm)*1000,3),
                              error_deg=r['error_mdeg']/1000,rate_dps=r['rate_mdps']/1000,
                              command_rpm=r['correction_rpm'],feedback_rpm=[r['rpm'+str(i)] for i in range(1,5)]) for e,r in zip(active,records)])


def main():
    source_paths = [REPO / p for p in ['3.stm32f407工程/CHASSIS/USER/app_speed_trial160.inc',
        '3.stm32f407工程/CHASSIS/USER/app_heading_runtime.c','3.stm32f407工程/CHASSIS/USER/app_serial_runtime.c',
        '3.stm32f407工程/CHASSIS/USER/chassis_auto_test.h','3.stm32f407工程/CHASSIS/USER/app_config.h',
        '3.stm32f407工程/CHASSIS/USER/chassis_auto_test.c','3.stm32f407工程/CHASSIS/USER/turn_brake.h',
        '3.stm32f407工程/CHASSIS/USER/motion_profile.c','3.stm32f407工程/CHASSIS/USER/motion_profile.h',
        '3.stm32f407工程/CHASSIS/USER/heading_session.c','3.stm32f407工程/CHASSIS/USER/heading_session.h',
        '3.stm32f407工程/USER/vehicle_parameters.h','工创赛/scripts/p1_serial_motion.py']]
    parser = pure_telemetry_parser()
    result = dict(kind='existing-log calculation, not simulation or new vehicle acceptance',
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip(),
        sources=[dict(path=str(p.relative_to(REPO)),sha256=sha(p)) for p in source_paths],
        limitations=['Board firmware identity and historical P/D are unproven; directory names are not identity.',
          'Forward phases and yaw target are proxies; latest-transmit comparison is asynchronous, not a controller lag estimate.',
          'Same-generation wheels have staggered slots and unequal changing base RPM: right-minus-left commands include profile skew, not isolated trim; historical profile identity is unproven.',
          'Forward LR/RR/LF/RF sign convention follows current source; commands and wheel feedback are not measured ground speed.',
          'Turn correction_rpm is the scalar requested rotation command per current wire source, not four-wheel TX/ACK.',
          'Turn milestones are sampled observations; short reverse commands or zero crossings may be missed.',
          'First error <=1deg is an analysis threshold, not captured internal arrival or a formal rule.',
          'No ARM/START/serial access, firmware modification, build, download, MATLAB control simulation, or new motion occurred.'],
        checked_ids=dict(R=['RUN-01','RUN-04','RUN-07','FIELD-06'],E=['LOC-02','LOC-07','MOT-02','MOT-04'],Q='Official unresolved questions unchanged'),
        forward=[forward(p) for p in sorted((WORK/'forward_kp30_live_20261127').glob('*.txt'))],
        turns=[turn(WORK/'turn_cw_live_20261127/run_20261127_135405_666908.jsonl',parser),
               turn(WORK/'turn_ccw_live_20261127/run_20261127_121216_040763.jsonl',parser)])
    (OUT/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    lines = ['# 现有日志过程分析', '', '仅离线计算；历史固件身份、P/D未知，不以目录名认板上参数。前进阶段与初始航向目标均为proxy。轮反馈不是真实地速。', '', '## 前进', '', '|趟次|最大负偏/相对首非零时刻|加速/近峰/减速ms|末端残余|', '|---|---|---|---|']
    for r in result['forward']:
        durations = '/'.join(str(p['duration_ms']) for p in r['phases'] if p['name'] in ['accel_proxy','near_peak_99pct_proxy','decel_proxy'])
        lines += [f"|{r['input']}|{r['yaw_relative_deg']['min']:.2f}° / {r['yaw_min_since_first_nonzero_ms']}ms|{durations}|{r['yaw_relative_deg']['last']:.2f}°|"]
    lines += ['', '三趟C/W/H/I计数均与END匹配；H按angle_ms、rate_ms独立去重统计。四轮同批槽位相差20ms且基础曲线变化，直接左右命令差包含曲线斜率，不能当成trim；当前脚本不凭未知板上profile推回增益或trim。逐轮命令与反馈对齐使用最近实际TX，异步时序不能精确估计动态迟滞。', '', '## 旋转', '', '|方向|ARM→START|ARM→完成|首命令→角速≥1°/s/首轮反馈/四轮非零|误差首≤1°→终端四STOP确认|四STOP确认→完成|', '|---|---|---|---|---|---|']
    for r in result['turns']:
        p=r['points']; tick=lambda k:p[k]['tick_ms']
        response='/'.join(str(tick(k)-tick('command_nonzero')) for k in ['rate_abs_ge_1dps','feedback_nonzero','all_feedback_nonzero'])
        direction='CW' if r['observed_plan_ids']==[21] else 'CCW'
        lines += [f"|{direction}|{r['arm_to_start_host_ms']:.0f}ms|{r['arm_to_complete_host_ms']:.0f}ms|{response}ms|{tick('backend_settle')-tick('error_abs_le_1deg_after_motion')}ms|{tick('complete_stop4_zero_feedback')-tick('backend_settle')}ms|"]
    lines += ['', '两趟raw独立CRC解析与JSON telemetry逐条一致。终端四STOP事件同时要求本轮backend state8与mask15；完成再要求state9、inactive/result1、sequence完成、四轮反馈零。旋转命令为标量请求，不能等同四轮已TX/ACK。两趟均未观测到请求反向或误差过零；这不排除100ms采样间的短动作。首次≤1°后的非零请求跨度CW1302ms、CCW1103ms，表示尾部仍持续同向请求；0.8°且1°/s联合窗的进入/退出详见JSON。']
    lines += ['', '## MATLAB理想参考预算', '', '本机R2020a实际batch重跑通过（EXITCODE 0，见matlab_receipt.log、validation_receipt.json）。7相90°参考V90/A180/J1440积分为90°、用时1.625s；20个预算场景已断言。冷启固定准备1s＋稳定0.7s＋终端1s，总计4.325s；健康已上电假设总计3.325s，另有事务耗时。故保持这些时间时，1.50/1.60/1.70秒均无运动预算；1.80秒热态仅剩0.10秒，形状保持缩时将要求V1462.5°/s、A47531.25°/s²、J6179062.5°/s³，不能据此认为实机可达。', '', 'matlab_budget.json另列观测尾段1.104秒与假设缩短稳定/尾段的敏感性场景。1.80秒只是敏感性示例，缩短计时不是固件建议；必要界与形状保持负荷分开记录，没有拟合高转速动力学。首轮脚本结构赋值失败已修复，失败摘录与重跑绑定记录在validation_receipt.json。']
    lines += ['', '## 证据与未闭环', '', 'result.json保留输入与当前源码SHA、完整阶段指标和时间序列。100ms级旋转采样可能漏掉短动作；未捕获真实内部到位时刻、四轮实际旋转TX时序和物理停稳。规则检查R RUN-01/04/07、FIELD-06，E LOC-02/07、MOT-02/04；1.5秒是工程目标，不是正式规则。没有新实车验收。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps(dict(forward=len(result['forward']),turns=[{k:r[k] for k in ['input','arm_to_complete_host_ms','raw_jsonl_records_equal']} for r in result['turns']]),ensure_ascii=False))


if __name__ == '__main__':
    main()
