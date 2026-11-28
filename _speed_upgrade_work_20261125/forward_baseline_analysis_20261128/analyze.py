"""Reduce three existing RAM captures; no hardware, control model, or parameter search."""
from pathlib import Path
import hashlib
import json
import re
import struct
import subprocess

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
INPUT = ROOT / '工创赛/tmp/chassis-speed-trial-160'
SOURCE = '3.stm32f407工程/CHASSIS/USER/app_speed_trial160.inc'
REV = 'b503ef89'


def digest(data):
    return hashlib.sha256(data).hexdigest()


def git_bytes(path):
    return subprocess.check_output(['git', 'show', f'{REV}:{path}'], cwd=ROOT)


def wrap(value):
    return (value + 180) % 360 - 180


def decode(ram, key, fmt, count):
    data = bytes.fromhex(ram[key])
    size = struct.calcsize(fmt)
    assert len(data) % size == 0 and count <= len(data) // size
    return list(struct.iter_unpack(fmt, data))[:count], len(data) // size


def summary(points, key):
    assert points
    lo, hi = min(points, key=lambda p: p[key]), max(points, key=lambda p: p[key])
    peak = max(points, key=lambda p: abs(p[key]))
    return dict(min=lo[key], min_ms=lo['ms'], max=hi[key], max_ms=hi['ms'],
                absolute_peak=abs(peak[key]), signed_peak=peak[key], peak_ms=peak['ms'],
                first=points[0][key], last=points[-1][key],
                first_ms=points[0]['ms'], last_ms=points[-1]['ms'], count=len(points))


def analyze(stamp, profile):
    path = INPUT / f'field_swd_20261123_{stamp}.json'
    measurement = path.with_name(path.stem + '_measurement.json')
    raw = path.read_bytes()
    trace = json.loads(raw)
    count, ram = trace['counters'], trace['ram']
    commands, cc = decode(ram, 's_trial_commands', '<IIIIBBh', count['s_trial_command_count'])
    heading, hc = decode(ram, 's_trial_headings', '<IIiiI', count['s_trial_heading_count'])
    wheels, wc = decode(ram, 's_trial_wheels', '<IIiBB2x', count['s_trial_wheel_count'])
    icm, ic = decode(ram, 's_trial_icm', '<II7h2x', count['s_trial_icm_count'])
    assert not trace['duplicate_of'] and not trace['volatile_changed']
    assert count['g_chassis_auto_cause'] == count['g_safety_fault'] == count['g_rtos_fault'] == 0
    assert count['s_trial_index'] == len(profile) == 25
    groups = {}
    for row in commands:
        groups.setdefault(row[0], []).append(row)
    groups = [sorted(group, key=lambda r: r[4]) for group in groups.values()]
    assert all([row[4] for row in group] == [1, 2, 3, 4] for group in groups)
    assert all(row[5] == 7 for row in commands)
    first_group = next(i for i, group in enumerate(groups) if any(row[-1] for row in group))
    first_ms = min(row[2] for row in groups[first_group])
    target = struct.unpack('<f', bytes.fromhex(ram['s_trial_target_yaw']))[0]
    angles = {r[0]: dict(ms=r[0]-first_ms, yaw_relative_deg=wrap(r[2]/100-target), valid_mask=r[4])
              for r in heading if r[4] & 1}
    rates = {r[1]: dict(ms=r[1]-first_ms, rate_dps=r[3]/100, valid_mask=r[4])
             for r in heading if r[4] & 2}
    angles, rates = [angles[t] for t in sorted(angles)], [rates[t] for t in sorted(rates)]
    batches = []
    for index, base in enumerate(profile):
        group_index = first_group + index
        group = groups[group_index]
        assert group[0][0] == groups[first_group][0][0] + index
        # Motor signs LR/RR/LF/RF = + - + -; yaw mix = - + - +.
        trim_by_wheel = [(row[-1] * (1 if i % 2 == 0 else -1) - base[i]) *
                         (-1 if i % 2 == 0 else 1) for i, row in enumerate(group)]
        assert len(set(trim_by_wheel)) == 1, (stamp, index, trim_by_wheel)
        trim, limit = trim_by_wheel[0], min(20, min(base))
        assert abs(trim) <= limit
        assert [row[1]-group[0][1] for row in group] == [0, 20, 40, 60]
        previous_ack = max(row[3] for row in groups[group_index-1])
        batches.append(dict(profile_index=index, generation=group[0][0], base_rpm=base,
                            slot_ms=group[0][1]-first_ms, tx_ms=[r[2]-first_ms for r in group],
                            ack_ms=[r[3]-first_ms for r in group], motor_rpm=[r[-1] for r in group],
                            inferred_trim_rpm=trim, limit_rpm=limit,
                            integer_at_limit=limit > 0 and abs(trim) == limit,
                            zero_trim_capacity=limit == 0,
                            decision_time_bracket_ms=[previous_ack-first_ms, min(r[2] for r in group)-first_ms]))
    assert all(b['slot_ms']-a['slot_ms'] == 80 for a, b in zip(batches, batches[1:]))
    speeds = [sum(row)/4 for row in profile]
    high = [i for i, speed in enumerate(speeds) if speed >= max(speeds)*.99]
    zero = next(i for i in range(high[-1]+1, len(profile)) if max(profile[i]) == 0)
    cuts = [('accel', 0, high[0]), ('near_peak_99pct', high[0], high[-1]+1),
            ('decel', high[-1]+1, zero)]
    phases = []
    for name, start, end in cuts:
        t0, t1 = batches[start]['slot_ms'], batches[end]['slot_ms']
        a = [r for r in angles if t0 <= r['ms'] < t1]
        w = [r for r in rates if t0 <= r['ms'] < t1]
        phases.append(dict(name=name, start_ms=t0, end_ms=t1,
                           yaw=summary(a, 'yaw_relative_deg'), rate=summary(w, 'rate_dps'),
                           sampled_yaw_change_deg=a[-1]['yaw_relative_deg']-a[0]['yaw_relative_deg'],
                           trim_rpm=[b['inferred_trim_rpm'] for b in batches[start:end]]))
    first_trim = next(b for b in batches if b['inferred_trim_rpm'])
    first_trim = dict(first_trim, direction=('positive yaw request: left slower/right faster'
                      if first_trim['inferred_trim_rpm'] > 0 else 'negative yaw request: left faster/right slower'))
    measured = json.loads(measurement.read_bytes())
    assert measured['direction'] == 'forward'
    assert measured['forward_mm'] + measured['shortfall_mm'] == measured['boundary_mm']
    moving_angles = [r for r in angles if 0 <= r['ms'] < batches[zero]['slot_ms']]
    follow = []
    for address in range(1, 5):
        sign = 1 if address % 2 else -1
        errors = []
        for wheel in wheels:
            if wheel[3] != address or not 1000 <= wheel[0]-first_ms <= 1650:
                continue
            eligible = [c for c in commands if c[4] == address and c[2] <= wheel[0]]
            if eligible:
                command = max(eligible, key=lambda c: c[2])
                errors.append(dict(reply_ms=wheel[0]-first_ms, tx_ms=command[2]-first_ms,
                                   feedback_rpm=wheel[2]/10*sign, command_rpm=command[-1]*sign,
                                   error_rpm=(wheel[2]/10-command[-1])*sign))
        assert errors
        values = [r['error_rpm'] for r in errors]
        follow.append(dict(address=address, count=len(values), mean_rpm=sum(values)/len(values),
                           min_rpm=min(values), max_rpm=max(values), samples=errors))
    return dict(input=path.name, input_sha256=digest(raw), measurement=measured,
                measurement_sha256=digest(measurement.read_bytes()),
                image_sha256=trace['sha256'], verified_bytes=trace['verified_bytes'], counters=count,
                array_capacity=dict(commands=cc, headings=hc, wheels=wc, icm=ic),
                array_used=dict(commands=len(commands), headings=len(heading), wheels=len(wheels), icm=len(icm)),
                command_overflow=bool(count['s_trial_overflow'] & 1),
                missing_tail_command_warning=('Command overflow: later command records absent; profile batches present and checked.'
                                              if count['s_trial_overflow'] & 1 else None),
                first_nonzero_tx_absolute_ms=first_ms, target_yaw_deg=target,
                yaw_all_capture=summary(angles, 'yaw_relative_deg'),
                yaw_motion=summary(moving_angles, 'yaw_relative_deg'),
                yaw_since_first_motion=summary([r for r in angles if r['ms'] >= 0], 'yaw_relative_deg'),
                rate_since_first_motion=summary([r for r in rates if r['ms'] >= 0], 'rate_dps'),
                heading_unique=len(angles), rate_unique=len(rates),
                max_heading_gap_ms=max(b['ms']-a['ms'] for a,b in zip(angles, angles[1:])),
                max_rate_gap_ms=max(b['ms']-a['ms'] for a,b in zip(rates, rates[1:])),
                profile_first_last_tx_span_ms=batches[-1]['tx_ms'][-1],
                first_correction=first_trim, trim_peak_rpm=max(abs(b['inferred_trim_rpm']) for b in batches),
                integer_at_limit_batches=[b['profile_index'] for b in batches if b['integer_at_limit']],
                zero_capacity_batches=[b['profile_index'] for b in batches if b['zero_trim_capacity']],
                asynchronous_following_proxy=dict(window_ms=[1000,1650], wheels=follow,
                    spread_of_wheel_means_rpm=max(r['mean_rpm'] for r in follow)-min(r['mean_rpm'] for r in follow),
                    caveat='Each feedback matched to latest prior actual TX of that wheel; asynchronous samples, not simultaneous wheel differential or delay estimate.'),
                phases=phases, batches=batches, heading_samples=angles, rate_samples=rates)


def main():
    source = git_bytes(SOURCE)
    table = re.search(rb's_trial_rpm\[\]\[4\] = \{([\s\S]*?)\};', source).group(1)
    assert b'#if' not in table
    profile = [[int(x) for x in row.split(b',')] for row in re.findall(rb'\{([^{}]+)\}', table)]
    config = git_bytes('3.stm32f407工程/CHASSIS/USER/app_config.h')
    assert re.search(rb'FORWARD_HEADING_KP_RPM_PER_DEG\s+2\.75f', config)
    assert re.search(rb'FORWARD_HEADING_KD_RPM_PER_DPS\s+0\.25f', config)
    runs = [analyze(stamp, profile) for stamp in ['122813', '123035', '123312']]
    assert len({r['image_sha256'] for r in runs}) == len({r['verified_bytes'] for r in runs}) == 1
    result = dict(kind='Existing measured data reduction, no simulation and no new vehicle validation',
                  time_reference='All metric ms are relative to first nonzero command actual TX; target is captured RAM float.',
                  checked_ids=dict(R=['RUN-01','RUN-04','RUN-07','FIELD-06','PWR-01'],
                                   E=['LOC-02','LOC-07','MOT-02'], Q='Official unresolved questions unchanged'),
                  historical_source_revision=REV, historical_source_sha256=digest(source),
                  historical_config_sha256=digest(config), historical_profile=profile,
                  reference_note='RAM layouts follow the prior check_current_heading_candidates.m decoder; its profile extractor is not executed or required.',
                  provenance='Historical source/config support intended P2.75/D0.25. Three captures share verified image hash; no archived AXF hash mapping to this source is proven here.',
                  direct_measurements='RAM yaw/rate timestamps, target yaw, transmitted motor commands and user tape-measurement JSON.',
                  derived='Relative yaw, command phase boundaries, common trim recovered from four wheels and historical profile.',
                  limitations=['Profile consistency is checked across every wheel of all 25 batches; not independent proof of source-to-image identity.',
                               'integer_at_limit means rounded trim equals cap; does not prove the floating request was clipped.',
                               'decision_time_bracket is inferred from preceding ACK to next TX, not a logged controller decision.',
                               'Near-peak means base RPM >=99% maximum, not measured constant ground speed.',
                               'End yaw is final captured HWT sample, not independently measured physical stopping orientation.',
                               'First two captures have command overflow in the tail; no claim of complete stop-command history.',
                               'No new parameters, dynamics model, fitting, hardware access, or effectiveness claim.'], runs=runs)
    (OUT/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps([dict(input=r['input'], yaw=r['yaw_since_first_motion'], rate=r['rate_since_first_motion'],
                           trim_peak_rpm=r['trim_peak_rpm'], first_trim_ms=r['first_correction']['slot_ms'],
                           integer_at_limit=r['integer_at_limit_batches'], measured=r['measurement']) for r in runs], ensure_ascii=False))


if __name__ == '__main__':
    main()
