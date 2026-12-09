from pathlib import Path
import argparse
import binascii
import json


def crc_valid(line):
    prefix, comma, checksum = line.rpartition(b',')
    if not comma or len(checksum) != 4:
        return False
    try:
        return binascii.crc_hqx(prefix + b',', 0xFFFF) == int(checksum, 16)
    except ValueError:
        return False


def parse_records(data):
    keys = []
    turns = []
    for raw_line in data.splitlines():
        line = raw_line.strip()
        if not (line.startswith((b'KEY1,', b'TURN1,')) and crc_valid(line)):
            continue
        values = line.rpartition(b',')[0].decode('ascii').split(',')
        if values[0] == 'KEY1' and len(values) == 18:
            keys.append({'tick': int(values[1]), 'event': int(values[2]), 'plan': int(values[3]),
                         'start_tick': int(values[4]), 'p_milli': int(values[5]), 'd_milli': int(values[6])})
        elif values[0] == 'TURN1' and len(values) == 3:
            start_tick, done_tick = map(int, values[1:])
            elapsed = (done_tick - start_tick) & 0xFFFFFFFF
            turns.append({'start_tick': start_tick, 'done_tick': done_tick,
                          'elapsed_ms': elapsed, 'meets_750ms_target': elapsed <= 750})
    return {'key_events': keys, 'turns': turns,
            'measurement_limit': 'device tick interval from accepted PC13 event to validated completion state; physical rotation acceptance remains field evidence'}


def main():
    parser = argparse.ArgumentParser(description='Summarize passive CW90 monitor KEY1/TURN1 records')
    parser.add_argument('raw', type=Path)
    args = parser.parse_args()
    print(json.dumps(parse_records(args.raw.read_bytes()), indent=2))

if __name__ == '__main__':
    main()
