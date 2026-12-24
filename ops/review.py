"""Offline replay of saved, stationary PB11 captures. Does not access a serial port."""
import argparse
import csv
import hashlib
from pathlib import Path
import tempfile

from verify import build, rawset, run


def evaluate(exe, folder, skip):
    binary = folder / 'PB11.bin'
    rows = rawset(folder)
    if not 0 <= skip < len(rows) - 31 or binary.stat().st_size != len(rows) * 38:
        raise ValueError('check skip count or missing/incomplete frames')
    with (folder/'OPS.csv').open(encoding='utf-8') as f:
        decoded = list(csv.DictReader(f))[skip:]
    samples = rows[skip:]
    values = run(exe, samples)
    if (len(values) != len(samples) or values[-1][10] != len(samples)
            or values[-1][9] != 1 or any(values[-1][11:]) or not values[-1][0]):
        raise ValueError('invalid frame, segment break or stale bias')
    for v, r in zip(values, decoded):
        if v[3] != int(r['seq']) or v[6] != round(float(r['yaw_deg'])*1000):
            raise ValueError('raw file and CSV do not match')
    # Unwrap differences, including a possible crossing of -180 / +180.
    def trace(col):
        total = 0
        for a, b in zip(values, values[1:]):
            total += ((b[col] - a[col] + 180000) % 360000) - 180000
            yield total / 1000
    raw = list(trace(6))
    fixed = list(trace(7))
    print('file', binary, 'SHA256', hashlib.sha256(binary.read_bytes()).hexdigest())
    print(f'offset={skip} frames={len(values)} duration={(samples[-1][0]-samples[0][0])/1000:.3f}s '
          f'seq={values[0][3]}..{values[-1][3]} valid_bias={sum(i[0] for i in values)}')
    print(f'net_raw={raw[-1]:+.3f} deg net_corrected={fixed[-1]:+.3f} deg '
          f'max_corrected_excursion={max(map(abs,fixed)):.3f} deg')
    print('Zero motion is assumed from the selected capture. No independent ground truth.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--skip', type=int, default=0, help='skip initial frames before cold start')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder)/'replay.exe'
        build(exe)
        evaluate(exe, args.folder, args.skip)
