"""Reproduce the 60-case local speed and suspension stress run.

From the source root, execute:
    python tests/stress_local_speed.py

Reference result, indices 0 to 59:
    47 first pass, 11 local, 2 global fallback. All 60 passed.

Use --start 5 --count 1 to isolate the sixth case. The generator and physical
checks are shared with stress.py. Inputs include wet and dry grip coefficients,
three vehicle types, exact camera marks, closed laps and open start/stop runs.
"""
import argparse
from collections import Counter
from dataclasses import replace
import os
from unittest.mock import patch

for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'

import stress
from hilo_vehicle_dynamics.api import run
from hilo_vehicle_dynamics.suspension import preset


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start', type=int, default=0)
    parser.add_argument('--count', type=int, default=60)
    args = parser.parse_args()
    if args.start < 0 or args.count < 1:
        parser.error('Require nonnegative start and positive count.')
    counts, warnings = Counter(), Counter()

    def configured(road, settings, fps, substeps):
        cfg = replace(settings, suspension=preset(settings.profile), local_speed=True)
        p, samples, report = run(road, cfg, fps, substeps=substeps)
        steps = report['tire_checks']
        if steps[-1]['local']:
            counts['local'] += 1
        elif len(steps) > 1:
            counts['global fallback'] += 1
        else:
            counts['first pass'] += 1
        return p, samples, report

    with patch.object(stress, 'run', configured):
        for i in range(args.start, args.start+args.count):
            try:
                mode, events = stress.check(i, tires=True, subframes=True)
            except Exception:
                print(f'Failed index {i}, seed {4130+i}', flush=True)
                raise
            warnings.update(events)
    print(f'{args.count} passed', dict(counts), 'warnings', dict(warnings))


if __name__ == '__main__':
    main()
