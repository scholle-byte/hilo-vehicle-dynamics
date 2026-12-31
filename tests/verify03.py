"""Run a repeatable local QA pass using Python 3.10+, NumPy and Blender 4.3.

python tests/verify03.py
python tests/verify03.py --baseline ../HILO-Vehicle-Dynamics-0.2.0.zip --strips ../data

The optional data directory must contain lag_edges.npy and coast_edges.npy.
Pass only trusted add-on code. The install test uses temporary Blender user paths.
Each Blender test starts from factory settings and writes no user preferences.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import zipfile


def main():
    if not __debug__:
        raise RuntimeError('Keep Python assertions enabled.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--blender', default='blender', help='Blender executable')
    parser.add_argument('--baseline', type=Path)
    parser.add_argument('--strips', type=Path)
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument('--skip-blender', action='store_true')
    scope.add_argument('--installer-only', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1',
               PYTHONDONTWRITEBYTECODE='1')
    env.pop('PYTHONOPTIMIZE', None)
    tests, failures = [], []

    def check(name, *cmd):
        tests.append(name)
        print(f'\n[ {name} ]', flush=True)
        result = subprocess.run(cmd, cwd=root, env=env)
        if result.returncode:
            failures.append(name)
            print('FAILED', name, result.returncode, flush=True)

    if not args.installer_only:
        check('Python', sys.executable, '-m', 'unittest', 'discover', '-s', 'tests')
        benchmark = [sys.executable, 'tests/benchmark03.py']
        if args.baseline:
            benchmark.extend(['--baseline', args.baseline.resolve(strict=True)])
        if args.strips:
            benchmark.extend(['--strips', args.strips.resolve(strict=True)])
        check('Motion benchmarks', *benchmark)
    if not args.skip_blender:
        with TemporaryDirectory(prefix='hilo03_') as folder:
            stage = Path(folder).resolve()
            for resource in ('CONFIG', 'SCRIPTS', 'DATAFILES'):
                private = stage / resource.lower()
                private.mkdir()
                env['BLENDER_USER_'+resource] = str(private)
            target = stage / 'HILO-Vehicle-Dynamics-0.3.1.zip'
            check('Package', sys.executable, 'build_addon.py', target)
            with zipfile.ZipFile(target) as package:
                assert package.testzip() is None
                assert all(n.endswith('.py') and n.startswith('hilo_vehicle_dynamics/')
                           for n in package.namelist())
            launch = [args.blender, '--background', '--factory-startup', '--threads', '1',
                      '--disable-autoexec', '--python-exit-code', '1', '--python']
            check('Installer', *launch, root/'tests'/'check_installer03.py', '--', target)
            if not args.installer_only:
                for path in sorted((root/'tests').glob('blender_*.py')):
                    check(path.name, *launch, path, '--', target)
    print(json.dumps(dict(passed=[t for t in tests if t not in failures], failed=failures)))
    if failures:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
