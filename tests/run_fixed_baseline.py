"""Record a fixed Release workload on one machine. Not a portable speed gate."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
from statistics import median
import subprocess

import run_benchmark as bench

ROOT = Path(__file__).resolve().parents[1]
JOBS = {
    'grid3000': ['bench_large_scale', 'provincial_grid', '3000'],
    'grid5000': ['bench_large_scale', 'provincial_grid', '5000'],
    'route': ['bench_large_scale', 'local4', '10000'],
    'canvas': ['bench_canvas_smoke', '--hidpi=off'],
}
QT_ENV = {'QT_QPA_PLATFORM': 'offscreen', 'QT_SCALE_FACTOR': '1',
          'QT_AUTO_SCREEN_SCALE_FACTOR': '0', 'QT_SCREEN_SCALE_FACTORS': '1'}
FIXTURES = ('tests/provincial_grid_fixture.h', 'src/topology_generator.cc',
            'tests/bench_large_scale.cc', 'tests/bench/canvas_bench_runner.cc',
            'tests/ui/canvas_test_peer.cc')
CANVAS = ('drag10k_move_ms', 'drag10k_paint_ms', 'marquee10k_drag_move_ms',
          'marquee10k_drag_paint_ms', 'marquee10k_frame_p95_ms',
          'marquee10k_rel_ms', 'marquee10k_ov_paint_ms', 'marquee10k_zoom_paint_ms',
          'undo_ms', 'redo_ms')


def pairs(tokens):
    fields = {}
    for token in tokens:
        key, value = token.split('=', 1)
        if not key or not value or key in fields:
            raise ValueError(f'invalid or duplicate field: {token}')
        fields[key] = value
    return fields


def grid(output, size):
    kind, blocks, *tokens = output.strip().split(',')
    row = pairs(tokens)
    buses, conns = {3000: (300, 3837), 5000: (500, 6397)}[size]
    actual = kind, int(blocks), int(row['buses']), int(row['conns'])
    if actual != ('provincial_grid', size, buses, conns):
        raise ValueError(f'unexpected grid fixture: {actual}')
    counts = {k: int(row[k]) for k in ('routed', 'fallback', 'overlaps',
                                       'non_finite', 'bad_routes', 'bad_pins')}
    fraction = counts['routed'] / conns
    if (counts['routed'] + counts['fallback'] != conns or not .40 <= fraction <= 1
            or not math.isclose(float(row['routed_ratio']), fraction, abs_tol=1e-6)
            or any(counts[k] for k in ('overlaps', 'non_finite', 'bad_routes', 'bad_pins'))):
        raise ValueError(f'grid correctness: {counts}')
    return {'elapsed_ms': float(row['elapsed_ms'])}, counts


def route(rows):
    status = bench.validate_rows(rows, 'local4', 10000)
    if status != 'OK':
        raise ValueError(status)
    timings, counts = {}, {}
    for row in rows:
        scene = row['scene']
        if row['solver_name'] != 'LazyHananAStarSolver':
            raise ValueError(f'{scene}: wrong solver')
        expected = {'D_cold': (4, 1), 'D_drag': (1, 10)}.get(scene, (1, 200))
        if (int(row['threads']), int(row['samples'])) != expected:
            raise ValueError(f'{scene}: wrong threads or samples')
        counters = {k: int(row[k]) for k in ('valid', 'display_only', 'failed',
                                             'pending', 'unexpected_frames')}
        total = counters['valid'] + counters['display_only']
        if (not total or (scene == 'D_cold' and total != 20000)
                or counters['failed'] or counters['pending'] or counters['unexpected_frames']):
            raise ValueError(f'{scene}: invalid route counters {counters}')
        counts[scene] = counters
        for field in ('avg_ms',) if scene == 'D_cold' else ('p50_ms', 'p95_ms', 'p99_ms'):
            timings[f'{scene}.{field}'] = float(row[field])
    return timings, counts


def canvas(output):
    marker, *tokens = output.split()
    row = pairs(tokens)
    if marker != 'SMOKE_PASS' or row['dup_rehash_ok'] != '1' or int(row['marquee10k_sel']) < 500:
        raise ValueError('invalid canvas smoke result')
    times = {k: float(row[k]) for k in CANVAS}
    times['drag10k_move_plus_paint_mean_ms'] = times['drag10k_move_ms'] + times['drag10k_paint_ms']
    return times, {'marquee10k_sel': int(row['marquee10k_sel']), 'dup_rehash_ok': 1}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def machine(build, label):
    cache = (build / 'CMakeCache.txt').read_text(encoding='utf-8')
    cfg = dict(re.findall(r'^(\w+):\w+=(.*)$', cache, re.M))
    if (cfg['CMAKE_BUILD_TYPE'] != 'Release' or cfg['CMAKE_GENERATOR'] != 'Ninja'
            or Path(cfg['CMAKE_HOME_DIRECTORY']).resolve() != ROOT):
        raise ValueError('need a Ninja Release build from this checkout')

    def setting(path, name):
        value = re.search(r'set\(' + name + r'\s+"?([^"\s)]+)', path.read_text(encoding='utf-8'))
        if not value:
            raise ValueError(f'missing {name} in {path}')
        return value[1]

    compiler, = (build / 'CMakeFiles').glob('*/CMakeCXXCompiler.cmake')
    qt = Path(cfg['Qt5Core_DIR']) / 'Qt5CoreConfigVersion.cmake'
    cpu = platform.processor() or platform.machine()
    if platform.system() == 'Linux':
        names = re.findall(r'^model name\s*:\s*(.+)$', Path('/proc/cpuinfo').read_text(), re.M)
        if names:
            cpu = names[0]
    return {'label': label, 'cpu': cpu, 'logical_cpus': os.cpu_count(), 'os': platform.platform(),
            'compiler': setting(compiler, 'CMAKE_CXX_COMPILER_ID'),
            'compiler_version': setting(compiler, 'CMAKE_CXX_COMPILER_VERSION'),
            'flags': [cfg['CMAKE_CXX_FLAGS'], cfg['CMAKE_CXX_FLAGS_RELEASE']],
            'qt': setting(qt, 'PACKAGE_VERSION'), 'qt_env': QT_ENV}


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT).decode().strip()


def measure(job, binary, log, sample):
    command = [str(binary), *JOBS[job][1:]]
    if job == 'route':
        status, peak, rows = bench.run(command, 900, log)
    else:
        status, peak = bench.run_process(command, 900, log, {**os.environ, **QT_ENV})
    sample.update(process=status, peak_working_mib=peak)
    if status != 'OK':
        raise ValueError(f'{job}: {status}; see {log} and raw stdout')
    if job == 'route':
        timings, checks = route(rows)
    else:
        raw = log.with_suffix('.stdout').read_text(encoding='utf-8')
        timings, checks = canvas(raw) if job == 'canvas' else grid(raw, int(command[-1]))
    if not all(math.isfinite(t) and t >= 0 for t in timings.values()):
        raise ValueError(f'{job}: invalid timing')
    sample.update(checks=checks, timings_ms=timings)


def summary(samples):
    values = {}
    for sample in samples:
        if sample['round'] == 0:
            continue
        for name, value in sample['timings_ms'].items():
            values.setdefault(sample['job'] + '.' + name, []).append(value)
    return {name: {'median': median(v), 'min': min(v), 'max': max(v)}
            for name, v in values.items()}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('output', type=Path, help='new directory, preferably outside the checkout')
    parser.add_argument('--machine', required=True, help='stable non-sensitive reference machine label')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--rounds', type=int, choices=range(3, 11), default=5)
    group.add_argument('--smoke', action='store_true', help='one diagnostic pass; no baseline')
    args = parser.parse_args(argv)
    build, output = args.build.resolve(), args.output.resolve()
    host = machine(build, args.machine)
    head = git('rev-parse', 'HEAD')
    dirty = bool(git('status', '--porcelain'))
    if dirty and not args.smoke:
        parser.error('commit changes before recording a baseline')
    binaries = {cmd[0]: build / (cmd[0] + ('.exe' if os.name == 'nt' else ''))
                for cmd in JOBS.values()}
    output.mkdir(parents=True)  # never mix runs, including retries of failed runs
    subprocess.run(['cmake', '--build', str(build), '--target', *binaries], check=True)
    report = {'schema': 1, 'started_utc': datetime.now(timezone.utc).isoformat(),
              'machine': host, 'git_head': head, 'dirty': dirty,
              'binaries_sha256': {k: digest(v) for k, v in binaries.items()},
              'fixtures_sha256': {k: digest(ROOT / k) for k in FIXTURES},
              'commands': JOBS, 'samples': [], 'status': 'incomplete'}
    rounds = [1] if args.smoke else range(args.rounds + 1)
    report['requested_rounds'] = 1 if args.smoke else args.rounds
    try:
        for rnd in rounds:
            for job, cmd in JOBS.items():
                print(rnd, job, flush=True)
                log = output / f'{rnd}-{job}.log'
                sample = {'round': rnd, 'job': job, 'log': log.name}
                report['samples'].append(sample)
                measure(job, binaries[cmd[0]], log, sample)
        if not args.smoke and (head != git('rev-parse', 'HEAD') or git('status', '--porcelain')
                               or report['binaries_sha256'] != {k: digest(v) for k, v in binaries.items()}):
            raise ValueError('source or binaries changed during measurement')
        if not args.smoke:
            report['summary_ms'] = summary(report['samples'])
        report['status'] = 'smoke' if args.smoke else 'complete'
    except (OSError, ValueError, KeyError) as error:
        report['error'] = str(error)
        raise
    finally:
        (output / 'run.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc))
