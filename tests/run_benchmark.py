"""Run the Release matrix with process-isolated timeouts; write CSV and a readable report."""
import argparse
import csv
import ctypes as ct
import math
import os
import subprocess
import sys
import time
from ctypes import wintypes as wt
from pathlib import Path

FIELDS = 'solver_name,blocks,scene,threads,samples,avg_ms,p50_ms,p95_ms,p99_ms,max_ms,valid,display_only,failed,solver_calls,retries,window_p99,window_max,unexpected_frames,reused,simple,pending,query_ms,setup_ms,graph_ms,search_ms,validation_ms,other_ms,invalid_attempts,collision_attempts,capped_attempts,coincident,buried,invalid_candidate,collision,budget'.split(',')

# Keep this contract in sync with the return points in bench_large_scale.cc.
SCENES = {
    'local1': {'D_cold', 'D_drag'},
    'local4': {'D_cold', 'D_drag', 'A', 'B20', 'B50', 'C'},
    'legacy4': {'D_cold'},
    'profile4': {'D_cold'},
    'async': {'first_interactive_proxy', 'async_full', 'owner_A_proxy',
              'settled_A', 'owner_B20_proxy', 'settled_B20', 'cold_poll',
              'settle_poll_A', 'settle_poll_B20'},
}


def validate_rows(rows, mode, blocks):
    """Require one complete, numeric row per scene; allow absent route stats."""
    seen = set()
    for row in rows:
        scene = row['scene']
        if scene in seen or scene not in SCENES[mode]:
            return 'BAD_SCENE'
        seen.add(scene)
        if not row['solver_name'] or row['blocks'] != str(blocks):
            return 'BAD_IDENTITY'
        # A settle can complete before its first poll. This is the only
        # valid zero-sample timing row; PrintRow emits NA for all timings.
        idle = scene in {'settle_poll_A', 'settle_poll_B20'} and row['samples'] == '0'
        no_routes = row['valid'] == 'NA'
        if no_routes and scene in {'D_cold', 'async_full', 'cold_poll'}:
            return 'BAD_COUNTERS'
        for field in FIELDS[3:]:
            value = row[field]
            if (idle and field in FIELDS[5:10]) or (no_routes and field in FIELDS[10:]):
                if value != 'NA':
                    return 'BAD_VALUE'
                continue
            try:
                number = float(value) if field.endswith('_ms') else int(value)
                if not math.isfinite(number) or number < 0:
                    return 'BAD_VALUE'
                if not number and (field == 'threads' or (field == 'samples' and not idle)):
                    return 'BAD_VALUE'
            except (ValueError, OverflowError):
                return 'BAD_VALUE'
    if seen != SCENES[mode]:
        return 'MISSING_SCENE'
    return 'OK'


if os.name == 'nt':
    class Counters(ct.Structure):
        _fields_ = [('cb', wt.DWORD), ('faults', wt.DWORD), ('peak', ct.c_size_t),
                    ('working', ct.c_size_t)] + [(f'n{i}', ct.c_size_t) for i in range(6)]

    info = ct.WinDLL('psapi').GetProcessMemoryInfo
    info.argtypes = [wt.HANDLE, ct.POINTER(Counters), wt.DWORD]
    info.restype = wt.BOOL


def run_process(args, limit, log, env=None):
    """Keep raw process evidence even for a timeout or a failed native gate."""
    peak = 0
    with log.open('wb') as err, log.with_suffix('.stdout').open('wb') as out:
        with subprocess.Popen(args, stdout=out, stderr=err, cwd=log.parent, env=env) as proc:
            start = time.monotonic()
            if os.name == 'nt':
                while proc.poll() is None:
                    m = Counters()
                    m.cb = ct.sizeof(m)
                    if info(wt.HANDLE(int(proc._handle)), ct.byref(m), m.cb):
                        peak = max(peak, m.peak)
                    if time.monotonic() - start >= limit:
                        proc.kill()
                        proc.wait()
                        status = 'TIMEOUT'
                        break
                    time.sleep(.05)
                else:
                    status = 'OK' if not proc.returncode else f'ERROR({proc.returncode})'
            else:
                rss_scale = 1 if sys.platform == 'darwin' else 1024
                while True:
                    pid, wait_status, rusage = os.wait4(proc.pid, os.WNOHANG)
                    if pid != 0:
                        peak = max(peak, int(rusage.ru_maxrss * rss_scale))
                        rc = os.waitstatus_to_exitcode(wait_status)
                        proc.returncode = rc
                        status = 'OK' if not rc else f'ERROR({rc})'
                        break
                    if time.monotonic() - start >= limit:
                        proc.kill()
                        _, _, rusage = os.wait4(proc.pid, 0)
                        peak = max(peak, int(rusage.ru_maxrss * rss_scale))
                        proc.returncode = -9
                        status = 'TIMEOUT'
                        break
                    time.sleep(.05)
    return status, round(peak / 2**20, 2) if peak else ''


def run(args, limit, log):
    status, peak = run_process(args, limit, log)
    with log.with_suffix('.stdout').open(encoding='utf-8') as out:
        rows = []
        try:
            for values in csv.reader(out, strict=True):
                if len(values) != len(FIELDS):
                    if status == 'OK':
                        status = 'BAD_COLUMNS'
                    continue
                rows.append(dict(zip(FIELDS, values)))
        except (csv.Error, UnicodeDecodeError):
            if status == 'OK':
                status = 'BAD_CSV'
    return status, peak, rows


def main(argv=None, timeout=900):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('exe', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--rounds', type=int, default=1, choices=range(1, 11))
    p.add_argument('--scales', type=int, nargs='+', default=[1000, 3000, 5000, 10000])
    p.add_argument('--modes', nargs='+', choices=['local1', 'local4', 'async', 'legacy4', 'profile4'],
                   default=['local1', 'local4'])
    a = p.parse_args(argv)
    if len(set(a.scales)) != len(a.scales) or len(set(a.modes)) != len(a.modes):
        p.error('use --rounds to repeat a scale or mode')
    failed = False
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'benchmark_results.csv').open('w', newline='', encoding='utf-8') as f:
        cols = ['round', 'mode', 'process_status', 'peak_working_mib'] + FIELDS
        w = csv.DictWriter(f, cols)
        w.writeheader()
        peak_src = (
            'Windows peak working set'
            if os.name == 'nt'
            else 'POSIX child max RSS (wait4 ru_maxrss)'
        )
        report = ['# Local Orthogonal Router Release benchmark', '',
                  f'Seed 42; same input per scale. Peak is per process, sampled using {peak_src}.', '',
                  '| Round | Blocks | Mode | Scene | Process | Threads | Samples | P99 ms | Max ms | Valid / display / failed | Unexpected frames | Peak MiB |',
                  '|---:|---:|---|---|---|---:|---:|---:|---:|---|---:|---:|']
        for rnd in range(1, a.rounds + 1):
            artifacts = out if a.rounds == 1 else out / f'round-{rnd}'
            artifacts.mkdir(exist_ok=True)
            for n in sorted(a.scales):
                for mode in a.modes:
                    prefix = out / f'{rnd}-{n}-{mode}.log'
                    try:
                        status, peak, rows = run(
                            [str(a.exe.resolve()), mode, str(n), str(artifacts)], timeout, prefix)
                    except OSError as exc:
                        prefix.write_text(str(exc), encoding='utf-8')
                        status, peak, rows = 'PROCESS_ERROR', '', []
                    if status == 'OK':
                        status = validate_rows(rows, mode, n)
                    failed |= status != 'OK'
                    print(rnd, n, mode, status, flush=True)
                    for row in rows or [{'blocks': n, 'scene': 'no completed scene'}]:
                        w.writerow({'round': rnd, 'mode': mode, 'process_status': status,
                                    'peak_working_mib': peak, **row})
                        counts = '/'.join(str(row.get(k, '-')) for k in ['valid', 'display_only', 'failed'])
                        report.append(f"| {rnd} | {n} | {mode} | {row['scene']} | {status} | "
                                      f"{row.get('threads','-')} | {row.get('samples','-')} | {row.get('p99_ms','-')} | "
                                      f"{row.get('max_ms','-')} | {counts} | {row.get('unexpected_frames','-')} | {peak} |")
                    f.flush()
                    (out / 'benchmark_results.md').write_text('\n'.join(report) + '\n', encoding='utf-8')
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
