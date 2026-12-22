"""Regression coverage for benchmark reporting and repository gates."""
from contextlib import redirect_stderr, redirect_stdout
import csv
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import run_benchmark as bench
import run_fixed_baseline as fixed

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import check_canvas_tests as canvas
import check_complexity as complexity
import check_format as fmt
import check_repo_redlines as gate
import check_windows_release as windows


class WindowsReleaseTest(unittest.TestCase):
    def test_native_exit_and_exact_markers(self):
        builtin, synthetic = windows.NATIVE_MARKERS
        both = builtin + b'\r\n' + synthetic + b'\r\n'
        with mock.patch.object(sys, 'stdout'), mock.patch.object(subprocess, 'run') as run:
            run.return_value = subprocess.CompletedProcess([], 0, both)
            windows.check_native('test_canvas_ui.exe')
            self.assertEqual(run.call_args.args[0], ['test_canvas_ui.exe', '--windows-fidelity-only'])
            self.assertEqual(run.call_args.kwargs['env']['QT_QPA_PLATFORM'], 'windows')
            for invalid in (builtin, synthetic, both + both, b'prefix ' + both,
                            both.replace(b'platform=windows', b'platform=offscreen'),
                            both.replace(b'Release', b'Debug'), both.replace(b'5.12.11', b'5.15')):
                run.return_value = subprocess.CompletedProcess([], 0, invalid)
                with self.assertRaises(RuntimeError):
                    windows.check_native('test_canvas_ui.exe')
            run.return_value = subprocess.CompletedProcess([], 1, both)
            with self.assertRaises(subprocess.CalledProcessError):
                windows.check_native('test_canvas_ui.exe')

    def test_native_save_recovery_requires_its_own_marker(self):
        marker = b'WINDOWS_SAVE_RECOVERY_PASS qt=5.12.11 platform=windows\r\n'
        with mock.patch.object(sys, 'stdout'), mock.patch.object(subprocess, 'run') as run:
            run.return_value = subprocess.CompletedProcess([], 0, marker)
            windows.check_native_save_recovery('test_canvas_ui.exe')
            self.assertEqual(run.call_args.args[0],
                             ['test_canvas_ui.exe', '--windows-save-recovery-only'])
            self.assertEqual(run.call_args.kwargs['env']['QT_QPA_PLATFORM'], 'windows')
            for invalid in (b'', marker + marker,
                            marker.replace(b'platform=windows', b'platform=offscreen'),
                            marker.replace(b'5.12.11', b'5.15'),
                            b'\r\n'.join(windows.NATIVE_MARKERS)):
                run.return_value = subprocess.CompletedProcess([], 0, invalid)
                with self.assertRaises(RuntimeError):
                    windows.check_native_save_recovery('test_canvas_ui.exe')
            run.return_value = subprocess.CompletedProcess([], 1, marker)
            with self.assertRaises(subprocess.CalledProcessError):
                windows.check_native_save_recovery('test_canvas_ui.exe')

    def test_reject_corrupt_sdk_before_extraction(self):
        with tempfile.TemporaryDirectory() as root, mock.patch.object(subprocess, 'run') as run:
            def download(command, **kwargs):
                self.assertEqual(command[0], 'curl.exe')
                command[command.index('--output') + 1].write_bytes(b'not a Qt archive')
            run.side_effect = download
            with self.assertRaisesRegex(RuntimeError, 'SHA-256'):
                windows.install_qt(Path(root) / 'sdk')
            self.assertEqual(run.call_count, 1)


class BenchmarkTest(unittest.TestCase):
    def check_process(self, script, expected, timeout=10):
        # Launch a real child without relying on Unix shebangs on Windows.
        popen = subprocess.Popen

        def launch(_args, **kwargs):
            return popen([sys.executable, '-c', script], **kwargs)

        with tempfile.TemporaryDirectory() as path:
            with mock.patch.object(subprocess, 'Popen', launch), redirect_stdout(io.StringIO()):
                result = bench.main(['stub', path, '--modes', 'local1', '--scales', '64'],
                                    timeout=timeout)
            report = Path(path) / 'benchmark_results'
            self.assertIn(expected, report.with_suffix('.md').read_text(encoding='utf-8'))
            with report.with_suffix('.csv').open(encoding='utf-8') as f:
                self.assertEqual({r['process_status'] for r in csv.DictReader(f)}, {expected})
            self.assertEqual(result, int(expected != 'OK'))

    @unittest.skipUnless(os.environ.get('LOCALROUTE_BENCH_EXE'), 'requires bench_large_scale')
    def test_small_grid_and_profile_rounds(self):
        with tempfile.TemporaryDirectory() as path, redirect_stdout(io.StringIO()):
            exe = os.environ['LOCALROUTE_BENCH_EXE']
            args = ['--scales', '64', '--modes']
            drag = [exe, str(Path(path) / 'drag')] + args
            profile = [exe, path] + args
            self.assertEqual(bench.main(drag + ['local4', 'async']), 0)
            self.assertEqual(bench.main(profile + ['profile4', '--rounds', '2']), 0)
            for rnd in (1, 2):
                lines = Path(path) / f'round-{rnd}' / 'profile4-64-lines.csv'
                with lines.open(encoding='utf-8') as f:
                    rows = list(csv.DictReader(f))
                self.assertEqual(len(rows), 128)
                for field in ('setup_ms', 'graph_ms', 'search_ms', 'other_ms'):
                    self.assertGreater(sum(float(row[field]) for row in rows), 0)

    def test_duplicate_matrix_entry(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            bench.main(['stub', '.', '--scales', '64', '64'])

    def test_settled_without_poll(self):
        rows = [dict.fromkeys(bench.FIELDS, '1') for _ in bench.SCENES['async']]
        for scene, row in zip(sorted(bench.SCENES['async']), rows):
            row.update(scene=scene, blocks='64', solver_name='async_owner')
            if scene == 'settle_poll_A':
                row.update(dict.fromkeys(bench.FIELDS[5:], 'NA'))
                row['samples'] = '0'
        self.assertEqual(bench.validate_rows(rows, 'async', 64), 'OK')
        self.assertEqual(bench.validate_rows(rows[:-1], 'async', 64), 'MISSING_SCENE')
        next(r for r in rows if r['scene'] == 'cold_poll')['samples'] = '0'
        self.assertEqual(bench.validate_rows(rows, 'async', 64), 'BAD_VALUE')

    def test_completion_and_errors(self):
        cold = ','.join(['solver', '64', 'D_cold'] + ['1'] * (len(bench.FIELDS) - 3))
        good = repr(cold + '\n' + cold.replace('D_cold', 'D_drag'))
        self.check_process(f'print({good})', 'OK')
        self.check_process('raise SystemExit(2)', 'ERROR(2)')
        self.check_process(f'print({cold!r})', 'MISSING_SCENE')
        self.check_process('import time; time.sleep(30)', 'TIMEOUT', timeout=.15)
        self.check_process(f'print({good}); print("short,row")', 'BAD_COLUMNS')
        self.check_process(f'print({good}.replace(",1,", ",nan,", 1))', 'BAD_VALUE')
        self.check_process(f'print({good}); print({cold!r})', 'BAD_SCENE')


class FixedBaselineTest(unittest.TestCase):
    grid = ('provincial_grid,3000,buses=300,conns=3837,elapsed_ms=40,routed=3058,'
            'fallback=779,routed_ratio=0.796977,overlaps=0,non_finite=0,bad_routes=0,bad_pins=0')

    def test_grid_accounting_and_geometry(self):
        self.assertEqual(fixed.grid(self.grid, 3000)[0]['elapsed_ms'], 40)
        for bad in ('bad_pins=1', 'fallback=780', 'routed_ratio=0.2', 'buses=500'):
            key = bad.split('=')[0]
            row = ','.join(bad if item.startswith(key + '=') else item
                           for item in self.grid.split(','))
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                fixed.grid(row, 3000)

    def test_drag_and_cold_route_integrity(self):
        rows = []
        for scene in sorted(bench.SCENES['local4']):
            row = dict.fromkeys(bench.FIELDS, '0')
            row.update(scene=scene, solver_name='LazyHananAStarSolver', threads='1',
                       blocks='10000', samples='200', valid='100')
            if scene == 'D_cold':
                row.update(threads='4', samples='1', valid='19928', display_only='72')
            if scene == 'D_drag':
                row.update(samples='10', valid='20')
                drag = row
            rows.append(row)
        self.assertEqual(fixed.route(rows)[1]['D_cold']['display_only'], 72)
        for key in ('unexpected_frames', 'samples', 'failed', 'pending'):
            with self.subTest(key=key), mock.patch.dict(drag, {key: '1'}), self.assertRaises(ValueError):
                fixed.route(rows)

    def test_canvas_and_nonfinite_timings(self):
        line = 'SMOKE_PASS marquee10k_sel=2197 dup_rehash_ok=1 ' + ' '.join(
            f'{name}=2' for name in fixed.CANVAS)
        with tempfile.TemporaryDirectory() as path, mock.patch.object(
                bench, 'run_process', return_value=('OK', '')):
            log = Path(path) / 'canvas.log'
            raw = log.with_suffix('.stdout')
            sample = {}
            raw.write_text(line)
            fixed.measure('canvas', Path('stub'), log, sample)
            self.assertEqual(sample['timings_ms']['drag10k_move_plus_paint_mean_ms'], 4)
            for bad in (line.replace('2197', '0'), line.replace('=2 ', '=nan ', 1),
                        line + ' dup_rehash_ok=1'):
                raw.write_text(bad)
                with self.assertRaises(ValueError):
                    fixed.measure('canvas', Path('stub'), log, {})

    @mock.patch.object(fixed, 'machine', return_value={})
    @mock.patch.object(fixed, 'git', return_value='')
    @mock.patch.object(fixed, 'digest', return_value='sha256')
    @mock.patch.object(subprocess, 'run')
    def test_round_order_and_failed_runs(self, *_):
        def fake_measure(job, binary, log, sample):
            sample['timings_ms'] = {'time': sample['round'] or 100}

        with tempfile.TemporaryDirectory() as path, redirect_stdout(io.StringIO()):
            dest = Path(path) / 'report'
            args = ['build', str(dest), '--machine', 'test', '--rounds', '3']
            with mock.patch.object(fixed, 'measure', fake_measure):
                fixed.main(args)
            report = json.loads((dest / 'run.json').read_text())
            self.assertEqual([s['job'] for s in report['samples']], list(fixed.JOBS) * 4)
            self.assertEqual(report['summary_ms']['canvas.time'], {'min': 1, 'median': 2, 'max': 3})
            with self.assertRaises(FileExistsError):
                fixed.main(args)
            args[1] = str(Path(path) / 'failure')
            with mock.patch.object(bench, 'run_process', return_value=('ERROR(1)', '')):
                with self.assertRaises(ValueError):
                    fixed.main(args)
            failed = json.loads((Path(args[1]) / 'run.json').read_text())
            self.assertEqual(failed['status'], 'incomplete')
            self.assertNotIn('summary_ms', failed)


class ComplexityGateTest(unittest.TestCase):
    @staticmethod
    def _fn(name, ccn, start_line=2):
        return complexity.FuncMetric(
            name=name,
            long_name=f'{name}(int)',
            ccn=ccn,
            nloc=ccn,
            start_line=start_line,
            end_line=start_line + ccn,
        )

    def test_new_and_normal_function_limits(self):
        self.assertEqual(
            complexity.evaluate_file_ratchet(
                'src/a.cc', [], [self._fn('NewOk', 50)], ['void NewOk(int) {}']
            ),
            [],
        )
        bad_new = complexity.evaluate_file_ratchet(
            'src/a.cc', [], [self._fn('NewBad', 51)], ['void NewBad(int) {}']
        )
        self.assertEqual(len(bad_new), 1)
        self.assertIn('NewBad', bad_new[0])

        self.assertEqual(
            complexity.evaluate_file_ratchet(
                'src/a.cc',
                [self._fn('GrowOk', 35)],
                [self._fn('GrowOk', 50)],
                ['void GrowOk(int) {}'],
            ),
            [],
        )
        bad_grow = complexity.evaluate_file_ratchet(
            'src/a.cc',
            [self._fn('GrowBad', 35)],
            [self._fn('GrowBad', 51)],
            ['void GrowBad(int) {}'],
        )
        self.assertEqual(len(bad_grow), 1)
        self.assertIn('35 -> 51', bad_grow[0])

    def test_oversized_ratchet_and_escape_hatch(self):
        self.assertEqual(
            complexity.evaluate_file_ratchet(
                'src/a.cc',
                [self._fn('Big', 120)],
                [self._fn('Big', 120)],
                ['void Big(int) {}'],
            ),
            [],
        )
        self.assertEqual(
            complexity.evaluate_file_ratchet(
                'src/a.cc',
                [self._fn('Big', 120)],
                [self._fn('Big', 90)],
                ['void Big(int) {}'],
            ),
            [],
        )
        bad = complexity.evaluate_file_ratchet(
            'src/a.cc',
            [self._fn('Big', 120)],
            [self._fn('Big', 121)],
            ['void Big(int) {}'],
        )
        self.assertEqual(len(bad), 1)
        self.assertIn('120 -> 121', bad[0])

        # Reasoned escape hatch suppresses; empty reason does not.
        lines_ok = ['// complexity-ok: cohesive D4 state table', 'void Big(int) {}']
        self.assertEqual(
            complexity.evaluate_file_ratchet(
                'src/a.cc',
                [self._fn('Big', 120)],
                [self._fn('Big', 121, start_line=2)],
                lines_ok,
            ),
            [],
        )
        lines_empty = ['// complexity-ok:', 'void Big(int) {}']
        self.assertEqual(
            len(
                complexity.evaluate_file_ratchet(
                    'src/a.cc',
                    [self._fn('Big', 120)],
                    [self._fn('Big', 121, start_line=2)],
                    lines_empty,
                )
            ),
            1,
        )

    def test_main_since_exit_codes(self):
        base_fn = [self._fn('Big', 80)]
        cur_ok = [self._fn('Big', 80)]
        cur_bad = [self._fn('Big', 85)]
        with mock.patch.object(complexity, 'changed_files', return_value=['src/a.cc']), \
                mock.patch.object(complexity, 'base_source', return_value='base'), \
                mock.patch.object(complexity, 'read_current', return_value='cur'):
            with mock.patch.object(
                complexity, 'analyze_source', side_effect=[cur_ok, base_fn]
            ), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                self.assertEqual(complexity.main(['--since', 'BASE']), 0)
            with mock.patch.object(
                complexity, 'analyze_source', side_effect=[cur_bad, base_fn]
            ), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                self.assertEqual(complexity.main(['--since', 'BASE']), 1)


class FormatTest(unittest.TestCase):
    @unittest.skipUnless(shutil.which('git'), 'format checks require a Git checkout')
    def test_added_ranges(self):
        with tempfile.TemporaryDirectory() as path, mock.patch.object(fmt, 'ROOT', Path(path)):
            fmt.git('init', '-q')
            src = Path(path) / 'nested'
            src.mkdir()
            target = src / 'with spaces.cc'
            target.write_text('int a;\nint b;\nint c;\n')
            removed = src / 'removed.h'
            removed.write_text('int a;\n')
            fmt.git('add', '.')
            base = fmt.git('write-tree').decode().strip()
            target.write_text('int a;\nint x;\nint c;\n')
            removed.unlink()
            (src / 'new.h').write_text('int d;\nint e;\n')
            fmt.git('add', 'nested/new.h')
            self.assertEqual(dict(fmt.candidates(base)), {
                'nested/new.h': ['--lines=1:2'],
                'nested/with spaces.cc': ['--lines=2:2']})

    def test_summary_preserves_failures(self):
        output = io.StringIO()
        files = [('sample.cc', ['--lines=3:7'])]
        result = subprocess.CompletedProcess([], 1, stderr=b'first error\nsecond error\n')
        with mock.patch.object(fmt, 'candidates', return_value=files), \
                mock.patch.object(subprocess, 'check_output', return_value='version 18.1.4'), \
                mock.patch.object(subprocess, 'run', return_value=result) as run, \
                redirect_stdout(output), redirect_stderr(output):
            self.assertEqual(fmt.main(['--summary']), 1)
            self.assertIn('--lines=3:7', run.call_args[0][0])
            self.assertIn('first error', output.getvalue())
            self.assertNotIn('second error', output.getvalue())
            self.assertIn('1 failed / 1 checked', output.getvalue())


class CanvasGateTest(unittest.TestCase):
    def test_missing_disabled_or_misrouted_group(self):
        tests = []
        for name in sorted(canvas.REQUIRED):
            env = ["QT_QPA_PLATFORM=offscreen"]
            if name.endswith(("_1x", "_2x")):
                env.append(f"QT_SCALE_FACTOR={name[-2]}")
            tests.append({"name": name,
                          "command": ["test_canvas_ui", *canvas.UI_ARGUMENTS.get(name, [])],
                          "properties": [{"name": "ENVIRONMENT", "value": env}]})
        canvas.check_tests(tests)
        item = next(t for t in tests if t["name"] == "qt.ui_annotation_links")
        with self.assertRaisesRegex(ValueError, "Missing CTest entries"):
            canvas.check_tests([t for t in tests if t is not item])
        for change in ({"command": []}, {"command": ["test_canvas_ui"]},
                       {"properties": [{"name": "DISABLED", "value": True}]}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                canvas.check_tests([dict(t, **change) if t is item else t for t in tests])


class LayersTest(unittest.TestCase):
    def test_quoted_and_reverse_headers(self):
        self.assertTrue(gate.ROUTER_FORBIDDEN_INC.search('#include "QFile"'))
        self.assertTrue(gate.CORE_FORBIDDEN_INC.search('#include "QtGui/QPainter"'))
        self.assertTrue(gate.reverse_include('src/demo.cc', '#include "canvas/core/canvas_model.h"'))
        self.assertTrue(gate.reverse_include('src/demo.cc', '#include "../tests/test_assert.h"'))
        self.assertFalse(gate.reverse_include('modules/canvas_widgets/demo.cc',
                                              '#include "localroute/layered_layout.h"'))

    def test_root_and_quoted_edges(self):
        # The root owns both L0 and the legitimate test executables.
        with tempfile.TemporaryDirectory() as path, mock.patch.object(sys, 'argv', ['gate']):
            root = Path(path)
            (root / 'src').mkdir()
            (root / 'tests').mkdir()
            (root / 'tests/demo.h').touch()
            cmake = root / 'CMakeLists.txt'
            cmake.write_text('add_executable(test_unit tests/demo.cc)\n', encoding='utf-8')
            with mock.patch.object(gate, 'ROOT', root), redirect_stdout(io.StringIO()):
                self.assertEqual(gate.main(), 0)
                cmake.write_text('target_sources(local_router PRIVATE\n  tests/demo.cc)\n'
                                 'target_include_directories(local_router PRIVATE\n'
                                 '  "${CMAKE_SOURCE_DIR}/tests")\n', encoding='utf-8')
                (root / 'src/output.cc').write_text('#include "QtWidgets/QWidget"\n'
                                                    '#include "../tests/demo.h"\n',
                                                    encoding='utf-8')
                (root / 'README.md').write_text(gate.BANNED_BRAND, encoding='utf-8')
                errors = io.StringIO()
                with redirect_stderr(errors):
                    self.assertEqual(gate.main(), 1)
                self.assertEqual(errors.getvalue().count('production target local_router'), 2)
                for marker in ('README.md:1:', 'output.cc:1: L0', 'output.cc:2: reverse'):
                    self.assertIn(marker, errors.getvalue())

    def test_target_edges(self):
        router = f'local_router|Threads::Threads|{gate.ROOT}|src/demo.cc|{gate.ROOT}/include'
        base = gate.ROOT / 'modules/canvas_core'
        core = f'canvas_core|Qt5::Core;local_router|{base}|src/canvas_model.cc|include'
        self.assertFalse(list(gate.check_target_graph([router, core])))
        for row, error in [
                (router.replace('Threads::Threads', 'wrapper_to_ui'), 'disallowed target'),
                (core.replace('local_router', 'canvas_render'), 'disallowed target'),
                (core.replace('src/canvas_model.cc', '../../tests/demo.cc'), 'test source'),
                (core.replace('src/canvas_model.cc', '../canvas_widgets/x.cc'), 'reverse source'),
                (core + ';../../tests', 'reverse include'),
                (core + ';../canvas_widgets', 'reverse include'),
                (core + r';C:\Qt\include\QtGui', 'forbidden Qt include'),
                ('unknown|invalid', 'invalid production target')]:
            with self.subTest(row=row):
                records = [row] if row.startswith('local_router|') else [router, row]
                errors = list(gate.check_target_graph(records))
                self.assertEqual(len(errors), 1)
                self.assertIn(error, errors[0])

    def test_partial_ninja_build(self):
        first = 'CMakeFiles/local_router.dir/src/a.cc.o'
        second = 'CMakeFiles/local_router.dir/src/sub dir/b.cc.o'
        moc = 'modules/core/CMakeFiles/canvas_core.dir/autogen/mocs_compilation.cpp.o'
        graph = [obj + ': CXX_COMPILER' for obj in (first, second, moc)]
        graph.append('CMakeFiles/test_unit.dir/tests/test.cc.o: CXX_COMPILER')
        valid = ': #deps 1, deps mtime 1 (VALID)'
        deps = [first + valid, '    include/localroute/x.h', moc + valid,
                '    include/localroute/x.h', 'CMakeFiles/local_router.dir/old.o' + valid]

        def errors(records, targets):
            return list(gate.check_compiled_deps(records, gate.ROOT,
                                                 {'local_router', 'canvas_core'}, targets))

        for records in (deps, deps + [second + valid.replace('VALID', 'STALE')]):
            found = errors(records, graph)
            self.assertEqual(len(found), 1)
            self.assertIn(second, found[0])
        full = deps + [second + valid, '    include/localroute/x.h']
        self.assertFalse(errors(full, graph))
        self.assertIn(moc, errors([line for line in full if moc not in line], graph)[0])
        self.assertIn('no production objects', errors(full, [graph[0]])[0])

    def test_msvc_ninja_paths(self):
        # Ninja uses the same deps headings for .obj; drive letters and path
        # separators differ, and paths may include spaces.
        title = r'CMakeFiles\local_router.dir\src\x.cc.obj: #deps 1, deps mtime 1 (VALID)'
        graph = ['CMakeFiles/local_router.dir/src/x.cc.obj: CXX_COMPILER__local_router']
        lines = [title, r'    C:\Program Files\Qt\include\QtCore\QFile']
        found = list(gate.check_compiled_deps(lines, gate.ROOT, {'local_router'}, graph))
        self.assertEqual(len(found), 1)
        self.assertIn('forbidden Qt dependency', found[0])
        clean = [title, r'    C:\Program Files\MSVC\include\vector']
        self.assertFalse(list(gate.check_compiled_deps(clean, gate.ROOT, {'local_router'}, graph)))

    def test_indirect_headers(self):
        title = 'CMakeFiles/local_router.dir/src/a.cc.o: #deps 2, deps mtime 1 (VALID)'
        graph = ['CMakeFiles/local_router.dir/src/a.cc.o: CXX_COMPILER__local_router']
        for path in ['modules/canvas_widgets/canvas_widget.h', 'tests/demo.h',
                     'external/QtCore/QFile']:
            lines = [title, '    ' + str(gate.ROOT / path)]
            self.assertTrue(list(gate.check_compiled_deps(lines, gate.ROOT, {'local_router'}, graph)))
        clean = [title, '    ' + str(gate.ROOT / 'include/localroute/layered_layout.h')]
        self.assertFalse(list(gate.check_compiled_deps(clean, gate.ROOT, {'local_router'}, graph)))
        self.assertTrue(list(gate.check_compiled_deps([], gate.ROOT, {'local_router'}, graph)))


if __name__ == '__main__':
    unittest.main()
