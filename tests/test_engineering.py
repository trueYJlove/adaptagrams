"""Regression coverage for benchmark reporting and repository gates."""
from contextlib import redirect_stdout
import csv
import io
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import run_benchmark as bench

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import check_repo_redlines as gate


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


class LayersTest(unittest.TestCase):
    def test_quoted_and_reverse_headers(self):
        self.assertTrue(gate.ROUTER_FORBIDDEN_INC.search('#include "QFile"'))
        self.assertTrue(gate.CORE_FORBIDDEN_INC.search('#include "QtGui/QPainter"'))
        self.assertTrue(gate.reverse_include('src/demo.cc', '#include "canvas/core/canvas_model.h"'))
        self.assertTrue(gate.reverse_include('src/demo.cc', '#include "../tests/test_assert.h"'))
        self.assertFalse(gate.reverse_include('modules/canvas_widgets/demo.cc',
                                              '#include "localroute/layered_layout.h"'))

    def test_target_edges(self):
        clean = ['local_router|Threads::Threads|src/demo.cc',
                 'canvas_core|Qt5::Core;local_router|src/canvas_model.cc']
        self.assertFalse(list(gate.check_target_graph(clean)))
        for bad in ['local_router|wrapper_to_ui|src/demo.cc',
                    'canvas_core|canvas_render|src/demo.cc',
                    'canvas_app|canvas_widgets|../tests/demo.cc']:
            self.assertTrue(list(gate.check_target_graph(clean + [bad])))

    def test_msvc_ninja_paths(self):
        # Ninja uses the same deps headings for .obj; drive letters and path
        # separators differ, and paths may include spaces.
        title = r'CMakeFiles\local_router.dir\src\x.cc.obj: #deps 1, deps mtime 1 (VALID)'
        lines = [title, r'    C:\Program Files\Qt\include\QtCore\QFile']
        found = list(gate.check_compiled_deps(lines, gate.ROOT, {'local_router'}))
        self.assertEqual(len(found), 1)
        self.assertIn('forbidden Qt dependency', found[0])
        clean = [title, r'    C:\Program Files\MSVC\include\vector']
        self.assertFalse(list(gate.check_compiled_deps(clean, gate.ROOT, {'local_router'})))

    def test_indirect_headers(self):
        title = 'CMakeFiles/local_router.dir/src/a.cc.o: #deps 2, deps mtime 1 (VALID)'
        for path in ['modules/canvas_widgets/canvas_widget.h', 'tests/demo.h',
                     'external/QtCore/QFile']:
            lines = [title, '    ' + str(gate.ROOT / path)]
            self.assertTrue(list(gate.check_compiled_deps(lines, gate.ROOT, {'local_router'})))
        clean = [title, '    ' + str(gate.ROOT / 'include/localroute/layered_layout.h')]
        self.assertFalse(list(gate.check_compiled_deps(clean, gate.ROOT, {'local_router'})))
        self.assertTrue(list(gate.check_compiled_deps([], gate.ROOT, {'local_router'})))


if __name__ == '__main__':
    unittest.main()
