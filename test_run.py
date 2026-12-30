"""从仓库外调用命令行，核对输出和失败分支。"""
import csv
import json
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

SCRIPT = Path(__file__).resolve().with_name("run.py")


class Pipeline(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def launch(self, *args, success=True):
        result = subprocess.run([sys.executable, '-X', 'utf8', str(SCRIPT), '--out', 'demo', *args],
                                cwd=self.root, capture_output=True, encoding='utf8')
        self.assertEqual(result.returncode == 0, success, result.stderr)
        return result

    def test_default(self):
        self.launch()
        out = self.root/'demo'
        info = json.loads((out/'summary.json').read_text())
        self.assertEqual(info['nodes'], [66,28,6])
        self.assertEqual(info['duration_s'],22.8)
        self.assertEqual(info['control_points'],26)
        self.assertLessEqual(info['speed_bound_mps'],2)
        self.assertLessEqual(info['accel_bound_mps2'],1.5)
        self.assertNotIn('__DATA__',(out/'flight.html').read_text(encoding='utf8'))

    def test_custom(self):
        (self.root/'demo').mkdir()
        (self.root/'demo/keep').write_text('keep')
        self.launch('--scene','doors','--start','6','8','6','--goal','53','31','6',
                    '--speed','1','--accel','1','--hz','17')
        out = self.root/'demo-2'
        with (out/'trajectory.csv').open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(float(rows[0]['x_m']),1.3)
        self.assertEqual(float(rows[-1]['x_m']),10.7)
        self.assertAlmostEqual(float(rows[1]['t_s']),1/17)
        self.assertEqual(float(rows[-1]['speed_mps']),0)
        for field in ['speed_mps','accel_mps2']:
            self.assertLessEqual(max(float(q[field]) for q in rows),1)
        self.assertTrue((self.root/'demo/keep').exists())

    def test_refusal(self):
        for args in [('--scene','blocked'),('--spacing','1'),('--speed','0'),('--start','0','0','0')]:
            with self.subTest(args=args):
                self.launch(*args,success=False)
                self.assertFalse((self.root/'demo').exists())


if __name__ == '__main__':
    unittest.main()
