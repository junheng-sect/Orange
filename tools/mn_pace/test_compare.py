"""离线对照工具回归。无需 ROS、地图文件或独立的模拟工作区。"""
import json
from pathlib import Path
import tempfile
import unittest

from tools.mn_pace import compare


class ComparisonTests(unittest.TestCase):
    def test_profiles_for_home_and_transfer(self):
        with tempfile.TemporaryDirectory() as folder:
            pnc = compare.compile_probe(Path(folder))
            for pace, car, follow in (
                (compare.Pace(), (.30, .30), (.45, .40)),
                (compare.Pace('fast', 4, 4), (.60, .60), (.90, .80)),
                (compare.Pace('fast', 4, 4, True), (.60, .30), (.90, .40)),
                (compare.Pace('motion'), (.30, .30), (.45, .40)),
            ):
                with self.subTest(pace=pace):
                    for home in (True, False):
                        limits = compare.reset_car(pnc, (0, 0, 0), (1, 0, 0), pace, home)
                        self.assertEqual(limits, car)
                    cfg = pace.follow_config(compare.CFG)
                    self.assertEqual((cfg['follow_max_vel'], cfg['follow_max_acc']), follow)

    def test_replay_preserves_profile_and_final_stop(self):
        pace = compare.Pace('fast', 4, 4)
        calls = []

        def drive(start, goal, trial, selected, *, home=False, overlap=False):
            self.assertEqual(selected, pace)
            calls.append((home, overlap))
            return dict(seconds=10., end=goal, xy=goal[:2], stop_m=0., stop_deg=0.,
                        credit=float(overlap), peak_v=.4, follow_m=.02)

        def fly(kind, distance, trial, selected):
            return dict(seconds=2., peak_v=.3, peak_acc=.3, early_s=0.,
                        overshoot=0., error_m=0.)

        row, legs = compare.replay(15, 0, 'S4C4', pace, drive, fly)
        self.assertEqual(calls, [(True, False)] + [(False, True)] * 3 + [(False, False)])
        self.assertEqual(len(legs), 15)
        self.assertEqual(row['home_s'], 10.)
        self.assertEqual(row['inspection_s'], 4 * 10. + 15 * (2. + .5))

    def test_matrix_and_velocity_only_case(self):
        cases = dict(compare.scenarios())
        self.assertEqual(len(cases), 16)
        self.assertEqual(cases['velocity'], compare.Pace('fast', 4, 0, True))
        self.assertEqual(cases['S4C4'].car_profile, 'c4')

    def test_rejects_mixed_or_incomplete_traces(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 's0').mkdir()
            for pace, reason in ((compare.Pace(), '档位'), (compare.Pace('fast'), '升降轨迹')):
                (root / 's0/trace.json').write_text(json.dumps(dict(pace=pace.as_dict(), rows=[])))
                with self.assertRaisesRegex(ValueError, reason):
                    compare.aircraft_model(root)
