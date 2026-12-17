import unittest

import numpy as np

from audit_coverage import coverage, later_heights, validation
from terrain import SIZE, WIDTH


class TestCoverage(unittest.TestCase):
    def test_counts_use_separate_denominators(self):
        region, live, fresh, known = np.array([
            [1, 1, 1, 1, 0], [1, 0, 1, 0, 0],
            [1, 0, 0, 0, 0], [1, 1, 0, 0, 1]], dtype=bool)
        stats = coverage(region, live, fresh, known)
        self.assertEqual(stats['blind_filled_pct'], 50.)
        self.assertEqual(stats['added_pct'], 25.)
        self.assertEqual(stats['net_pp'], 0.)
        self.assertIsNone(coverage(~region, known, known, known)['blind_filled_pct'])

    def test_delayed_reprojection_and_history(self):
        times = np.arange(6)*.1
        poses = np.repeat(np.eye(4)[None], len(times), axis=0)
        poses[1:, 0, 3] = .1
        poses[1:, 2, 3] = .05
        live = np.full((len(times), SIZE), np.nan)
        age = live.copy()
        j = WIDTH+3
        live[1:, j] = [1., -.45, .8, -.44, -.46]
        age[1:, j] = [.1, 0., .1, 0., 0.]
        first, stable = later_heights(times, poses, live, age, .5)
        self.assertAlmostEqual(first[0, j+1], -.4)
        self.assertAlmostEqual(stable[0, j+1], -.4)
        self.assertEqual(np.isfinite(first).sum(), 1)
        live[-1, j] = -.1
        self.assertTrue(np.isnan(later_heights(times, poses, live, age, .5)[1]).all())

    def test_fallback_is_not_an_observation(self):
        report = validation(np.array([-.38, 0., np.nan, -.38]),
                            np.array([np.nan, 0., 1., .1]),
                            np.array([False, True, True, True]))
        self.assertEqual(report['checked'], 2)
        self.assertEqual(report['filled_and_within_10cm_pct'], 33.33)
        self.assertEqual(report['within_10cm_pct'], 50.)
        self.assertEqual(report['gained_vs_ground'], 1)
        self.assertEqual(report['lost_vs_ground'], 1)

    def test_high_recall_includes_unfilled_cells(self):
        report = validation(np.array([-.38, -.38, .2, .2, np.nan]),
                            np.array([.2, np.nan, .2, np.nan, .2]),
                            np.array([True, False, True, False, True]))
        self.assertEqual(report['raised_checked'], 1)
        self.assertEqual(report['raised_seen'], 2)
        self.assertEqual(report['raised_recall_pct'], 50.)
        self.assertEqual(report['raised_good_pct'], 50.)
        self.assertEqual(report['flat_false_raised_pct'], 50.)
        self.assertEqual(report['all_mae_cm'], 29.)
        empty = validation(np.array([np.nan]), np.array([.2]), np.array([True]))
        self.assertIsNone(empty['raised_recall_pct'])
        self.assertIsNone(empty['all_mae_cm'])
