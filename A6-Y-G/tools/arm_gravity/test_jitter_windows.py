"""Offline tests for report selection independent of any particular session."""
import csv
from pathlib import Path
import tempfile
import unittest

import numpy as np

from analyze_teaching_jitter import hold_windows, write_summary


class JitterWindowTests(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(0., 5., .004)

    def axis(self, cmd, actual, keep=slice(None)):
        sent = np.array([self.t, cmd, np.ones_like(self.t)])[:, keep]
        feedback = np.array([self.t, actual, np.gradient(actual, self.t)])[:, keep]
        return dict(master=feedback, actual=feedback, sent=sent, raw=sent, safe=sent)

    def test_stationary_feedback_does_not_imply_an_oscillation(self):
        axis = self.axis(self.t*0, self.t*0)
        windows = hold_windows(axis, 5.)
        self.assertEqual(len(windows), 1)
        with tempfile.TemporaryDirectory() as tmp:
            holds = write_summary(Path(tmp), [axis]*7, [('full', 0., 5.), *windows])
            self.assertEqual(holds[windows[0][0]], (0., ''))
            with (Path(tmp)/'metrics.csv').open(encoding='utf-8-sig') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 14)
            self.assertTrue(all(not r['j4_peak_hz'] for r in rows))

    def test_moving_or_incomplete_intervals_are_not_holds(self):
        self.assertEqual(hold_windows(self.axis(self.t, self.t), 5.), [])
        self.assertEqual(hold_windows(self.axis(self.t*0, self.t*0), .5), [])
        # Each uninterrupted fragment lasts less than the required 0.6 s.
        keep = (self.t % .5) < .45
        self.assertEqual(hold_windows(self.axis(self.t*0, self.t*0, keep), 5.), [])

    def test_holds_are_distinct_and_ranked_by_measured_excursion(self):
        cmd = np.clip(self.t-1., 0., 2.)
        feedback = cmd + np.where(self.t>3., .02, .004)*np.sin(2*np.pi*5*self.t)
        windows = hold_windows(self.axis(cmd, feedback), 5.)
        self.assertEqual(len(windows), 2)
        self.assertGreaterEqual(windows[0][1], 3.)
        self.assertLessEqual(windows[1][2], 1.)
        for _, start, end in windows:
            self.assertAlmostEqual(end-start, .6)
            self.assertLessEqual(np.ptp(cmd[(self.t>=start) & (self.t<end)]), .0004)
