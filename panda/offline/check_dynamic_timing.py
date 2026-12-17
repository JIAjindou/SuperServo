"""Timing-only tests. No route submission or intervention in the simulation."""
import unittest
from unittest.mock import Mock, patch

import numpy as np
from cameras import models_for
from live import Live
from scenarios import Scenario


class DynamicTiming(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = models_for('dynamic')['CTC']

    def test_profile_and_reset(self):
        for options, duration, factor in [
            ({}, .9, 1.),
            (dict(gate_rise_s=1.35, realtime_factor=.08), 1.35, .08),
        ]:
            with self.subTest(options=options):
                run = Live(self.model, task='dynamic', **options)
                for trial in range(2):
                    run.reset()
                    self.assertEqual(run.dt, .002)
                    self.assertEqual(run.realtime_factor, factor)
                    scene = run.scenario
                    self.assertIsNone(scene.onset)
                    self.assertEqual(scene.gate_rise_s, duration)
                    scene.onset = 0.
                    for u in (0., .25, .5, .75, 1., 1.1):
                        run.d.time = u * duration
                        scene.apply(self.model, run.d)
                        t = min(1., u)
                        expected = .24 + .155 * t*t*(3-2*t)
                        self.assertAlmostEqual(run.d.mocap_pos[0, 2], expected)

    def test_wall_clock_only(self):
        for rate in (1., .08):
            run = Live(self.model, task='dynamic', realtime_factor=rate)
            run.stop = Mock()
            run.stop.is_set.side_effect = [False, True]
            with patch('live.time.perf_counter', return_value=0.):
                run.run()
            run.stop.wait.assert_called_once_with(.002 / rate)
            self.assertEqual(run.dt, .002)

    def test_invalid_durations(self):
        for value in (0., -1., np.nan, np.inf):
            with self.assertRaises(ValueError):
                Scenario('dynamic', gate_rise_s=value)
        for value in (0., .001, -1., 2., np.nan, np.inf):
            with self.assertRaises(ValueError):
                Live(self.model, task='dynamic', realtime_factor=value)


if __name__ == '__main__':
    unittest.main()
