"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

model_reset_replay's helpers that need no model run: the desire it rebuilds from the log, the settle and drift metrics,
and the executed-steering chain that bounds a hand-back's transient (controlsd's curvature limits, then the Tesla
angle limits, which cap lateral jerk at 3.6 m/s^3). Importing the tool must not touch the process environment: the
test runner reuses its workers.
"""
import importlib
import os
import sys
import unittest

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.tesla.interface import CarInterface
from openpilot.cereal import log
from openpilot.tools.sunnypilot.vtb import model_reset_replay as mrr

MAX_LATERAL_JERK = 3.6   # m/s^3, Tesla's AngleSteeringLimitsVM


class TestDesire(unittest.TestCase):
  def test_lane_change_starting_sets_the_direction(self):
    LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
    self.assertEqual(mrr._desire_from_meta(LCS.laneChangeStarting, LCD.left, 0, 0), (log.Desire.laneChangeLeft, 0))
    self.assertEqual(mrr._desire_from_meta(LCS.laneChangeStarting, LCD.right, 0, 0), (log.Desire.laneChangeRight, 0))
    self.assertEqual(mrr._desire_from_meta(LCS.off, LCD.left, 0, 0), (log.Desire.none, 0))

  def test_a_turn_repulses_every_turn_repulse_frames(self):
    self.assertEqual(mrr._desire_from_meta(0, 0, 1, 0), (log.Desire.turnLeft, 1))
    self.assertEqual(mrr._desire_from_meta(0, 0, 2, 5), (log.Desire.turnRight, 6))
    self.assertEqual(mrr._desire_from_meta(0, 0, 1, mrr.TURN_REPULSE - 1), (log.Desire.none, mrr.TURN_REPULSE))


class TestMetrics(unittest.TestCase):
  def test_latest_takes_the_message_at_or_before(self):
    series = (np.array([10, 20, 30]), ["a", "b", "c"])
    self.assertEqual(mrr._latest(series, 25), "b")
    self.assertEqual(mrr._latest(series, 30), "c")
    self.assertEqual(mrr._latest(series, 5), "a")          # before the first: the first
    self.assertIsNone(mrr._latest((np.array([], dtype=np.int64), []), 5))

  def test_band_has_a_floor(self):
    self.assertEqual(mrr._band(np.zeros(10), 0.05), 0.05)
    self.assertAlmostEqual(mrr._band(np.arange(10, dtype=float), 0.05), 1.0)
    self.assertEqual(mrr._band(np.array([1.0]), 0.05), 0.05)

  def test_settle(self):
    t = np.arange(0, 6, 0.05)
    self.assertEqual(mrr._settle(t, np.zeros_like(t), 0.1, 6.0), 0.)          # never outside
    err = np.where(t < 1.0, 1.0, 0.0)
    settled = mrr._settle(t, err, 0.1, 6.0)
    assert settled is not None
    self.assertAlmostEqual(settled, 1.0, places=6)                              # inside from 1 s to the end
    self.assertIsNone(mrr._settle(t, err, 0.1, 1.5))                            # tracked < SETTLE_HOLD past it
    self.assertIsNone(mrr._settle(t, np.ones_like(t), 0.1, 6.0))                # never settles

  def test_open_loop_drift_of_a_constant_curvature_error(self):
    t = np.arange(0, 3.0001, 0.01)
    v = np.full_like(t, 20.0)
    heading, offset = mrr._open_loop_drift(t, v, np.full_like(t, 1e-3))
    self.assertAlmostEqual(heading[-1], 20.0 * 1e-3 * 3.0, places=6)            # v * dk * t
    self.assertAlmostEqual(offset[-1], 0.5 * 20.0 ** 2 * 1e-3 * 3.0 ** 2, delta=0.02)


class TestExecutedSteering(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.steer = mrr.Steering(CarInterface.get_non_essential_params("TESLA_MODEL_3"))

  def test_the_car_limits_the_executed_step(self):
    # a hand-back's worst shape: the model's curvature jumps. What the car executes ramps at the lateral-jerk limit
    t_model = np.arange(0, 3, 0.05)
    curv = np.where(t_model >= 0.5, 0.01, 0.0)
    car_t = np.arange(-1, 5, DT_CTRL)
    ex = self.steer.execute(t_model, curv, car_t, np.full_like(car_t, 15.0), 0.0, 0.0, 3.0)
    accel = ex['executed'] * ex['v'] ** 2
    step = self.steer.params.STEER_STEP * DT_CTRL                                # the car controller's period
    self.assertLessEqual(float(np.abs(np.diff(accel)).max()), MAX_LATERAL_JERK * step * 1.01)
    self.assertAlmostEqual(float(accel[-1]), 0.01 * 15.0 ** 2, places=3)         # and still gets there
    self.assertGreater(float(ex['t'][np.argmax(accel >= 0.9 * accel[-1])]), 0.5)

  def test_rate_limit_falls_with_speed_and_is_unbounded_without_angle_limits(self):
    self.assertGreater(self.steer.rate_limit(15.0), self.steer.rate_limit(30.0))
    self.assertEqual(mrr._limits(structs.CarParams(brand="toyota")), (None, None))   # a torque-steered brand


class TestImport(unittest.TestCase):
  def test_importing_the_tool_leaves_the_environment_alone(self):
    before = dict(os.environ)
    sys.modules.pop(mrr.__name__, None)
    try:
      importlib.import_module(mrr.__name__)
    finally:
      sys.modules[mrr.__name__] = mrr
    self.assertEqual(dict(os.environ), before)


if __name__ == "__main__":
  unittest.main()
