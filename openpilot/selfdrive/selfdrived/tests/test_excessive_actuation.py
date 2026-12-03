"""
ExcessiveActuationCheck with longitudinal control kept active through a gas override.

On a Tesla, controlsd keeps CC.longActive True while the driver presses the gas (dzid26's "Long control
active on gas override") and the panda keeps accepting openpilot's accel (longitudinal_allowed_on_gas).
Upstream's long-engaged buffer (#39384) assumed longActive drops on override. These tests pin the merge:
  - the +accel limit is the driver's while gas is pressed: no +accel verdict then, and its 1 s buffer re-arms
    after release;
  - the DECEL limit stays armed through the override (openpilot is still commanding accel), as before the sync;
  - with no gas, both limits trip after the engage buffer.
A false positive here latches the PERSISTENT Offroad_ExcessiveActuation alert, so over-triggering matters.
"""
import unittest
from types import SimpleNamespace

from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from openpilot.selfdrive.selfdrived.helpers import (
  ExcessiveActuationCheck, ExcessiveActuationType, MIN_ENGAGE_BUFFER, MIN_EXCESSIVE_ACTUATION_COUNT,
)

# Enough frames to pass the engage buffer and then the excessive-actuation counter, with margin.
TRIP_FRAMES = MIN_ENGAGE_BUFFER + MIN_EXCESSIVE_ACTUATION_COUNT + 5


def _sm(long_active=True, lat_active=False):
  return {
    'carControl': SimpleNamespace(longActive=long_active, latActive=lat_active),
    'vehicleParameters': SimpleNamespace(roll=0.0, valid=True),
    'controlsState': SimpleNamespace(curvature=0.0),
  }


def _cs(accel, gas_pressed=False):
  # aEgo agrees with the IMU so device_motion_valid holds; straight line so lateral never trips.
  return SimpleNamespace(gasPressed=gas_pressed, aEgo=accel, vEgo=20.0, steeringPressed=False)


def _pose(accel):
  return SimpleNamespace(acceleration=SimpleNamespace(x=accel), angular_velocity=SimpleNamespace(yaw=0.0))


class TestExcessiveActuationGasOverride(unittest.TestCase):
  def _run(self, check, frames, accel, gas_pressed=False, long_active=True):
    verdicts = []
    for _ in range(frames):
      verdicts.append(check.update(_sm(long_active), _cs(accel, gas_pressed), _pose(accel)))
    return verdicts

  def test_excessive_decel_trips_after_buffer(self):
    check = ExcessiveActuationCheck()
    verdicts = self._run(check, TRIP_FRAMES, ACCEL_MIN * 2 - 1.0)
    first = next(i for i, v in enumerate(verdicts) if v is not None)
    self.assertEqual(verdicts[first], ExcessiveActuationType.LONGITUDINAL)
    # Never before the engage buffer has elapsed AND the counter has filled.
    self.assertGreater(first, MIN_ENGAGE_BUFFER + MIN_EXCESSIVE_ACTUATION_COUNT - 1)

  def test_excessive_accel_trips_without_gas(self):
    check = ExcessiveActuationCheck()
    assert ExcessiveActuationType.LONGITUDINAL in self._run(check, TRIP_FRAMES, ACCEL_MAX * 2 + 1.0)

  def test_no_accel_verdict_while_gas_pressed(self):
    # Driver flooring it: the +accel is the driver's, not openpilot's.
    check = ExcessiveActuationCheck()
    self.assertTrue(all(v is None for v in self._run(check, TRIP_FRAMES * 3, ACCEL_MAX * 2 + 1.0, gas_pressed=True)))

  def test_decel_limit_stays_armed_through_gas_override(self):
    # openpilot's accel is still transmitted during the override on a Tesla, so an excessive decel is still its.
    check = ExcessiveActuationCheck()
    verdicts = self._run(check, TRIP_FRAMES, ACCEL_MIN * 2 - 1.0, gas_pressed=True)
    assert ExcessiveActuationType.LONGITUDINAL in verdicts

  def test_accel_buffer_rearms_after_gas_release(self):
    check = ExcessiveActuationCheck()
    # Long engaged well past the buffer, then a gas override, then release into an excessive +accel.
    self._run(check, MIN_ENGAGE_BUFFER * 2, 0.0)
    self._run(check, 50, 1.0, gas_pressed=True)
    verdicts = self._run(check, TRIP_FRAMES, ACCEL_MAX * 2 + 1.0)
    first = next(i for i, v in enumerate(verdicts) if v is not None)
    # Without the re-arm this would trip after MIN_EXCESSIVE_ACTUATION_COUNT frames, not after the buffer.
    self.assertGreater(first, MIN_ENGAGE_BUFFER + MIN_EXCESSIVE_ACTUATION_COUNT - 1)

  def test_decel_buffer_rearms_after_disengage(self):
    # upstream's #39384 buffer: dropping longActive resets it, so a re-engage gets the full 1 s again
    check = ExcessiveActuationCheck()
    self._run(check, MIN_ENGAGE_BUFFER * 2, 0.0)
    self._run(check, 5, 0.0, long_active=False)
    verdicts = self._run(check, TRIP_FRAMES, ACCEL_MIN * 2 - 1.0)
    first = next(i for i, v in enumerate(verdicts) if v is not None)
    self.assertGreater(first, MIN_ENGAGE_BUFFER + MIN_EXCESSIVE_ACTUATION_COUNT - 1)

  def test_no_verdict_when_long_inactive(self):
    check = ExcessiveActuationCheck()
    self.assertTrue(all(v is None for v in self._run(check, TRIP_FRAMES, ACCEL_MIN * 2 - 1.0, long_active=False)))


if __name__ == "__main__":
  unittest.main()
