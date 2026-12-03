import math
from enum import StrEnum, auto

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_ENGAGE_BUFFER = int(1 / DT_CTRL)


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._long_engaged_counter = 0
    self._long_no_gas_counter = 0
    self._lat_engaged_counter = 0

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    # On a Tesla, longActive stays True through a gas override (controlsd) and openpilot's accel is still sent (the
    # panda's Tesla-only longitudinal_allowed_on_gas), so the DECEL limit stays armed through the override. Only the
    # +accel limit belongs to the driver while gas is pressed: its own buffer resets on the override and re-arms on
    # release. Elsewhere longActive drops on gas and both counters reset, so this matches upstream's check except on
    # the 1-2 frames at gas onset before controlsd's longActive=False arrives, where it is (only) more lenient.
    self._long_engaged_counter = self._long_engaged_counter + 1 if sm['carControl'].longActive else 0
    self._long_no_gas_counter = self._long_no_gas_counter + 1 if sm['carControl'].longActive and not CS.gasPressed else 0
    excessive_long_actuation = ((self._long_no_gas_counter > MIN_ENGAGE_BUFFER and accel_calibrated > ACCEL_MAX * 2) or
                                (self._long_engaged_counter > MIN_ENGAGE_BUFFER and accel_calibrated < ACCEL_MIN * 2))

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # A loose mount can give a false yaw rate, so the steering angle must agree. Both need a valid paramsd roll and angle offset
    steering_lateral_accel = (CS.vEgo ** 2 * sm['controlsState'].curvature) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)
    steering_agrees = roll_compensated_lateral_accel * steering_lateral_accel > 0 and abs(steering_lateral_accel) > ISO_LATERAL_ACCEL

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._lat_engaged_counter = self._lat_engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed and sm['vehicleParameters'].valid else 0
    if self._lat_engaged_counter > MIN_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2 and steering_agrees:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type
