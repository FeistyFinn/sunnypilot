"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The offline tools name the MADS button behind each lkas tap (mads_events.LkasSourceAttributor): the multi-finger screen
gesture or a right scroll-wheel tilt mapped to MADS. Checked against the real carstate_ext: the attributor, fed the same
frames, must name the button carstate_ext actually raised the event for, and never credit a tilt on Personality, a
seat-switch frame (mux 0 reuses the tilt bits) or a stale press.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP
from openpilot.tools.sunnypilot.vtb.mads_events import (SOURCE_BOTH, SOURCE_SCREEN, SOURCE_TILT, SOURCE_UNKNOWN, SOURCE_WINDOW_S,
                                                       LkasSourceAttributor, MadsEventDetector)

ButtonType = structs.CarState.ButtonEvent.Type
PACKER = CANPacker("tesla_model3_vehicle")
SW_OFF, SW_ON = 1, 2
OFF, PERSONALITY, MADS = ScrollTiltFunction.OFF, ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS
FINGERS = {0: MadsScreenButtonType.OFF, 3: MadsScreenButtonType.THREE_FINGER, 5: MadsScreenButtonType.FIVE_FINGER}


def touch(n: int):
  addr, dat, bus = PACKER.make_can_msg("UI_status2", 1, {"UI_activeTouchPoints": n})
  return addr, dat, bus


def switch(left=SW_OFF, right=SW_OFF, mux=1):
  values = {"VCLEFT_switchStatusIndex": mux, "VCLEFT_swcRightTiltLeft": left, "VCLEFT_swcRightTiltRight": right}
  addr, dat, bus = PACKER.make_can_msg("VCLEFT_switchStatus", 1, values)
  return addr, dat, bus


def car_start(left: int, right: int, fingers: int):
  fingerprint = gen_empty_fingerprint()
  fingerprint[1][0x3DF] = fingerprint[1][0x3C2] = 8
  CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.TESLA_MODEL_3, fingerprint, [], False, False, False)
  params = {"TeslaMadsScreenButton": FINGERS[fingers], "TeslaRightScrollTiltLeft": left, "TeslaRightScrollTiltRight": right}
  setup_interfaces(CarInterface, CP, CP_SP, [{k: str(v)} for k, v in params.items()])
  return CP, CP_SP


class Car:
  """carstate_ext (the device's code) and the attributor fed the same frames: one update = one carState"""

  def __init__(self, left: int, right: int, fingers: int, configure: bool = True):
    CP, CP_SP = car_start(left, right, fingers)
    self.ext = CarStateExt(CP, CP_SP)
    self.parser = CarStateExt.get_parser(CP, CP_SP)[Bus.adas]
    self.attr = LkasSourceAttributor()
    if configure:
      self.attr.configure(CP_SP.flags)
    self.t = 0.0
    self.update([touch(0), switch()])

  def update(self, frames, dt: float = 1.0) -> tuple[int, int, str]:
    """-> (lkas presses, gapAdjustCruise presses, the attributor's source at the carState)"""
    self.t += dt
    for i, (addr, dat, bus) in enumerate(frames):
      self.attr.on_frame(self.t - 0.003 + i * 1e-4, addr, bus, dat)   # logged a few ms before the carState
    self.parser.update([(int(self.t * 1e9), [(addr, dat, bus) for addr, dat, bus in frames])])
    events = self.ext.vehicle_bus_button_events(self.parser)
    lkas = sum(1 for e in events if e.pressed and e.type == ButtonType.lkas)
    gap = sum(1 for e in events if e.pressed and e.type == ButtonType.gapAdjustCruise)
    return lkas, gap, self.attr.source(self.t)


class TestLkasSourceAgainstCarstateExt(unittest.TestCase):
  def test_each_button_is_named(self):
    car = Car(PERSONALITY, MADS, 5)
    self.assertEqual(car.update([touch(5)]), (1, 0, SOURCE_SCREEN))
    self.assertEqual(car.update([touch(0)]), (0, 0, SOURCE_UNKNOWN))
    self.assertEqual(car.update([switch(right=SW_ON)]), (1, 0, SOURCE_TILT))
    self.assertEqual(car.update([switch()]), (0, 0, SOURCE_UNKNOWN))
    self.assertEqual(car.update([switch(left=SW_ON)]), (0, 1, SOURCE_UNKNOWN))   # Personality: never a MADS source

  def test_a_tilt_and_the_screen_in_one_update_is_one_event_from_both(self):
    car = Car(OFF, MADS, 3)
    self.assertEqual(car.update([touch(3), switch(right=SW_ON)]), (1, 0, SOURCE_BOTH))

  def test_both_clicks_on_mads_are_one_level(self):
    car = Car(MADS, MADS, 0)
    self.assertEqual(car.update([switch(left=SW_ON)]), (1, 0, SOURCE_TILT))
    self.assertEqual(car.update([switch(right=SW_ON)], dt=0.2), (0, 0, SOURCE_UNKNOWN))   # left -> right, no OFF frame
    self.assertEqual(car.update([switch()]), (0, 0, SOURCE_UNKNOWN))

  def test_a_seat_switch_frame_is_no_tilt(self):
    car = Car(MADS, MADS, 0)
    self.assertEqual(car.update([switch(left=SW_ON, right=SW_ON, mux=0)]), (0, 0, SOURCE_UNKNOWN))
    self.assertIsNone(car.attr.tilt_rise)

  def test_a_held_finger_count_rising_past_the_minimum_names_the_screen(self):
    # fingers land one by one: the 5-finger level rises 0.2 s after the 3-finger one, and the gesture fires on it
    car = Car(OFF, OFF, 5)
    self.assertEqual(car.update([touch(4)]), (0, 0, SOURCE_UNKNOWN))
    self.assertEqual(car.update([touch(5)], dt=0.2), (1, 0, SOURCE_SCREEN))

  def test_before_the_flags_any_minimum_and_click_counts(self):
    car = Car(OFF, MADS, 5, configure=False)
    self.assertEqual(car.update([touch(4)]), (0, 0, SOURCE_SCREEN))       # an unconfigured attributor cannot tell N
    self.assertEqual(car.update([touch(5)], dt=0.2), (1, 0, SOURCE_SCREEN))
    self.assertEqual(car.update([touch(0)]), (0, 0, SOURCE_UNKNOWN))
    self.assertEqual(car.update([switch(right=SW_ON)]), (1, 0, SOURCE_TILT))

  def test_flags_without_a_tilt_never_credit_one(self):
    attr = LkasSourceAttributor()
    attr.configure(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER)   # a drive before the tilt
    addr, dat, bus = switch(left=SW_ON, right=SW_ON)
    attr.on_frame(1.0, addr, bus, dat)
    self.assertEqual(attr.source(1.0), SOURCE_UNKNOWN)
    attr.configure(TeslaFlagsSP.HAS_VEHICLE_BUS)                                            # screen Off too
    addr, dat, bus = touch(5)
    attr.on_frame(2.0, addr, bus, dat)
    self.assertEqual(attr.source(2.0), SOURCE_UNKNOWN)

  def test_a_rise_counts_only_inside_the_window_and_on_the_vehicle_bus(self):
    attr = LkasSourceAttributor()
    addr, dat, _ = touch(5)
    attr.on_frame(1.0, addr, 0, dat)                       # the same frame on another bus
    self.assertEqual(attr.source(1.0), SOURCE_UNKNOWN)
    attr.on_frame(1.0, addr, 1, dat)
    self.assertEqual(attr.source(1.0 + SOURCE_WINDOW_S - 0.001), SOURCE_SCREEN)
    self.assertEqual(attr.source(1.0 + SOURCE_WINDOW_S + 0.01), SOURCE_UNKNOWN)
    self.assertEqual(attr.source(0.99), SOURCE_UNKNOWN)    # a rise after the event is not its source

  def test_reset_lets_a_held_level_rise_again(self):
    for frame, source in ((switch(right=SW_ON), SOURCE_TILT), (touch(5), SOURCE_SCREEN)):
      with self.subTest(source=source):
        attr = LkasSourceAttributor()
        addr, dat, bus = frame
        attr.on_frame(1.0, addr, bus, dat)
        attr.on_frame(5.0, addr, bus, dat)
        self.assertEqual(attr.source(5.0), SOURCE_UNKNOWN)     # held since 1.0: no new rise
        attr.reset()                                           # a missing segment: the level before it is unknown
        attr.on_frame(9.0, addr, bus, dat)
        self.assertEqual(attr.source(9.0), source)


class TestDetectorCountsSources(unittest.TestCase):
  def test_taps_are_counted_per_source_and_a_grant_carries_its_source(self):
    det = MadsEventDetector()
    det.on_lkas(1.0, 1, SOURCE_TILT)
    grants = det.on_panda(1.05, [("tesla", True, True)])
    self.assertEqual(grants[0]["source"], SOURCE_TILT)
    det.on_panda(1.5, [("tesla", True, False)])
    det.on_lkas(2.0, 2, SOURCE_SCREEN)
    timeout = det.tick(2.6)
    self.assertEqual((timeout[0]["kind"], timeout[0]["source"]), ("lkas", SOURCE_SCREEN))
    det.on_lkas(3.0, 1)                                    # no attributor (live): unknown
    self.assertEqual(det.summary()["lkas_taps"], 4)
    self.assertEqual(det.summary()["lkas_sources"], {SOURCE_SCREEN: 2, SOURCE_TILT: 1, SOURCE_UNKNOWN: 1})

  def test_a_lat_active_request_has_no_source(self):
    det = MadsEventDetector()
    det.on_lat_active(1.0, True)
    grants = det.on_panda(1.02, [("tesla", True, True)])
    self.assertEqual((grants[0]["kind"], grants[0]["source"]), ("latActive", None))


if __name__ == "__main__":
  unittest.main()
