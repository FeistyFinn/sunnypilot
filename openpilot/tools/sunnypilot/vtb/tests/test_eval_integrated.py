"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

eval_integrated's verdict on the right scroll-wheel tilt buttons. The personality-drift root cause was a gas+scroll
combo that read UI_warning.scrollWheelPressed (it rises on ANY scroll-wheel activity, rolls included) as a gap-adjust
press: a gapAdjustCruise with no tilt on Personality behind it is that shape, and must never read as OK.
"""
import unittest

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.tools.sunnypilot.vtb.eval_integrated import RouteEval

FLAGS = int(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.TILT_LEFT_PERSONALITY |
            TeslaFlagsSP.TILT_RIGHT_MADS)
SWITCH_OFF, TILT_LEFT_ON, TILT_RIGHT_ON = (bytes([0x29, b, 0, 0, 0, 0, 0, 0]) for b in (0x55, 0x56, 0x59))
SEAT_BACK = bytes([0x00, 0x56, 0, 0, 0, 0, 0, 0])   # mux 0: the same bits are the seat switches


def _at(m, sec: float):
  m.logMonoTime = int(round(sec * 1e9))
  return m.as_reader()


def _flags(sec: float, flags: int):
  m = messaging.new_message("carParamsSP")
  m.carParamsSP.flags = flags
  return _at(m, sec)


def _switch(sec: float, dat: bytes):
  m = messaging.new_message("can", 1)
  m.can[0].address, m.can[0].dat, m.can[0].src = 0x3C2, dat, 1
  return _at(m, sec)


def _cs(sec: float, button: str | None = None, scroll: bool = False):
  m = messaging.new_message("carState")
  m.carState.genericToggle = scroll
  if button is not None:
    events = m.carState.init("buttonEvents", 2)
    for be, pressed in zip(events, (True, False), strict=True):
      be.type, be.pressed = button, pressed
  return _at(m, sec)


def tilt_verdict(msgs) -> str:
  ev = RouteEval()
  for m in msgs:
    ev.feed(m)
  return next(ln for ln in ev.report("r").splitlines() if "scroll-wheel tilts" in ln).split(": ", 1)[1]


class TestTiltVerdict(unittest.TestCase):
  def test_presses_behind_mapped_tilts_are_ok(self):
    msgs = [_flags(0.0, FLAGS), _switch(0.1, SWITCH_OFF), _switch(1.0, TILT_LEFT_ON), _cs(1.003, "gapAdjustCruise", scroll=True),
            _switch(1.1, SWITCH_OFF), _switch(2.0, TILT_RIGHT_ON), _cs(2.003, "lkas", scroll=True)]
    self.assertEqual(tilt_verdict(msgs), "OK — 1 personality press(es), 1 MADS toggle(s) from a tilt")

  def test_a_gap_press_with_no_personality_tilt_is_the_drift_shape(self):
    # a wheel roll with the gas held: scrollWheelPressed high, no tilt frame -- what the removed combo turned into a press
    msgs = [_flags(0.0, FLAGS), _switch(0.1, SWITCH_OFF), _cs(1.0, scroll=True), _cs(1.01, "gapAdjustCruise", scroll=True)]
    assert tilt_verdict(msgs).startswith("UNEXPECTED — 1 gapAdjustCruise press(es)")

  def test_a_tilt_on_mads_or_the_seat_is_no_personality_press(self):
    msgs = [_flags(0.0, FLAGS), _switch(0.1, SWITCH_OFF), _switch(1.0, TILT_RIGHT_ON), _cs(1.003, "gapAdjustCruise"),
            _switch(2.0, SEAT_BACK), _cs(2.003, "gapAdjustCruise")]
    assert tilt_verdict(msgs).startswith("UNEXPECTED — 2 gapAdjustCruise press(es)")

  def test_a_press_before_the_car_start_flags_is_judged_when_they_arrive(self):
    # card logs carParamsSP only every 50 s, so a segment or a partial route can tilt before the mapping is known
    msgs = [_switch(0.1, SWITCH_OFF), _switch(10.0, TILT_LEFT_ON), _cs(10.003, "gapAdjustCruise"), _flags(30.0, FLAGS)]
    self.assertEqual(tilt_verdict(msgs), "OK — 1 personality press(es), 0 MADS toggle(s) from a tilt")
    # held, not excused: behind the MADS click alone it is still the drift shape once the mapping says so (once, not
    # again at every later carParamsSP)
    msgs = [_switch(0.1, SWITCH_OFF), _switch(10.0, TILT_RIGHT_ON), _cs(10.003, "gapAdjustCruise"), _flags(30.0, FLAGS),
            _flags(80.0, FLAGS)]
    assert tilt_verdict(msgs).startswith("UNEXPECTED — 1 gapAdjustCruise press(es)")

  def test_a_press_with_no_tilt_at_all_needs_no_mapping(self):
    # gapAdjustCruise comes only from a tilt on Personality, so a press with no click behind it is the drift shape
    # under every mapping, before the carParamsSP or with none logged at all
    for tail in ([_flags(30.0, FLAGS)], []):
      with self.subTest(flags_logged=bool(tail)):
        msgs = [_switch(0.1, SWITCH_OFF), _switch(5.0, TILT_LEFT_ON), _switch(5.1, SWITCH_OFF),
                _cs(10.0, scroll=True), _cs(10.01, "gapAdjustCruise", scroll=True), *tail]
        assert tilt_verdict(msgs).startswith("UNEXPECTED — 1 gapAdjustCruise press(es)")

  def test_no_car_start_flags_leaves_a_tilt_press_unjudged(self):
    msgs = [_switch(0.1, SWITCH_OFF), _switch(10.0, TILT_RIGHT_ON), _cs(10.003, "gapAdjustCruise")]
    self.assertEqual(tilt_verdict(msgs), "mapping unknown (no carParamsSP logged): 1 gapAdjustCruise press(es) behind a tilt, "
                                         + "0 lkas from a tilt")

  def test_scroll_activity_alone_is_context_not_a_verdict(self):
    self.assertEqual(tilt_verdict([_flags(0.0, int(TeslaFlagsSP.HAS_VEHICLE_BUS)), _cs(1.0, scroll=True)]),
                     "not configured (no tilt mapped, or no VCLEFT_switchStatus on the vehicle bus at car start)")
    self.assertEqual(tilt_verdict([_flags(0.0, FLAGS), _cs(1.0, scroll=True)]),
                     "not exercised (no mapped tilt used; left=Personality right=MADS)")


if __name__ == "__main__":
  unittest.main()
