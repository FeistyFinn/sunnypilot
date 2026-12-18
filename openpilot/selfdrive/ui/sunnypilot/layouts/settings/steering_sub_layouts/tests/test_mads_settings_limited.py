"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

MadsSettingsLayout._mads_limited_settings() used to be a hand-duplicated twin of the device's
get_mads_limited_brands(), and had no test at all. It now resolves the brand (UI-specific: bundle-first while
offroad) and calls the shared helpers.is_mads_limited(). These tests pin both halves, GL-free (the staticmethod
under test never builds a widget). The right scroll-wheel tilts come from the stored params here, gated on the last car
start's HAS_SWC_STATUS (helpers.tesla_tilt_mads_configured; sunnylink's mirror reads the same), never from CP_SP's tilt
flags: those are the previous drive's mapping, and the car start decides from its own.
"""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts import mads_settings
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.steering_sub_layouts.mads_settings import MadsSettingsLayout
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake

# a vehicle-bus car whose start saw VCLEFT_switchStatus (an 8-byte 0x3C2): the one where a tilt param on MADS maps a click
VEHICLE_BUS_WITH_SWITCH_STATUS = TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.HAS_SWC_STATUS


def _params(values: dict):
  """Per-KEY params mock. MadsScreenButtonType.OFF and MadsSteeringModeOnBrake.REMAIN_ACTIVE are both 0, so a
  blanket return_value would answer both keys and make an Off selection indistinguishable from Remain Active."""
  params = mock.MagicMock()
  params.get = mock.MagicMock(side_effect=lambda key, **kw: values.get(key))
  return params


class TestMadsSettingsLimited(unittest.TestCase):
  def _patch_ui_state(self, *, offroad: bool, bundle_brand: str | None, cp_brand: str | None, cp_sp_flags: int | None,
                      screen_button: int = MadsScreenButtonType.FIVE_FINGER, tilt_left: int | None = ScrollTiltFunction.PERSONALITY,
                      tilt_right: int | None = ScrollTiltFunction.OFF):
    values = {
      "CarPlatformBundle": {"brand": bundle_brand} if bundle_brand is not None else None,
      "TeslaMadsScreenButton": screen_button,
      "TeslaRightScrollTiltLeft": tilt_left,
      "TeslaRightScrollTiltRight": tilt_right,
      "MadsSteeringMode": MadsSteeringModeOnBrake.REMAIN_ACTIVE,
    }
    state = mads_settings.ui_state
    for attr, value in (("params", _params(values)),
                        ("CP", SimpleNamespace(brand=cp_brand) if cp_brand is not None else None),
                        ("CP_SP", SimpleNamespace(flags=cp_sp_flags) if cp_sp_flags is not None else None),
                        ("is_offroad", lambda: offroad)):
      patcher = mock.patch.object(state, attr, value, create=True)
      patcher.start()
      self.addCleanup(patcher.stop)

  def test_vehicle_bus_tesla_off_is_limited(self):
    self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=TeslaFlagsSP.HAS_VEHICLE_BUS,
                         screen_button=MadsScreenButtonType.OFF)
    self.assertTrue(MadsSettingsLayout._mads_limited_settings())

  def test_vehicle_bus_tesla_off_with_a_tilt_on_mads_is_full(self):
    for tilt in ({"tilt_left": ScrollTiltFunction.MADS}, {"tilt_right": ScrollTiltFunction.MADS}):
      with self.subTest(**tilt):
        self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=VEHICLE_BUS_WITH_SWITCH_STATUS,
                             screen_button=MadsScreenButtonType.OFF, **tilt)
        self.assertFalse(MadsSettingsLayout._mads_limited_settings())

  def test_vehicle_bus_tesla_off_with_a_tilt_on_mads_but_no_switch_status_is_limited(self):
    # Without VCLEFT_switchStatus the car start maps no tilt click, so a tilt param on MADS is no MADS button: the car start
    # forces the limited set, and the panel must say so rather than offer settings that start overwrites.
    self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=TeslaFlagsSP.HAS_VEHICLE_BUS,
                         screen_button=MadsScreenButtonType.OFF, tilt_right=ScrollTiltFunction.MADS)
    self.assertTrue(MadsSettingsLayout._mads_limited_settings())

  def test_tilt_comes_from_the_params_not_the_last_car_start(self):
    # The params are what the next car start applies, gated on the last car start's HAS_SWC_STATUS (a fingerprint fact,
    # the car's own); the stored CP_SP tilt flags are the previous drive's mapping and do not count.
    self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla",
                         cp_sp_flags=VEHICLE_BUS_WITH_SWITCH_STATUS | TeslaFlagsSP.TILT_RIGHT_MADS, screen_button=MadsScreenButtonType.OFF,
                         tilt_left=ScrollTiltFunction.OFF, tilt_right=ScrollTiltFunction.PERSONALITY)
    self.assertTrue(MadsSettingsLayout._mads_limited_settings())

  def test_tilt_getter_without_car_params_is_no_mads_button(self):
    # CP_SP is None until CarParamsSPPersistent exists: no evidence of the switch status, so a tilt on MADS counts as none.
    self._patch_ui_state(offroad=True, bundle_brand="tesla", cp_brand=None, cp_sp_flags=None, screen_button=MadsScreenButtonType.OFF,
                         tilt_right=ScrollTiltFunction.MADS)
    with mock.patch.object(mads_settings, "is_mads_limited") as shared:
      MadsSettingsLayout._mads_limited_settings()
    brand, has_vehicle_bus, _, tilt_getter = shared.call_args.args
    self.assertEqual((brand, has_vehicle_bus), ("tesla", False))
    self.assertIs(tilt_getter(), False)

  def test_vehicle_bus_tesla_finger_count_is_full(self):
    self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=TeslaFlagsSP.HAS_VEHICLE_BUS,
                         screen_button=MadsScreenButtonType.THREE_FINGER)
    self.assertFalse(MadsSettingsLayout._mads_limited_settings())

  def test_tesla_before_car_seen_is_limited(self):
    # CP_SP is None until CarParamsSPPersistent exists: no evidence of the vehicle bus -> limited.
    self._patch_ui_state(offroad=True, bundle_brand="tesla", cp_brand=None, cp_sp_flags=None)
    self.assertTrue(MadsSettingsLayout._mads_limited_settings())

  def test_bundle_brand_wins_offroad(self):
    # A platform picked in the selector applies before the car is seen: bundle says rivian, CP still says toyota.
    self._patch_ui_state(offroad=True, bundle_brand="rivian", cp_brand="toyota", cp_sp_flags=0)
    self.assertTrue(MadsSettingsLayout._mads_limited_settings())

  def test_cp_brand_used_onroad(self):
    # Onroad the bundle is ignored; the live car's brand decides.
    self._patch_ui_state(offroad=False, bundle_brand="rivian", cp_brand="toyota", cp_sp_flags=0)
    self.assertFalse(MadsSettingsLayout._mads_limited_settings())

  def test_decision_is_delegated_to_the_shared_predicate(self):
    """Structural lock: the panel must CALL helpers.is_mads_limited (not re-inline it), with the resolved brand,
    the vehicle-bus bit, a lazy getter for the screen button and one for the tilt params."""
    self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=VEHICLE_BUS_WITH_SWITCH_STATUS,
                         screen_button=MadsScreenButtonType.FOUR_FINGER, tilt_left=ScrollTiltFunction.OFF, tilt_right=ScrollTiltFunction.MADS)
    sentinel = object()
    with mock.patch.object(mads_settings, "is_mads_limited", return_value=sentinel) as shared:
      self.assertIs(MadsSettingsLayout._mads_limited_settings(), sentinel)
    brand, has_vehicle_bus, getter, tilt_getter = shared.call_args.args
    self.assertEqual((brand, has_vehicle_bus), ("tesla", True))
    self.assertEqual(getter(), MadsScreenButtonType.FOUR_FINGER)
    self.assertIs(tilt_getter(), True)

  def test_tilt_getter_counts_only_the_mads_ordinal(self):
    for left, right, expected in ((ScrollTiltFunction.OFF, ScrollTiltFunction.OFF, False),
                                  (ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.PERSONALITY, False),
                                  (ScrollTiltFunction.MADS, ScrollTiltFunction.OFF, True),
                                  (ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS, True),
                                  (3, 7, False), (None, None, False)):  # out of range / unreadable = Off in opendbc
      with self.subTest(left=left, right=right):
        self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=VEHICLE_BUS_WITH_SWITCH_STATUS,
                             tilt_left=left, tilt_right=right)
        with mock.patch.object(mads_settings, "is_mads_limited") as shared:
          MadsSettingsLayout._mads_limited_settings()
        self.assertIs(shared.call_args.args[3](), expected)

  def test_tilt_getter_needs_the_switch_status(self):
    for left, right in ((ScrollTiltFunction.MADS, ScrollTiltFunction.OFF), (ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS)):
      with self.subTest(left=left, right=right):
        self._patch_ui_state(offroad=True, bundle_brand=None, cp_brand="tesla", cp_sp_flags=TeslaFlagsSP.HAS_VEHICLE_BUS,
                             tilt_left=left, tilt_right=right)
        with mock.patch.object(mads_settings, "is_mads_limited") as shared:
          MadsSettingsLayout._mads_limited_settings()
        self.assertIs(shared.call_args.args[3](), False)


if __name__ == "__main__":
  unittest.main()
