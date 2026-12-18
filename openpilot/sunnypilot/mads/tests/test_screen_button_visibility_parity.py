"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Where the MADS screen-button picker (and sunnylink's two right scroll-wheel tilt pickers) is shown, decided once.

openpilot/sunnypilot/mads/helpers.py:tesla_screen_button_configurable() decides it for the comma 4 (mici) and comma 3X
(tici) Tesla panels. sunnylink's remote page cannot call Python, so settings_ui_src/pages/vehicle.yaml re-expresses it as
a visibility rule over capabilities. This test feeds the REAL capability generator (capabilities.generate_capabilities)
the same raw inputs the panels read -- CarParamsSPPersistent (the CAN-detected HAS_VEHICLE_BUS) and CarPlatformBundle (a
manual fingerprint) -- evaluates the YAML rule on its output through the compiler's own $ref resolver, and requires the
same answer as the Python predicate over the full input cross-product. The tilt pickers (TeslaRightScrollTiltLeft /
TeslaRightScrollTiltRight, sunnylink only) read the tilt from the vehicle bus too, so they share the same rule.

Why the manual fingerprint opens the picker: a Tesla software update can break FW fingerprinting, and the manual
fingerprint is the owner's fallback for exactly that, so the picker must not hide behind "start the vehicle" then.
Showing it changes only WHEN the value can be set: TeslaMadsScreenButton is read at car start and applied only if
HAS_VEHICLE_BUS is detected there (opendbc sunnypilot/car/interfaces.py _initialize_tesla_mads_screen_button), and the
panda and carstate_ext both take N from that same CP_SP.
"""
import itertools
import os
import unittest
from typing import cast

import yaml

from opendbc.car.structs import car
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.sunnypilot.mads.helpers import tesla_manual_fingerprint, tesla_screen_button_configurable
from openpilot.sunnypilot.mads.tests.test_mads_limited_parity import _leaves, _macros, evaluate
from openpilot.sunnypilot.sunnylink.capabilities import CAR_CAPABILITY_FIELDS, generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.compile_settings_ui import DEFAULT_SRC, _resolve_refs

TESLA_BUNDLE = {"platform": "TESLA_MODEL_3", "make": "Tesla", "brand": "tesla", "model": "Model 3 (with HW3)"}
TOYOTA_BUNDLE = {"platform": "TOYOTA_RAV4", "make": "Toyota", "brand": "toyota", "model": "RAV4"}
TESLA_BUNDLE_NO_PLATFORM = {"platform": "", "brand": "tesla"}
PICKER_KEYS = ("TeslaMadsScreenButton", "TeslaRightScrollTiltLeft", "TeslaRightScrollTiltRight")

CP_BRANDS = (None, "tesla", "mock")              # None = no CarParamsPersistent; "mock" = a failed fingerprint
VEHICLE_BUS = (None, False, True)                # None = no CarParamsSPPersistent (the fork has not seen the car)
BUNDLES = (None, TESLA_BUNDLE, TOYOTA_BUNDLE, TESLA_BUNDLE_NO_PLATFORM)

# Every capability the rule may read. A rule reading anything else fails test_rule_reads_only_swept_inputs, the cue to
# extend the sweep instead of leaving the new input unchecked.
SWEPT_INPUTS = {("capability", "tesla_has_vehicle_bus"), ("capability", "manual_fingerprint")}


class _FakeParams:
  def __init__(self, values: dict):
    self._values = values

  def get(self, key, *args, **kwargs):
    return self._values.get(key)

  def get_bool(self, key, *args, **kwargs):
    return bool(self._values.get(key, False))


def _caps(cp_brand, vehicle_bus, bundle) -> dict:
  return generate_capabilities(cast(Params, _FakeParams(_raw_params(cp_brand, vehicle_bus, bundle))))


def _raw_params(cp_brand, vehicle_bus, bundle) -> dict:
  values: dict = {}
  if cp_brand is not None:
    values["CarParamsPersistent"] = car.CarParams.new_message(brand=cp_brand).to_bytes()
  if vehicle_bus is not None:
    values["CarParamsSPPersistent"] = custom.CarParamsSP.new_message(flags=int(TeslaFlagsSP.HAS_VEHICLE_BUS) if vehicle_bus else 0).to_bytes()
  if bundle is not None:
    values["CarPlatformBundle"] = bundle
  return values


def _cp_sp(vehicle_bus):
  if vehicle_bus is None:
    return None
  return custom.CarParamsSP.new_message(flags=int(TeslaFlagsSP.HAS_VEHICLE_BUS) if vehicle_bus else 0)


def _visibility(key: str = "TeslaMadsScreenButton") -> list:
  with open(os.path.join(DEFAULT_SRC, "pages", "vehicle.yaml")) as f:
    page = yaml.safe_load(f)
  for section in page["sections"]:
    if section.get("id") != "tesla":
      continue
    for item in section["items"]:
      if item.get("key") == key:
        return _resolve_refs(item.get("visibility", []), _macros())
  raise AssertionError(f"{key} not found in the tesla section of vehicle.yaml")


class TestScreenButtonVisibilityParity(unittest.TestCase):
  def test_rule_reads_only_swept_inputs(self):
    for key in PICKER_KEYS:
      with self.subTest(key=key):
        self.assertLessEqual(_leaves(_visibility(key)), SWEPT_INPUTS)

  def test_yaml_matches_python_over_all_inputs(self):
    for key in PICKER_KEYS:
      rule = _visibility(key)
      shown = 0
      for cp_brand, vehicle_bus, bundle in itertools.product(CP_BRANDS, VEHICLE_BUS, BUNDLES):
        caps = _caps(cp_brand, vehicle_bus, bundle)
        if caps["brand"] != "tesla":
          continue  # sunnylink shows the tesla section only for a tesla brand (bundle-first), so the item is not on screen
        shown += 1
        with self.subTest(key=key, cp_brand=cp_brand, vehicle_bus=vehicle_bus, bundle=bundle):
          self.assertEqual(evaluate(rule, caps, {}), tesla_screen_button_configurable(_cp_sp(vehicle_bus), bundle))
      self.assertGreaterEqual(shown, 12)  # guard against a sweep that silently skips everything

  def test_manual_fingerprint_opens_the_picker_before_the_car_is_seen(self):
    """The case that prompted this: a manual Tesla fingerprint, no CarParamsSPPersistent yet, stale stock MOCK CP."""
    caps = _caps("mock", None, TESLA_BUNDLE)
    self.assertTrue(caps["manual_fingerprint"])
    for key in PICKER_KEYS:
      with self.subTest(key=key):
        self.assertTrue(evaluate(_visibility(key), caps, {}))
    self.assertTrue(tesla_screen_button_configurable(None, TESLA_BUNDLE))

  def test_without_bus_or_manual_fingerprint_the_picker_stays_hidden(self):
    caps = _caps("tesla", False, None)
    for key in PICKER_KEYS:
      with self.subTest(key=key):
        self.assertFalse(evaluate(_visibility(key), caps, {}))
    self.assertFalse(tesla_screen_button_configurable(_cp_sp(False), None))

  def test_manual_fingerprint_capability_is_a_car_field(self):
    # A failing rule on a car field means "select or start the vehicle" in sunnylink, not a permanent reason.
    assert "manual_fingerprint" in CAR_CAPABILITY_FIELDS


class TestTeslaManualFingerprint(unittest.TestCase):
  def test_only_a_tesla_bundle_with_a_platform_counts(self):
    self.assertTrue(tesla_manual_fingerprint(TESLA_BUNDLE))
    for bundle in (None, {}, "TESLA_MODEL_3", TOYOTA_BUNDLE, TESLA_BUNDLE_NO_PLATFORM, {"brand": "tesla"}):
      with self.subTest(bundle=bundle):
        self.assertFalse(tesla_manual_fingerprint(bundle))

  def test_vehicle_bus_alone_still_opens_the_picker(self):
    self.assertTrue(tesla_screen_button_configurable(_cp_sp(True), None))
    self.assertFalse(tesla_screen_button_configurable(None, None))


if __name__ == "__main__":
  unittest.main()
