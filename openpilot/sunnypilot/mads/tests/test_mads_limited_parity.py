"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The MADS-limited predicate has ONE Python definition, helpers.is_mads_limited(), shared by the device
(get_mads_limited_brands, at car start) and the MADS settings panel. The sunnylink remote settings page cannot
call Python, so settings_ui_src/_macros.yaml re-expresses it declaratively as mads_limited_platforms and
mads_full_platforms. If the two disagree, the remote page offers MADS writes the device silently overwrites at
the next car start (or hides ones it would accept). TestMadsBrandGates only checks that the YAML *references*
the capability fields; this file evaluates the rules and compares the RESULTS over the full input cross-product.
"""
import itertools
import operator
import os
import unittest
from unittest import mock

import yaml

from opendbc.car import structs
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP
from openpilot.sunnypilot.mads.helpers import get_mads_limited_brands, is_mads_limited, tesla_has_vehicle_bus
from openpilot.sunnypilot.sunnylink.tools.compile_settings_ui import DEFAULT_SRC, _resolve_refs

# Every input the rules may read. A rule that reads anything else makes test_rules_read_only_swept_inputs fail,
# which is the cue to add that input to the sweep below rather than to silently leave it unchecked.
SWEPT_INPUTS = {("capability", "brand"), ("capability", "tesla_has_vehicle_bus"), ("param", "TeslaMadsScreenButton")}

BRANDS = ("tesla", "rivian", "toyota", "hyundai", "honda", "")  # "" = no car seen yet / no bundle
VEHICLE_BUS = (True, False, None)  # None = CarParamsSPPersistent not written yet (ui_state.CP_SP is None)
SCREEN_BUTTONS = (MadsScreenButtonType.OFF, MadsScreenButtonType.THREE_FINGER,
                  MadsScreenButtonType.FOUR_FINGER, MadsScreenButtonType.FIVE_FINGER)

_COMPARE_OPS = {">": operator.gt, ">=": operator.ge, "<": operator.lt, "<=": operator.le, "==": operator.eq, "!=": operator.ne}


def _macros() -> dict:
  with open(os.path.join(DEFAULT_SRC, "_macros.yaml")) as f:
    return yaml.safe_load(f)["macros"]


def _rule(name: str) -> list:
  # Resolve through the compiler's own $ref resolver, so a macro rewritten in terms of another macro
  # (e.g. mads_full_platforms as `not $ref mads_limited_platforms`) is evaluated exactly as compiled.
  return _resolve_refs([{"$ref": f"#/macros/{name}"}], _macros())


def _leaves(node) -> set[tuple[str, str]]:
  if isinstance(node, list):
    return set().union(*(_leaves(n) for n in node)) if node else set()
  kind = node["type"]
  if kind in ("all", "any"):
    return _leaves(node["conditions"])
  if kind == "not":
    return _leaves(node["condition"])
  if kind == "capability":
    return {(kind, node["field"])}
  if kind in ("param", "param_compare"):
    return {("param", node["key"])}
  return {(kind, "")}


def evaluate(node, caps: dict, params: dict) -> bool:
  """Test-only evaluator for the sunnylink condition DSL (a list = AND, like enablement/visibility)."""
  if isinstance(node, list):
    return all(evaluate(n, caps, params) for n in node)
  kind = node["type"]
  if kind == "all":
    return all(evaluate(n, caps, params) for n in node["conditions"])
  if kind == "any":
    return any(evaluate(n, caps, params) for n in node["conditions"])
  if kind == "not":
    return not evaluate(node["condition"], caps, params)
  if kind == "capability":
    return caps[node["field"]] == node["equals"]
  if kind == "param":
    return params[node["key"]] == node["equals"]
  if kind == "param_compare":
    return _COMPARE_OPS[node["op"]](params[node["key"]], node["value"])
  raise AssertionError(f"rule type {kind!r} is not modeled by this parity test -- extend evaluate()")


def _cp_sp(vehicle_bus: bool | None):
  if vehicle_bus is None:
    return None
  cp_sp = structs.CarParamsSP()
  cp_sp.flags = TeslaFlagsSP.HAS_VEHICLE_BUS if vehicle_bus else 0
  return cp_sp


def _cases():
  for brand, vehicle_bus, screen_button in itertools.product(BRANDS, VEHICLE_BUS, SCREEN_BUTTONS):
    # Capabilities exactly as capabilities.py derives them: tesla_has_vehicle_bus defaults to False until
    # CarParamsSPPersistent exists; the screen button is the INT param's ordinal.
    caps = {"brand": brand, "tesla_has_vehicle_bus": vehicle_bus is True}
    params = {"TeslaMadsScreenButton": int(screen_button)}
    yield brand, vehicle_bus, screen_button, caps, params


def _python(brand: str, vehicle_bus: bool | None, screen_button: int) -> bool:
  return is_mads_limited(brand, tesla_has_vehicle_bus(_cp_sp(vehicle_bus)), lambda: screen_button)


class TestMadsLimitedYamlParity(unittest.TestCase):
  def test_rules_read_only_swept_inputs(self):
    for name in ("mads_limited_platforms", "mads_full_platforms"):
      unswept = _leaves(_rule(name)) - SWEPT_INPUTS
      self.assertFalse(unswept, f"{name} reads {sorted(unswept)}, which this parity test does not sweep -- add it")

  def test_limited_platforms_match_python(self):
    mismatches = []
    for brand, vehicle_bus, screen_button, caps, params in _cases():
      expected = _python(brand, vehicle_bus, screen_button)
      if evaluate(_rule("mads_limited_platforms"), caps, params) != expected:
        mismatches.append((brand, vehicle_bus, screen_button, expected))
    msg = "_macros.yaml mads_limited_platforms disagrees with helpers.is_mads_limited() at (brand, vehicle_bus, screen_button, python_says)"
    self.assertEqual(mismatches, [], msg)

  def test_full_platforms_are_the_complement(self):
    mismatches = []
    for brand, vehicle_bus, screen_button, caps, params in _cases():
      expected = not _python(brand, vehicle_bus, screen_button)
      if evaluate(_rule("mads_full_platforms"), caps, params) != expected:
        mismatches.append((brand, vehicle_bus, screen_button, expected))
    msg = "_macros.yaml mads_full_platforms is not the complement of helpers.is_mads_limited() at (brand, vehicle_bus, screen_button, python_says)"
    self.assertEqual(mismatches, [], msg)

  def test_sweep_covers_both_outcomes(self):
    # Guards the sweep itself: a degenerate cross-product (e.g. an empty brand list) would make the parity
    # tests pass vacuously.
    outcomes = {_python(brand, bus, sb) for brand, bus, sb, _, _ in _cases()}
    self.assertEqual(outcomes, {True, False})


class TestIsMadsLimited(unittest.TestCase):
  def _getter(self, value=MadsScreenButtonType.FIVE_FINGER):
    return mock.MagicMock(return_value=value)

  def test_rivian_is_limited_without_reading_the_screen_button(self):
    getter = self._getter()
    self.assertTrue(is_mads_limited("rivian", True, getter))
    getter.assert_not_called()

  def test_tesla_without_vehicle_bus_is_limited_without_reading_the_screen_button(self):
    getter = self._getter()
    self.assertTrue(is_mads_limited("tesla", False, getter))
    getter.assert_not_called()

  def test_vehicle_bus_tesla_off_is_limited(self):
    self.assertTrue(is_mads_limited("tesla", True, self._getter(MadsScreenButtonType.OFF)))

  def test_vehicle_bus_tesla_finger_count_is_full(self):
    for screen_button in (MadsScreenButtonType.THREE_FINGER, MadsScreenButtonType.FOUR_FINGER, MadsScreenButtonType.FIVE_FINGER):
      with self.subTest(screen_button=screen_button):
        self.assertFalse(is_mads_limited("tesla", True, self._getter(screen_button)))

  def test_other_brands_are_full_without_reading_the_screen_button(self):
    getter = self._getter(MadsScreenButtonType.OFF)
    for brand in ("toyota", "hyundai", ""):
      with self.subTest(brand=brand):
        self.assertFalse(is_mads_limited(brand, True, getter))
    getter.assert_not_called()

  def test_vehicle_bus_helper_tolerates_missing_car_params(self):
    self.assertFalse(tesla_has_vehicle_bus(None))
    self.assertFalse(tesla_has_vehicle_bus(_cp_sp(False)))
    self.assertTrue(tesla_has_vehicle_bus(_cp_sp(True)))
    coop_only = structs.CarParamsSP()
    coop_only.flags = TeslaFlagsSP.COOP_STEERING
    self.assertFalse(tesla_has_vehicle_bus(coop_only))


class TestGetMadsLimitedBrandsDelegates(unittest.TestCase):
  def test_device_entry_point_matches_the_predicate(self):
    """get_mads_limited_brands is the device's entry point (car start); it must be a thin call, so it agrees with
    is_mads_limited over the whole sweep. Params are mocked PER KEY: TeslaMadsScreenButton OFF and
    MadsSteeringMode REMAIN_ACTIVE are both 0, so a blanket mock would answer both keys."""
    for brand, vehicle_bus, screen_button, _, _ in _cases():
      if vehicle_bus is None:
        continue  # the device always has a CP_SP; None is a UI-only state
      CP = structs.CarParams()
      CP.brand = brand
      values = {"TeslaMadsScreenButton": int(screen_button)}
      params = mock.MagicMock()
      params.get = mock.MagicMock(side_effect=lambda k, values=values, **kw: values[k])
      with self.subTest(brand=brand, vehicle_bus=vehicle_bus, screen_button=screen_button):
        self.assertEqual(get_mads_limited_brands(CP, _cp_sp(vehicle_bus), params), _python(brand, vehicle_bus, screen_button))


if __name__ == "__main__":
  unittest.main()
