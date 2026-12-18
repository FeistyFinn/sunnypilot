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

The right scroll-wheel tilt is the one input the two callers read differently: the car start from its effective CP_SP
flags (a tilt maps to MADS only when the car also has VCLEFT_switchStatus), the settings pages from the stored params
gated on the last car start's HAS_SWC_STATUS (helpers.tesla_tilt_mads_configured). The YAML mirrors the settings-page
form, so the sweep feeds is_mads_limited that form here, and TestSettingsFormMatchesTheCarStart runs opendbc's own tilt
mapping to pin that the settings-page form equals the car start's answer over every input.
TestGetMadsLimitedBrandsDelegates pins that the car start reads the tilt params only with MADS off (where opendbc maps no
click to MADS, so the flags cannot tell) on a car that has VCLEFT_switchStatus.
"""
import functools
import itertools
import operator
import os
import unittest
from typing import cast
from unittest import mock

import yaml

from opendbc.car import structs
from opendbc.sunnypilot.car.interfaces import _initialize_tesla_scroll_tilt
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.sunnypilot.mads.helpers import (get_mads_limited_brands, is_mads_limited, tesla_has_swc_status, tesla_has_vehicle_bus,
                                               tesla_tilt_mads, tesla_tilt_mads_at_car_start, tesla_tilt_mads_configured,
                                               tesla_tilt_mads_selected)
from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
from openpilot.sunnypilot.sunnylink.tools.compile_settings_ui import DEFAULT_SRC, _resolve_refs

# Every input the rules may read. A rule that reads anything else makes test_rules_read_only_swept_inputs fail,
# which is the cue to add that input to the sweep below rather than to silently leave it unchecked.
SWEPT_INPUTS = {("capability", "brand"), ("capability", "tesla_has_vehicle_bus"), ("capability", "tesla_has_swc_status"),
                ("param", "TeslaMadsScreenButton"), ("param", "TeslaRightScrollTiltLeft"), ("param", "TeslaRightScrollTiltRight")}

BRANDS = ("tesla", "rivian", "toyota", "hyundai", "honda", "")  # "" = no car seen yet / no bundle
VEHICLE_BUS = (True, False, None)  # None = CarParamsSPPersistent not written yet (ui_state.CP_SP is None)
SWC_STATUS = (True, False)  # HAS_SWC_STATUS: the car start saw an 8-byte VCLEFT_switchStatus (0x3C2) on the vehicle bus
SCREEN_BUTTONS = (MadsScreenButtonType.OFF, MadsScreenButtonType.THREE_FINGER,
                  MadsScreenButtonType.FOUR_FINGER, MadsScreenButtonType.FIVE_FINGER)
# Each tilt param: every ScrollTiltFunction ordinal, plus an out-of-range value (opendbc maps it to Off)
TILTS = (ScrollTiltFunction.OFF, ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS, 3)
TILT_MADS_FLAGS = TeslaFlagsSP.TILT_LEFT_MADS | TeslaFlagsSP.TILT_RIGHT_MADS
# the car start's effective tilt flags: none, each click on MADS, both, and both on Personality (not a MADS button)
TILT_FLAG_SETS = (0, TeslaFlagsSP.TILT_LEFT_MADS, TeslaFlagsSP.TILT_RIGHT_MADS, TILT_MADS_FLAGS,
                  TeslaFlagsSP.TILT_LEFT_PERSONALITY | TeslaFlagsSP.TILT_RIGHT_PERSONALITY)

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


def _cp_sp(vehicle_bus: bool | None, tilt_flags: int = 0, swc: bool = False):
  if vehicle_bus is None:
    return None
  cp_sp = structs.CarParamsSP()
  cp_sp.flags = (TeslaFlagsSP.HAS_VEHICLE_BUS if vehicle_bus else 0) | (TeslaFlagsSP.HAS_SWC_STATUS if swc else 0) | tilt_flags
  return cp_sp


class _FakeParams:
  def __init__(self, values: dict):
    self._values = values

  def get(self, key, *args, **kwargs):
    return self._values.get(key)

  def get_bool(self, key, *args, **kwargs):
    return bool(self._values.get(key, False))


@functools.cache
def _device_caps(vehicle_bus: bool | None, swc: bool) -> tuple[bool, bool]:
  """(tesla_has_vehicle_bus, tesla_has_swc_status) as the device reports them: capabilities.generate_capabilities fed the
  CarParamsSPPersistent a car start with those flags writes (none before the car is seen). Hand-built, the sweep would
  stay green if capabilities.py stopped deriving one of them (CAPABILITY_DEFAULTS reports False)."""
  values = {}
  if vehicle_bus is not None:
    flags = (TeslaFlagsSP.HAS_VEHICLE_BUS if vehicle_bus else 0) | (TeslaFlagsSP.HAS_SWC_STATUS if swc else 0)
    values["CarParamsSPPersistent"] = custom.CarParamsSP.new_message(flags=int(flags)).to_bytes()
  caps = generate_capabilities(cast(Params, _FakeParams(values)))
  return caps["tesla_has_vehicle_bus"], caps["tesla_has_swc_status"]


def _cases():
  for brand, vehicle_bus, swc, screen_button, tilt_left, tilt_right in itertools.product(BRANDS, VEHICLE_BUS, SWC_STATUS, SCREEN_BUTTONS,
                                                                                         TILTS, TILTS):
    # The two flag capabilities from the device's own generator; the brand by hand (bundle-first resolution is
    # test_screen_button_visibility_parity's), and the screen button and the tilts are the INT params' ordinals.
    has_vehicle_bus, has_swc_status = _device_caps(vehicle_bus, swc)
    caps = {"brand": brand, "tesla_has_vehicle_bus": has_vehicle_bus, "tesla_has_swc_status": has_swc_status}
    params = {"TeslaMadsScreenButton": int(screen_button), "TeslaRightScrollTiltLeft": tilt_left, "TeslaRightScrollTiltRight": tilt_right}
    yield (brand, vehicle_bus, swc, screen_button, tilt_left, tilt_right), caps, params


def _python(brand: str, vehicle_bus: bool | None, swc: bool, screen_button: int, tilt_left: int, tilt_right: int) -> bool:
  cp_sp = _cp_sp(vehicle_bus, swc=swc)
  return is_mads_limited(brand, tesla_has_vehicle_bus(cp_sp), lambda: screen_button,
                         lambda: tesla_tilt_mads_configured(cp_sp, tilt_left, tilt_right))


class TestMadsLimitedYamlParity(unittest.TestCase):
  def test_rules_read_only_swept_inputs(self):
    for name in ("mads_limited_platforms", "mads_full_platforms"):
      unswept = _leaves(_rule(name)) - SWEPT_INPUTS
      self.assertFalse(unswept, f"{name} reads {sorted(unswept)}, which this parity test does not sweep -- add it")

  def test_limited_platforms_match_python(self):
    mismatches = []
    rule = _rule("mads_limited_platforms")
    for case, caps, params in _cases():
      expected = _python(*case)
      if evaluate(rule, caps, params) != expected:
        mismatches.append((*case, expected))
    msg = ("_macros.yaml mads_limited_platforms disagrees with helpers.is_mads_limited() at " +
           "(brand, vehicle_bus, swc_status, screen_button, tilt_left, tilt_right, python_says)")
    self.assertEqual(mismatches, [], msg)

  def test_full_platforms_are_the_complement(self):
    mismatches = []
    rule = _rule("mads_full_platforms")
    for case, caps, params in _cases():
      expected = not _python(*case)
      if evaluate(rule, caps, params) != expected:
        mismatches.append((*case, expected))
    msg = ("_macros.yaml mads_full_platforms is not the complement of helpers.is_mads_limited() at " +
           "(brand, vehicle_bus, swc_status, screen_button, tilt_left, tilt_right, python_says)")
    self.assertEqual(mismatches, [], msg)

  def test_sweep_covers_both_outcomes(self):
    # Guards the sweep itself: a degenerate cross-product (e.g. an empty brand list) would make the parity
    # tests pass vacuously.
    outcomes = {_python(*case) for case, _, _ in _cases()}
    self.assertEqual(outcomes, {True, False})

  def test_sweep_reaches_the_tilt(self):
    # The tilt only matters for a vehicle-bus Tesla with the screen button Off whose car start saw VCLEFT_switchStatus;
    # that slice must hold both outcomes, or a YAML that ignores the tilt params would still pass.
    outcomes = {_python(*case) for case, _, _ in _cases() if case[:4] == ("tesla", True, True, MadsScreenButtonType.OFF)}
    self.assertEqual(outcomes, {True, False})

  def test_sweep_reaches_the_switch_status(self):
    # Without VCLEFT_switchStatus no tilt is a MADS button, so the same slice without it is always limited: a YAML that
    # ignores tesla_has_swc_status would disagree there.
    outcomes = {_python(*case) for case, _, _ in _cases() if case[:4] == ("tesla", True, False, MadsScreenButtonType.OFF)}
    self.assertEqual(outcomes, {True})


class TestIsMadsLimited(unittest.TestCase):
  def _getter(self, value=MadsScreenButtonType.FIVE_FINGER):
    return mock.MagicMock(return_value=value)

  def test_rivian_is_limited_without_reading_the_screen_button(self):
    getter, tilt = self._getter(), self._getter(False)
    self.assertTrue(is_mads_limited("rivian", True, getter, tilt))
    getter.assert_not_called()
    tilt.assert_not_called()

  def test_tesla_without_vehicle_bus_is_limited_without_reading_the_screen_button(self):
    getter, tilt = self._getter(), self._getter(True)
    self.assertTrue(is_mads_limited("tesla", False, getter, tilt))
    getter.assert_not_called()
    tilt.assert_not_called()

  def test_vehicle_bus_tesla_off_without_a_tilt_on_mads_is_limited(self):
    self.assertTrue(is_mads_limited("tesla", True, self._getter(MadsScreenButtonType.OFF), self._getter(False)))

  def test_vehicle_bus_tesla_off_with_a_tilt_on_mads_is_full(self):
    """The tilt click is a MADS button of its own, so turning the gesture Off no longer leaves MADS without one."""
    self.assertFalse(is_mads_limited("tesla", True, self._getter(MadsScreenButtonType.OFF), self._getter(True)))

  def test_vehicle_bus_tesla_finger_count_is_full_without_reading_the_tilt(self):
    for screen_button in (MadsScreenButtonType.THREE_FINGER, MadsScreenButtonType.FOUR_FINGER, MadsScreenButtonType.FIVE_FINGER):
      with self.subTest(screen_button=screen_button):
        tilt = self._getter(False)
        self.assertFalse(is_mads_limited("tesla", True, self._getter(screen_button), tilt))
        tilt.assert_not_called()

  def test_other_brands_are_full_without_reading_the_screen_button(self):
    getter, tilt = self._getter(MadsScreenButtonType.OFF), self._getter(False)
    for brand in ("toyota", "hyundai", ""):
      with self.subTest(brand=brand):
        self.assertFalse(is_mads_limited(brand, True, getter, tilt))
    getter.assert_not_called()
    tilt.assert_not_called()

  def test_tilt_mads_selected_counts_only_the_mads_ordinal(self):
    for left, right in itertools.product(TILTS + (None,), repeat=2):
      with self.subTest(left=left, right=right):
        self.assertEqual(tesla_tilt_mads_selected(left, right), ScrollTiltFunction.MADS in (left, right))
    self.assertFalse(tesla_tilt_mads_selected(None, None))  # an unreadable param is no MADS button

  def test_tilt_mads_configured_needs_the_switch_status(self):
    for swc, left, right in itertools.product(SWC_STATUS, TILTS + (None,), TILTS + (None,)):
      with self.subTest(swc=swc, left=left, right=right):
        self.assertEqual(tesla_tilt_mads_configured(_cp_sp(True, swc=swc), left, right), swc and ScrollTiltFunction.MADS in (left, right))
    # no car seen yet: no evidence of the switch status, so no MADS tilt (the same as the vehicle bus)
    self.assertFalse(tesla_tilt_mads_configured(None, ScrollTiltFunction.MADS, ScrollTiltFunction.MADS))

  def test_swc_status_helper_tolerates_missing_car_params(self):
    self.assertFalse(tesla_has_swc_status(None))
    self.assertFalse(tesla_has_swc_status(_cp_sp(True)))
    self.assertTrue(tesla_has_swc_status(_cp_sp(True, swc=True)))
    self.assertTrue(tesla_has_swc_status(_cp_sp(False, swc=True)))  # its own bit, like capabilities.py reads it

  def test_tilt_mads_reads_only_the_mads_flags(self):
    self.assertFalse(tesla_tilt_mads(None))
    for tilt_flags in TILT_FLAG_SETS:
      with self.subTest(tilt_flags=tilt_flags):
        self.assertEqual(tesla_tilt_mads(_cp_sp(True, tilt_flags)), bool(tilt_flags & TILT_MADS_FLAGS))

  def test_vehicle_bus_helper_tolerates_missing_car_params(self):
    self.assertFalse(tesla_has_vehicle_bus(None))
    self.assertFalse(tesla_has_vehicle_bus(_cp_sp(False)))
    self.assertTrue(tesla_has_vehicle_bus(_cp_sp(True)))
    coop_only = structs.CarParamsSP()
    coop_only.flags = TeslaFlagsSP.COOP_STEERING
    self.assertFalse(tesla_has_vehicle_bus(coop_only))


class TestGetMadsLimitedBrandsDelegates(unittest.TestCase):
  @staticmethod
  def _params(screen_button: int, tilt_param: int = ScrollTiltFunction.OFF, mads: bool = True):
    """Params mocked PER KEY: TeslaMadsScreenButton OFF and MadsSteeringMode REMAIN_ACTIVE are both 0, so a blanket mock
    would answer both keys. The tilt params hold tilt_param, so a car start that read them would show it."""
    values = {"TeslaMadsScreenButton": int(screen_button), "TeslaRightScrollTiltLeft": tilt_param, "TeslaRightScrollTiltRight": tilt_param}
    params = mock.MagicMock()
    params.get = mock.MagicMock(side_effect=lambda k, **kw: values[k])
    params.get_bool = mock.MagicMock(side_effect=lambda k, **kw: {"Mads": mads}[k])
    return params

  def test_device_entry_point_matches_the_predicate(self):
    """get_mads_limited_brands is the device's entry point (car start); it must be a thin call, so it agrees with
    is_mads_limited over the whole sweep, with the tilt taken from the car start's effective CP_SP flags."""
    for brand, vehicle_bus, screen_button, tilt_flags in itertools.product(BRANDS, (True, False), SCREEN_BUTTONS, TILT_FLAG_SETS):
      # the device always has a CP_SP (None is a UI-only state)
      CP = structs.CarParams()
      CP.brand = brand
      params = self._params(screen_button)
      expected = is_mads_limited(brand, vehicle_bus, lambda sb=screen_button: sb, lambda tf=tilt_flags: bool(tf & TILT_MADS_FLAGS))
      with self.subTest(brand=brand, vehicle_bus=vehicle_bus, screen_button=screen_button, tilt_flags=tilt_flags):
        self.assertEqual(get_mads_limited_brands(CP, _cp_sp(vehicle_bus, tilt_flags), params), expected)
        self.assertEqual({c.args[0] for c in params.get.call_args_list} - {"TeslaMadsScreenButton"}, set())

  def test_car_start_takes_the_tilt_from_the_effective_flags_not_the_params(self):
    """A tilt param on MADS maps nothing on a car without VCLEFT_switchStatus (opendbc sets no TILT_*_MADS flag there),
    so it must not lift the limit: that car has no MADS button at all. And the flags alone decide the other way too."""
    CP = structs.CarParams()
    CP.brand = "tesla"
    self.assertTrue(get_mads_limited_brands(CP, _cp_sp(True), self._params(MadsScreenButtonType.OFF, ScrollTiltFunction.MADS)))
    for tilt_flags in (TeslaFlagsSP.TILT_LEFT_MADS, TeslaFlagsSP.TILT_RIGHT_MADS):
      with self.subTest(tilt_flags=tilt_flags):
        self.assertFalse(get_mads_limited_brands(CP, _cp_sp(True, tilt_flags), self._params(MadsScreenButtonType.OFF)))

  def test_mads_off_takes_the_stored_tilt_on_a_car_with_the_switch_status(self):
    """With MADS off the car start maps no click to MADS (opendbc: no MADS to toggle, and the panda would RX check
    0x3C2 for it), so the flags cannot tell. On a car whose start saw VCLEFT_switchStatus the stored selection stands in:
    that click is the car's MADS button once MADS is on, and a MADS-off drive must not persist the limited set's writes.
    With MADS on, or without the switch status, the flags alone decide, as before."""
    CP = structs.CarParams()
    CP.brand = "tesla"
    with_switch_status = _cp_sp(True, TeslaFlagsSP.HAS_SWC_STATUS)
    for tilt in TILTS:
      with self.subTest(tilt=tilt):
        mads_selected = tilt == ScrollTiltFunction.MADS
        self.assertEqual(not mads_selected, get_mads_limited_brands(CP, with_switch_status, self._params(MadsScreenButtonType.OFF, tilt, mads=False)))
        self.assertEqual(mads_selected, tesla_tilt_mads_at_car_start(with_switch_status, self._params(MadsScreenButtonType.OFF, tilt, mads=False)))
    for cp_sp, mads in ((with_switch_status, True), (_cp_sp(True), False), (None, False)):
      with self.subTest(cp_sp=cp_sp, mads=mads):
        params = self._params(MadsScreenButtonType.OFF, ScrollTiltFunction.MADS, mads=mads)
        self.assertFalse(tesla_tilt_mads_at_car_start(cp_sp, params))
        self.assertEqual({c.args[0] for c in params.get.call_args_list}, set(), "read a tilt param")
    # a click the car start did map to MADS answers from the flags without reading any param
    params = self._params(MadsScreenButtonType.OFF, mads=False)
    self.assertTrue(tesla_tilt_mads_at_car_start(_cp_sp(True, TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.TILT_RIGHT_MADS), params))
    params.get.assert_not_called()
    params.get_bool.assert_not_called()


class TestSettingsFormMatchesTheCarStart(unittest.TestCase):
  """The settings pages (the comma 3X MADS panel, and sunnylink through the YAML the sweep above pins) answer from the
  stored params plus the last car start's HAS_SWC_STATUS; the car start from the flags opendbc's
  _initialize_tesla_scroll_tilt sets. Running opendbc's REAL mapping here pins the two to agree over every input, so a
  future change to that mapping (a new gate on a tilt click, say) fails this instead of a silent settings mismatch."""

  def test_settings_form_equals_the_car_start(self):
    mismatches = []
    for vehicle_bus, swc, mads, screen_button, tilt_left, tilt_right in itertools.product((True, False), SWC_STATUS, (True, False),
                                                                                          SCREEN_BUTTONS, TILTS, TILTS):
      CP = structs.CarParams()
      CP.brand = "tesla"
      CP_SP = _cp_sp(vehicle_bus, swc=swc)
      values = {"Mads": mads, "TeslaMadsScreenButton": int(screen_button), "TeslaRightScrollTiltLeft": tilt_left,
                "TeslaRightScrollTiltRight": tilt_right}
      _initialize_tesla_scroll_tilt(CP, CP_SP, {k: str(v) for k, v in values.items()})  # opendbc takes the params as strings
      params = mock.MagicMock()
      params.get = mock.MagicMock(side_effect=lambda k, v=values, **kw: v[k])
      params.get_bool = mock.MagicMock(side_effect=lambda k, v=values, **kw: bool(v[k]))
      car_start = get_mads_limited_brands(CP, CP_SP, params)
      settings = is_mads_limited("tesla", tesla_has_vehicle_bus(CP_SP), lambda sb=screen_button: sb,
                                 lambda cp_sp=CP_SP, tl=tilt_left, tr=tilt_right: tesla_tilt_mads_configured(cp_sp, tl, tr))
      if car_start != settings:
        mismatches.append((vehicle_bus, swc, mads, screen_button, tilt_left, tilt_right, car_start))
    self.assertEqual(mismatches, [], "(vehicle_bus, swc_status, mads, screen_button, tilt_left, tilt_right, car_start_says)")

  def test_the_stored_params_alone_would_disagree(self):
    """Guards the sweep above: the params-only form (what the settings pages read before the HAS_SWC_STATUS gate) must
    disagree with the car start somewhere, or the equivalence would prove nothing about the gate."""
    CP = structs.CarParams()
    CP.brand = "tesla"
    CP_SP = _cp_sp(True)  # a vehicle bus without VCLEFT_switchStatus
    values = {"Mads": True, "TeslaMadsScreenButton": int(MadsScreenButtonType.OFF), "TeslaRightScrollTiltLeft": ScrollTiltFunction.PERSONALITY,
              "TeslaRightScrollTiltRight": ScrollTiltFunction.MADS}
    _initialize_tesla_scroll_tilt(CP, CP_SP, {k: str(v) for k, v in values.items()})
    params = mock.MagicMock()
    params.get = mock.MagicMock(side_effect=lambda k, **kw: values[k])
    params.get_bool = mock.MagicMock(side_effect=lambda k, **kw: bool(values[k]))
    self.assertTrue(get_mads_limited_brands(CP, CP_SP, params))
    self.assertFalse(tesla_tilt_mads(CP_SP))  # opendbc mapped no tilt: the car has no MADS button
    self.assertFalse(is_mads_limited("tesla", True, lambda: MadsScreenButtonType.OFF,
                                     lambda: tesla_tilt_mads_selected(ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS)))
    self.assertTrue(is_mads_limited("tesla", True, lambda: MadsScreenButtonType.OFF,
                                    lambda: tesla_tilt_mads_configured(CP_SP, ScrollTiltFunction.PERSONALITY, ScrollTiltFunction.MADS)))


class TestDeviceCapabilities(unittest.TestCase):
  def test_the_generator_derives_each_flag(self):
    # what the sweep used to hand-build: False until CarParamsSPPersistent exists, then each its own CP_SP.flags bit
    for vehicle_bus, swc in itertools.product(VEHICLE_BUS, SWC_STATUS):
      with self.subTest(vehicle_bus=vehicle_bus, swc=swc):
        self.assertEqual(_device_caps(vehicle_bus, swc), (vehicle_bus is True, vehicle_bus is not None and swc))


if __name__ == "__main__":
  unittest.main()
