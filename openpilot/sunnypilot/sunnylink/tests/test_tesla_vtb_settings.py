"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The sunnylink remote page is the comma 4's main configuration surface for the VTB (cooperative steering) Tesla
params: its small on-device UI has no Developer UI and no tici settings panels. These tests pin what the remote
page offers for each of them, so a schema edit cannot quietly offer a value the car ignores, drop a gate, or
reword away a safety note.
"""
from typing import Any

from opendbc.sunnypilot.car.tesla.coop_steering import STEER_INERTIA_J, STEER_INERTIA_J_MAX
from opendbc.sunnypilot.car.interfaces import TESLA_SCROLL_TILT_CLICKS
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction
from openpilot.common.params import Params, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import generate_schema

# Read once per drive, at car start (CarParamsSP flags / panda safetyParam). See test_remote_write_safety.py.
INIT_TIME_KEYS = ("TeslaCoopSteering", "TeslaCoopSteeringInertiaJ", "TeslaMadsScreenButton", "TeslaRightScrollTiltLeft",
                  "TeslaRightScrollTiltRight")
TILT_KEYS = ("TeslaRightScrollTiltLeft", "TeslaRightScrollTiltRight")
# Shown where the car start can detect the vehicle bus, or ahead of it with a manual fingerprint
VEHICLE_BUS_OR_MANUAL_FINGERPRINT = [{"type": "any", "conditions": [
  {"type": "capability", "field": "tesla_has_vehicle_bus", "equals": True},
  {"type": "capability", "field": "manual_fingerprint", "equals": True},
]}]

WIDGET_PARAM_TYPE = {
  "toggle": ParamKeyType.BOOL,
  "multiple_button": ParamKeyType.INT,
}


def schema():
  return generate_schema()


def _tesla_items(schema: dict[str, Any]) -> dict[str, dict[str, Any]]:
  return {item["key"]: item for item in schema["vehicle_settings"]["tesla"]["items"]}


def _rule_types(rules: list[dict[str, Any]] | None) -> set[str]:
  return {rule.get("type", "") for rule in rules or []}


def _panel_item(schema: dict[str, Any], panel_id: str, key: str) -> tuple[dict[str, Any], dict[str, Any]] | None:
  panel = next(p for p in schema["panels"] if p["id"] == panel_id)
  for section in panel.get("sections", []):
    for item in section.get("items", []):
      if item["key"] == key:
        return section, item
  return None


class TestTeslaVtbSettings(OpenpilotTestCase):
  def test_tesla_section_exposes_every_vtb_param(self, schema):
    keys = set(_tesla_items(schema))
    assert {"TeslaCoopSteering", "TeslaCoopSteeringInertiaJ", "TeslaMadsScreenButton", "TeslaVtbHud", *TILT_KEYS} <= keys

  def test_widget_matches_param_type(self, schema):
    """A toggle writes a bool and a multiple_button an int; a mismatch makes saveParams store a value of the
    wrong type, which the device then reads back as garbage at car start."""
    params = Params()
    for key, item in _tesla_items(schema).items():
      if item["widget"] in WIDGET_PARAM_TYPE:
        assert params.get_type(key) == WIDGET_PARAM_TYPE[item["widget"]], key
    assert params.get_type("TeslaCoopSteeringInertiaJ") == ParamKeyType.FLOAT

  def test_init_time_params_are_offroad_only_with_cycle_badge(self, schema):
    """Each of these is applied only at the next car start, so the page must refuse writes while driving and
    say that the change waits for the next drive."""
    items = _tesla_items(schema)
    for key in INIT_TIME_KEYS:
      assert "offroad_only" in _rule_types(items[key].get("enablement")), key
      assert items[key].get("needs_onroad_cycle") is True, key
      assert "next drive" in items[key]["description"], key

  def test_screen_button_options_are_enum_ordinals(self, schema):
    """The stored value is a MadsScreenButtonType ORDINAL, not a finger count: 3 means five fingers."""
    item = _tesla_items(schema)["TeslaMadsScreenButton"]
    assert [(o["value"], o["label"]) for o in item["options"]] == [
      (MadsScreenButtonType.OFF, "Off"),
      (MadsScreenButtonType.THREE_FINGER, "3 Finger"),
      (MadsScreenButtonType.FOUR_FINGER, "4 Finger"),
      (MadsScreenButtonType.FIVE_FINGER, "5 Finger"),
    ]

  def test_screen_button_description_keeps_minimum_semantics_and_off_warning(self, schema):
    """The count is a FLOOR (the panda and carstate_ext match touch points >= N, the on-car fix for the MADS
    storm), and Off re-enters the MADS-limited set, which persists Disengage-on-brake + UEM on and is not
    undone by picking a count again. Both are load-bearing for a user with no on-device picker."""
    desc = _tesla_items(schema)["TeslaMadsScreenButton"]["description"]
    assert "minimum" in desc
    assert "4- and 5-finger" in desc
    assert "Disengage" in desc and "Unified Engagement Mode" in desc
    assert "does not restore" in desc
    # Off forces those only when no scroll-wheel tilt is a MADS button either (helpers.is_mads_limited), and the tilt
    # right is one by default (params_keys.h), so a fresh install's Off forces nothing
    assert "tilt is set to MADS" in desc and "stays toggleable" in desc
    assert "tilting right is MADS by default" in desc

  def test_screen_button_and_tilts_need_vehicle_bus_or_manual_fingerprint(self, schema):
    """Shown when the car start detected the vehicle bus OR a manual fingerprint is selected (the fallback when a Tesla
    update breaks FW fingerprinting). The tilt pickers share the screen-button picker's rule: the tilt is read from the
    vehicle bus too. openpilot/sunnypilot/mads/tests/test_screen_button_visibility_parity.py locks the semantics against
    the Python predicate the device panels use; this pins the compiled shape."""
    items = _tesla_items(schema)
    for key in ("TeslaMadsScreenButton", *TILT_KEYS):
      assert (items[key].get("visibility") or []) == VEHICLE_BUS_OR_MANUAL_FINGERPRINT, key

  def test_tilt_options_are_enum_ordinals(self, schema):
    """The stored value is a ScrollTiltFunction ORDINAL, the int opendbc _initialize_tesla_scroll_tilt reads."""
    items = _tesla_items(schema)
    for key in TILT_KEYS:
      assert items[key]["widget"] == "multiple_button", key
      assert [(o["value"], o["label"]) for o in items[key]["options"]] == [
        (ScrollTiltFunction.OFF, "Off"),
        (ScrollTiltFunction.PERSONALITY, "Driving Personality"),
        (ScrollTiltFunction.MADS, "MADS"),
      ], key

  def test_tilt_defaults_match_opendbc(self):
    """params_keys.h holds the defaults a fresh install reads (left Personality, right MADS); opendbc falls back to its own
    when a key is missing from the params list. The two must agree, and each must be an offered option."""
    params = Params()
    defaults = {param: default for param, default, *_ in TESLA_SCROLL_TILT_CLICKS}
    assert set(defaults) == set(TILT_KEYS)
    assert defaults == {"TeslaRightScrollTiltLeft": ScrollTiltFunction.PERSONALITY, "TeslaRightScrollTiltRight": ScrollTiltFunction.MADS}
    for key in TILT_KEYS:
      assert params.get_default_value(key) == defaults[key], key

  def test_tilt_descriptions_explain_each_function(self, schema):
    """Personality only acts under openpilot longitudinal (selfdrived steps it on a gapAdjustCruise release only then),
    MADS is a second MADS button next to the screen gesture (and maps to nothing with MADS off: opendbc
    _initialize_tesla_scroll_tilt), and the tilt is read from the vehicle bus."""
    items = _tesla_items(schema)
    for key, side in zip(TILT_KEYS, ("left", "right"), strict=True):
      desc = items[key]["description"]
      assert f"to the {side}" in desc, key
      assert "driving personality" in desc and "openpilot longitudinal" in desc, key
      assert "toggles MADS" in desc and "screen gesture" in desc and "while MADS is on" in desc, key
      assert "vehicle bus" in desc, key

  def test_tilt_descriptions_warn_of_the_limited_set(self, schema):
    """The tilts are a way into the MADS-limited set too: with the screen button Off, moving the last tilt off MADS
    leaves no MADS button (helpers.is_mads_limited), and the next car start persists Disengage-on-brake + UEM on, which
    setting MADS again does not undo. The tilt pickers are sunnylink only, so this text is the only warning there is."""
    items = _tesla_items(schema)
    for key in TILT_KEYS:
      desc = items[key]["description"]
      assert "Screen Button is Off" in desc and "no MADS button" in desc, key
      assert "Disengage" in desc and "Unified Engagement Mode" in desc, key
      assert "does not restore" in desc, key

  def test_inertia_j_range_is_used_verbatim(self, schema):
    """Every offered J must reach the shadow feed-forward unchanged: coop_steering clips J to
    [0, STEER_INERTIA_J_MAX] and treats 0 as 'use the default', so a slider past either end would store a value
    the car silently replaces."""
    item = _tesla_items(schema)["TeslaCoopSteeringInertiaJ"]
    assert item["widget"] == "option"
    assert 0.0 < item["min"] < item["max"] <= STEER_INERTIA_J_MAX
    n_steps = (item["max"] - item["min"]) / item["step"]
    assert abs(n_steps - round(n_steps)) < 1e-9, "max must sit on the step grid"

  def test_inertia_j_default_is_offered_and_described(self, schema):
    item = _tesla_items(schema)["TeslaCoopSteeringInertiaJ"]
    default = Params().get_default_value("TeslaCoopSteeringInertiaJ")
    assert default == STEER_INERTIA_J, "params_keys.h default drifted from the opendbc default"
    assert item["min"] <= default <= item["max"]
    on_grid = (default - item["min"]) / item["step"]
    assert abs(on_grid - round(on_grid)) < 1e-9, "the default must be a selectable slider value"
    assert f"Default {default}" in item["description"]

  def test_inertia_j_is_shadow_only_and_gated(self, schema):
    """J only does anything with cooperative steering on (_initialize_coop_steering ignores it otherwise), and it
    is a tuning constant, so it sits behind Show Advanced Controls."""
    item = _tesla_items(schema)["TeslaCoopSteeringInertiaJ"]
    assert "Shadow only" in item["description"]
    enablement = item.get("enablement") or []
    assert {"type": "param", "key": "TeslaCoopSteering", "equals": True} in enablement
    assert {"type": "param", "key": "ShowAdvancedControls", "equals": True} in enablement

  def test_vtb_hud_is_a_display_only_mici_toggle(self, schema):
    """The strip lives only in the comma 4 (mici) HUD and never feeds controls, so it is not offroad-gated and
    has no restart badge."""
    item = _tesla_items(schema)["TeslaVtbHud"]
    assert item["widget"] == "toggle"
    assert {"type": "capability", "field": "device_type", "equals": "mici"} in (item.get("visibility") or [])
    assert "offroad_only" not in _rule_types(item.get("enablement"))
    assert not item.get("needs_onroad_cycle", False)


class TestWideCameraAtLowSpeed(OpenpilotTestCase):
  def test_exposed_once_on_visuals_for_every_device(self, schema):
    """Both the tici and the mici road views honor this param, so it must not carry hide_on_mici."""
    found = _panel_item(schema, "visuals", "WideCameraAtLowSpeed")
    assert found is not None, "WideCameraAtLowSpeed missing from the visuals page"
    section, item = found
    assert item["widget"] == "toggle"
    assert Params().get_type("WideCameraAtLowSpeed") == ParamKeyType.BOOL
    hide_on_mici = {"type": "not", "condition": {"type": "capability", "field": "device_type", "equals": "mici"}}
    assert hide_on_mici not in (item.get("visibility") or []) + (section.get("visibility") or [])
