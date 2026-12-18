"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Wiring tests for the comma 4 (mici) Tesla panel, GL-free: textures and fonts are mocked, so no window opens
(raylib_nb's InitWindow segfaults intermittently on macOS). Each test runs in its own OPENPILOT_PREFIX, so the
real Params the widgets write are isolated and read back for the assertions.
"""
from types import SimpleNamespace
from unittest import mock

from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.sunnypilot.mici.layouts import tesla
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tesla import (SCREEN_BUTTON_LABELS, SCREEN_BUTTON_PARAM, TeslaLayoutMici, is_tesla_car,
                                                                  read_screen_button)
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.system.ui.widgets.slider import RedBigSlider

ORDINALS = (MadsScreenButtonType.OFF, MadsScreenButtonType.THREE_FINGER, MadsScreenButtonType.FOUR_FINGER, MadsScreenButtonType.FIVE_FINGER)
COUNTS = ORDINALS[1:]
TESLA_BUNDLE = {"platform": "TESLA_MODEL_3", "make": "Tesla", "brand": "tesla", "model": "Model 3 (with HW3)"}


class TeslaMiciTestCase(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    texture = mock.MagicMock(width=64, height=64)
    self.update_params = mock.MagicMock()
    for target, attr, value in ((gui_app, "texture", texture), (gui_app, "font", mock.MagicMock()),
                                (tesla.ui_state, "update_params", self.update_params),  # never read the host's real params
                                (tesla.ui_state, "started", False),
                                (tesla.ui_state, "CP", SimpleNamespace(brand="tesla")),
                                (tesla.ui_state, "CP_SP", SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS)),
                                (tesla.ui_state, "car_platform_bundle", None)):
      patcher = mock.patch.object(target, attr, value)
      patcher.start()
      self.addCleanup(patcher.stop)
    self.push_widget = self._patch(gui_app, "push_widget")
    self.params = Params()
    self.panel = TeslaLayoutMici()
    self.picker = self.panel.screen_button_picker

  def _patch(self, target, attr):
    patcher = mock.patch.object(target, attr)
    self.addCleanup(patcher.stop)
    return patcher.start()

  def tap(self, widget):
    widget._handle_mouse_release(MousePos(0, 0))

  def set_onroad(self, onroad: bool):
    tesla.ui_state.started = onroad

  def screen_button_param(self) -> int:
    return self.params.get(SCREEN_BUTTON_PARAM, return_default=True)


class TestTeslaPanelWiring(TeslaMiciTestCase):
  def test_params_are_the_ones_opendbc_and_the_hud_read(self):
    self.assertEqual(self.panel._coop_toggle.param, "TeslaCoopSteering")
    self.assertEqual(self.panel._vtb_hud_toggle.param, "TeslaVtbHud")
    self.assertEqual(SCREEN_BUTTON_PARAM, "TeslaMadsScreenButton")

  def test_coop_toggle_writes_param(self):
    self.tap(self.panel._coop_toggle)
    self.assertTrue(self.params.get_bool("TeslaCoopSteering"))

  def test_labels_are_keyed_by_enum_ordinal(self):
    """TeslaMadsScreenButton stores the MadsScreenButtonType ORDINAL, not a finger count: 3 means five fingers."""
    self.assertEqual(SCREEN_BUTTON_LABELS, {
      MadsScreenButtonType.OFF: "off",
      MadsScreenButtonType.THREE_FINGER: "3+ fingers",
      MadsScreenButtonType.FOUR_FINGER: "4+ fingers",
      MadsScreenButtonType.FIVE_FINGER: "5+ fingers",
    })
    self.assertEqual(list(self.picker.options), list(ORDINALS))

  def test_selecting_a_count_writes_its_ordinal(self):
    for ordinal in COUNTS:
      with self.subTest(ordinal=ordinal):
        self.tap(self.picker.options[ordinal])
        self.assertEqual(self.screen_button_param(), ordinal)
        self.assertEqual(self.picker.selected, ordinal)
        self.assertEqual([o for o, opt in self.picker.options.items() if opt._checked], [ordinal])
    self.push_widget.assert_not_called()

  def test_retapping_the_selected_count_keeps_it_selected(self):
    self.tap(self.picker.options[MadsScreenButtonType.FIVE_FINGER])
    self.tap(self.picker.options[MadsScreenButtonType.FIVE_FINGER])  # BigToggle flips its own pill on every tap
    self.assertEqual(self.screen_button_param(), MadsScreenButtonType.FIVE_FINGER)
    self.assertTrue(self.picker.options[MadsScreenButtonType.FIVE_FINGER]._checked)

  def test_panel_value_follows_the_selection(self):
    self.tap(self.picker.options[MadsScreenButtonType.FOUR_FINGER])
    self.panel.sync_screen_button_value()
    self.assertEqual(self.panel._screen_button_btn.value, "4+ fingers")


class TestOffNeedsSlideToConfirm(TeslaMiciTestCase):
  def setUp(self):
    super().setUp()
    self.tap(self.picker.options[MadsScreenButtonType.FIVE_FINGER])

  def _tap_off(self) -> BigConfirmationDialog:
    self.tap(self.picker.options[MadsScreenButtonType.OFF])
    self.push_widget.assert_called_once()
    dialog = self.push_widget.call_args.args[0]
    self.assertIsInstance(dialog, BigConfirmationDialog)
    return dialog

  def test_off_warning_names_the_tilt_exception(self):
    """Off resets the MADS settings only when no right scroll-wheel tilt is a MADS button either (helpers.is_mads_limited),
    and the tilts are set in sunnylink only, so the description must say where the other MADS button lives."""
    desc = tesla.SCREEN_BUTTON_DESC
    assert "Off removes only the gesture" in desc
    assert "tilt is set to MADS (in sunnylink)" in desc and "MADS stays toggleable" in desc
    assert "tilting right is MADS by default" in desc  # params_keys.h: a fresh install's Off forces nothing
    assert "does not restore" in desc

  def test_tapping_off_only_opens_a_red_warning_slider(self):
    dialog = self._tap_off()
    self.assertIsInstance(dialog._slider, RedBigSlider)
    assert "reset MADS" in dialog._slider._label.text
    # nothing written and the Off pill not lit until the slide confirms
    self.assertEqual(self.screen_button_param(), MadsScreenButtonType.FIVE_FINGER)
    self.assertFalse(self.picker.options[MadsScreenButtonType.OFF]._checked)
    self.assertTrue(self.picker.options[MadsScreenButtonType.FIVE_FINGER]._checked)

  def test_confirming_the_slide_writes_off(self):
    dialog = self._tap_off()
    dialog._confirm_callback()
    self.assertEqual(self.screen_button_param(), MadsScreenButtonType.OFF)
    self.assertEqual(self.picker.selected, MadsScreenButtonType.OFF)

  def test_car_started_while_slider_open_writes_nothing(self):
    dialog = self._tap_off()
    self.set_onroad(True)
    dialog._confirm_callback()
    self.assertEqual(self.screen_button_param(), MadsScreenButtonType.FIVE_FINGER)
    self.assertEqual(self.picker.selected, MadsScreenButtonType.FIVE_FINGER)

  def test_off_when_already_off_needs_no_confirm(self):
    self._tap_off()._confirm_callback()
    self.push_widget.reset_mock()
    self.tap(self.picker.options[MadsScreenButtonType.OFF])
    self.push_widget.assert_not_called()
    self.assertTrue(self.picker.options[MadsScreenButtonType.OFF]._checked)


class TestOffroadLockAndGating(TeslaMiciTestCase):
  def test_coop_and_screen_button_lock_onroad_hud_does_not(self):
    self.assertTrue(self.panel._coop_toggle.enabled)
    self.assertTrue(self.panel._screen_button_btn.enabled)
    self.assertTrue(all(opt.enabled for opt in self.picker.options.values()))

    self.set_onroad(True)
    self.assertFalse(self.panel._coop_toggle.enabled)
    self.assertFalse(self.panel._screen_button_btn.enabled)
    self.assertFalse(any(opt.enabled for opt in self.picker.options.values()))
    self.assertTrue(self.panel._vtb_hud_toggle.enabled)  # display-only, safe to flip while driving

  def test_onroad_select_is_refused_even_if_a_tap_lands(self):
    self.set_onroad(True)
    self.picker._on_tap(MadsScreenButtonType.THREE_FINGER)
    self.assertEqual(self.screen_button_param(), MadsScreenButtonType.OFF)  # still the default
    self.push_widget.assert_not_called()

  def test_picker_hidden_without_vehicle_bus(self):
    btn = self.panel._screen_button_btn
    for cp_sp, visible in ((None, False), (SimpleNamespace(flags=TeslaFlagsSP.COOP_STEERING), False),
                           (SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING), True)):
      with self.subTest(cp_sp=cp_sp), mock.patch.object(tesla.ui_state, "CP_SP", cp_sp):
        self.assertEqual(btn.is_visible, visible)
    self.assertTrue(self.panel._coop_toggle.is_visible)  # coop steering does not need the vehicle bus

  def test_manual_tesla_fingerprint_shows_the_picker_without_the_vehicle_bus(self):
    """A manual fingerprint is the fallback when a Tesla update breaks FW fingerprinting: the picker must be
    configurable then even though no car start has written HAS_VEHICLE_BUS yet."""
    btn = self.panel._screen_button_btn
    for cp_sp, bundle, visible in ((None, TESLA_BUNDLE, True), (SimpleNamespace(flags=0), TESLA_BUNDLE, True),
                                   (None, {"platform": "TOYOTA_RAV4", "brand": "toyota"}, False),
                                   (None, {"platform": "", "brand": "tesla"}, False), (None, None, False)):
      with self.subTest(cp_sp=cp_sp, bundle=bundle), mock.patch.object(tesla.ui_state, "CP_SP", cp_sp), \
           mock.patch.object(tesla.ui_state, "car_platform_bundle", bundle):
        self.assertEqual(btn.is_visible, visible)

  def test_settings_button_is_tesla_only(self):
    for cp, expected in ((None, False), (SimpleNamespace(brand="toyota"), False), (SimpleNamespace(brand="tesla"), True)):
      with self.subTest(cp=cp), mock.patch.object(tesla.ui_state, "CP", cp):
        self.assertEqual(is_tesla_car(), expected)

  def test_settings_button_follows_a_manual_tesla_fingerprint(self):
    """Bundle-first like sunnylink and the 3X vehicle page: a manual Tesla fingerprint shows the panel even while the
    last-seen CarParams are a stale MOCK (stock, or a failed fingerprint after a Tesla update)."""
    for cp, bundle, expected in ((SimpleNamespace(brand="mock"), TESLA_BUNDLE, True), (None, TESLA_BUNDLE, True),
                                 (SimpleNamespace(brand="mock"), {"platform": "TOYOTA_RAV4", "brand": "toyota"}, False),
                                 (SimpleNamespace(brand="mock"), None, False),
                                 # bundle-first: a manual NON-Tesla selection hides the panel even over a stale Tesla CP,
                                 # as on sunnylink and the 3X page (the forced platform starts the car as that brand)
                                 (SimpleNamespace(brand="tesla"), {"platform": "TOYOTA_RAV4", "brand": "toyota"}, False),
                                 (SimpleNamespace(brand="tesla"), None, True)):
      with self.subTest(cp=cp, bundle=bundle), mock.patch.object(tesla.ui_state, "CP", cp), \
           mock.patch.object(tesla.ui_state, "car_platform_bundle", bundle):
        self.assertEqual(is_tesla_car(), expected)


class TestUiStateBundleCache(TeslaMiciTestCase):
  def test_update_params_refreshes_the_manual_fingerprint(self):
    """The panel predicates read ui_state.car_platform_bundle every frame, so the periodic UIStateSP.update_params must
    refresh it from CarPlatformBundle -- selecting or removing a manual fingerprint (on-device or via sunnylink) has to
    show/hide the Tesla panel and the picker without a restart."""
    from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
    # CP/CP_SP None: no car seen yet, so is_tesla_car() and the picker can only come from the bundle
    with mock.patch.object(tesla.ui_state, "params", self.params), mock.patch.object(tesla.ui_state, "CP", None), \
         mock.patch.object(tesla.ui_state, "CP_SP", None):
      self.params.put("CarPlatformBundle", TESLA_BUNDLE, block=True)
      UIStateSP.update_params(tesla.ui_state)
      self.assertEqual(tesla.ui_state.car_platform_bundle, TESLA_BUNDLE)
      self.assertTrue(is_tesla_car())
      self.assertTrue(self.panel._screen_button_btn.is_visible)
      self.params.remove("CarPlatformBundle")
      UIStateSP.update_params(tesla.ui_state)
      self.assertIsNone(tesla.ui_state.car_platform_bundle)
      self.assertFalse(is_tesla_car())
      self.assertFalse(self.panel._screen_button_btn.is_visible)


class TestRefreshFromParams(TeslaMiciTestCase):
  def test_show_event_mirrors_external_changes(self):
    """sunnylink / ssh can change the params while the panel object lives; opening it must show the new values."""
    self.params.put_bool("TeslaCoopSteering", True, block=True)
    self.params.put_bool("TeslaVtbHud", True, block=True)
    self.params.put(SCREEN_BUTTON_PARAM, MadsScreenButtonType.THREE_FINGER, block=True)
    self.panel.show_event()
    self.panel.sync_screen_button_value()
    self.assertTrue(self.panel._coop_toggle._checked)
    self.assertTrue(self.panel._vtb_hud_toggle._checked)
    self.assertEqual(self.picker.selected, MadsScreenButtonType.THREE_FINGER)
    self.assertEqual(self.panel._screen_button_btn.value, "3+ fingers")
    self.update_params.assert_called()

  def test_out_of_range_value_reads_as_off(self):
    # e.g. a finger COUNT (5) written instead of the ordinal: opendbc sets no finger bit, so the car has it off
    self.params.put(SCREEN_BUTTON_PARAM, 5, block=True)
    self.assertEqual(read_screen_button(self.params), MadsScreenButtonType.OFF)
