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


class TeslaMiciTestCase(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    texture = mock.MagicMock(width=64, height=64)
    self.update_params = mock.MagicMock()
    for target, attr, value in ((gui_app, "texture", texture), (gui_app, "font", mock.MagicMock()),
                                (tesla.ui_state, "update_params", self.update_params),  # never read the host's real params
                                (tesla.ui_state, "started", False),
                                (tesla.ui_state, "CP", SimpleNamespace(brand="tesla")),
                                (tesla.ui_state, "CP_SP", SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS))):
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

  def test_settings_button_is_tesla_only(self):
    for cp, expected in ((None, False), (SimpleNamespace(brand="toyota"), False), (SimpleNamespace(brand="tesla"), True)):
      with self.subTest(cp=cp), mock.patch.object(tesla.ui_state, "CP", cp):
        self.assertEqual(is_tesla_car(), expected)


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
