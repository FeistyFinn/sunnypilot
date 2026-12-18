"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Lean comma 4 (mici) Tesla panel: cooperative steering, the MADS screen-button finger minimum, and the onroad
VTB HUD toggle. Everything else (the MADS sub-settings) stays on sunnylink. Mirrors the 3X page
(layouts/settings/vehicle/brands/tesla.py): same params, offroad-locked, picker shown with the vehicle bus or a manual Tesla fingerprint.
"""
from collections.abc import Callable

from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType
from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigToggle, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.mads.helpers import tesla_screen_button_configurable
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

SCREEN_BUTTON_PARAM = "TeslaMadsScreenButton"

# Explicit ordinal -> label. TeslaMadsScreenButton stores the MadsScreenButtonType ORDINAL (opendbc reads that int),
# so the picker writes these keys, never a list position. The count is a MINIMUM: this fork matches touch points
# >= N in both panda and carstate_ext (VTB DIVERGENCE from upstream's ==), hence "N+".
SCREEN_BUTTON_LABELS = {
  MadsScreenButtonType.OFF: "off",
  MadsScreenButtonType.THREE_FINGER: "3+ fingers",
  MadsScreenButtonType.FOUR_FINGER: "4+ fingers",
  MadsScreenButtonType.FIVE_FINGER: "5+ fingers",
}

OFFROAD_NOTE = "Park and turn the car off to change it."
COOP_STEERING_DESC = ("Converts light steering input into steering-wheel rotation. The faster you go, the stiffer the steering gets. " +
                      OFFROAD_NOTE)
SCREEN_BUTTON_DESC = ("A multi-finger press on the car's touchscreen toggles MADS. The count is a minimum: 3+ also fires on 4- and " +
                      "5-finger touches like map zoom or climate swipes, so a higher count avoids accidental toggles. " +
                      "Off removes only the gesture. If no right scroll wheel tilt is set to MADS (in sunnylink) either, Off leaves no " +
                      "way to toggle MADS, so it forces disengage-on-brake and unified engagement on, and picking a count again does " +
                      "not restore your previous MADS settings. With a tilt set to MADS, on a car whose vehicle bus carries the " +
                      "steering-wheel switches, MADS stays toggleable, and tilting right is MADS by default. With a manual " +
                      "fingerprint it is always configurable; it takes effect only when the car's vehicle bus is detected at car start. " +
                      OFFROAD_NOTE)
VTB_HUD_DESC = ("Shows a small VTB readout on the driving screen on drives with cooperative steering enabled (hidden " +
                "while navigation is shown): " +
                "inertia mode, J, fit progress toward 200 samples, and the MADS finger minimum.")
# The slider is the warning: Off is not always just "no gesture". When no right scroll-wheel tilt is mapped to MADS
# either (sunnylink only, no picker here), a vehicle-bus car has no way left to toggle MADS, so Off re-enters the
# MADS-limited set (helpers.is_mads_limited), whose car-start writes PERSIST MadsSteeringMode=DISENGAGE and
# MadsUnifiedEngagementMode=on, and switching back to a finger count does not restore them. With a tilt on MADS it
# resets nothing, but the slider stays: the car start, not this panel, decides whether the tilt is really mapped.
OFF_CONFIRM_TITLE = "slide to turn\noff & maybe\nreset MADS"


def make_off_confirm_dialog(confirm_callback: Callable[[], None]) -> BigConfirmationDialog:
  return BigConfirmationDialog(tr(OFF_CONFIRM_TITLE), gui_app.texture("icons_mici/settings/device/power.png", 62, 64),
                               confirm_callback=confirm_callback, red=True)


def is_tesla_car() -> bool:
  # Bundle-first, like sunnylink (capabilities.py) and the 3X vehicle page (vehicle/__init__.py get_brand): a manual
  # fingerprint is the fallback when FW fingerprinting fails (e.g. after a Tesla update), and the last-seen CarParams may
  # then be a stale MOCK -- or another brand's. Only without a manual selection does the last-seen CarParams decide.
  bundle = ui_state.car_platform_bundle
  if isinstance(bundle, dict) and bundle.get("brand"):
    return bundle["brand"] == "tesla"
  return ui_state.CP is not None and ui_state.CP.brand == "tesla"


def read_screen_button(params: Params) -> int:
  # An out-of-range value (e.g. a finger COUNT written as 5) sets no finger bit in opendbc's
  # _initialize_tesla_mads_screen_button, so the car treats it as Off; show it that way.
  value = params.get(SCREEN_BUTTON_PARAM, return_default=True)
  return int(value) if value in SCREEN_BUTTON_LABELS else MadsScreenButtonType.OFF


class MadsScreenButtonPickerMici(NavScroller):
  """Radio list of finger minimums. Off sits behind a red slide-to-confirm because it resets the MADS settings;
  a tap-to-cycle toggle would pass through Off on the way between counts."""

  def __init__(self, params: Params):
    super().__init__()
    self._params = params
    self.selected = read_screen_button(params)

    # GreyBigButton leaves line breaks to the caller: the first line must clear the icon (top right)
    header = GreyBigButton(tr("finger minimum"), tr("3+ also fires on\n4 and 5 fingers"),
                           gui_app.texture("icons_mici/setup/green_info.png", 64, 64))
    self.options: dict[int, BigToggle] = {}
    for ordinal, label in SCREEN_BUTTON_LABELS.items():
      value = tr("may reset MADS") if ordinal == MadsScreenButtonType.OFF else ""
      option = BigToggle(tr(label), value, toggle_callback=lambda _checked, o=ordinal: self._on_tap(o))
      option.set_enabled(lambda: ui_state.is_offroad())
      self.options[ordinal] = option
    self._scroller.add_widgets([header, *self.options.values()])
    self._sync()

  def show_event(self):
    super().show_event()
    self.refresh()

  def refresh(self) -> None:
    self.selected = read_screen_button(self._params)
    self._sync()

  def _sync(self) -> None:
    for ordinal, option in self.options.items():
      option.set_checked(ordinal == self.selected)

  def _on_tap(self, ordinal: int) -> None:
    if ordinal == MadsScreenButtonType.OFF and self.selected != MadsScreenButtonType.OFF and ui_state.is_offroad():
      gui_app.push_widget(make_off_confirm_dialog(lambda: self._select(MadsScreenButtonType.OFF)))
      self._sync()  # BigToggle already flipped its own pill; Off is not selected until the slide confirms
      return
    self._select(ordinal)

  def _select(self, ordinal: int) -> None:
    # Re-checked here, not only via set_enabled: the car can start while the Off slider is open.
    if ui_state.is_offroad():
      self._params.put(SCREEN_BUTTON_PARAM, int(ordinal), block=True)
      self.selected = ordinal
    self._sync()


class TeslaLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    self._coop_toggle = BigParamControl(tr("cooperative steering"), "TeslaCoopSteering", description=tr(COOP_STEERING_DESC))
    self._coop_toggle.set_enabled(lambda: ui_state.is_offroad())

    self.screen_button_picker = MadsScreenButtonPickerMici(self._params)
    self._screen_button_btn = BigButton(tr("mads screen button"), tr(SCREEN_BUTTON_LABELS[self.screen_button_picker.selected]),
                                        description=tr(SCREEN_BUTTON_DESC))
    self._screen_button_btn.set_click_callback(lambda: gui_app.push_widget(self.screen_button_picker))
    # Shown when the car start detected the vehicle bus (the deprecated Tesla harness) or a manual Tesla fingerprint is
    # selected; CP_SP is None until a car is seen. The one shared predicate also decides the 3X page and sunnylink.
    self._screen_button_btn.set_visible(lambda: tesla_screen_button_configurable(ui_state.CP_SP, ui_state.car_platform_bundle))
    self._screen_button_btn.set_enabled(lambda: ui_state.is_offroad())

    self._vtb_hud_toggle = BigParamControl(tr("vtb hud"), "TeslaVtbHud", description=tr(VTB_HUD_DESC))

    self._scroller.add_widgets([self._coop_toggle, self._screen_button_btn, self._vtb_hud_toggle])
    self._refresh_toggles = (self._coop_toggle, self._vtb_hud_toggle)

  def show_event(self):
    super().show_event()
    # Mirror external changes (sunnylink, ssh) each time the panel opens.
    ui_state.update_params()
    for toggle in self._refresh_toggles:
      toggle.refresh()
    self.screen_button_picker.refresh()

  def _update_state(self):
    super()._update_state()
    self.sync_screen_button_value()

  def sync_screen_button_value(self) -> None:
    # The picker keeps its selection in memory, so this is a dict lookup per frame, not a params read.
    label = tr(SCREEN_BUTTON_LABELS[self.screen_button_picker.selected])
    if label != self._screen_button_btn.value:
      self._screen_button_btn.set_value(label)
