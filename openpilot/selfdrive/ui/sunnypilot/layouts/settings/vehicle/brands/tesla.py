"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.mads.helpers import tesla_screen_button_configurable
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp, toggle_item_sp

# The count is a FLOOR, not an exact match: this fork's panda hook grants on `touch points >= N`
# (the on-car-confirmed fix for the N-finger controlsMismatchLateral storm), so a lower setting
# also fires on higher-finger gestures such as map zoom and climate swipes. 5 is the count
# validated on-car. The default is upstream's Off; installs that predate the param are seeded
# 3-finger by params_migration -- with `>=`, that floor also accepts 4- and 5-finger gestures.
# Off is not always merely "no gesture": unless a right scroll-wheel tilt is mapped to MADS (sunnylink only),
# a vehicle-bus car has no way left to toggle MADS, so Off re-enters the MADS-limited set (see
# get_mads_limited_brands), which forces Disengage-on-brake + UEM on. Those writes persist and are NOT
# restored by switching back to a finger count, so the warning is load-bearing -- do not trim it (pinned by
# tests/test_tesla_screen_button_desc.py).
# (MadsMainCruiseAllowed is cleared for every Tesla either way, so it is deliberately not attributed to Off.)
SCREEN_BUTTON_DESC = (
  "Use a multi-finger press on the infotainment screen as a MADS button. " +
  "The selected count is a minimum -- 3 Finger also triggers on 4- and 5-finger gestures, " +
  "so a higher setting avoids accidental toggles from map zoom or climate swipes. " +
  "Off disables only the gesture. " +
  "<b>Note: if no right scroll wheel tilt is set to MADS (in sunnylink) either, Off leaves no other way to toggle " +
  "MADS, so it forces Steering Mode on Brake to Disengage and Unified Engagement Mode on, and picking a finger " +
  "count again does not restore your previous MADS settings. With a tilt set to MADS, on a car whose vehicle bus " +
  "carries the steering-wheel switches, MADS stays toggleable, and tilting right is MADS by default.</b>"
)


class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.coop_steering_toggle = toggle_item_sp(tr("Cooperative Steering"), "", param="TeslaCoopSteering")
    # The widget writes the selected button INDEX to the param, which is exactly the
    # MadsScreenButtonType ordinal opendbc reads (OFF=0, THREE=1, FOUR=2, FIVE=3) -- so the button
    # order below is load-bearing; do not reorder it.
    self.mads_screen_button = multiple_button_item_sp(
      title=lambda: tr("MADS Screen Button"),
      description="",
      buttons=[lambda: tr("Off"), lambda: tr("3 Finger"), lambda: tr("4 Finger"), lambda: tr("5 Finger")],
      param="TeslaMadsScreenButton",
      inline=False,
    )
    self.items = [self.coop_steering_toggle, self.mads_screen_button]

  def update_settings(self):
    coop_steering_desc = (
      f"{tr('Converts light steering input into steering-wheel rotation.')}<br>" +
      f"{tr('The faster you go, the stiffer the steering gets.')}"
    )
    mads_screen_button_desc = tr(SCREEN_BUTTON_DESC)   # the load-bearing Off warning: see SCREEN_BUTTON_DESC

    enable_offroad_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
    if not ui_state.is_offroad():
      coop_steering_desc = f"<b>{enable_offroad_msg}</b><br><br>{coop_steering_desc}"
      mads_screen_button_desc = f"<b>{enable_offroad_msg}</b><br><br>{mads_screen_button_desc}"

    self.coop_steering_toggle.set_description(coop_steering_desc)
    self.mads_screen_button.set_description(mads_screen_button_desc)

    # Shown when the car start detected the vehicle bus (the deprecated Tesla harness) or a manual Tesla fingerprint is
    # selected (the fallback when a Tesla update breaks FW fingerprinting); CP_SP is None until the car has been seen.
    self.mads_screen_button.set_visible(tesla_screen_button_configurable(ui_state.CP_SP, ui_state.car_platform_bundle))

    offroad = ui_state.is_offroad()
    self.coop_steering_toggle.action_item.set_enabled(offroad)
    self.mads_screen_button.action_item.set_enabled(offroad)
