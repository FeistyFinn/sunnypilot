"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.selfdrive.ui.mici.onroad.hud_renderer import SET_SPEED_PERSISTENCE, HudRenderer
from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.vtb_strip import VtbHudStrip
from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_indicators import BlindSpotIndicators
from openpilot.selfdrive.ui.ui_state import ui_state


class HudRendererSP(HudRenderer):
  def __init__(self):
    super().__init__()
    self.blind_spot_indicators = BlindSpotIndicators()
    self.vtb_strip = VtbHudStrip()
    self._sp_engaged: bool = False
    self._drew_jetlink_waiting: bool = False

  def _update_state(self) -> None:
    super()._update_state()
    self.blind_spot_indicators.update()
    self.vtb_strip.update()  # once per frame: it integrates the FIT meter's frame time

    sp_engaged = ui_state.engaged
    if sp_engaged != self._sp_engaged:
      self._chestnut_fade_time = rl.get_time() if sp_engaged else 0
    self._sp_engaged = sp_engaged

  def _render(self, rect: rl.Rectangle) -> None:
    super()._render(rect)
    self.blind_spot_indicators.render(rect)
    # yield the top of the screen to alerts and to the set-speed box (drawn by super()._render just above)
    self.vtb_strip.set_can_draw(self._can_draw_top_icons and not self.drawing_top_icons())
    self.vtb_strip.render(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    """Upstream's model-source slot (bottom left). jetlink feeds chestnut_state (UIStateSP), so upstream draws the link's
    loading, active and failed icons as a chestnut's. Upstream never draws READY; jetlink's waiting is READY, and onroad is
    where it matters: the big model is ready and waits for the driver to disengage fully. So that one is drawn here, the
    green icon dimmed, at upstream's place and with its fade (2.5 s after a change or an engage, MADS included)."""
    if not ui_state.jetlink_waiting:
      self._drew_jetlink_waiting = False
      super()._draw_model_source(rect)
      return
    icon = self._txt_chestnut_green
    now = rl.get_time()
    if not self._drew_jetlink_waiting:
      self._drew_jetlink_waiting = True
      self._chestnut_fade_time = now
      self._chestnut_icon = None  # whatever upstream draws next is a change, and fades in again
    alpha = self._chestnut_alpha_filter.update(now - self._chestnut_fade_time < SET_SPEED_PERSISTENCE)
    if alpha < 1e-2:
      return
    pos = rl.Vector2(rect.x + 14, rect.y + rect.height - 10 - icon.height)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * jetlink_ui.WAITING_OPACITY * alpha)))
