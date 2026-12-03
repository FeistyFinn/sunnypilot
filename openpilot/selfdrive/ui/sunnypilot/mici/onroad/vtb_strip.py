"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Compact VTB / MADS readout for the comma 4 (mici) onroad HUD -- the mici counterpart of the 3X Developer UI's
VTB trio, so in-car testing keeps a live on-screen signal with no logger running on the device.

Two rows in the top-right corner of the camera view, clear of the confidence ball (right edge) and the blind-spot
icons (from y=100):
  VTB <mode>   J <J>
  FIT <n>/200  MADS <floor>+

Shown when TeslaVtbHud is on, the car is a Tesla and the drive started with cooperative steering ENABLED: coopActive
is the per-drive COOP_STEERING flag (latched at car start), not "openpilot is steering", so the gate is sticky per
session (reset when ui_state.started_time is re-stamped) and SHADOW shows from the start of such a drive. J is the
inertiaJUsed the FF actually used, or the configured J while openpilot is not steering (the FF zeroes it then).
It yields to upstream's top-of-screen elements: it fades out while an alert is up or the set-speed box is drawn,
and it is not drawn at all when the camera view is too narrow for it beside the left column (navigation shown).
"""
import time
from collections.abc import Callable

import raylib_nb as rl

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.elements import VTB_FIT_COLORS, VTB_MODE_COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.vtb_fit import VTB_FIT_SAMPLES, VtbFitAccumulator, vtb_fit_status, vtb_mode
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

PARAM_REFRESH_S = 1.0  # TeslaVtbHud / CP / CP_SP are re-read at most this often, never per frame

# Same first-match order as opendbc carstate_ext (3, then 4, then 5): show the floor the car is actually using.
_FINGER_FLOOR_FLAGS = (
  (TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, 3),
  (TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, 4),
  (TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, 5),
)

# Layout (px, mici 536x240). RIGHT_INSET clears the confidence ball: radius 16 + margin 10 on the right edge.
RIGHT_INSET = 52
# The strip must start right of the left column (LEFT_COLUMN_WIDTH 92, where the DMoji is drawn after us); with
# navigation shown the camera view narrows to ~275 px and there is no room, so the strip is skipped.
MIN_LEFT_CLEARANCE = 100
STEER_INERTIA_J_DEFAULT = 0.08  # opendbc coop_steering.STEER_INERTIA_J: what a configured J of 0 means
TOP_INSET = 10
PAD_X = 10
PAD_Y = 4
ROW_GAP = 0
PAIR_GAP = 12
LABEL_GAP = 5
VALUE_SIZE = 24
LABEL_SIZE = 17
LABEL_COLOR = rl.Color(255, 255, 255, int(255 * 0.6))
VALUE_COLOR = rl.Color(255, 255, 255, int(255 * 0.9))
BG_COLOR = rl.Color(0, 0, 0, int(255 * 0.55))


def mads_finger_floor(flags: int) -> int | None:
  """The MADS screen-button minimum finger count encoded in CarParamsSP.flags, or None when the gesture is Off
  (or the car has no vehicle bus, in which case opendbc sets none of these bits)."""
  for bit, fingers in _FINGER_FLOOR_FLAGS:
    if flags & bit:
      return fingers
  return None


class VtbHudStrip:
  def __init__(self, params: Params | None = None, clock: Callable[[], float] = time.monotonic):
    self._params = params if params is not None else Params()
    self._clock = clock
    self._next_refresh = 0.0

    # refreshed at PARAM_REFRESH_S
    self._enabled = False
    self._is_tesla = False
    self._finger_floor: int | None = None

    # per-session state
    self._started_time: float | None = None
    self._coop_seen = False
    self._configured_j = STEER_INERTIA_J_DEFAULT
    self.fit = VtbFitAccumulator()

    # per-frame snapshot of what to draw
    self.mode = "-"
    self.j = 0.0
    self.fit_status = "gathering"
    self._can_draw = True
    self._alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    self._font_label = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_value = gui_app.font(FontWeight.BOLD)

  @property
  def visible(self) -> bool:
    return self._enabled and self._is_tesla and ui_state.started and self._coop_seen

  def set_can_draw(self, can_draw: bool) -> None:
    """False while an alert or the set-speed box owns the top of the screen."""
    self._can_draw = can_draw

  def _refresh(self) -> None:
    now = self._clock()
    if now < self._next_refresh:
      return
    self._next_refresh = now + PARAM_REFRESH_S
    self._enabled = self._params.get_bool("TeslaVtbHud")
    self._is_tesla = ui_state.CP is not None and ui_state.CP.brand == "tesla"
    self._finger_floor = mads_finger_floor(ui_state.CP_SP.flags) if ui_state.CP_SP is not None else None
    configured = ui_state.CP_SP.teslaCoopSteeringInertiaJ if ui_state.CP_SP is not None else 0.0
    self._configured_j = configured if configured > 0 else STEER_INERTIA_J_DEFAULT

  def update(self) -> None:
    """Call exactly once per UI frame (the FIT accumulator integrates frame time)."""
    self._refresh()

    if ui_state.started_time != self._started_time:
      self._started_time = ui_state.started_time
      self._coop_seen = False
      self.fit.reset()

    if not (self._enabled and self._is_tesla and ui_state.started):
      return
    # sm keeps the previous drive's last message until this session's first one arrives
    if not (ui_state.received_since_started("carState") and ui_state.received_since_started("carStateSP")):
      return

    sm = ui_state.sm
    coop = sm['carStateSP'].coopSteering
    self._coop_seen = self._coop_seen or coop.coopActive
    self.fit.update(coop, sm['carState'], rl.get_frame_time())
    self.mode = vtb_mode(coop)
    self.j = coop.inertiaJUsed if coop.inertiaJUsed > 0 else self._configured_j
    self.fit_status = vtb_fit_status(coop, self.fit.n)

  def rows(self) -> list[list[tuple[str, str, rl.Color]]]:
    """(label, value, value color) pairs per row, in draw order."""
    second = [("FIT", f"{self.fit.n}/{VTB_FIT_SAMPLES}", VTB_FIT_COLORS[self.fit_status])]
    if self._finger_floor is not None:
      second.append(("MADS", f"{self._finger_floor}+", VALUE_COLOR))
    return [
      [("VTB", self.mode, VTB_MODE_COLORS[self.mode]), ("J", f"{self.j:.3f}", VALUE_COLOR)],
      second,
    ]

  def _row_width(self, row) -> float:
    width = 0.0
    for i, (label, value, _) in enumerate(row):
      width += (PAIR_GAP if i else 0) + measure_text_cached(self._font_label, label, LABEL_SIZE).x + LABEL_GAP
      width += measure_text_cached(self._font_value, value, VALUE_SIZE).x
    return width

  def render(self, rect: rl.Rectangle) -> None:
    alpha = self._alpha_filter.update(1.0 if self.visible and self._can_draw else 0.0)
    if alpha < 1e-2:
      return

    rows = self.rows()
    row_h = measure_text_cached(self._font_value, "0", VALUE_SIZE).y
    width = max(self._row_width(row) for row in rows) + 2 * PAD_X
    height = len(rows) * row_h + (len(rows) - 1) * ROW_GAP + 2 * PAD_Y
    x = rect.x + rect.width - RIGHT_INSET - width
    if x < rect.x + MIN_LEFT_CLEARANCE:
      # camera view too narrow (navigation shown): it would clip and sit under the DMoji. Drop the fade to 0 so the
      # strip fades back in when the view widens instead of popping in (e.g. over an alert that hid navigation).
      self._alpha_filter.x = 0.0
      return
    y = rect.y + TOP_INSET

    def faded(color: rl.Color) -> rl.Color:
      return rl.Color(color.r, color.g, color.b, int(color.a * alpha))

    rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), 0.35, 8, faded(BG_COLOR))

    label_dy = (measure_text_cached(self._font_value, "0", VALUE_SIZE).y - measure_text_cached(self._font_label, "0", LABEL_SIZE).y) * 0.7
    for r, row in enumerate(rows):
      cx = x + PAD_X
      cy = y + PAD_Y + r * (row_h + ROW_GAP)
      for i, (label, value, color) in enumerate(row):
        cx += PAIR_GAP if i else 0
        rl.draw_text_ex(self._font_label, label, rl.Vector2(cx, cy + label_dy), LABEL_SIZE, 0, faded(LABEL_COLOR))
        cx += measure_text_cached(self._font_label, label, LABEL_SIZE).x + LABEL_GAP
        rl.draw_text_ex(self._font_value, value, rl.Vector2(cx, cy), VALUE_SIZE, 0, faded(color))
        cx += measure_text_cached(self._font_value, value, VALUE_SIZE).x
