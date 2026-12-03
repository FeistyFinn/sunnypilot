#!/usr/bin/env python3
"""
Offscreen preview harness for the comma 4 (mici) VTB UI: the Tesla settings panel, the MADS screen-button
picker, its Off slide-to-confirm, and the onroad VTB/MADS HUD strip in several coop states.

Everything runs against an isolated OPENPILOT_PREFIX params dir (seeded with a synthetic Tesla CarParams /
CarParamsSP), so it never reads or writes this machine's real params. Run from anywhere:
    PYTHONPATH=$(pwd) .venv/bin/python openpilot/tools/sunnypilot/vtb/preview_mici.py
    WINDOWED=1 PYTHONPATH=$(pwd) .venv/bin/python openpilot/tools/sunnypilot/vtb/preview_mici.py   # live window

PNGs land in notes/preview/mici_*.png at the repo root (an absolute path: gui_app.init_window chdirs into the
assets dir). raylib_nb's InitWindow segfaults intermittently on macOS; the launcher re-runs the render in a child
process when that happens.
"""
import os
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[4]
OUT_DIR = REPO_ROOT / "notes" / "preview"
CHILD_ENV = "VTB_PREVIEW_MICI_CHILD"
SEGFAULT_RETRIES = 5


def _launch() -> int:
  for attempt in range(1, SEGFAULT_RETRIES + 1):
    rc = subprocess.run([sys.executable, __file__, *sys.argv[1:]], env={**os.environ, CHILD_ENV: "1"}, check=False).returncode
    if rc != -signal.SIGSEGV:
      return rc
    print(f"render process segfaulted (raylib_nb InitWindow on macOS), retry {attempt}/{SEGFAULT_RETRIES}", file=sys.stderr)
  return 1


if __name__ == "__main__" and os.getenv(CHILD_ENV) != "1":
  raise SystemExit(_launch())

# ---- child: everything below renders -----------------------------------------------------------------------------

from openpilot.common.prefix import OpenpilotPrefix

# Isolated params BEFORE anything instantiates Params (the ui_state singleton does at import).
_PREFIX = OpenpilotPrefix(f"vtbmici{os.getpid()}")
_PREFIX.__enter__()

os.environ["BIG"] = "0"          # mici layout
os.environ["SCALE"] = "1.0"      # native 536x240 framebuffer, no auto-scale
WINDOWED = os.getenv("WINDOWED", "0") == "1"

import numpy as np
import raylib_nb as rl
from PIL import Image

if not WINDOWED:
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  os.environ["OFFSCREEN"] = "1"  # raylib without an FPS limit (must be set before importing gui_app)

from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.ui_state import ui_state, device, UIStatus

# Keep builder Events alive: capnp readers alias the builder's backing memory.
_KEEPALIVE: list = []


class _Lookup:
  def __init__(self, d: dict, default):
    self._d = d
    self._default = default

  def __getitem__(self, key):
    return self._d.get(key, self._default)


class FakeSubMaster:
  """Any service on demand (default-initialized), with explicit overrides; no msgq/zmq."""
  def __init__(self, msgs: dict):
    self._msgs = msgs
    self.valid = _Lookup({}, True)
    self.alive = _Lookup({}, True)
    self.updated = _Lookup({}, True)
    self.frame = 1000
    self.recv_frame = _Lookup({}, 1000)  # all > ui_state._started_frame, so received_since_started() is True

  def __getitem__(self, key):
    if key not in self._msgs:
      evt = log.Event.new_message()
      evt.init(key)
      _KEEPALIVE.append(evt)
      self._msgs[key] = getattr(evt.as_reader(), key)
    return self._msgs[key]

  def update(self, timeout: int = 0) -> None:
    pass


def _reader(service: str):
  evt = log.Event.new_message()
  evt.init(service)
  _KEEPALIVE.append(evt)
  return evt, getattr(evt, service)


def seed_car_params(params: Params, cp_sp_flags: int) -> None:
  cp = car.CarParams.new_message()
  cp.brand = "tesla"
  cp.carFingerprint = "TESLA_MODEL_3"
  cp.steerControlType = car.CarParams.SteerControlType.angle
  params.put("CarParamsPersistent", cp.to_bytes(), block=True)  # put() is async otherwise
  cp_sp = custom.CarParamsSP.new_message()
  cp_sp.flags = int(cp_sp_flags)
  params.put("CarParamsSPPersistent", cp_sp.to_bytes(), block=True)
  ui_state.update_params()


def save(name: str) -> None:
  out = OUT_DIR / f"mici_{name}.png"
  # raylib_nb has no take_screenshot; the CPU mirror of the framebuffer is RGBA with rows bottom-up.
  Image.fromarray(np.flipud(rl.cpu.screen()), "RGBA").save(out)
  print(f"wrote {out}")


def draw_frames(render, frames: int = 45) -> None:
  for _ in range(frames):
    rl.begin_drawing()
    rl.clear_background(rl.BLACK)
    render()
    rl.end_drawing()


# ---- settings ------------------------------------------------------------------------------------------------------

def show_nav(widget) -> None:
  widget.show_event()
  widget._y_pos_filter.x = 0.0  # skip the slide-in animation
  widget._y_pos_filter.velocity.x = 0.0


def scroll_to_item(nav, item) -> None:
  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  draw_frames(lambda: nav.render(rect), 2)  # lay out once so item rects are real
  nav._scroller.scroll_panel.set_offset(0.0)
  draw_frames(lambda: nav.render(rect), 2)
  offset = (item.rect.x + item.rect.width / 2) - (rect.x + rect.width / 2)
  nav._scroller.scroll_to(offset, smooth=False)
  draw_frames(lambda: nav.render(rect))


def preview_settings(params: Params) -> None:
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.tesla import TeslaLayoutMici, make_off_confirm_dialog

  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  params.put_bool("TeslaCoopSteering", True, block=True)
  params.put_bool("TeslaVtbHud", True, block=True)
  params.put("TeslaMadsScreenButton", MadsScreenButtonType.FIVE_FINGER, block=True)
  seed_car_params(params, TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER)
  ui_state.started = False

  panel = TeslaLayoutMici()
  show_nav(panel)
  items = panel._scroller.items
  for item, tag in zip(items, ("coop", "screen_button", "vtb_hud"), strict=True):
    scroll_to_item(panel, item)
    save(f"tesla_panel_{tag}")

  ui_state.started = True  # onroad: offroad-locked controls grey out, the HUD toggle stays live
  scroll_to_item(panel, items[1])
  save("tesla_panel_onroad_locked")
  ui_state.started = False

  seed_car_params(params, TeslaFlagsSP.COOP_STEERING)  # no vehicle bus: the picker button disappears
  show_nav(panel)
  scroll_to_item(panel, items[0])
  save("tesla_panel_no_vehicle_bus")
  seed_car_params(params, TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER)

  picker = panel.screen_button_picker
  show_nav(picker)
  p_items = picker._scroller.items
  for item, tag in zip(p_items, ("header", "off", "3", "4", "5"), strict=True):
    scroll_to_item(picker, item)
    save(f"picker_{tag}")

  dlg = make_off_confirm_dialog(lambda: None)  # exactly what tapping Off pushes
  show_nav(dlg)
  draw_frames(lambda: dlg.render(rect))
  save("off_confirm")


def preview_settings_button(params: Params) -> None:
  # Best effort: the full SP settings layout builds every upstream panel (network, device, ...).
  try:
    from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
    settings = SettingsLayoutSP()
  except Exception as e:
    print(f"skipping settings-row shot: {type(e).__name__}: {e}")
    return
  show_nav(settings)
  scroll_to_item(settings, settings.tesla_btn)
  save("settings_tesla_button")


# ---- onroad strip --------------------------------------------------------------------------------------------------

SHADOW = {"coopActive": True, "shadowActive": True, "alphaFilt": 7.5, "tauInertia": 0.6, "inertiaJUsed": 0.08}


@dataclass(frozen=True)
class StripScenario:
  coop: dict[str, bool | float]   # carStateSP.coopSteering fields
  fit_n: int                      # FIT count to show (injected; frame time is frozen)
  floor: int = 0                  # TeslaFlagsSP finger-floor bit in CarParamsSP (0 = gesture Off)
  seen_first: bool = False        # coop active on an earlier frame, idle now (sticky gate)
  set_speed: bool = False         # upstream's set-speed box is up -> the strip must yield
  bsm: bool = False               # right blind-spot icon up -> the strip must stay clear of it


STRIP_SCENARIOS = {
  "shadow_gathering": StripScenario(SHADOW, 120, TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER),
  "shadow_ready": StripScenario({**SHADOW, "alphaFilt": 8.0, "tauInertia": 0.64}, 200, TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER),
  "live_saturated": StripScenario({"coopActive": True, "inertiaCompActive": True, "alphaFilt": 40.0, "tauInertia": 2.45, "inertiaJUsed": 0.14},
                                  60, TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER),
  "live_sign_error": StripScenario({"coopActive": True, "inertiaCompActive": True, "alphaFilt": 8.0, "tauInertia": -0.6, "inertiaJUsed": 0.08},
                                   80, TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER),
  "gesture_off_idle": StripScenario({"coopActive": False, "inertiaJUsed": 0.08}, 35, seen_first=True),
  "yields_to_set_speed": StripScenario(SHADOW, 143, TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, set_speed=True),
  "with_blind_spot": StripScenario(SHADOW, 143, TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, bsm=True),
}


def strip_messages(coop: dict[str, bool | float], set_speed: bool = False, bsm: bool = False) -> dict:
  msgs = {}
  evt, cs = _reader("carState")
  cs.vEgo = 12.0
  cs.vEgoCluster = 12.0
  cs.vCruiseCluster = 72.0 if set_speed else 0.0
  cs.steeringAngleDeg = -6.0
  cs.steeringTorque = 0.1
  cs.rightBlindspot = bsm
  msgs["carState"] = evt.as_reader().carState

  evt, ss = _reader("selfdriveState")
  ss.enabled = True
  ss.state = log.SelfdriveState.OpenpilotState.enabled
  msgs["selfdriveState"] = evt.as_reader().selfdriveState

  evt, md = _reader("modelV2")
  md.meta.disengagePredictions.brakeDisengageProbs = [0.0]
  md.meta.disengagePredictions.steerOverrideProbs = [0.0]  # full confidence: the ball sits at the TOP right
  msgs["modelV2"] = evt.as_reader().modelV2

  evt, csp = _reader("carStateSP")
  c = csp.coopSteering
  for k, v in coop.items():
    setattr(c, k, v)
  msgs["carStateSP"] = evt.as_reader().carStateSP
  return msgs


def preview_strip(params: Params) -> None:
  from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
  from openpilot.selfdrive.ui.mici.onroad.confidence_ball import ConfidenceBall
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP

  params.put_bool("TeslaVtbHud", True, block=True)
  ui_state.started = True
  ui_state.status = UIStatus.ENGAGED
  ui_state._started_frame = 0
  vars(rl).update(get_frame_time=lambda: 0.0)  # freeze the FIT accumulator at the injected count
  content = rl.Rectangle(SIDE_PANEL_WIDTH, 0, gui_app.width - SIDE_PANEL_WIDTH, gui_app.height)
  fade = gui_app.texture("icons_mici/onroad/onroad_fade.png")

  for name, sc in STRIP_SCENARIOS.items():
    seed_car_params(params, TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING | sc.floor)
    ui_state.blindspot = sc.bsm
    ui_state.started_time = float(len(name))  # new session per scenario
    hud = HudRendererSP()
    ball = ConfidenceBall()

    def frame(hud=hud, ball=ball):
      rl.draw_rectangle_gradient_v(int(content.x), int(content.y), int(content.width), int(content.height),
                                   rl.Color(92, 104, 112, 255), rl.Color(52, 56, 60, 255))  # stand-in road scene
      rl.draw_texture_ex(fade, rl.Vector2(content.x, content.y), 0.0, 1.0, rl.WHITE)
      hud.render(content)
      ball.render(content)
      hud.render_steering_wheel(rl.Rectangle(0, 0, SIDE_PANEL_WIDTH, gui_app.height))

    if sc.seen_first:
      ui_state.sm = FakeSubMaster(strip_messages(SHADOW))  # ty: ignore[invalid-assignment]
      draw_frames(frame, 2)
    ui_state.sm = FakeSubMaster(strip_messages(sc.coop, sc.set_speed, sc.bsm))  # ty: ignore[invalid-assignment]
    draw_frames(frame, 2)
    hud.vtb_strip.fit.seconds = sc.fit_n / 100.0 + 1e-6  # exact FIT count for the shot
    draw_frames(frame, 60)
    save(f"strip_{name}")


def main() -> int:
  OUT_DIR.mkdir(parents=True, exist_ok=True)
  gui_app.init_window("vtb mici preview")
  device._awake = True
  ui_state.is_metric = False
  params = Params()
  try:
    preview_settings(params)
    preview_settings_button(params)
    preview_strip(params)
  finally:
    gui_app.close()
    _PREFIX.__exit__(None, None, None)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
