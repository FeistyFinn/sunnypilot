#!/usr/bin/env python3
"""
Offscreen preview harness for the comma 4 (mici) VTB UI: the Tesla settings panel, the MADS screen-button
picker, its Off slide-to-confirm, the onroad VTB/MADS HUD strip in several coop states, and jetlink's panel, link
picker, iOS device confirm page and chestnut icon states (home footer and onroad slot).

Everything runs against an isolated OPENPILOT_PREFIX params dir (seeded with a synthetic Tesla CarParams /
CarParamsSP), so it never reads or writes this machine's real params. Run from anywhere:
    PYTHONPATH=$(pwd) .venv/bin/python openpilot/tools/sunnypilot/vtb/preview_mici.py
    WINDOWED=1 PYTHONPATH=$(pwd) .venv/bin/python openpilot/tools/sunnypilot/vtb/preview_mici.py   # live window
    ... preview_mici.py --only jetlink --out /some/absolute/dir                                     # one group

PNGs land in notes/preview/mici_*.png at the repo root, or in --out (made absolute: gui_app.init_window chdirs into
the assets dir). The jetlink shots need the jetlink package importable (the repo root's jetlink link). raylib_nb's
InitWindow segfaults intermittently on macOS; the launcher re-runs the render in a child process when that happens.
"""
import argparse
import os
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[4]
OUT_DIR = REPO_ROOT / "notes" / "preview"
GROUPS = ("tesla", "strip", "jetlink")


def parse_args(argv: list[str]) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description="render the mici VTB UI previews")
  parser.add_argument("--out", type=Path, default=OUT_DIR, help="directory for the PNGs")
  parser.add_argument("--only", choices=GROUPS, action="append", help="render only these groups (repeatable)")
  return parser.parse_args(argv)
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
  out = OUT_DIR / f"mici_{name}.png"  # main() points OUT_DIR at --out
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


def preview_settings_button(params: Params, buttons: tuple[str, ...] = ("tesla",)) -> None:
  # Best effort: the full SP settings layout builds every upstream panel (network, device, ...).
  try:
    from openpilot.selfdrive.ui.sunnypilot.mici.layouts.settings import SettingsLayoutSP
    settings = SettingsLayoutSP()
  except Exception as e:
    print(f"skipping settings-row shot: {type(e).__name__}: {e}")
    return
  show_nav(settings)
  for name in buttons:
    scroll_to_item(settings, getattr(settings, f"{name}_btn"))
    save(f"settings_{name}_button")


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


# ---- jetlink -------------------------------------------------------------------------------------------------------

def jetlink_status(**kw):
  """jetlink's real Status: a USB link on, a host there, its picked model built, nothing in progress."""
  from jetlink.openpilot.status import Status
  fields: dict[str, Any] = {"enabled": True, "mode": "usb", "transport": "USB", "present": True, "port": "host", "ready": True, "reason": None,
            "progress": None, "model": "big model", "default_model": "big model"}
  fields.update(kw)
  return Status(**fields)


class FixedJetlinkCache:
  """jetlink_ui's cache, holding one snapshot: no thread."""
  def __init__(self, snapshot):
    self.snapshot = snapshot

  def start(self) -> None:
    pass

  def get(self):
    return self.snapshot


def jetlink_snapshot(params: Params, link: int, status=None, reason: str | None = None, effective: int | None = None):
  """jetlink_ui.read_snapshot, the real read, over a given jetlink Status and reason (the adapter's two calls). The
  effective link (hardwared's key) mirrors the choice unless `effective` says otherwise (0 held, None undecided)."""
  from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
  from openpilot.sunnypilot import jetlink_adapter
  params.put("JetlinkLink", link, block=True)
  effective = link if effective == -1 else effective
  if effective is None:
    params.remove("JetlinkLinkEffective")
  else:
    params.put("JetlinkLinkEffective", effective, block=True)
  saved = {"status": jetlink_adapter.status, "reason": jetlink_adapter.reason}
  vars(jetlink_adapter).update(status=lambda: status, reason=lambda: reason)
  try:
    return jetlink_ui.read_snapshot(params)
  finally:
    vars(jetlink_adapter).update(saved)


def jetlink_messages(big: bool) -> dict:
  msgs = strip_messages(SHADOW)
  evt, md = _reader("modelV2")
  md.big = big
  msgs["modelV2"] = evt.as_reader().modelV2
  return msgs


def jetlink_frame_state(snapshot, started: bool, big: bool, started_time: float) -> None:
  """ui_state as UIState.update leaves it, with this snapshot in jetlink_ui's cache: UIStateSP maps it onto the
  chestnut icon."""
  from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
  from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
  from openpilot.selfdrive.ui.ui_state import ChestnutState
  jetlink_ui.set_cache(FixedJetlinkCache(snapshot))  # ty: ignore[invalid-argument-type]
  ui_state.sm = FakeSubMaster(jetlink_messages(big))  # ty: ignore[invalid-assignment]
  ui_state.started, ui_state.started_time = started, started_time
  ui_state.status = UIStatus.ENGAGED if started else UIStatus.DISENGAGED
  ui_state.usb_connected, ui_state.usb_unknown = True, True  # the host enumerates nothing: the link clears it
  ui_state.chestnut_state = ChestnutState.DISCONNECTED       # upstream's own answer without a chestnut
  UIStateSP._update_jetlink(ui_state)


def preview_jetlink(params: Params) -> None:
  from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
  from openpilot.selfdrive.ui.sunnypilot.jetlink_ui import IOS, OFF, USB, WIFI
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import jetlink
  from openpilot.sunnypilot import jetlink_adapter

  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  previous_cache = jetlink_ui.set_cache(None)
  ui_state.started = False
  try:
    # the panel on another device: no picker
    jetlink_adapter._device_model = ""
    panel = jetlink.JetlinkLayoutMici(params)
    show_nav(panel)
    draw_frames(lambda: panel.render(rect))
    save("jetlink_panel_other_device")

    jetlink_adapter._device_model = jetlink_adapter.SUPPORTED_MODEL
    # name -> (link, Status, reason, effective: -1 the choice, 0 held by hardwared, None undecided, seconds past the host
    # configured with no peer dialed)
    panel_scenarios = {
      "off": (OFF, None, None, -1, 0),
      "wifi_stored": (WIFI, None, None, -1, 0),
      "not_installed": (USB, None, None, -1, 0),
      "usb_preparing": (USB, jetlink_status(ready=False, progress={"stage": "build", "frac": 0.4}), None, -1, 0),
      "usb_ready": (USB, jetlink_status(), None, -1, 0),
      "ios_waiting": (IOS, jetlink_status(mode="ios", transport="iOS over USB (peer)", running="ready"), None, -1, 0),
      "ios_driving": (IOS, jetlink_status(mode="ios", transport="iOS over USB (peer)", running="running", active=True), None, -1, 0),
      "custom_model": (USB, jetlink_status(), jetlink_adapter.CUSTOM_MODEL, -1, 0),
      "ios_held": (IOS, None, None, 0, 0),
      "ios_checking": (IOS, None, None, None, 0),
      "ios_no_answer": (IOS, jetlink_status(mode="ios", transport="iOS over USB", running="none"), None, -1, 13),
    }
    for name, (link, status, reason, effective, unanswered_s) in panel_scenarios.items():
      jetlink_ui.set_cache(FixedJetlinkCache(jetlink_snapshot(params, link, status, reason, effective)))  # ty: ignore[invalid-argument-type]
      clock = [100.0]
      panel = jetlink.JetlinkLayoutMici(params, clock=lambda clock=clock: clock[0])
      show_nav(panel)
      draw_frames(lambda panel=panel: panel.render(rect), 2)  # the cards follow the snapshot on the first frames
      clock[0] += unanswered_s  # hint 2: the host has been there this long, unanswered
      draw_frames(lambda panel=panel: panel.render(rect), 2)
      tags = {id(panel._status_card): "card", id(panel._link_btn): "link", id(panel._note_card): "note", id(panel._model_card): "model"}
      for item in [item for item in panel._scroller.items if item.is_visible]:
        scroll_to_item(panel, item)
        save(f"jetlink_panel_{name}_{tags[id(item)]}")

    ui_state.started = True  # onroad: the link button is disabled
    scroll_to_item(panel, panel._link_btn)
    save("jetlink_panel_onroad_locked")
    ui_state.started = False

    params.put("JetlinkLink", USB, block=True)
    picker = jetlink.JetlinkLinkPickerMici(params)
    show_nav(picker)
    for item, tag in zip(picker._scroller.items, ("header", "ios", "usb", "off"), strict=True):
      scroll_to_item(picker, item)
      save(f"jetlink_picker_{tag}")

    page = jetlink.IosLinkConfirmPage(lambda: None)  # what tapping iOS device pushes
    show_nav(page)
    for i, item in enumerate(page._scroller.items, start=1):
      scroll_to_item(page, item)
      save(f"jetlink_ios_confirm_{i}")

    preview_jetlink_icons(params)
  finally:
    jetlink_ui.set_cache(previous_cache)
    ui_state.started = False


def preview_jetlink_icons(params: Params) -> None:
  """Each icon state, on the home footer and in the onroad model-source slot (next to the VTB strip)."""
  from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
  from openpilot.selfdrive.ui.sunnypilot.jetlink_ui import USB
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.home import MiciHomeLayoutSP
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad.hud_renderer import HudRendererSP
  from openpilot.sunnypilot import jetlink_adapter

  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  # (Status, reason, started, modelV2.big, a big-model frame first)
  icon_scenarios = {
    "no_host": (jetlink_status(present=False), None, False, False, False),
    "preparing": (jetlink_status(ready=False, progress={"stage": "build", "frac": 0.4}), None, False, False, False),
    "ready": (jetlink_status(), None, False, False, False),
    "unavailable": (jetlink_status(), jetlink_adapter.CUSTOM_MODEL, False, False, False),
    "joining": (jetlink_status(running="joining"), None, True, False, False),
    "waiting": (jetlink_status(running="ready"), None, True, False, False),
    "driving": (jetlink_status(running="running", active=True), None, True, True, False),
    "handed_back": (jetlink_status(present=False), None, True, False, True),
  }

  home = MiciHomeLayoutSP()
  home._wake_pending, home._wake_start = False, None  # no greeting animation in the shots
  for i, (name, (status, reason, started, big, big_first)) in enumerate(icon_scenarios.items()):
    snapshot = jetlink_snapshot(params, USB, status, reason)
    if big_first:
      jetlink_frame_state(jetlink_snapshot(params, USB, jetlink_status(running="running", active=True)), started, True, 100.0 + i)
    jetlink_frame_state(snapshot, started, big, 100.0 + i)
    print(f"jetlink icon {name}: chestnut_state={ui_state.chestnut_state.value} waiting={ui_state.jetlink_waiting}")
    draw_frames(lambda: home.render(rect), 30)
    save(f"jetlink_home_{name}")

  seed_car_params(params, TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER)
  params.put_bool("TeslaVtbHud", True, block=True)
  ui_state._started_frame = 0
  vars(rl).update(get_frame_time=lambda: 0.0)
  content = rl.Rectangle(SIDE_PANEL_WIDTH, 0, gui_app.width - SIDE_PANEL_WIDTH, gui_app.height)
  fade = gui_app.texture("icons_mici/onroad/onroad_fade.png")
  for i, (name, (status, reason, started, big, big_first)) in enumerate(icon_scenarios.items()):
    if not started:
      continue
    hud = HudRendererSP()
    snapshot = jetlink_snapshot(params, USB, status, reason)

    def frame(hud=hud, snapshot=snapshot, big=big, i=i):
      jetlink_frame_state(snapshot, True, big, 200.0 + i)
      rl.draw_rectangle_gradient_v(int(content.x), int(content.y), int(content.width), int(content.height),
                                   rl.Color(92, 104, 112, 255), rl.Color(52, 56, 60, 255))  # stand-in road scene
      rl.draw_texture_ex(fade, rl.Vector2(content.x, content.y), 0.0, 1.0, rl.WHITE)
      hud.render(content)
      hud.render_steering_wheel(rl.Rectangle(0, 0, SIDE_PANEL_WIDTH, gui_app.height))

    if big_first:
      big_snapshot = jetlink_snapshot(params, USB, jetlink_status(running="running", active=True))
      draw_frames(lambda hud=hud, s=big_snapshot, i=i: (jetlink_frame_state(s, True, True, 200.0 + i), hud.render(content)), 2)
    draw_frames(frame, 40)
    save(f"jetlink_onroad_{name}")


def main() -> int:
  global OUT_DIR
  args = parse_args(sys.argv[1:])
  OUT_DIR = args.out.resolve()
  groups = set(args.only or GROUPS)
  OUT_DIR.mkdir(parents=True, exist_ok=True)
  gui_app.init_window("vtb mici preview")
  device._awake = True
  ui_state.is_metric = False
  params = Params()
  ui_state.update_params()  # every field a panel reads, whichever group renders first
  try:
    if "tesla" in groups:
      preview_settings(params)
    if groups & {"tesla", "jetlink"}:
      preview_settings_button(params, tuple(b for b, g in (("tesla", "tesla"), ("jetlink", "jetlink")) if g in groups))
    if "strip" in groups:
      preview_strip(params)
    if "jetlink" in groups:
      preview_jetlink(params)
  finally:
    gui_app.close()
    _PREFIX.__exit__(None, None, None)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
