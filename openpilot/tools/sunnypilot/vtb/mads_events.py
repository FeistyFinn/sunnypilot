"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Pure MADS finger-count grant / storm / timeout state machine, shared by the live watcher
(live_watch.py, which formats these events to stdout) and the offline transcriber
(transcribe_events.py, which serializes them to a per-segment events.jsonl). Dependency-free on
purpose -- no cereal / numpy / GL imports -- so both a headless replay and the live process can use
the SAME state machine without dragging in a display context (and so there is ONE implementation to
keep correct, not two copies).

The caller decodes cereal and feeds plain scalars per message, in the same order the live SubMaster
delivers them, then calls tick(t) once per processed message for the grant-timeout check. Each on_*()
returns a list of event dicts (often empty); tick() returns the timeout event if one fired. Event
dicts carry only the semantic payload -- the caller stamps t / mono and either formats them
(live_watch) or serializes them (transcribe_events).

All time arguments are a single monotonically-increasing clock in seconds; only differences are used,
so the epoch is free (route-relative, segment-relative, wall-clock -- all give identical counts).

LkasSourceAttributor names the MADS button behind each lkas event (the multi-finger screen gesture or a right
scroll-wheel tilt mapped to MADS) from the raw vehicle-bus CAN, for the offline tools only. Its one import, the Tesla
flag bits from opendbc, is a plain enum module.
"""
from __future__ import annotations

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

# The services the state machine needs alive before it starts (mirrors MadsMonitor.SERVICES order).
MADS_SERVICES = ("pandaStates", "carState", "carControl", "selfdriveState", "onroadEventsSP")

GRANT_OK_S = 0.1          # grant latency below this is healthy
GRANT_TIMEOUT_S = 0.5     # no controlsAllowedLateral this long after a request -> warn (storm precursor)
IGNORED_SAFETY_MODELS = ("silent", "noOutput")

# The two MADS buttons on the Tesla vehicle bus, decoded from the raw frames the way the panda decodes them
# (opendbc/safety/modes/tesla.h): UI_status2 (0x3DF) byte 3 = UI_activeTouchPoints; VCLEFT_switchStatus (0x3C2) byte 0
# bits 0-1 = the mux index, and on mux 1 only (mux 0 reuses the bits for the seat switches), byte 1 bits 0-1 =
# swcRightTiltLeft and bits 2-3 = swcRightTiltRight, pressed when ON (2).
VEHICLE_BUS = 1
SCREEN_ADDR = 0x3DF
SWITCH_ADDR = 0x3C2
SOURCE_ADDRS = (SCREEN_ADDR, SWITCH_ADDR)
SWITCH_ON = 2
SCREEN_FINGERS = ((TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, 3), (TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, 4),
                  (TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, 5))
SCREEN_MINIMUMS = tuple(n for _, n in SCREEN_FINGERS)
# card raises the lkas event in the update that reads the frame (on the comma 4's drives the frame was logged 2-3 ms
# before the carState); the window leaves room for a lagging card
SOURCE_WINDOW_S = 0.1
SOURCE_SCREEN, SOURCE_TILT, SOURCE_BOTH, SOURCE_UNKNOWN = "screen", "tilt", "screen+tilt", "unknown"


def _recent(t: float, rise: float | None) -> bool:
  return rise is not None and 0.0 <= t - rise <= SOURCE_WINDOW_S


class LkasSourceAttributor:
  """Which MADS button raised an lkas event: `screen` (the multi-finger gesture), `tilt` (a right scroll-wheel tilt
  mapped to MADS), `screen+tilt` (both rose in the window; carstate_ext raises one event then) or `unknown` (no MADS
  button rose in the SOURCE_WINDOW_S before it). `unknown` is expected in a live watch, which never reads the raw CAN,
  and without vehicle-bus CAN (a qlog). On a pulled rlog, which logs every CAN frame, it is an lkas with no visible
  button edge (card lagging past the window, or an lkas from outside carstate_ext): look at it. A button is the source
  when its level ROSE within SOURCE_WINDOW_S before the event: the level the panda's MADS button follows, and carstate_ext raises an lkas event
  only in an update where one rose. configure() takes CarParamsSP.flags (the finger minimum and the clicks mapped to
  MADS); before it, any finger minimum and both clicks count (a 3-finger level can rise long before the 5-finger one
  that fired). Flags from before the tilt existed map no click, so a tilt never takes the credit on those drives."""

  def __init__(self):
    self.screen_fingers: tuple[int, ...] = SCREEN_MINIMUMS   # the minimums that count; () = the gesture is off
    self.tilt_left = self.tilt_right = True
    self.reset()

  def reset(self) -> None:
    """Forget the levels (e.g. after a missing segment): the first frame after it can rise"""
    self.screen_level = dict.fromkeys(SCREEN_MINIMUMS, False)
    self.screen_rise: dict[int, float | None] = dict.fromkeys(SCREEN_MINIMUMS)
    self.tilt_level = False
    self.tilt_rise: float | None = None

  def configure(self, flags: int) -> None:
    self.screen_fingers = tuple(n for flag, n in SCREEN_FINGERS if flags & flag)
    self.tilt_left = bool(flags & TeslaFlagsSP.TILT_LEFT_MADS)
    self.tilt_right = bool(flags & TeslaFlagsSP.TILT_RIGHT_MADS)

  def on_frame(self, t: float, address: int, bus: int, dat: bytes) -> None:
    """One raw CAN frame (any address and bus: the rest are ignored)"""
    if bus != VEHICLE_BUS or len(dat) < 4:
      return
    if address == SCREEN_ADDR:
      for n in SCREEN_MINIMUMS:
        level = dat[3] >= n
        if level and not self.screen_level[n]:
          self.screen_rise[n] = t
        self.screen_level[n] = level
    elif address == SWITCH_ADDR and (dat[0] & 0x03) == 1:
      level = (self.tilt_left and (dat[1] & 0x03) == SWITCH_ON) or (self.tilt_right and ((dat[1] >> 2) & 0x03) == SWITCH_ON)
      if level and not self.tilt_level:
        self.tilt_rise = t
      self.tilt_level = level

  def source(self, t: float) -> str:
    screen = any(_recent(t, self.screen_rise[n]) for n in self.screen_fingers)
    tilt = _recent(t, self.tilt_rise)
    if screen and tilt:
      return SOURCE_BOTH
    return SOURCE_SCREEN if screen else SOURCE_TILT if tilt else SOURCE_UNKNOWN


class MadsEventDetector:
  """Finger-count grant / storm / timeout state machine. One instance per ROUTE -- state persists
  across that route's segments, exactly as the live MadsMonitor persists across a whole replay."""

  def __init__(self):
    self.cal = None                 # controlsAllowed / controlsAllowedLateral of the chosen panda
    self.pal = None
    self.req_t = None               # time of the engage-request edge currently being timed
    self.req_kind = ""              # "lkas" or "latActive"
    self.req_source: str | None = None   # an lkas request's MADS button (LkasSourceAttributor); None for latActive
    self.prev_lat_active = False
    self.prev_pal = None
    self._storm_prev = False
    # cumulative counters (behind the live "MADS ..." summary line)
    self.n_lkas = 0
    self.n_lkas_source: dict[str, int] = {}
    self.n_grant_ok = 0
    self.n_grant_slow = 0
    self.n_timeout = 0
    self.n_storm = 0
    self.max_lat = 0.0

  def _arm(self, t: float, kind: str, source: str | None = None) -> None:
    # first request edge of an engage cycle wins; ignore once already waiting or already granted
    if self.req_t is None and not self.pal:
      self.req_t = t
      self.req_kind = kind
      self.req_source = source

  def on_panda(self, t: float, panda_states: list) -> list[dict]:
    """panda_states: list of (safety_model_str, controls_allowed, controls_allowed_lateral) for the
    pandaStates frame. Picks the first non-ignored panda (if none match, cal/pal retain their prior
    value), then resolves a pending grant when controlsAllowedLateral rises. Returns [grant] or []."""
    out: list[dict] = []
    for sm_model, ca, ca_lat in panda_states:
      if sm_model not in IGNORED_SAFETY_MODELS:
        self.cal, self.pal = ca, ca_lat
        break
    if self.pal and not self.prev_pal and self.req_t is not None:    # grant resolved
      lat = t - self.req_t
      ok = lat < GRANT_OK_S
      self.n_grant_ok += int(ok)
      self.n_grant_slow += int(not ok)
      self.max_lat = max(self.max_lat, lat)
      out.append({"event": "mads_grant", "lat": lat, "ok": ok, "kind": self.req_kind, "source": self.req_source})
      self.req_t = None
    if self.prev_pal and not self.pal:                               # disengage/revoke ends the cycle
      self.req_t = None
    self.prev_pal = self.pal
    return out

  def on_lat_active(self, t: float, lat_active: bool) -> None:
    if lat_active and not self.prev_lat_active:
      self._arm(t, "latActive")
    self.prev_lat_active = lat_active

  def on_lkas(self, t: float, n_pressed: int, source: str = SOURCE_UNKNOWN) -> None:
    """n_pressed lkas presses in one carState; source = the MADS button behind them (LkasSourceAttributor.source)"""
    for _ in range(int(n_pressed)):
      self.n_lkas += 1
      self.n_lkas_source[source] = self.n_lkas_source.get(source, 0) + 1
      self._arm(t, "lkas", source)

  def on_storm(self, t: float, has_storm: bool, immediate, vego) -> list[dict]:
    """has_storm: a controlsMismatchLateral event is present this onroadEventsSP frame. Counts
    distinct storm ONSETS (rising edge). Returns [storm] or []."""
    out: list[dict] = []
    if has_storm and not self._storm_prev:
      self.n_storm += 1
      out.append({"event": "mads_storm", "immediate": bool(immediate),
                  "vego": round(vego, 2) if vego is not None else None})
    self._storm_prev = has_storm
    return out

  def tick(self, t: float) -> list[dict]:
    """Grant-timeout check: a request that never got controlsAllowedLateral within GRANT_TIMEOUT_S is
    abandoned (so a later grant can't report a stale latency, and the next edge re-arms cleanly). Call
    once per processed message. Returns [timeout] or []."""
    out: list[dict] = []
    if self.req_t is not None and not self.pal and (t - self.req_t) > GRANT_TIMEOUT_S:
      self.n_timeout += 1
      out.append({"event": "mads_grant_timeout", "elapsed": t - self.req_t, "kind": self.req_kind, "source": self.req_source})
      self.req_t = None
    return out

  def summary(self) -> dict:
    """The fields behind the live "MADS ..." summary line, as a dict (live_watch formats the string)."""
    return {"lkas_taps": self.n_lkas, "grants_ok": self.n_grant_ok, "grants_slow": self.n_grant_slow,
            "timeouts": self.n_timeout, "storms": self.n_storm, "max_lat": self.max_lat,
            "lkas_sources": dict(sorted(self.n_lkas_source.items()))}
