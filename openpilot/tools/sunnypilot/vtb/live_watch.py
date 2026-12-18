#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

VTB cereal watcher for in-car MADS / inertia-comp testing -- compact, line-buffered, parseable.

Two analysis monitors:
  --mads     MADS button desync monitor. Mirrors storm_state_dump.py columns + a grant-latency
             timer (an lkas buttonEvent / carControl.latActive rising -> panda controlsAllowedLateral;
             healthy < ~0.1 s) and a LOUD controlsMismatchLateral ("storm") flag. A replay also names the
             MADS button behind each lkas tap from the raw vehicle-bus CAN (lkas_src: screen = the
             multi-finger gesture, tilt = a right scroll-wheel tilt mapped to MADS; unknown = no button rose
             just before it: always so live, which never reads the raw CAN, but on a replayed rlog an lkas
             with no visible button edge -- look at it).
  --inertia  VTB inertia-comp fit-readiness monitor. Mirrors the on-device FIT meter (qualifying hands-off
             high-alpha samples toward its 200-sample "ready" floor -- the meter's floor, not a fit gate: the
             offline fit_steer_inertia estimator has no sample-count gate and labels its result DATA-INFORMED or
             PRIOR-DOMINATED) + live |alphaFilt| peak.
  --both     both monitors; lines tagged MADS / INRT.

Two run modes:
  LIVE (default, on the comma): subscribes to the running msgq.
       *** REFUSES to run unless offroad (IsOffroad==1), and STOPS within about a second once IsOffroad
       leaves 1 *** -- a 100 Hz polling subscriber steals CPU from the control stack and can make
       openpilot disengage, and a MADS watcher has nothing to read until the car is onroad, so a start-up
       check alone would invite exactly that. Use --replay for analysis; --force (skips both checks) only
       for an offroad bench. Runs at low priority (os.nice) as defense in depth.
         cd /data/openpilot && PYTHONPATH=/data:/data/openpilot \
           /usr/local/venv/bin/python openpilot/tools/sunnypilot/vtb/live_watch.py --both
  --replay ROUTE|PATH (offline, on a laptop): replays a saved route's rlog through the SAME monitors
       (zero device load) and prints a summary. ROUTE is a route name resolved across the device-profile
       log roots (device_profile.py; --device narrows to one), or an explicit rlog.zst / segment-dir path.
       A monitor whose services never all came alive reports NO DATA -- e.g. a stock-openpilot route has
       no onroadEventsSP, so its MADS verdict is "NO DATA (not a sunnypilot route ...)", never CLEAN.
         .venv/bin/python openpilot/tools/sunnypilot/vtb/live_watch.py --both --replay ROUTE_ID
"""
from __future__ import annotations

import argparse
import os
import sys
import time

# --- bootstrap: make 'openpilot' resolve to this repo root regardless of dir name ---
_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
try:
  import openpilot  # noqa: F401
except ModuleNotFoundError:
  import types
  _pkg = types.ModuleType("openpilot")
  _pkg.__path__ = [_REPO]
  sys.modules["openpilot"] = _pkg

# cereal.messaging is imported lazily inside run_live() so --replay works without a live msgq env.
from openpilot.tools.sunnypilot.vtb.mads_events import LkasSourceAttributor, MadsEventDetector, MADS_SERVICES, SOURCE_ADDRS
from openpilot.tools.sunnypilot.vtb import logio
from openpilot.tools.sunnypilot.vtb.vtb_constants import ALPHA_FLOOR, DEADZONE_NM, VTB_FIT_SAMPLES, VTB_FF_LIMIT

# VTB fit thresholds now live in vtb_constants (the DevUI vtb_fit.py mirror — keep them in sync there).
# The VTB_-prefixed aliases keep this file's call sites unchanged.
VTB_ALPHA_FLOOR = ALPHA_FLOOR    # rad/s^2 - min |alpha| excitation for a usable ID sample
VTB_DEADZONE_NM = DEADZONE_NM    # Nm - hands-off torque gate

DT_MAX_S = 0.05          # clamp the per-tick fit integration so a stall can't inflate the count
INERTIA_HEARTBEAT_S = 2.0  # live: refresh the FIT line at least this often so alphaPk stays visible
OFFROAD_RECHECK_S = 1.0  # live: re-read IsOffroad this often while running (not just at start-up)
EXIT_NOT_OFFROAD = 3     # live: exit status when the comma stopped being confirmed offroad mid-run


def vtb_sample_qualifies(coop, car_state) -> bool:
  """Mirror vtb_fit.vtb_sample_qualifies / fit_steer_inertia.id_mask: hands-OFF, openpilot-steered,
  high-alpha -- the only moments where J is identifiable from tau = J*alpha."""
  return bool(coop.coopActive
              and not car_state.steeringPressed
              and abs(car_state.steeringTorque) < VTB_DEADZONE_NM
              and abs(coop.alphaFilt) > VTB_ALPHA_FLOOR)


def vtb_fit_status(coop, n: int) -> str:
  """Mirror vtb_fit.vtb_fit_status: sign_error / saturated / ready / gathering, in priority order."""
  ti, af = coop.tauInertia, coop.alphaFilt
  if abs(ti) > 0.01 and abs(af) > 0.01 and ti * af < 0:
    return "sign_error"
  if abs(ti) >= 0.95 * VTB_FF_LIMIT:
    return "saturated"
  if n >= VTB_FIT_SAMPLES:
    return "ready"
  return "gathering"


def emit(t: float, tag: str, body: str) -> None:
  """One flushed line: seconds-since-start timestamp, optional demux tag, body."""
  print((f"{t:8.2f} {tag} " if tag else f"{t:8.2f} ") + body, flush=True)


def _fv(v) -> str:
  return f"{v:4.1f}" if v is not None else " n/a"


def _request(ev: dict) -> str:
  """A grant / timeout's request: latActive, or lkas with its MADS button (lkas/screen, lkas/tilt, ...)"""
  return f"{ev['kind']}/{ev['source']}" if ev.get("source") else ev["kind"]


class Monitor:
  SERVICES: list[str] = []

  def __init__(self, tag: str = ""):
    self.tag = tag
    self.verbose = True       # live streams every state line; replay sets False (notable events + summary)
    self._last_wait = -1e9
    self.n_updates = 0        # replay: how many frames reached update() (0 = the monitor never ran)
    self.no_data_reason = ""  # replay: why it never ran (set by run_replay), shown instead of a verdict

  def wait(self, sm, t: float) -> None:
    """Rate-limited offroad/services-down banner while this monitor's services aren't alive (live only)."""
    if t - self._last_wait > 1.0:
      dead = [s for s in self.SERVICES if not sm.alive[s]]
      emit(t, self.tag, f"waiting for: {', '.join(dead)}")
      self._last_wait = t

  def update(self, sm, t: float) -> None:
    raise NotImplementedError

  def summary(self) -> str:
    return ""


class MadsMonitor(Monitor):
  SERVICES = list(MADS_SERVICES)

  def __init__(self, tag: str = ""):
    super().__init__(tag)
    self.det = MadsEventDetector()          # grant/storm/timeout logic, shared with transcribe_events.py
    # the MADS button behind each lkas event, from the raw CAN: fed by the replay only (on_raw), so live it is "unknown"
    self.lkas_source = LkasSourceAttributor()
    self._prev_seg = -1                     # replay: the last segment number (a route starts at segment 0)
    # display-only cached state (mirror storm_state_dump.py); the event logic lives in self.det
    self.lat_active = self.enabled_cc = None
    self.ss_en = self.ss_act = None
    self.sft = self.sfp = self.veg = self.spress = None
    self.last_key = None

  def on_raw(self, w: str, msg, t: float) -> None:
    """Replay only: every logged message, before the subscribed ones reach update(). The vehicle-bus frames and the car
    start's flags name the MADS button behind each lkas event (a live watcher never subscribes to the raw CAN). A
    ("segment", number) marker starts each segment: after a missing one (or a route whose first local segment is not 0)
    whether a button fell in the gap is unknown, so the levels are forgotten, as transcribe_events does."""
    if w == "segment":
      if msg is not None:
        if msg != self._prev_seg + 1:
          self.lkas_source.reset()
        self._prev_seg = msg
    elif w == "can":
      for c in msg.can:
        if c.address in SOURCE_ADDRS:
          self.lkas_source.on_frame(t, c.address, c.src, bytes(c.dat))
    elif w == "carParamsSP":
      self.lkas_source.configure(int(msg.carParamsSP.flags))

  def update(self, sm, t: float) -> None:
    d = self.det
    if sm.updated['pandaStates']:
      ps = [(str(p.safetyModel), p.controlsAllowed, p.controlsAllowedLateral) for p in sm['pandaStates']]
      for ev in d.on_panda(t, ps):
        emit(t, self.tag, f"GRANT  lat={ev['lat']:.3f}s {'OK' if ev['ok'] else 'SLOW'}  ({_request(ev)}->pLat)")

    if sm.updated['carControl']:
      self.lat_active, self.enabled_cc = sm['carControl'].latActive, sm['carControl'].enabled
      d.on_lat_active(t, self.lat_active)

    if sm.updated['selfdriveState']:
      self.ss_en, self.ss_act = sm['selfdriveState'].enabled, sm['selfdriveState'].active

    btxt = ""
    if sm.updated['carState']:
      cs = sm['carState']
      self.sft, self.sfp = cs.steerFaultTemporary, cs.steerFaultPermanent
      self.veg, self.spress = cs.vEgo, cs.steeringPressed
      btxt = "".join(f" BTN:{b.type}:{int(b.pressed)}" for b in cs.buttonEvents)
      d.on_lkas(t, sum(1 for b in cs.buttonEvents if str(b.type) == "lkas" and b.pressed), self.lkas_source.source(t))

    if sm.updated['onroadEventsSP']:
      storm = next((e for e in sm['onroadEventsSP'].events if str(e.name) == "controlsMismatchLateral"), None)
      for ev in d.on_storm(t, storm is not None, storm.immediateDisable if storm else False, self.veg):
        emit(t, self.tag, f"*** controlsMismatchLateral *** immediateDisable={ev['immediate']} vEgo={_fv(self.veg)}  <<<< STORM")

    # grant timeout: abandon the cycle so a later grant can't report a stale latency and the next
    # request edge re-arms cleanly. Checked every tick (mirrors the original block placement).
    for ev in d.tick(t):
      emit(t, self.tag, f"GRANT-TIMEOUT  no pLat {ev['elapsed']:.2f}s after {_request(ev)} request  <-- WATCH")

    key = (d.cal, d.pal, self.lat_active, self.enabled_cc, self.ss_en, self.ss_act, self.sft, self.sfp, self.spress)
    if self.verbose and (key != self.last_key or btxt):
      self.last_key = key
      emit(t, self.tag, f"pAllow={d.cal} pLat={d.pal} | ccLatAct={self.lat_active} ccEn={self.enabled_cc} | " +
                        f"ssEn={self.ss_en} ssAct={self.ss_act} | sFaultT={self.sft} sFaultP={self.sfp} " +
                        f"vEgo={_fv(self.veg)} sPress={self.spress}{btxt}")

  def summary(self) -> str:
    s = self.det.summary()
    if self.n_updates == 0:
      # The monitor never ran (its services were never all alive): zero storms here means "no data",
      # not "clean". A stock-openpilot route is the common case (no onroadEventsSP / carStateSP).
      verdict = f"NO DATA ({self.no_data_reason or 'MADS services never all alive'})"
    else:
      verdict = "CLEAN" if (s['storms'] == 0 and s['timeouts'] == 0) else "CHECK FAILURES"
    # lkas_src: the MADS button behind the taps (screen = the multi-finger gesture, tilt = a right scroll-wheel tilt)
    src = ",".join(f"{k}:{v}" for k, v in s['lkas_sources'].items()) or "none"
    return (f"MADS lkas_taps={s['lkas_taps']} grants_ok={s['grants_ok']} grants_slow={s['grants_slow']} " +
            f"timeouts={s['timeouts']} storms={s['storms']} max_lat={s['max_lat']:.3f}s lkas_src={src} -> {verdict}")


class InertiaMonitor(Monitor):
  SERVICES = ['carStateSP', 'carState']

  def __init__(self, tag: str = ""):
    super().__init__(tag)
    self._seconds = 0.0          # cumulative qualifying time (mirrors VtbFitCoverageElement._seconds)
    self._last_t = None
    self._alpha_peak = 0.0       # |alphaFilt| peak since the last emitted line
    self._prev_status = None
    self._last_emit_n = -1
    self._last_emit_t = -1e9
    # summary state
    self.max_n = 0
    self.alpha_peak_all = 0.0
    self.saw_saturated = False
    self.saw_sign_error = False

  def update(self, sm, t: float) -> None:
    if not sm.updated['carStateSP']:       # carStateSP is the 100 Hz driver carrying coopSteering
      return
    coop = sm['carStateSP'].coopSteering
    cs = sm['carState']

    # Integrate qualifying *time* (x100 -> equivalent 100 Hz samples), matching the DevUI's frame-time
    # accumulation rather than a message count, so the live meter tracks the on-screen FIT meter.
    if self._last_t is not None and vtb_sample_qualifies(coop, cs):
      self._seconds += min(t - self._last_t, DT_MAX_S)
    self._last_t = t
    n = min(int(self._seconds * 100.0), VTB_FIT_SAMPLES)
    status = vtb_fit_status(coop, n)
    self._alpha_peak = max(self._alpha_peak, abs(coop.alphaFilt))
    self.max_n = max(self.max_n, n)
    self.alpha_peak_all = max(self.alpha_peak_all, abs(coop.alphaFilt))
    self.saw_saturated = self.saw_saturated or status == "saturated"
    self.saw_sign_error = self.saw_sign_error or status == "sign_error"

    trigger = status != self._prev_status or (n // 10) != (self._last_emit_n // 10)
    if self.verbose:
      trigger = trigger or (t - self._last_emit_t) > INERTIA_HEARTBEAT_S
    if trigger:
      body = (f"FIT n={n:3d}/{VTB_FIT_SAMPLES} {status:9s} alphaPk={self._alpha_peak:5.1f} " +
              f"|tau|={abs(cs.steeringTorque):4.2f} vEgo={cs.vEgo:4.1f} " +
              f"coop={int(coop.coopActive)} comp={int(coop.inertiaCompActive)} shadow={int(coop.shadowActive)} J={coop.inertiaJUsed:.3f}")
      if status == "saturated":
        body += f"  tauI={coop.tauInertia:+.2f} af={coop.alphaFilt:+.1f}  <-- FF clamped"
      elif status == "sign_error":
        body += f"  tauI={coop.tauInertia:+.2f} af={coop.alphaFilt:+.1f}  <-- POLARITY BUG"
      emit(t, self.tag, body)
      self._prev_status, self._last_emit_n, self._last_emit_t = status, n, t
      self._alpha_peak = 0.0

  def summary(self) -> str:
    if self.n_updates == 0:
      return f"INERTIA NO DATA ({self.no_data_reason or 'no carStateSP coopSteering telemetry'})"
    meter = int(self._seconds * 100.0)
    ready = self.max_n >= VTB_FIT_SAMPLES
    flags = [f for f, seen in (("saturated", self.saw_saturated), ("sign_error", self.saw_sign_error)) if seen]
    # This mirrors the DevUI meter (logged alphaFilt). The offline fit recomputes alpha and is stricter,
    # so the meter is OPTIMISTIC -- /vtb-tune gives the authoritative fit coverage (often much lower).
    return (f"INERTIA meter_samples={meter} (DevUI {self.max_n}/{VTB_FIT_SAMPLES}{', READY' if ready else ''}) " +
            f"alpha_peak={self.alpha_peak_all:.1f}rad/s^2" + (f" flags={','.join(flags)}" if flags else "") +
            "  NOTE: DevUI meter is optimistic -- run /vtb-tune for authoritative fit coverage")


class ReplaySubMaster:
  """Minimal SubMaster-like shim over LogReader for offline --replay: exposes sm[svc], sm.updated[svc],
  sm.alive[svc] and sm.update() so the live monitors run UNCHANGED. One message per update(); time comes
  from logMonoTime. Retains the latest Event per service (_keepalive) so cached capnp readers stay valid
  across segment boundaries (LogReader frees a segment's events once it advances). The raw hooks also get a
  ("segment", number, t) marker before each path's messages (number None when the path names no <route>--<n>)."""

  def __init__(self, services: list[str], paths: list[str], raw_hooks=()):
    self.services = list(services)
    self.raw_hooks = list(raw_hooks)   # (which, msg, t) for EVERY logged message, subscribed or not, in log order
    self._data: dict = dict.fromkeys(self.services)
    self._keepalive: dict = {}
    self.updated = dict.fromkeys(self.services, False)
    self.alive = dict.fromkeys(self.services, False)
    self._iter = self._messages(paths)
    self._t0 = None
    self.t = 0.0
    self.done = False
    self.seen: set[str] = set()     # every service name logged (subscribed or not): fork vs stock evidence
    self.init_fields: dict | None = None

  @staticmethod
  def _messages(paths: list[str]):
    """(segment number, None) before each path's messages, then (segment number, message) in time order: one
    LogReader per path, the same order as one over all of them (it sorts within each file)"""
    from openpilot.tools.lib.logreader import LogReader
    for p in paths:
      try:
        seg_no = logio._seg_idx(p)
      except (IndexError, ValueError):
        seg_no = None
      yield seg_no, None
      for msg in LogReader([p], sort_by_time=True):
        yield seg_no, msg

  def __getitem__(self, s: str):
    return self._data[s]

  def update(self, timeout: int = 0) -> None:
    for s in self.services:
      self.updated[s] = False
    while True:
      try:
        seg_no, msg = next(self._iter)
      except StopIteration:
        self.done = True
        return
      if msg is None:
        for hook in self.raw_hooks:
          hook("segment", seg_no, self.t)
        continue
      if self._t0 is None:
        self._t0 = msg.logMonoTime
      self.t = (msg.logMonoTime - self._t0) / 1e9
      w = msg.which()
      self.seen.add(w)
      if w == "initData" and self.init_fields is None:
        self.init_fields = logio._init_fields(msg.initData)
      for hook in self.raw_hooks:
        hook(w, msg, self.t)
      if w in self._data:
        self._keepalive[w] = msg              # keep the Event alive so _data[w]'s buffer survives
        self._data[w] = getattr(msg, w)
        self.updated[w] = True
        self.alive[w] = True
        return


def resolve_replay(arg: str, device: str | None = None) -> list[str]:
  """Resolve a --replay argument to a seg-index-sorted list of rlog.zst paths: an explicit file, a
  directory (recursive), or a route name under the device-profile log roots (`device` narrows to one).
  Delegates to the shared resolver (which also seg-sorts the directory case numerically, fixing the old
  lexicographic --replay <dir> order, and refuses a route name present under two device roots)."""
  return logio.resolve_segments(arg, device=device)


def no_data_reason(missing: list[str], seen: set[str], init_fields: dict | None) -> str:
  """Why a monitor never ran: a non-sunnypilot route (no fork services at all), else the dead services."""
  prov = logio.provenance_from(init_fields, seen)
  if not prov["fork_services"]:
    return f"not a sunnypilot route: {logio.describe_provenance(prov)}"
  return f"services never all alive: missing {', '.join(missing)}"


def build_monitors(args) -> list[Monitor]:
  mons: list[Monitor] = []
  if args.mads or args.both:
    mons.append(MadsMonitor("MADS" if args.both else ""))
  if args.inertia or args.both:
    mons.append(InertiaMonitor("INRT" if args.both else ""))
  return mons


def run_replay(args, monitors: list[Monitor], services: list[str]) -> int:
  paths = resolve_replay(args.replay, getattr(args, "device", None))
  for m in monitors:
    m.verbose = False                          # notable events + summary only (full routes are long)
  emit(0.0, "", f"replay {args.replay}: {len(paths)} seg(s), services={services}")
  sm = ReplaySubMaster(services, paths, raw_hooks=[m.on_raw for m in monitors if isinstance(m, MadsMonitor)])
  while True:
    sm.update()
    if sm.done:
      break
    for m in monitors:
      if all(sm.alive[s] for s in m.SERVICES):
        m.n_updates += 1
        m.update(sm, sm.t)
  emit(sm.t, "", "=== replay summary ===")
  for m in monitors:
    if m.n_updates == 0:
      m.no_data_reason = no_data_reason([s for s in m.SERVICES if not sm.alive[s]], sm.seen, sm.init_fields)
    line = m.summary()
    if line:
      emit(sm.t, m.tag, line)
  return 0


def run_live(args, monitors: list[Monitor], services: list[str], not_offroad=None, sm=None, clock=time.monotonic) -> int:
  """The live loop. `not_offroad` (default logio.on_comma_and_not_offroad), `sm` (default a SubMaster over `services`)
  and `clock` are injectable for tests."""
  # SAFETY: a 100 Hz polling subscriber steals CPU from the control stack -> openpilot can disengage.
  not_offroad = not_offroad or logio.on_comma_and_not_offroad
  if not args.force and not_offroad():
    raise SystemExit("live_watch: refusing to run on a comma that is not confirmed offroad (IsOffroad != 1) -- it may be " +
                     "MOVING. Use --replay <route> offline, or --force for an offroad bench.")
  try:
    os.nice(10)                                # defense in depth: lowest priority, never preempt control
  except OSError:
    pass

  if sm is None:
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(services)
  emit(0.0, "", f"live_watch up: services={services}")
  t0 = last_check = clock()
  try:
    while True:
      sm.update(args.timeout)
      now = clock()
      t = now - t0
      # The start-up check alone is not enough: a MADS watcher sees nothing until the car is onroad, so it would keep
      # polling a comma that has since started driving. Re-read IsOffroad about once a second and stop when it is not 1.
      if not args.force and now - last_check >= OFFROAD_RECHECK_S:
        last_check = now
        if not_offroad():
          emit(t, "", "live_watch stopped: the comma is no longer confirmed offroad (IsOffroad != 1) -- a polling " +
                      "subscriber on a moving comma can make openpilot disengage. Analyze the drive offline with --replay.")
          return EXIT_NOT_OFFROAD
      for m in monitors:
        if all(sm.alive[s] for s in m.SERVICES):
          m.update(sm, t)
        else:
          m.wait(sm, t)
  except KeyboardInterrupt:
    emit(clock() - t0, "", "live_watch stopped")
    return 0


def main() -> int:
  ap = argparse.ArgumentParser(description="VTB cereal watcher for MADS / inertia-comp testing.")
  g = ap.add_mutually_exclusive_group(required=True)
  g.add_argument("--mads", action="store_true", help="MADS finger-count desync monitor")
  g.add_argument("--inertia", action="store_true", help="VTB inertia-comp fit-readiness monitor")
  g.add_argument("--both", action="store_true", help="both monitors (lines tagged MADS/INRT)")
  ap.add_argument("--replay", metavar="ROUTE|PATH", help="offline: replay a saved route's rlog instead of live msgq")
  ap.add_argument("--device", default=None, help="--replay: device profile whose log root to search (default: all)")
  ap.add_argument("--timeout", type=int, default=100, help="live SubMaster.update timeout (ms)")
  ap.add_argument("--force", action="store_true",
                  help="override the offroad guard, at start-up and the once-a-second re-check (live, offroad bench only)")
  args = ap.parse_args()

  monitors = build_monitors(args)
  services = sorted({s for m in monitors for s in m.SERVICES})
  if args.replay:
    return run_replay(args, monitors, services)
  return run_live(args, monitors, services)


if __name__ == "__main__":
  raise SystemExit(main())
