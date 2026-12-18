#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

VTB per-segment event transcription -- decode each pulled rlog ONCE (offline) and persist a compact,
grep-able timeline of the notable VTB events to `events.jsonl` inside each segment dir, plus an
`events.meta.json` header for idempotency. The point: a parallel session / agent can read what
happened on a drive without re-running a replay or owning a cereal decoder.

It REUSES the existing event detectors rather than reinventing rlog decoding:
  - MADS grant / grant-timeout / storm  <- mads_events.MadsEventDetector (the SAME state machine
    live_watch.py drives, fed in the SAME order, so the storm/grant COUNTS match live_watch exactly;
    the detector persists across a route's segments, so a storm spanning a segment boundary is one
    onset, not two).
  - inertia-comp FF / coop / deadzone-guard  <- carStateSP.coopSteering, with the deadzone-guard
    condition and DEADZONE_NM taken from analyze_shadow.py, and the fit-qualify gate from
    live_watch.vtb_sample_qualifies -- so the per-segment summary is a superset of what
    analyze_shadow prints, computed in the same single pass.

Events (one JSON object per line, in timeline order):
  mads_grant, mads_grant_timeout, mads_storm   -- MADS button health; a grant / timeout of an lkas request carries the
                                                  request's `source` (below), a latActive one None
  mads_lkas                                    -- each carState with lkas presses (`n`) and the MADS button behind
                                                  them, `source`: screen (the multi-finger gesture), tilt (a right
                                                  scroll-wheel tilt mapped to MADS), screen+tilt (both rose at once) or
                                                  unknown (no MADS button rose in the 0.1 s before it), named from the
                                                  raw CAN just before it (mads_events.LkasSourceAttributor). These rlogs
                                                  log every CAN frame, so unknown here is an lkas with no visible button
                                                  edge (card lag, or an lkas from outside carstate_ext): look at it
  engage, disengage                            -- selfdriveState.active edges (openpilot's own engagement)
  mads_engage, mads_disengage                  -- selfdriveStateSP.mads.active edges: under MADS lateral follows
                                                  these, so a tap / brake / torque / soft-disable drop of MADS-only
                                                  lateral shows up here (a stalk TACC cancel is a selfdrive
                                                  `disengage` with NO mads edge: steering continued). Each carries
                                                  `new` (event names that appeared in the edge's own selfdrived
                                                  step: the trigger), `active` (every event active after that
                                                  step, e.g. a soft-disable's commIssue) and the driver inputs.
  coop_on, coop_off                            -- cooperative-steering session edges
  ff_engaged, ff_idle                          -- inertia FF actually doing something (Schmitt-gated)
  deadzone_guard_violation                     -- the FF-must-be-0-in-deadzone canary (should never fire)
  big_model_on, big_model_off                  -- modelV2.big edges (a big driving model took over / handed back),
                                                  with `engaged` (openpilot enabled or MADS lateral active),
                                                  `in_control` (openpilot or MADS enabled, a paused MADS included: the
                                                  rule a big model's swap waits on), `mads` state and `vego`. A route
                                                  starts on the small model, so a big first frame of segment 0 is an
                                                  edge; after a missing segment, or when the first LOCAL segment is
                                                  not segment 0, the first frame only seeds the state (no edge)
  big_model_loading, big_model_failed,         -- the big model's onroad events (onroadEvents bigModelLoading /
  modeld_lagging, big_model_ready,                bigModelFailed / modeldLagging, onroadEventsSP bigModelReady /
  big_model_link_lost (+ <name>_end)              bigModelLinkLost) at their onset; a held one also writes
                                                  `<name>_end` with `dur_s`
  sp_events                                    -- the onroadEventsSP active set each time it changes: `raw` (the logged
                                                  numbers) next to `names` (as this tree's schema reads them), so a
                                                  drive stays relabelable after an enum renumber
  alert                                        -- selfdriveState.alertType ("<event>/<type>", the name the device
                                                  itself used) and alertText1, each time the alert changes; after a
                                                  missing segment (or a first local segment that is not segment 0)
                                                  the history restarts: the first alert there is written, even ""
  segment_summary                              -- per-segment rollup (last line of each file), incl. `model` (frames,
                                                  big frames, modelExecutionTime p50/p99 split big/small, frameDropPerc
                                                  p95/max), `dm` (driverStateV2 rate and longest gap) and `big_model`
                                                  (the onsets above)
Each carries `t` (seconds from the route's first logged message, matching live_watch's clock) and
`mono` (raw logMonoTime ns, for exact ordering / cross-segment joins). A segment_summary's t/mono is the
segment's own first message: initData is skipped, since every segment's initData carries the ROUTE start.

Event names are read by number (event_names): a drive logged by a tree whose enums this one lacks never crashes the
transcription, and the persisted raw numbers keep it relabelable.

Provenance: each events.meta.json also records the route's device + software (initData deviceType /
dongleId / gitRemote / gitBranch, and which sunnypilot services were logged -- logio.route_provenance)
plus `mads_monitor`: False when the MADS services were never all alive. A stock-openpilot route
therefore reads as "NO DATA", never as a clean MADS run with zero storms. `big_model` (route-level, schema 4) counts
the route's big-model frames, edges, hand-backs (`off`, of which `off_in_control` / `off_engaged` -- exact, unlike the
capped --json record list), loading / failed / link-lost onsets and its logMessage lines that mention jetlink: a zero
block means no big model ran on the route.

Usage (OFFLINE, on the Mac -- never on a moving comma; on a comma it refuses unless IsOffroad == 1 and re-checks
before every segment, stopping the run once the comma leaves offroad):
  .venv/bin/python openpilot/tools/sunnypilot/vtb/transcribe_events.py --routes ROUTE_ID
  .venv/bin/python openpilot/tools/sunnypilot/vtb/transcribe_events.py --all          # every profile root
  .venv/bin/python openpilot/tools/sunnypilot/vtb/transcribe_events.py --all --device <name>   # one device
  .venv/bin/python openpilot/tools/sunnypilot/vtb/transcribe_events.py --routes <r> --force   # re-transcribe
  .venv/bin/python openpilot/tools/sunnypilot/vtb/transcribe_events.py --routes <r> --json    # + one JSON line per route
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from types import SimpleNamespace

# --- bootstrap: make 'openpilot' resolve to this repo root regardless of dir name ---
_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
try:
  import openpilot  # noqa: F401
except ModuleNotFoundError:
  import types
  _pkg = types.ModuleType("openpilot")
  _pkg.__path__ = [_REPO]
  sys.modules["openpilot"] = _pkg

import numpy as np

from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.sunnypilot.vtb import event_names, logio
from openpilot.tools.sunnypilot.vtb.mads_events import LkasSourceAttributor, MadsEventDetector, MADS_SERVICES, SOURCE_ADDRS
from openpilot.tools.sunnypilot.vtb.live_watch import vtb_sample_qualifies, resolve_replay
from openpilot.tools.sunnypilot.vtb.vtb_constants import DEADZONE_NM, FF_ON_NM, FF_OFF_NM, GUARD_EPS

EXIT_NOT_OFFROAD = 3  # the comma stopped being confirmed offroad mid-run (the rest was NOT transcribed)
SCHEMA_VERSION = 5   # events.jsonl sidecar schema (independent of logio's signals.npz schema); 2 = + provenance;
                     # 3 = + mads_engage/mads_disengage, segment_summary t from the segment's own first message;
                     # 4 = + big_model_* / sp_events / alert, summary model{} / dm{} / big_model{}, meta big_model;
                     # 5 = + mads_lkas (the MADS button behind each lkas tap: the screen gesture or a scroll-wheel
                     #     tilt), `source` on mads_grant / mads_grant_timeout, summary mads.lkas_sources. Additive: a
                     #     schema-4 sidecar lacks them and reads as "not attributed", never as zero taps
_MADS = set(MADS_SERVICES)
# selfdrived publishes selfdriveState, onroadEvents?, selfdriveStateSP, onroadEventsSP? in that order every step, and
# sends an event list only when it changes (or on a 1 Hz tick), each list being the FULL active set. So a MADS edge's
# step is delimited by publish order, not by time (steps bunch to < 4 ms when selfdrived lags): its onroadEvents sits
# between the step's selfdriveState and the edge, its onroadEventsSP between the edge and the next selfdriveState.

# the big model's onroad events -> the sidecar event written at each onset; a HELD one also writes "<name>_end"
WATCH_NATIVE = {"bigModelLoading": "big_model_loading", "bigModelFailed": "big_model_failed", "modeldLagging": "modeld_lagging"}
WATCH_SP = {"bigModelReady": "big_model_ready", event_names.LINK_LOST: "big_model_link_lost"}
HELD = frozenset({"big_model_loading", "big_model_failed", "modeld_lagging", "big_model_link_lost"})


def _seg_dir(rlog: str) -> str:
  return os.path.dirname(rlog)


def _events_path(seg_dir: str) -> str:
  return os.path.join(seg_dir, "events.jsonl")


def _meta_path(seg_dir: str) -> str:
  return os.path.join(seg_dir, "events.meta.json")


def _seg_current(rlog: str) -> bool:
  """True if this segment already has an up-to-date sidecar (same schema, same rlog size+mtime)."""
  sd = _seg_dir(rlog)
  if not (os.path.exists(_events_path(sd)) and os.path.exists(_meta_path(sd))):
    return False
  try:
    with open(_meta_path(sd)) as f:
      meta = json.load(f)
    st = os.stat(rlog)
  except (OSError, ValueError):
    return False
  return (meta.get("schema") == SCHEMA_VERSION and meta.get("rlog_size") == st.st_size
          and abs(meta.get("rlog_mtime", -1.0) - st.st_mtime) < 1e-6)


def _pcts(vals: list[float]) -> dict:
  if not vals:
    return {"p50": None, "p95": None, "max": None}
  a = np.abs(np.asarray(vals, dtype=float))
  return {"p50": round(float(np.percentile(a, 50)), 4),
          "p95": round(float(np.percentile(a, 95)), 4),
          "max": round(float(a.max()), 4)}


def _quantiles(vals: list[float], qs: tuple[int, ...], nd: int = 2) -> dict:
  """{"p<q>": ...} of the finite values (None for none), plus "max" when 100 is asked for."""
  a = np.asarray(vals, dtype=float)
  a = a[np.isfinite(a)]
  return {("max" if q == 100 else f"p{q}"): (round(float(np.percentile(a, q)), nd) if len(a) else None) for q in qs}


def _model_summary(n: int, n_big: int, ms_big: list[float], ms_small: list[float], drop: list[float]) -> dict:
  return {"n": n, "big": n_big,
          "exec_ms": {"big": _quantiles(ms_big, (50, 99)), "small": _quantiles(ms_small, (50, 99))},
          "drop": _quantiles(drop, (95, 100))}


def _dm_summary(times_ns: list[int]) -> dict:
  """driverStateV2 cadence in one segment: rate over its span and the longest gap (ms)."""
  if len(times_ns) < 2:
    return {"n": len(times_ns), "hz": None, "max_gap_ms": None}
  t = np.asarray(times_ns, dtype=np.int64)
  span = (t[-1] - t[0]) / 1e9
  return {"n": len(times_ns), "hz": round((len(times_ns) - 1) / span, 2) if span > 0 else None,
          "max_gap_ms": round(float(np.diff(t).max()) / 1e6, 1)}


def _enum_str(value) -> str:
  """str() of a capnp enum that never raises on a number this tree's schema lacks."""
  try:
    return str(value)
  except Exception:
    return str(event_names.raw_of(value))


def _write_sidecar(seg_dir: str, rlog: str, events: list[dict], extra: dict) -> None:
  """Atomically write events.jsonl + events.meta.json (write-tmp then os.replace, same-dir rename)."""
  ev_tmp = _events_path(seg_dir) + ".tmp"
  with open(ev_tmp, "w") as f:
    for e in events:
      f.write(json.dumps(e, separators=(",", ":")) + "\n")
  os.replace(ev_tmp, _events_path(seg_dir))
  st = os.stat(rlog)
  meta = {"schema": SCHEMA_VERSION, "rlog_size": st.st_size, "rlog_mtime": st.st_mtime,
          "n_events": len(events), **extra}
  mp_tmp = _meta_path(seg_dir) + ".tmp"
  with open(mp_tmp, "w") as f:
    json.dump(meta, f)
  os.replace(mp_tmp, _meta_path(seg_dir))


def transcribe_route(route: str, force: bool = False, device: str | None = None, not_offroad=None) -> dict:
  """Transcribe every segment of one route in a single continuous pass (detector + edge state persist
  across segments, so boundary-spanning storms/sessions aren't double-counted), writing one
  events.jsonl per segment. Idempotent at the route level: skips iff every segment is already current.
  `not_offroad` (default logio.on_comma_and_not_offroad) is re-checked before each segment's decode: True raises
  logio.NotOffroadError and writes nothing for this route."""
  not_offroad = not_offroad or logio.on_comma_and_not_offroad
  paths = resolve_replay(route, device)  # sorted rlog.zst paths (route name, seg dir, or explicit file)
  if not paths:
    raise SystemExit(f"no rlog.zst found for {route}")
  if not force and all(_seg_current(p) for p in paths):
    return {"route": route, "skipped": True, "n_segs": len(paths)}
  prov = logio.route_provenance(paths)
  prov_warn = logio.provenance_warning(paths, prov)
  dev_name = logio.device_of(paths[0])

  det = MadsEventDetector()              # persists across the route's segments
  lkas_source = LkasSourceAttributor()   # the MADS button behind each lkas tap, from the vehicle-bus CAN (persists)
  seen: set[str] = set()                 # MADS all-alive gate (mirrors run_replay's all(alive) guard)
  prev_active = prev_coop = None         # selfdriveState.active / coopActive edge state (persist)
  prev_mads = None                       # selfdriveStateSP.mads.active edge state (persist)
  cur_ev: set[str] = set()               # the active onroadEvents / onroadEventsSP sets (last list published)
  cur_sp: set[str] = set()
  cur_sp_raw: list[int] = []             # ...and the SP set's logged numbers
  step_ev0: set[str] = set()             # ...as they stood when the current selfdrived step began
  step_sp0: set[str] = set()
  open_edge: dict | None = None          # a MADS edge still collecting its step's onroadEventsSP
  prev_seg_no = -1                       # a route starts at segment 0: a later first LOCAL segment is a gap before it
  last_brake = False
  outputs: list[tuple[str, str, list[dict], bool]] = []   # written after the whole route (late same-step names)
  ff_on = False
  prev_guard = False
  last_vego = 0.0
  last_spress = False
  last_storque = 0.0
  route_t0 = None
  # the big model (persist across segments; a missing segment forgets them like the other edge state)
  sd_enabled = mads_active = mads_enabled = False   # latest selfdriveState.enabled / selfdriveStateSP.mads
  mads_state = "?"
  prev_big: bool | None = False          # modelV2.big; a route starts on the small model
  watch_native: set[str] | None = set()  # the watched names active in the last onroadEvents / onroadEventsSP list
  watch_sp: set[str] | None = set()
  watch_since: dict[str, tuple[float, int]] = {}   # sidecar name -> its onset (t, mono), while held
  prev_sp_raw: tuple[int, ...] | None = None
  prev_alert: str | None = ""           # None after a gap: the next alert is written whatever it is
  # route-level and exact: the --json record list is capped, so the hand-back counts a report relies on live here
  big_tot = {"model_frames": 0, "frames": 0, "edges": 0, "off": 0, "off_in_control": 0, "off_engaged": 0,
             "loading": 0, "failed": 0, "link_lost": 0, "jetlink_log_lines": 0}

  def control_fields() -> dict:
    return {"engaged": sd_enabled or mads_active, "in_control": sd_enabled or mads_enabled, "mads": mads_state,
            "vego": round(last_vego, 2)}

  def watch(names: set[str], prev: set[str] | None, table: dict[str, str], t: float, mono: int, out: list[dict],
            counts: dict[str, int]) -> set[str]:
    """Onsets (and the ends of held ones) of the watched events between two full active lists."""
    now = {n for n in names if n in table}
    if prev is None:                     # the first list after a gap: its state, not an edge
      for n in now:
        watch_since.setdefault(table[n], (t, mono))
      return now
    for n in sorted(now - prev):
      ev = table[n]
      out.append({"event": ev, "t": round(t, 3), "mono": mono, **control_fields()})
      counts[ev] = counts.get(ev, 0) + 1
      watch_since[ev] = (t, mono)
    for n in sorted(prev - now):
      ev = table[n]
      since = watch_since.pop(ev, None)
      if ev in HELD:
        out.append({"event": ev + "_end", "t": round(t, 3), "mono": mono,
                    "dur_s": round(t - since[0], 3) if since is not None else None, **control_fields()})
    return now

  tot_events = tot_storms = tot_guard = 0
  for seg_idx, rlog in enumerate(paths):
    sd = _seg_dir(rlog)
    # The start-up check alone is not enough: an --all backlog decodes for minutes, and the comma may go onroad
    # meanwhile. Re-check before each segment; the sidecars are written only after the whole route, so none land.
    if not_offroad():
      raise logio.NotOffroadError(f"the comma is no longer confirmed offroad (IsOffroad != 1) -- stopped before {os.path.basename(sd)}")
    seg_no = int(os.path.basename(sd).rsplit("--", 1)[1])
    if seg_no != prev_seg_no + 1:
      # a missing segment (or the route's first local segment is not segment 0): an edge across the gap would carry
      # the wrong time and driver inputs, and the route-start assumptions (small model, no events, no alert) no longer
      # hold, so forget edge state: the first value after the gap seeds it
      prev_active = prev_coop = prev_mads = open_edge = None
      cur_ev, cur_sp, step_ev0, step_sp0 = set(), set(), set(), set()
      cur_sp_raw = []
      ff_on = prev_guard = False
      prev_big = watch_native = watch_sp = prev_sp_raw = prev_alert = None
      watch_since.clear()
      lkas_source.reset()
    prev_seg_no = seg_no
    events: list[dict] = []
    seg_mono0 = None
    n = ncoop = nshadow = ncomp = nnudge = nqual = 0
    g_viol = g_checked = seg_lkas = 0
    seg_lkas_sources: dict[str, int] = {}
    tauI_nudge: list[float] = []
    alpha_nudge: list[float] = []
    j_used: set[float] = set()
    seg_mads = {"grants_ok": 0, "grants_slow": 0, "timeouts": 0, "storms": 0}
    n_model = n_big = 0
    ms_big: list[float] = []
    ms_small: list[float] = []
    drop: list[float] = []
    dm_mono: list[int] = []
    seg_big: dict[str, int] = {}

    for msg in LogReader([rlog], sort_by_time=True):
      mono = msg.logMonoTime
      w = msg.which()
      if route_t0 is None:
        route_t0 = mono
      if seg_mono0 is None and w != "initData":   # every segment's initData is stamped with the ROUTE start
        seg_mono0 = mono
      t = (mono - route_t0) / 1e9

      # latest carState scalars (needed by the carStateSP block + storm vEgo); cached unconditionally
      if w == "carState":
        cs = msg.carState
        last_vego = float(cs.vEgo)
        last_spress = bool(cs.steeringPressed)
        last_storque = float(cs.steeringTorque)
        last_brake = bool(cs.brakePressed)
      # the MADS buttons' raw frames and the car start's flags, for the lkas source (cheap: two addresses)
      elif w == "can":
        for c in msg.can:
          if c.address in SOURCE_ADDRS:
            lkas_source.on_frame(t, c.address, c.src, bytes(c.dat))
      elif w == "carParamsSP":
        lkas_source.configure(int(msg.carParamsSP.flags))

      # --- MADS state machine (gated on all 5 MADS services alive, exactly like live_watch) ---
      if w in _MADS:
        seen.add(w)
        if _MADS <= seen:
          evs: list[dict] = []
          if w == "pandaStates":
            ps = [(str(p.safetyModel), p.controlsAllowed, p.controlsAllowedLateral) for p in msg.pandaStates]
            evs += det.on_panda(t, ps)
          elif w == "carControl":
            det.on_lat_active(t, bool(msg.carControl.latActive))
          elif w == "carState":
            np_lkas = sum(1 for b in msg.carState.buttonEvents if str(b.type) == "lkas" and b.pressed)
            if np_lkas:
              src = lkas_source.source(t)
              det.on_lkas(t, np_lkas, src)
              seg_lkas += np_lkas
              seg_lkas_sources[src] = seg_lkas_sources.get(src, 0) + np_lkas
              events.append({"event": "mads_lkas", "t": round(t, 3), "mono": mono, "n": np_lkas, "source": src})
          elif w == "onroadEventsSP":
            storm = next((e for e in msg.onroadEventsSP.events
                          if event_names.sp_name(event_names.raw_of(e.name)) == "controlsMismatchLateral"), None)
            evs += det.on_storm(t, storm is not None, storm.immediateDisable if storm else False, last_vego)
          evs += det.tick(t)
          for ev in evs:
            ev["t"] = round(t, 3)
            ev["mono"] = mono
            events.append(ev)
            if ev["event"] == "mads_grant":
              seg_mads["grants_ok" if ev["ok"] else "grants_slow"] += 1
            elif ev["event"] == "mads_grant_timeout":
              seg_mads["timeouts"] += 1
            elif ev["event"] == "mads_storm":
              seg_mads["storms"] += 1

      # --- engage / disengage (selfdriveState.active edges) ---
      if w == "selfdriveState":
        open_edge = None                        # a new selfdrived step: the previous edge's step is complete
        step_ev0, step_sp0 = set(cur_ev), set(cur_sp)
        act = bool(msg.selfdriveState.active)
        sd_enabled = bool(msg.selfdriveState.enabled)
        if prev_active is not None and act != prev_active:
          events.append({"event": "engage" if act else "disengage", "t": round(t, 3), "mono": mono,
                         "enabled": sd_enabled})
        prev_active = act
        alert = str(msg.selfdriveState.alertType)
        if alert != prev_alert:                 # the alert history, by the name the device itself used
          events.append({"event": "alert", "t": round(t, 3), "mono": mono, "type": alert,
                         "text1": str(msg.selfdriveState.alertText1)})
          prev_alert = alert

      # --- MADS lateral engage / disengage (selfdriveStateSP.mads.active edges) + the step's events ---
      if w == "onroadEvents":
        cur_ev = {name for _, name in event_names.native_events(msg.onroadEvents)}
        watch_native = watch(cur_ev, watch_native, WATCH_NATIVE, t, mono, events, seg_big)
      elif w == "onroadEventsSP":
        sp = event_names.sp_events(msg.onroadEventsSP.events)
        cur_sp = {name for _, name in sp}
        cur_sp_raw = sorted({r for r, _ in sp})
        if open_edge is not None:               # the edge step's own onroadEventsSP (published after the edge)
          open_edge["new"] = sorted(set(open_edge["new"]) | (cur_sp - step_sp0))
          open_edge["active"] = sorted(cur_ev | cur_sp)
          open_edge["active_sp_raw"] = cur_sp_raw
        sp_raw = tuple(cur_sp_raw)
        if sp_raw != prev_sp_raw and (prev_sp_raw is not None or sp_raw):
          events.append({"event": "sp_events", "t": round(t, 3), "mono": mono, "raw": list(sp_raw),
                         "names": [event_names.sp_name(r) for r in sp_raw]})
        prev_sp_raw = sp_raw
        watch_sp = watch(cur_sp, watch_sp, WATCH_SP, t, mono, events, seg_big)
      elif w == "selfdriveStateSP":
        mads = msg.selfdriveStateSP.mads
        mact = bool(mads.active)
        mads_active, mads_enabled, mads_state = mact, bool(mads.enabled), _enum_str(mads.state)
        if prev_mads is not None and mact != prev_mads:
          open_edge = {"event": "mads_engage" if mact else "mads_disengage", "t": round(t, 3), "mono": mono,
                       "new": sorted(cur_ev - step_ev0), "active": sorted(cur_ev | cur_sp),
                       "active_sp_raw": cur_sp_raw,
                       "vego": round(last_vego, 2), "brake": last_brake, "steer_nm": round(last_storque, 3)}
          events.append(open_edge)
        prev_mads = mact

      # --- the driving model: big / small, its timing and drops (modelV2 @ 20 Hz, rlog only) ---
      elif w == "modelV2":
        mv = msg.modelV2
        big = bool(mv.big)
        ms = float(mv.modelExecutionTime) * 1e3
        n_model += 1
        n_big += int(big)
        (ms_big if big else ms_small).append(ms)
        drop.append(float(mv.frameDropPerc))
        if prev_big is not None and big != prev_big:
          ctl = control_fields()
          events.append({"event": "big_model_on" if big else "big_model_off", "t": round(t, 3), "mono": mono,
                         **ctl, "exec_ms": round(ms, 1), "drop_perc": round(float(mv.frameDropPerc), 2)})
          big_tot["edges"] += 1
          if not big:                           # a hand-back: in control, it soft-disables openpilot or MADS
            big_tot["off"] += 1
            big_tot["off_in_control"] += int(ctl["in_control"])
            big_tot["off_engaged"] += int(ctl["engaged"])
        prev_big = big
      elif w == "driverStateV2":
        dm_mono.append(mono)
      elif w == "logMessage" and "jetlink" in msg.logMessage:
        big_tot["jetlink_log_lines"] += 1   # jetlink_events.py decodes them; counted here for the report's probe

      # --- cooperative-steering FF telemetry (carStateSP.coopSteering @ 100 Hz) ---
      if w == "carStateSP":
        c = msg.carStateSP.coopSteering
        coop = bool(c.coopActive)
        ti = float(c.tauInertia)
        al = float(c.alphaFilt)
        ju = round(float(c.inertiaJUsed), 4)
        tau_raw = float(c.tauIntent) + ti          # carstate logs tauIntent = tau_raw - tauInertia
        n += 1

        if prev_coop is not None and coop != prev_coop:
          ev = {"event": "coop_on" if coop else "coop_off", "t": round(t, 3), "mono": mono}
          if coop:
            ev["vego"] = round(last_vego, 2)
          events.append(ev)
        prev_coop = coop

        if coop:
          ncoop += 1
          nshadow += int(bool(c.shadowActive))
          ncomp += int(bool(c.inertiaCompActive))
          j_used.add(ju)
          if vtb_sample_qualifies(c, SimpleNamespace(steeringPressed=last_spress, steeringTorque=last_storque)):
            nqual += 1
          if abs(tau_raw) > DEADZONE_NM:             # driver nudge: FF is allowed to act
            nnudge += 1
            tauI_nudge.append(abs(ti))
            alpha_nudge.append(abs(al))
            prev_guard = False                       # leaving the deadzone resets the guard-violation edge
          else:                                      # inside deadzone: FF MUST be ~0 (guard)
            g_checked += 1
            violation = abs(ti) > GUARD_EPS
            if violation:
              g_viol += 1
              if not prev_guard:
                events.append({"event": "deadzone_guard_violation", "t": round(t, 3), "mono": mono,
                               "tau_inertia": round(ti, 4), "tau_raw": round(tau_raw, 4)})
            prev_guard = violation
          # FF engaged/idle, Schmitt-triggered to avoid chatter around the 0.01 Nm floor
          if not ff_on and abs(ti) > FF_ON_NM:
            ff_on = True
            events.append({"event": "ff_engaged", "t": round(t, 3), "mono": mono,
                           "tau_inertia": round(ti, 4), "alpha": round(al, 3), "j_used": ju})
          elif ff_on and abs(ti) < FF_OFF_NM:
            ff_on = False
            events.append({"event": "ff_idle", "t": round(t, 3), "mono": mono})
        else:
          prev_guard = False
          if ff_on:
            ff_on = False
            events.append({"event": "ff_idle", "t": round(t, 3), "mono": mono})

    # --- per-segment summary (last line of the file) ---
    # seg_mono0 / route_t0 are None only for a segment with zero decodable messages (the first such
    # segment of a route leaves route_t0 None too) -> a None-safe t avoids a TypeError on a corrupt rlog.
    seg_t = round((seg_mono0 - route_t0) / 1e9, 3) if (seg_mono0 is not None and route_t0 is not None) else 0.0
    summary = {"event": "segment_summary", "seg": os.path.basename(sd), "seg_idx": seg_idx,
               "t": seg_t, "mono": seg_mono0,
               "n_carstatesp": n, "dur_s": round(n / 100.0, 1),
               "n_coop": ncoop, "n_shadow": nshadow, "n_comp": ncomp, "n_nudge": nnudge,
               "qualifying": nqual,
               "tauI_nudge_nm": _pcts(tauI_nudge), "alpha_nudge": _pcts(alpha_nudge),
               "guard_violations": g_viol, "guard_checked": g_checked,
               "j_used": sorted(j_used),
               "mads": {**seg_mads, "lkas_taps": seg_lkas, "lkas_sources": dict(sorted(seg_lkas_sources.items()))},
               "model": _model_summary(n_model, n_big, ms_big, ms_small, drop),
               "dm": _dm_summary(dm_mono),
               "big_model": {ev: seg_big.get(ev, 0) for ev in (*WATCH_NATIVE.values(), *WATCH_SP.values())}}
    events.append(summary)
    outputs.append((sd, rlog, events, _MADS <= seen))
    big_tot["model_frames"] += n_model
    big_tot["frames"] += n_big
    big_tot["loading"] += seg_big.get("big_model_loading", 0)
    big_tot["failed"] += seg_big.get("big_model_failed", 0)
    big_tot["link_lost"] += seg_big.get("big_model_link_lost", 0)

    tot_events += len(events)
    tot_storms += seg_mads["storms"]
    tot_guard += g_viol

  # Written only now: a MADS edge in a segment's last step keeps collecting that step's onroadEventsSP, which can be
  # logged at the start of the next segment. (A crash mid-route leaves the route stale, so it re-transcribes whole.)
  for sd, rlog, events, mads_alive in outputs:
    _write_sidecar(sd, rlog, events, {"route": route, "seg": os.path.basename(sd), "device": dev_name,
                                      "provenance": prov, "mads_monitor": mads_alive, "big_model": big_tot})

  return {"route": route, "skipped": False, "n_segs": len(paths),
          "events": tot_events, "storms": tot_storms, "guard": tot_guard,
          "mads_monitor": _MADS <= seen, "provenance": prov, "warning": prov_warn, "big_model": big_tot}


def route_meta(route: str, device: str | None = None) -> dict:
  """The route-level part of an already-written sidecar (its first segment's events.meta.json): schema, device,
  provenance, mads_monitor and big_model. {} when the route has no sidecar yet."""
  paths = resolve_replay(route, device)
  if not paths:
    return {}
  try:
    with open(_meta_path(_seg_dir(paths[0]))) as f:
      meta = json.load(f)
  except (OSError, ValueError):
    return {}
  return {k: meta.get(k) for k in ("schema", "route", "device", "provenance", "mads_monitor", "big_model")}


BIG_MODEL_EVENTS = ("big_model_",)   # the record prefixes route_big_model_events lists (edges, onsets, ends)


def route_big_model_events(route: str, device: str | None = None, limit: int = 200) -> tuple[list[dict], int]:
  """The route's big-model records from its written sidecars, in order: (the first `limit`, how many more)."""
  out: list[dict] = []
  more = 0
  for rlog in resolve_replay(route, device) or []:
    try:
      with open(_events_path(_seg_dir(rlog))) as f:
        for line in f:
          if '"big_model_' not in line:
            continue
          ev = json.loads(line)
          if not str(ev.get("event", "")).startswith(BIG_MODEL_EVENTS):
            continue
          if len(out) < limit:
            out.append(ev)
          else:
            more += 1
    except (OSError, ValueError):
      continue
  return out, more


def local_routes(device: str | None = None) -> list[str]:
  return logio.list_local_routes(device=device)


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description="Transcribe per-segment VTB events to events.jsonl sidecars (offline).")
  ap.add_argument("--routes", nargs="*", default=None, help="route names / seg dirs / rlog paths to transcribe")
  ap.add_argument("--all", action="store_true", help="transcribe every local drive (backfill)")
  ap.add_argument("--force", action="store_true", help="re-transcribe even if the sidecar is up-to-date")
  ap.add_argument("--device", default=None, help="device profile whose log root to use (default: every profile root)")
  ap.add_argument("--json", action="store_true",
                  help="after each route, also print one JSON line: its sidecar's route-level meta (incl. big_model, " +
                       "whose counts are exact) and its big_model_* records (the first 200; big_model_events_more = the rest)")
  args = ap.parse_args(argv)

  # SAFETY: this decodes every segment (CPU-heavy). Never let it run on a MOVING comma -> commIssue.
  if logio.on_comma_and_not_offroad():
    raise SystemExit("transcribe_events: refusing to run on a comma that is not confirmed offroad (IsOffroad != 1) -- it may " +
                     "be MOVING. Run it offline on the Mac.")
  try:
    os.nice(10)                                    # defense in depth: never preempt anything important
  except OSError:
    pass

  if args.all:
    routes = local_routes(args.device)
  elif args.routes:
    routes = args.routes
  else:
    raise SystemExit("transcribe_events: pass --routes <route...> or --all")
  if not routes:
    raise SystemExit("transcribe_events: no routes found")

  n_done = n_skip = n_err = 0
  for route in routes:
    try:
      r = transcribe_route(route, force=args.force, device=args.device)
    except logio.NotOffroadError as e:              # the comma left offroad: stop the whole run, not just this route
      print(f"{route}: STOPPED -- {e}", flush=True)
      print(f"\nstopped: {n_done} transcribed, {n_skip} up-to-date, {n_err} skipped; this route and the rest NOT transcribed",
            flush=True)
      return EXIT_NOT_OFFROAD
    except (SystemExit, Exception) as e:           # one bad/corrupt route must not abort an --all run
      print(f"{route}: SKIP -- {e}", flush=True)
      n_err += 1
      continue
    if r.get("skipped"):
      print(f"{route}: up-to-date ({r['n_segs']} segs) -- skipped (use --force to redo)", flush=True)
      n_skip += 1
    else:
      line = (f"{route}: {r['n_segs']} seg(s), {r['events']} events, {r['storms']} storms, " +
              f"{r['guard']} guard-violations")
      if not r["mads_monitor"]:
        line += f"  [MADS NO DATA: {logio.describe_provenance(r['provenance'])}]"
      bm = r["big_model"]
      if bm["frames"] or bm["edges"] or bm["link_lost"] or bm["jetlink_log_lines"]:
        line += (f"  [big model: {bm['frames']}/{bm['model_frames']} frames, {bm['edges']} edges, " +
                 f"{bm['off']} hand-backs ({bm['off_in_control']} in control), " +
                 f"{bm['link_lost']} link-lost, {bm['jetlink_log_lines']} jetlink log lines]")
      print(line, flush=True)
      if r.get("warning"):
        print(f"  WARNING: {r['warning']}", flush=True)
      n_done += 1
    if args.json:
      evs, more = route_big_model_events(route, args.device)
      print(json.dumps({"route": route, **route_meta(route, args.device), "big_model_events": evs,
                        "big_model_events_more": more}, separators=(",", ":")), flush=True)
  print(f"\ndone: {n_done} transcribed, {n_skip} up-to-date, {n_err} skipped", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
