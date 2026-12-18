#!/usr/bin/env python3
"""Onroad device-health readout (thermals + software performance) from pulled comma rlogs.

Greenfield, self-contained, offline. Decodes each segment ONCE with a single which()-dispatch
LogReader pass, caches the extracted per-segment signals next to the log (device_health.npz +
device_health.meta.json), and aggregates per-route-first, then across routes. Reads rlog when
present, else qlog (24x smaller, pulled over LTE for a device-health-only refresh); every service
it needs is in both EXCEPT modelV2 (rlog-only), so model-loop timing reads '-' on qlog routes.

Design constraints (validated against source + real rlogs):
 - Data is ONROAD-ONLY: loggerd runs only while `deviceState.started` is True, so there is no
   offroad/idle population. The thermal verdict is ambient-INDEPENDENT: the device's own
   thermalStatus bands + fan-100% saturation + absolute maxTempC vs that device's ok->overheated
   edge. The edge is per hardware (initData.deviceType -> vtb_constants.DEVICE_HW): 96C on the 3X,
   100C on the comma 4. The 3X has no ambient sensor (intakeTempC reads 0.0); the comma 4 does, so
   its intake p95 is reported. Routes are grouped per device type; worst-case stats are never
   pooled across device types.
 - Route dates come from the first GPS fix (gpsLocationExternal / gpsLocation unixTimestampMillis),
   else initData.wallTimeNanos (the device clock -- possibly unset), else the rlog mtime; the source
   is shown, because a device that booted without time sync logs a wrong clock.
 - comm/thermal/space/model events come from `onroadEvents`, plus the one SP event a big driving model adds
   (bigModelLinkLost, read from onroadEventsSP by its logged number: event_names). Each list is the full active
   set, so we count rising edges + seconds-active, not raw per-frame occurrences.
 - Software performance (schema 3): per-core CPU (cpuUsagePercent[i]; core 7 is where modeld runs), the driver-
   monitoring model's cadence (driverStateV2 rate + longest gap, rlog only: the qlog keeps 1 in 10), the big model's
   share of modelV2 frames and modelExecutionTime split big/small (with a host-linked big model it includes the
   link's round trip).
 - maxTempC is 5s-filtered (lags load, ramps from 0 at drive start); use percentiles, not min.
 - Self-contained: reuses only the device-profile log roots, the LogReader read pattern, event_names and logio's offroad
   guard (on a comma it refuses unless IsOffroad == 1); the shared signals.npz cache and logio resolvers are never touched.

Usage:
  device_health.py <route|seg|rlog ...>     # specific routes
  device_health.py --all                    # every locally-preserved route (every device-profile root)
  device_health.py --all --device <name>    # one device profile's root
  device_health.py --all --note out.md      # also write the dated markdown note
"""
import argparse
import glob
import json
import os
import sys
from datetime import UTC, datetime
from multiprocessing import Pool, cpu_count

# --- bootstrap: make 'openpilot' resolve to this repo root regardless of dir name (mirror logio) ---
_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
try:
  import openpilot  # noqa: F401
except ModuleNotFoundError:
  import types
  _pkg = types.ModuleType("openpilot")
  _pkg.__path__ = [_REPO]
  sys.modules["openpilot"] = _pkg

import numpy as np

from openpilot.tools.sunnypilot.vtb import device_profile, event_names, logio
from openpilot.tools.sunnypilot.vtb.vtb_constants import DEFAULT_DEVICE_TYPE, ONROAD_START_WINDOW_S, device_hw

# Log file preference per segment: rlog (full, carries modelV2) first, else qlog (24x smaller, no
# modelV2 — pulled over LTE for a device-health-only refresh; model-loop timing then reads as '-').
_LOG_NAMES = ("rlog.zst", "rlog.bz2", "rlog", "qlog.zst", "qlog.bz2", "qlog")

# Cache schema + the exact extracted metric set. Bump SCHEMA (or the signature changes) to invalidate.
CACHE_SCHEMA = 3   # 2 = + per-segment ident (deviceType, wall clock, first GPS fix) and intakeTempC;
                   # 3 = + per-core CPU, driverStateV2 cadence, modelV2 big + frameDropPerc, big-model events
_NPZ = "device_health.npz"
_META = "device_health.meta.json"

# thermalStatus enum (log.capnp): ok@0 warmDEPRECATED@1 overheated@2 critical@3
THERMAL_NAMES = {0: "ok", 1: "warm", 2: "overheated", 3: "critical"}
OVERHEATED_RAW = 2
MODEL_BUDGET_MS = 50.0        # modelV2 @ 20Hz -> 50ms period; steady-state p95 should sit well under
FAN_SATURATED = 100          # fanSpeedPercentDesired at 100% = cooling maxed
CRASH_STREAK = 3             # consecutive managerState samples (2Hz) 'shouldBeRunning and not running' = ~1.5s

# onroadEvents we care about for device health (EventName strings, read by number: event_names)
HEALTH_EVENTS = ("overheat", "commIssue", "commIssueAvgFreq", "outOfSpace", "lowMemory",
                 "processNotRunning", "highCpuUsage", "tooDistracted", "modeldLagging", "bigModelLoading", "bigModelFailed")
# ...and from onroadEventsSP: the big model's host link dropping (the fork's own ordinal, read by number)
HEALTH_EVENTS_SP = (event_names.LINK_LOST,)
N_CORES = 8                  # cpuUsagePercent entries kept per sample (the SDM845 has 8; fewer pad with NaN)
MODEL_CORE = 7               # modeld's realtime core
DM_HZ = 20.0                 # driverStateV2's rate (cereal services)
DM_HZ_MIN = 18.0             # a route below this rate is an anomaly
DM_GAP_MAX_MS = 250.0        # ...as is any gap longer than this (5 frames), outside segment 0's start window
DM_START_WINDOW_S = ONROAD_START_WINDOW_S   # segment 0's first seconds: driver monitoring's onroad start-up, apart
DM_START_GAP_MAX_MS = 1000.0  # its one gap is 408-441 ms on every drive: a start gap longer than this is a real outage

# the deviceState series columns we extract + persist (name -> npz dtype)
_DS_COLS = {
  "t": np.float64, "started": np.bool_, "maxTempC": np.float32,
  "cpuTempMax": np.float32, "gpuTempMax": np.float32, "memoryTempC": np.float32, "dspTempC": np.float32,
  "cpuUsageMean": np.float32, "cpuUsageMax": np.float32, "gpuUsage": np.float32, "memUsage": np.float32,
  "freeSpace": np.float32, "fanSpeed": np.float32, "thermalRaw": np.int8,
  "powerDrawW": np.float32, "somPowerDrawW": np.float32, "intakeTempC": np.float32,
}
GPS_SERVICES = ("gpsLocationExternal", "gpsLocation")
_GPS_SANE_MS = 1_577_836_800_000   # 2020-01-01: an earlier GPS timestamp is a not-yet-valid fix
# metric-set signature -> any change to what/how we extract invalidates stale caches
_METRIC_SIG = ("ds:" + ",".join(_DS_COLS) + f"|cores:{N_CORES}|model:execMs,big,drop|dm:t|ev:" + ",".join(HEALTH_EVENTS) +
               "|evsp:" + ",".join(HEALTH_EVENTS_SP) + f"|crash>={CRASH_STREAK}" + "|ident:deviceType,wallTimeNanos,gps,qlog")


def _fmax(seq):
  """max of a capnp List, nan on empty (early-boot/partial frames carry empty temp lists)."""
  return max(seq) if len(seq) else float("nan")


def _fmean(seq):
  return float(np.mean(seq)) if len(seq) else float("nan")


def _cores(seq):
  """cpuUsagePercent as N_CORES floats, NaN-padded (an early-boot frame carries none)."""
  out = [float(seq[i]) for i in range(min(len(seq), N_CORES))]   # a capnp list does not slice
  return out + [float("nan")] * (N_CORES - len(out))


class _EdgeCounter:
  """Rising edges + seconds-active of named events across full active lists (within a segment)."""
  def __init__(self, names):
    self.names = names
    self.prev = dict.fromkeys(names, False)
    self.edges = dict.fromkeys(names, 0)
    self.secs = dict.fromkeys(names, 0.0)
    self.last_t = dict.fromkeys(names, None)

  def update(self, t, active):
    for n in self.names:
      on = n in active
      if on and not self.prev[n]:
        self.edges[n] += 1                                 # rising edge = one incident
      if self.prev[n] and self.last_t[n] is not None:
        # seconds-active: the interval since the last list, if the event was on at its start. selfdrived publishes a
        # list on every change (and once a second), so that is exact; counting it when the event is on at its END
        # instead would charge up to a second before each onset and drop the second before each end
        self.secs[n] += max(0.0, t - self.last_t[n])
      self.prev[n] = on
      self.last_t[n] = t

  def summary(self):
    return {n: {"edges": self.edges[n], "secs": round(self.secs[n], 2)} for n in self.names if self.edges[n] or self.secs[n]}


# --------------------------------------------------------------------------- per-segment decode
def _decode_segment(rlog):
  """ONE which()-dispatch LogReader pass over a segment -> (arrays, events, manager, ident) where ident =
  {"device_type", "wall_time_ns", "gps_ms"} (each None when the segment did not log it)."""
  from openpilot.tools.lib.logreader import LogReader

  cols = {k: [] for k in _DS_COLS}  # each value is an independent per-message accumulator list
  cores = []
  model_t, model_ms, model_big, model_drop = [], [], [], []
  dm_t = []
  ev = _EdgeCounter(HEALTH_EVENTS)
  ev_sp = _EdgeCounter(HEALTH_EVENTS_SP)
  mgr_streak = {}      # proc name -> current consecutive-bad streak
  mgr_maxstreak = {}   # proc name -> max streak seen
  mgr_exit_pos = set()  # procs that exited with exitCode > 0 (crash)
  mgr_exit_neg = set()  # procs that exited with exitCode < 0 (signal / clean shutdown)
  ident = {"device_type": None, "wall_time_ns": None, "gps_ms": None,
           "qlog": os.path.basename(rlog).startswith("qlog")}   # the qlog keeps 1 in 10 driverStateV2: no DM cadence

  for msg in LogReader([rlog], sort_by_time=True):
    w = msg.which()
    if w == "initData" and ident["device_type"] is None:
      ident["device_type"] = str(msg.initData.deviceType)
      ident["wall_time_ns"] = int(msg.initData.wallTimeNanos) or None
    elif w in GPS_SERVICES and ident["gps_ms"] is None:
      g = getattr(msg, w)
      if g.hasFix and int(g.unixTimestampMillis) > _GPS_SANE_MS:
        ident["gps_ms"] = int(g.unixTimestampMillis)
    if w == "deviceState":
      ds = msg.deviceState
      t = msg.logMonoTime * 1e-9
      cols["t"].append(t)
      cols["started"].append(bool(ds.started))
      cols["maxTempC"].append(float(ds.maxTempC))
      cols["cpuTempMax"].append(_fmax(ds.cpuTempC))
      cols["gpuTempMax"].append(_fmax(ds.gpuTempC))
      cols["memoryTempC"].append(float(ds.memoryTempC))
      cols["dspTempC"].append(float(ds.dspTempC))
      cols["cpuUsageMean"].append(_fmean(ds.cpuUsagePercent))
      cols["cpuUsageMax"].append(_fmax(ds.cpuUsagePercent))
      cols["gpuUsage"].append(float(ds.gpuUsagePercent))
      cols["memUsage"].append(float(ds.memoryUsagePercent))
      cols["freeSpace"].append(float(ds.freeSpacePercent))
      cols["fanSpeed"].append(float(ds.fanSpeedPercentDesired))
      cols["thermalRaw"].append(int(ds.thermalStatus.raw))
      cols["powerDrawW"].append(float(ds.powerDrawW))
      cols["somPowerDrawW"].append(float(ds.somPowerDrawW))
      cols["intakeTempC"].append(float(ds.intakeTempC))
      cores.append(_cores(ds.cpuUsagePercent))
    elif w == "modelV2":
      model_t.append(msg.logMonoTime * 1e-9)
      model_ms.append(float(msg.modelV2.modelExecutionTime) * 1e3)
      model_big.append(bool(msg.modelV2.big))
      model_drop.append(float(msg.modelV2.frameDropPerc))
    elif w == "driverStateV2":
      dm_t.append(msg.logMonoTime * 1e-9)
    elif w == "onroadEvents":
      ev.update(msg.logMonoTime * 1e-9, {name for _, name in event_names.native_events(msg.onroadEvents)})
    elif w == "onroadEventsSP":
      ev_sp.update(msg.logMonoTime * 1e-9, {name for _, name in event_names.sp_events(msg.onroadEventsSP.events)})
    elif w == "managerState":
      for p in msg.managerState.processes:
        nm = str(p.name)
        bad = bool(p.shouldBeRunning) and not bool(p.running)
        streak = (mgr_streak.get(nm, 0) + 1) if bad else 0
        mgr_streak[nm] = streak
        mgr_maxstreak[nm] = max(mgr_maxstreak.get(nm, 0), streak)
        if not bool(p.running) and int(p.exitCode) != 0:
          (mgr_exit_pos if int(p.exitCode) > 0 else mgr_exit_neg).add(nm)

  arrays = {k: np.array(v, dtype=_DS_COLS[k]) for k, v in cols.items()}
  arrays["cpu_cores"] = np.array(cores, dtype=np.float32).reshape(-1, N_CORES)
  arrays["model_t"] = np.array(model_t, dtype=np.float64)
  arrays["model_ms"] = np.array(model_ms, dtype=np.float32)
  arrays["model_big"] = np.array(model_big, dtype=np.bool_)
  arrays["model_drop"] = np.array(model_drop, dtype=np.float32)
  arrays["dm_t"] = np.array(dm_t, dtype=np.float64)
  events = {**ev.summary(), **ev_sp.summary()}
  manager = {"crashed": sorted(nm for nm, s in mgr_maxstreak.items() if s >= CRASH_STREAK),
             "exit_pos": sorted(mgr_exit_pos), "exit_neg": sorted(mgr_exit_neg)}
  return arrays, events, manager, ident


# --------------------------------------------------------------------------- per-segment cache
def _seg_idx(rlog):
  return int(os.path.basename(os.path.dirname(rlog)).rsplit("--", 1)[1])


def _route_name(rlog):
  return os.path.basename(os.path.dirname(rlog)).rsplit("--", 1)[0]


def _seg_log(seg_dir):
  """Best available log file in a segment dir (rlog preferred, else qlog), or None."""
  for n in _LOG_NAMES:
    p = os.path.join(seg_dir, n)
    if os.path.exists(p):
      return p
  return None


def _profile_roots(device=None):
  return tuple(device_profile.log_roots(device).values())


def _all_routes(roots=None, device=None):
  """{route: [best-log path per segment, seg-sorted]} across roots (rlog preferred, else qlog).
  roots None = the device-profile roots (`device` narrows to one profile)."""
  roots = roots if roots is not None else _profile_roots(device)
  out = {}
  for root in roots:
    for seg_dir in glob.glob(os.path.join(os.path.expanduser(root), "*--*--*")):
      lp = _seg_log(seg_dir)
      if lp:
        out.setdefault(_route_name(lp), []).append(lp)
  for k in out:
    out[k].sort(key=_seg_idx)
  return dict(sorted(out.items()))


def _resolve(arg, roots=None, device=None):
  """arg -> best-log paths: a log file, a seg/route/root dir, or a bare route name (rlog|qlog)."""
  roots = roots if roots is not None else _profile_roots(device)
  a = os.path.expanduser(arg)
  if os.path.isfile(a):
    return [a]
  seg_dirs = []
  if os.path.isdir(a):
    if _seg_log(a):
      seg_dirs = [a]                                    # a is itself a segment dir
    else:
      seg_dirs = [d for d in glob.glob(os.path.join(a, "**", "*--*--*"), recursive=True) if os.path.isdir(d)]
  else:
    for root in roots:
      seg_dirs += glob.glob(os.path.join(os.path.expanduser(root), f"{arg}--*"))
  logs = [lp for d in seg_dirs if (lp := _seg_log(d))]
  return sorted(set(logs), key=_seg_idx)


def _load_seg_cache(rlog):
  sd = os.path.dirname(rlog)
  npzp, mp = os.path.join(sd, _NPZ), os.path.join(sd, _META)
  if not (os.path.exists(npzp) and os.path.exists(mp)):
    return None
  try:
    with open(mp) as f:
      meta = json.load(f)
    st = os.stat(rlog)
  except (OSError, ValueError):
    return None
  if not (meta.get("schema") == CACHE_SCHEMA and meta.get("sig") == _METRIC_SIG
          and meta.get("rlog_size") == st.st_size and abs(meta.get("rlog_mtime", -1.0) - st.st_mtime) < 1e-6):
    return None
  try:
    with np.load(npzp) as z:
      arrays = {k: z[k] for k in z.files}
  except Exception:
    return None
  return arrays, meta.get("events", {}), meta.get("manager", {}), meta.get("ident", {})


def _write_seg_cache(rlog, arrays, events, manager, ident):
  sd = os.path.dirname(rlog)
  npzp, mp = os.path.join(sd, _NPZ), os.path.join(sd, _META)
  st = os.stat(rlog)
  meta = {"schema": CACHE_SCHEMA, "sig": _METRIC_SIG, "rlog_size": st.st_size,
          "rlog_mtime": st.st_mtime, "events": events, "manager": manager, "ident": ident}
  tmp = npzp + ".tmp"
  with open(tmp, "wb") as f:
    np.savez_compressed(f, **arrays)
  os.replace(tmp, npzp)
  tmp = mp + ".tmp"
  with open(tmp, "w") as f:
    json.dump(meta, f)
  os.replace(tmp, mp)


def _worker(rlog):
  """Module-level (macOS spawn) worker: decode-or-cache ONE segment -> (route, seg_idx, payload)."""
  try:
    cached = _load_seg_cache(rlog)
    if cached is None:
      arrays, events, manager, ident = _decode_segment(rlog)
      try:
        _write_seg_cache(rlog, arrays, events, manager, ident)
      except OSError:
        pass  # a read-only / full log store must not fail the analysis
    else:
      arrays, events, manager, ident = cached
    return (_route_name(rlog), _seg_idx(rlog), rlog, arrays, events, manager, ident, None)
  except Exception as e:  # a corrupt segment is reported, never fatal (mirrors transcribe's guard)
    return (_route_name(rlog), _seg_idx(rlog), rlog, None, None, None, None, f"{type(e).__name__}: {e}")


# --------------------------------------------------------------------------- aggregation
def _pct(a, q):
  a = a[np.isfinite(a)]
  return float(np.percentile(a, q)) if len(a) else float("nan")


def _dm_cadence(ok):
  """(rate Hz, longest gap ms, frames, start gap ms) of driverStateV2 over the rlog segments: gaps are taken within each
  segment, so a segment that was never pulled is not a gap. The gaps starting in segment 0's first DM_START_WINDOW_S
  seconds are left out of the longest gap and reported as the start gap: every drive shows one there (about 400 ms,
  about 3 s in, as driver monitoring comes up onroad), so counting it would flag every route and hide a real mid-drive
  gap; build_report flags a start gap only past DM_START_GAP_MAX_MS (a real outage). The rate counts every frame. NaN
  when no rlog segment logged two frames; the start gap is NaN without segment 0."""
  n = 0
  span = 0.0
  gap = start_gap = float("nan")
  for s in ok:
    t = s["arrays"].get("dm_t")
    if (s.get("ident") or {}).get("qlog") or t is None or len(t) < 2:
      continue
    n += len(t) - 1
    span += float(t[-1] - t[0])
    d = np.diff(t) * 1e3
    if s.get("seg") == 0:
      k = int(np.searchsorted(t, t[0] + DM_START_WINDOW_S))  # d[:k] start in the window, d[k:] after it
      start_gap = float(d[:k].max())
      d = d[k:]
    if len(d):
      gap = float(d.max()) if not np.isfinite(gap) else max(gap, float(d.max()))
  return (n / span if span > 0 else float("nan")), gap, n, start_gap


def _route_date(ok):
  """(date string, source) for a route: first GPS fix > device wall clock (initData) > rlog mtime."""
  gps = [s["ident"].get("gps_ms") for s in ok if s.get("ident") and s["ident"].get("gps_ms")]
  if gps:
    return datetime.fromtimestamp(min(gps) / 1e3, tz=UTC).astimezone().strftime("%Y-%m-%d %H:%M"), "gps"
  wall = [s["ident"].get("wall_time_ns") for s in ok if s.get("ident") and s["ident"].get("wall_time_ns")]
  if wall:
    return datetime.fromtimestamp(min(wall) / 1e9, tz=UTC).astimezone().strftime("%Y-%m-%d %H:%M"), "clock"
  try:
    mt = min(os.path.getmtime(s["rlog"]) for s in ok)
    return datetime.fromtimestamp(mt, tz=UTC).astimezone().strftime("%Y-%m-%d %H:%M"), "mtime"
  except OSError:
    return "?", "none"


def _route_device_type(ok):
  """Most common logged initData.deviceType across the route's segments (DEFAULT_DEVICE_TYPE if none)."""
  types = [s["ident"]["device_type"] for s in ok if s.get("ident") and s["ident"].get("device_type")]
  return max(set(types), key=types.count) if types else DEFAULT_DEVICE_TYPE


def _route_summary(name, segs):
  """Aggregate per-segment payloads (seg-ordered) into one route's health summary."""
  segs = sorted(segs, key=lambda s: s["seg"])
  errors = [s for s in segs if s["err"]]
  ok = [s for s in segs if not s["err"]]
  if not ok:
    return {"route": name, "n_seg": len(segs), "errors": [s["err"] for s in errors], "empty": True}

  def cat(key):
    arrs = [s["arrays"][key] for s in ok if key in s["arrays"] and len(s["arrays"][key])]
    return np.concatenate(arrs) if arrs else np.array([], dtype=np.float32)

  t = cat("t")
  started = cat("started").astype(bool)
  maxT = cat("maxTempC")
  therm = cat("thermalRaw").astype(int)
  fan = cat("fanSpeed")
  cpu_mean, cpu_max = cat("cpuUsageMean"), cat("cpuUsageMax")
  mem, gpu = cat("memUsage"), cat("gpuUsage")
  model_ms = cat("model_ms")
  power = cat("powerDrawW")
  intake = cat("intakeTempC")
  big = cat("model_big").astype(bool)
  drop = cat("model_drop")
  core_arrs = [s["arrays"]["cpu_cores"] for s in ok if len(s["arrays"].get("cpu_cores", ()))]
  cores = np.concatenate(core_arrs) if core_arrs else np.full((0, N_CORES), np.nan, dtype=np.float32)
  dm_hz, dm_gap, dm_n, dm_start_gap = _dm_cadence(ok)

  # sample period for time-in-state (deviceState ~2Hz); robust to gaps via median dt
  dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.5
  secs_overheated = float(np.sum(therm >= OVERHEATED_RAW) * dt)
  therm_transitions = int(np.sum((therm[1:] >= OVERHEATED_RAW) & (therm[:-1] < OVERHEATED_RAW))) if len(therm) > 1 else 0
  secs_fan_sat = float(np.sum(fan >= FAN_SATURATED) * dt)

  # merge event + manager summaries across segments
  events = {}
  for s in ok:
    for n, d in (s["events"] or {}).items():
      e = events.setdefault(n, {"edges": 0, "secs": 0.0})
      e["edges"] += d.get("edges", 0)
      e["secs"] = round(e["secs"] + d.get("secs", 0.0), 2)
  crashed, exit_pos = set(), set()
  for s in ok:
    m = s["manager"] or {}
    crashed.update(m.get("crashed", []))
    exit_pos.update(m.get("exit_pos", []))

  date, date_src = _route_date(ok)
  device_type = _route_device_type(ok)
  hw = device_hw(device_type)

  return {
    "route": name, "date": date, "date_src": date_src, "n_seg": len(segs), "n_samp": int(len(maxT)),
    "device_type": device_type, "device": device_profile.device_for_path(ok[0]["rlog"]),
    "onroad_frac": float(np.mean(started)) if len(started) else float("nan"),
    "dur_min": round(float(t[-1] - t[0]) / 60.0, 1) if len(t) > 1 else 0.0,
    "maxT_p50": _pct(maxT, 50), "maxT_p95": _pct(maxT, 95), "maxT_max": _pct(maxT, 100),
    "secs_overheated": round(secs_overheated, 1), "therm_transitions": therm_transitions,
    "secs_fan_sat": round(secs_fan_sat, 1), "fan_p95": _pct(fan, 95),
    "cpu_mean_p50": _pct(cpu_mean, 50), "cpu_mean_p95": _pct(cpu_mean, 95), "cpu_max_p95": _pct(cpu_max, 95),
    "mem_p95": _pct(mem, 95), "mem_max": _pct(mem, 100), "gpu_p95": _pct(gpu, 95),
    "model_p95_ms": _pct(model_ms, 95), "model_peak_ms": _pct(model_ms, 100),
    "n_model": int(len(model_ms)), "big_share": float(np.mean(big)) if len(big) else float("nan"),
    "model_big_p50_ms": _pct(model_ms[big], 50), "model_big_p99_ms": _pct(model_ms[big], 99),
    "model_small_p50_ms": _pct(model_ms[~big], 50), "model_small_p99_ms": _pct(model_ms[~big], 99),
    "model_drop_p95": _pct(drop, 95), "model_drop_max": _pct(drop, 100),
    "cpu7_p50": _pct(cores[:, MODEL_CORE], 50), "cpu7_p95": _pct(cores[:, MODEL_CORE], 95),
    "cpu_core_p95": [_pct(cores[:, i], 95) for i in range(N_CORES)],
    "dm_hz": dm_hz, "dm_max_gap_ms": dm_gap, "dm_n": dm_n, "dm_start_gap_ms": dm_start_gap,
    "power_p95_w": _pct(power, 95),
    "intake_p95": _pct(intake, 95) if hw["has_ambient"] else float("nan"),
    "events": events, "crashed": sorted(crashed), "exit_pos": sorted(exit_pos),
    "errors": [s["err"] for s in errors],
  }


def analyze(routes, nproc=None):
  """Decode all segments (parallel), return sorted per-route summaries + a global cold reference."""
  paths = []
  for segs in routes.values():
    paths.extend(segs)
  nproc = nproc or max(1, min(cpu_count() - 1, 8))
  if nproc > 1 and len(paths) > 1:
    with Pool(nproc) as pool:
      raw = pool.map(_worker, paths)
  else:
    raw = [_worker(p) for p in paths]

  by_route = {}
  for name, seg, rlog, arrays, events, manager, ident, err in raw:
    by_route.setdefault(name, []).append(
      {"seg": seg, "rlog": rlog, "arrays": arrays, "events": events, "manager": manager, "ident": ident, "err": err})
  summaries = [_route_summary(n, s) for n, s in sorted(by_route.items())]

  # global onroad cold reference (illustrative fixed baseline, ambient-independent verdict elsewhere)
  cold = float("nan")
  mins = [s["maxT_p50"] for s in summaries if not s.get("empty") and np.isfinite(s.get("maxT_p50", np.nan))]
  if mins:
    cold = min(mins)
  return summaries, cold


# --------------------------------------------------------------------------- reporting
def _fmt(v, u="", nd=1):
  return f"{v:.{nd}f}{u}" if isinstance(v, (int, float)) and np.isfinite(v) else "-"


def _date_cell(s):
  """The route date, marked when it is not from GPS (the device clock may have been unset)."""
  src = s.get("date_src", "")
  return s.get("date", "?") + ("" if src in ("gps", "") else f" ({src}?)")


def _worst(rows, key):
  return max((r[key] for r in rows if np.isfinite(r[key])), default=float("nan"))


def _least(rows, key):
  return min((r[key] for r in rows if np.isfinite(r.get(key, float("nan")))), default=float("nan"))


def _perf_cell(s):
  """One route's software performance: DM cadence, modeld's core, the big model's share and the model timing."""
  big = s.get("big_share", float("nan"))
  parts = [f"DM {_fmt(s.get('dm_hz', float('nan')), ' Hz')} max gap {_fmt(s.get('dm_max_gap_ms', float('nan')), ' ms', 0)} " +
           f"start gap {_fmt(s.get('dm_start_gap_ms', float('nan')), ' ms', 0)}",
           f"core {MODEL_CORE} p50/p95 {_fmt(s.get('cpu7_p50', float('nan')), '%', 0)}/{_fmt(s.get('cpu7_p95', float('nan')), '%', 0)}",
           f"big {_fmt(big * 100 if np.isfinite(big) else big, '%', 0)}",
           f"model small p50/p99 {_fmt(s.get('model_small_p50_ms', float('nan')))}/{_fmt(s.get('model_small_p99_ms', float('nan')), ' ms')}"]
  if np.isfinite(big) and big > 0:
    parts.append(f"big p50/p99 {_fmt(s['model_big_p50_ms'])}/{_fmt(s['model_big_p99_ms'], ' ms')}")
  parts.append(f"drop p95/max {_fmt(s.get('model_drop_p95', float('nan')), '%')}/{_fmt(s.get('model_drop_max', float('nan')), '%')}")
  return " | ".join(parts)


def _device_block(device_type, rows):
  """Worst-case stats for ONE device type, judged against that hardware's thermal bands."""
  hw = device_hw(device_type)
  dates = sorted(r["date"] for r in rows if r.get("date") and r["date"] != "?")
  p50s = [r["maxT_p50"] for r in rows if np.isfinite(r["maxT_p50"])]
  return {
    "device_type": device_type, "label": hw["label"], "ok_max_c": hw["ok_max_c"], "has_ambient": hw["has_ambient"],
    "n_live": len(rows), "date_range": (dates[0], dates[-1]) if dates else ("?", "?"),
    "cold_ref": min(p50s) if p50s else float("nan"),
    "worst_p95": _worst(rows, "maxT_p95"), "worst_peak": _worst(rows, "maxT_max"),
    "worst_model_p95": _worst(rows, "model_p95_ms"), "worst_mem_max": _worst(rows, "mem_max"),
    "worst_cpu7_p95": _worst(rows, "cpu7_p95"), "worst_dm_gap_ms": _worst(rows, "dm_max_gap_ms"),
    "least_dm_hz": _least(rows, "dm_hz"), "any_big": any(np.isfinite(r["big_share"]) and r["big_share"] > 0 for r in rows),
    "worst_intake_p95": _worst(rows, "intake_p95") if hw["has_ambient"] else float("nan"),
    "hot_route": max(rows, key=lambda r: r["maxT_max"] if np.isfinite(r["maxT_max"]) else -1e9, default=None),
    "any_overheat": any(r["secs_overheated"] > 0 for r in rows),
    "any_crash": any(r["crashed"] or r["exit_pos"] for r in rows),
  }


def build_report(summaries, cold):
  live = [s for s in summaries if not s.get("empty")]
  anomalies = []
  for s in live:
    d = _date_cell(s)
    if s["secs_overheated"] > 0:
      anomalies.append(f"{s['route']} ({d}): OVERHEATED {s['secs_overheated']}s, " +
                       f"{s['therm_transitions']} transition(s), peak {_fmt(s['maxT_max'],'C')}")
    if s["secs_fan_sat"] > 0:
      anomalies.append(f"{s['route']} ({d}): fan at 100% for {s['secs_fan_sat']}s")
    if s["crashed"] or s["exit_pos"]:
      procs = ", ".join(sorted(set(s["crashed"]) | set(s["exit_pos"])))
      anomalies.append(f"{s['route']} ({d}): process death — {procs}")
    if s["model_p95_ms"] > MODEL_BUDGET_MS:
      anomalies.append(f"{s['route']} ({d}): model loop p95 {_fmt(s['model_p95_ms'],'ms')} > {MODEL_BUDGET_MS:.0f}ms budget")
    for n, e in s["events"].items():
      if n in ("commIssue", "outOfSpace", "lowMemory", "processNotRunning", "modeldLagging", "bigModelFailed",
               event_names.LINK_LOST) and (e["edges"] or e["secs"]):
        tag = " [not device-attributable]" if n == "commIssue" else ""
        anomalies.append(f"{s['route']} ({d}): {n} x{e['edges']} ({_fmt(e['secs'],'s')}){tag}")
    if np.isfinite(s["dm_hz"]) and s["dm_hz"] < DM_HZ_MIN:
      anomalies.append(f"{s['route']} ({d}): driver monitoring at {_fmt(s['dm_hz'], ' Hz')} < {DM_HZ_MIN:.0f} Hz")
    if np.isfinite(s["dm_max_gap_ms"]) and s["dm_max_gap_ms"] > DM_GAP_MAX_MS:
      anomalies.append(f"{s['route']} ({d}): driver monitoring gap {_fmt(s['dm_max_gap_ms'], ' ms', 0)} > {DM_GAP_MAX_MS:.0f} ms")
    start_gap = s.get("dm_start_gap_ms", float("nan"))
    if np.isfinite(start_gap) and start_gap > DM_START_GAP_MAX_MS:
      anomalies.append(f"{s['route']} ({d}): driver monitoring start gap {_fmt(start_gap, ' ms', 0)} > " +
                       f"{DM_START_GAP_MAX_MS:.0f} ms (segment 0's first {DM_START_WINDOW_S:.0f} s)")

  # never pool worst-case thermals across device types: each hardware has its own bands
  groups: dict[str, list] = {}
  for s in live:
    groups.setdefault(s.get("device_type") or DEFAULT_DEVICE_TYPE, []).append(s)
  by_device = {dt: _device_block(dt, rows) for dt, rows in sorted(groups.items())}
  dates = sorted(s["date"] for s in live if s.get("date") and s["date"] != "?")
  return {
    "n_routes": len(summaries), "n_live": len(live),
    "date_range": (dates[0], dates[-1]) if dates else ("?", "?"),
    "cold_ref": cold, "by_device": by_device,
    "any_overheat": any(b["any_overheat"] for b in by_device.values()),
    "any_crash": any(b["any_crash"] for b in by_device.values()),
    "anomalies": anomalies, "summaries": summaries,
  }


def print_terminal(rep):
  dr = rep["date_range"]
  print(f"\n=== Device health: {rep['n_live']}/{rep['n_routes']} routes  ({dr[0]} -> {dr[1]}, onroad-only) ===")
  for b in rep["by_device"].values():
    print(f"[{b['label']} / {b['device_type']}: {b['n_live']} route(s), {b['date_range'][0]} -> {b['date_range'][1]}]")
    print(f"Thermal (device {b['ok_max_c']:.0f}C ok->overheated edge; maxTempC 5s-filtered):")
    print(f"  worst-route maxTempC p95 = {_fmt(b['worst_p95'],'C')}   worst peak = {_fmt(b['worst_peak'],'C')}" +
          f"   (cold ref ~{_fmt(b['cold_ref'],'C')})")
    if b["has_ambient"]:
      print(f"  worst-route intake (ambient) p95 = {_fmt(b['worst_intake_p95'],'C')}")
    h = b.get("hot_route")
    if h:
      print(f"  high-water mark: {h['route']} ({_date_cell(h)}) peak {_fmt(h['maxT_max'],'C')} at cpu p95 " +
            f"{_fmt(h['cpu_mean_p95'],'%')}, {_fmt(h['dur_min'])}min")
    print(f"  any overheated (thermalStatus>=overheated): {'YES' if b['any_overheat'] else 'no'}")
    print(f"Software: worst model-loop p95 = {_fmt(b['worst_model_p95'],'ms')} (budget 50ms)" +
          f"   worst mem peak = {_fmt(b['worst_mem_max'],'%')}   process deaths: {'YES' if b['any_crash'] else 'no'}")
    print(f"  worst core {MODEL_CORE} p95 = {_fmt(b['worst_cpu7_p95'],'%')}   driver monitoring: lowest rate " +
          f"{_fmt(b['least_dm_hz'],' Hz')} (nominal {DM_HZ:.0f}), longest gap {_fmt(b['worst_dm_gap_ms'],' ms',0)}" +
          f"   big model ran: {'YES' if b['any_big'] else 'no'}")
  live = [s for s in rep["summaries"] if not s.get("empty")]
  if live:
    print("Per-route performance:")
    for s in live:
      print(f"  {s['route']}: {_perf_cell(s)}")
  verdict = "THERMALLY HEALTHY, no throttling, no process deaths" if not (rep["any_overheat"] or rep["any_crash"]) \
    else "ATTENTION NEEDED (see anomalies)"
  print(f"Verdict: {verdict}")
  if rep["anomalies"]:
    print(f"\nAnomalies ({len(rep['anomalies'])}):")
    for a in rep["anomalies"]:
      print(f"  - {a}")
  else:
    print("\nAnomalies: none")
  print()


def build_note(rep):
  dr = rep["date_range"]
  today = datetime.now().astimezone().strftime("%Y-%m-%d")
  labels = ", ".join(b["label"] for b in rep["by_device"].values()) or "comma device"
  L = []
  L.append(f"# VTB device-health readout — {today}\n")
  L.append(f"_Onroad thermals + software performance across locally-preserved drives ({labels})._\n")
  L.append("## Verdict\n")
  verdict = "**Thermally healthy** — no throttling, no process deaths." if not (rep["any_overheat"] or rep["any_crash"]) \
    else "**Attention needed** — see anomalies below."
  L.append(verdict + "\n")
  L.append(f"- Coverage: **{rep['n_live']}/{rep['n_routes']} routes**, drive dates **{dr[0]} → {dr[1]}** " +
           "(this is *locally-preserved* history; device log rotation may have dropped drives never pulled).")
  for b in rep["by_device"].values():
    L.append(f"- **{b['label']}** ({b['n_live']} routes): worst-route onroad `maxTempC` p95 = " +
             f"**{_fmt(b['worst_p95'],'C')}**, worst peak = **{_fmt(b['worst_peak'],'C')}** vs its " +
             f"{b['ok_max_c']:.0f} °C ok→overheated edge" +
             (f"; worst intake (ambient) p95 = **{_fmt(b['worst_intake_p95'],'C')}**" if b["has_ambient"] else "") +
             f". Worst model-loop p95 = **{_fmt(b['worst_model_p95'],'ms')}** (20 Hz ⇒ 50 ms budget); " +
             f"worst memory peak = **{_fmt(b['worst_mem_max'],'%')}**.")
    h = b.get("hot_route")
    if h:
      soak = (h["dur_min"] < 5.0 and np.isfinite(h["cpu_mean_p95"]) and h["cpu_mean_p95"] < 60.0)
      why = (" — a hot-soak start (short drive at modest CPU: the device was already warm, " +
             "not a compute-driven peak)") if soak else ""
      L.append(f"  - Thermal high-water mark: **{h['route']}** ({_date_cell(h)}) — peak **{_fmt(h['maxT_max'],'C')}** at " +
               f"{_fmt(h['cpu_mean_p95'],'%')} CPU p95 over a {_fmt(h['dur_min'])}-min drive{why}.")
  L.append("")
  L.append("## Method & caveats\n")
  L.append("- **Onroad-only data.** `loggerd` records only while `deviceState.started`, so there are no " +
           "offroad/idle samples. The thermal verdict is ambient-independent: the device's own `thermalStatus` " +
           "bands + `fanSpeedPercentDesired`=100 % saturation + absolute `maxTempC` percentiles vs that " +
           "hardware's edge (96 °C on the 3X, 100 °C on the comma 4; `initData.deviceType` decides). The 3X has " +
           "no ambient sensor (`intakeTempC`≡0); the comma 4 does, so its intake p95 is reported. `maxTempC` is " +
           "5 s-filtered (ramps from 0 at drive start), so we use percentiles, not min. Worst-case stats are " +
           "never pooled across device types.")
  L.append("- **Dates** come from the first GPS fix when one exists; a date marked `(clock?)` is the device's own " +
           "clock (wrong if it booted without time sync) and `(mtime?)` is the file time.")
  L.append("- **Per-route-first aggregation** (deviceState is 2 Hz; pooling would bias toward long drives). " +
           "Across-route stats are the worst per-route value.")
  L.append("- **Model-loop timing:** the verdict uses `modelExecutionTime` **p95** (steady-state). The per-route " +
           "**peak** column (~0.5 s on every route) is the first-frame warmup on drive start, not a live stall.")
  L.append("- **Performance (schema 3):** per-core CPU from `cpuUsagePercent` (core 7 runs modeld); driver monitoring " +
           "cadence from `driverStateV2` (20 Hz nominal; rate and longest gap within each rlog segment -- a qlog keeps " +
           "1 in 10, so qlog segments are left out). The gaps starting in segment 0's first " +
           f"{DM_START_WINDOW_S:.0f} s (the onroad start-up: one ~400 ms gap on every drive) are left out of the longest " +
           f"gap and shown as the start gap, flagged only above {DM_START_GAP_MAX_MS:.0f} ms, so the longest gap is not " +
           "comparable with notes written before that split; the big model's share of `modelV2` frames, and " +
           "`modelExecutionTime` split big/small (a host-linked big model's time includes the link's round trip).")
  L.append("- **Events** are read from `onroadEvents` (and the big model's link loss from `onroadEventsSP`, by its " +
           "logged number), counted as rising edges + seconds-active " +
           "(counted per-segment, so multi-segment events over-count edges / under-count seconds by a few % " +
           "at segment boundaries). `commIssue` is reported but **not attributed as a device defect** — it " +
           "cannot be separated from operator-induced load (e.g. a live logger on a moving comma) from the logs alone.\n")
  L.append("## Anomalies\n")
  if rep["anomalies"]:
    for a in rep["anomalies"]:
      L.append(f"- {a}")
  else:
    L.append("- None. No overheated windows, no fan saturation, no process deaths, no comm/space events.")
  L.append("\n## Per-route detail\n")
  L.append("| Route | Device | Date | Segs | Dur (min) | maxT p50/p95/peak (°C) | overheat s | fan100 s | " +
           "CPU mean p95 % | mem peak % | model p95/peak (ms) | events / deaths |")
  L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
  for s in rep["summaries"]:
    if s.get("empty"):
      L.append(f"| {s['route']} | - | - | {s['n_seg']} | - | DECODE FAILED | | | | | | {'; '.join(s.get('errors', []))[:60]} |")
      continue
    evs = "; ".join(f"{n}×{d['edges']}" for n, d in s["events"].items()) or "-"
    deaths = ", ".join(sorted(set(s["crashed"]) | set(s["exit_pos"]))) or ""
    notes = " / ".join(x for x in (evs if evs != "-" else "", deaths) if x) or "-"
    L.append(f"| {s['route']} | {device_hw(s.get('device_type'))['label']} | {_date_cell(s)} | {s['n_seg']} | " +
             f"{_fmt(s['dur_min'])} | {_fmt(s['maxT_p50'])}/{_fmt(s['maxT_p95'])}/{_fmt(s['maxT_max'])} | " +
             f"{_fmt(s['secs_overheated'])} | {_fmt(s['secs_fan_sat'])} | {_fmt(s['cpu_mean_p95'])} | " +
             f"{_fmt(s['mem_max'])} | {_fmt(s['model_p95_ms'])}/{_fmt(s['model_peak_ms'])} | {notes} |")
  L.append("\n## Per-route performance\n")
  L.append(f"| Route | DM Hz | DM max gap (ms) | DM start gap (ms) | core {MODEL_CORE} p50/p95 % | big model % | " +
           "model small p50/p99 (ms) | model big p50/p99 (ms) | frame drop p95/max % |")
  L.append("|---|---|---|---|---|---|---|---|---|")
  for s in rep["summaries"]:
    if s.get("empty"):
      continue
    big = s["big_share"] * 100 if np.isfinite(s["big_share"]) else float("nan")
    L.append(f"| {s['route']} | {_fmt(s['dm_hz'])} | {_fmt(s['dm_max_gap_ms'], nd=0)} | " +
             f"{_fmt(s.get('dm_start_gap_ms', float('nan')), nd=0)} | " +
             f"{_fmt(s['cpu7_p50'], nd=0)}/{_fmt(s['cpu7_p95'], nd=0)} | {_fmt(big, nd=0)} | " +
             f"{_fmt(s['model_small_p50_ms'])}/{_fmt(s['model_small_p99_ms'])} | " +
             f"{_fmt(s['model_big_p50_ms'])}/{_fmt(s['model_big_p99_ms'])} | " +
             f"{_fmt(s['model_drop_p95'])}/{_fmt(s['model_drop_max'])} |")
  L.append("")
  return "\n".join(L)


# --------------------------------------------------------------------------- main
def main():
  logio.refuse_unless_offroad("device_health")   # a full rlog decode: never on a moving comma
  ap = argparse.ArgumentParser(description="Onroad device-health readout from pulled comma rlogs.")
  ap.add_argument("routes", nargs="*", help="route names / seg dirs / rlog paths")
  ap.add_argument("--all", action="store_true", help="every locally-preserved route")
  ap.add_argument("--device", default=None, help="device profile whose log root to use (default: every profile root)")
  ap.add_argument("--note", metavar="PATH", help="also write the dated markdown note to PATH")
  ap.add_argument("-j", "--jobs", type=int, default=0, help="parallel workers (0=auto)")
  ap.add_argument("--json", metavar="PATH", help="dump the raw report JSON to PATH")
  args = ap.parse_args()

  if args.all:
    routes = _all_routes(device=args.device)
  elif args.routes:
    routes = {}
    for r in args.routes:
      for p in _resolve(r, device=args.device):
        routes.setdefault(_route_name(p), []).append(p)
    for n in routes:
      routes[n].sort(key=_seg_idx)
  else:
    ap.error("give route(s) or --all")

  if not routes:
    print("no routes resolved", file=sys.stderr)
    return 1
  n_seg = sum(len(v) for v in routes.values())
  print(f"analyzing {len(routes)} route(s) / {n_seg} segment(s) ...", file=sys.stderr)

  summaries, cold = analyze(routes, nproc=(args.jobs or None))
  rep = build_report(summaries, cold)
  print_terminal(rep)

  if args.note:
    with open(os.path.expanduser(args.note), "w") as f:
      f.write(build_note(rep))
    print(f"wrote note -> {args.note}", file=sys.stderr)
  if args.json:
    with open(os.path.expanduser(args.json), "w") as f:
      json.dump(rep, f, indent=2, default=float)
    print(f"wrote json -> {args.json}", file=sys.stderr)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
