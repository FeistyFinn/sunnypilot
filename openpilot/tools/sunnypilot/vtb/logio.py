"""Shared rlog parse + signal-cache layer for the VTB offline tools.

One route/segment resolver, one zero-order-hold aligner, and one multi-service signal
extractor with a per-segment parsed-signal cache (`signals.npz` + `signals.meta.json`
next to each `rlog.zst`, mirroring transcribe_events' `events.jsonl` sidecar). This lets
`fit_steer_inertia` / `analyze_shadow` become thin adapters so an rlog is decoded ONCE
and reused across tools and across runs (pulled rlogs are immutable, so the cache is
durable).

Import-light: only stdlib + numpy at module load. `LogReader` is imported lazily inside
the decode path so `import logio` stays cheap for headless callers (live_watch).

Behavior note: `read_signals` decodes each segment with a fresh `LogReader([seg])` and
concatenates across segments in `paths` order. `LogReader(sort_by_time=True)` only sorts
WITHIN a segment, never across segment boundaries, so this is bit-identical to the old
`LogReader(all_paths)` single-pass loops while bounding memory (no `__lrs` accumulation).
"""
import glob
import json
import os
import re
import zipfile

import sys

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

from openpilot.tools.sunnypilot.vtb import device_profile

SIGNALS_SCHEMA = 1
PROVENANCE_SCHEMA = 1
_PROV = "provenance.json"   # per-route initData provenance, cached next to the route's first segment
# sunnypilot-only services: a route without them came from stock openpilot (or a non-fork build), so the
# MADS / coop-steering monitors have nothing to read and must report NO DATA, never a clean pass.
FORK_SERVICES = ("carStateSP", "onroadEventsSP")
_DONGLE_ROUTE_RE = re.compile(r"^([0-9a-f]{16})[/|_]([0-9a-f]{8}--[0-9a-f]{10})$")
_NPZ = "signals.npz"
_META = "signals.meta.json"

# The VTB signal set: {service: {field_path: numpy dtype}}. A field_path may be dotted
# for a nested capnp group (e.g. "coopSteering.alphaFilt"). Each tool requests a subset;
# one signals.npz superset serves them all (fit reads carState+carControl, analyze_shadow
# reads carStateSP+carState).
VTB_SIGNAL_SPEC: dict[str, dict[str, type]] = {
  "carState": {
    "steeringTorque": np.float64, "steeringRateDeg": np.float64, "steeringAngleDeg": np.float64,
    "steeringPressed": np.bool_, "vEgo": np.float64,
  },
  "carControl": {"latActive": np.bool_},
  "carStateSP": {
    "coopSteering.coopActive": np.bool_, "coopSteering.inertiaCompActive": np.bool_,
    "coopSteering.shadowActive": np.bool_, "coopSteering.alphaFilt": np.float64,
    "coopSteering.tauInertia": np.float64, "coopSteering.tauIntent": np.float64,
    "coopSteering.inertiaJUsed": np.float64, "coopSteering.angleOverride": np.float64,
  },
}


# --------------------------------------------------------------------------- resolvers
def _seg_idx(rlog_path: str) -> int:
  """Numeric segment index parsed from a `<route>--<idx>/rlog.zst` path."""
  return int(os.path.basename(os.path.dirname(rlog_path)).rsplit("--", 1)[1])


def profile_roots(device: str | None = None) -> dict[str, str]:
  """{device name: log root} from the device profiles (default device first; "all"/None = every root).
  With no profile file this is {"default": <the historical single root>}, i.e. the old behavior."""
  return device_profile.log_roots(device)


def _roots(roots, device: str | None) -> tuple[str, ...]:
  return tuple(roots) if roots is not None else tuple(profile_roots(device).values())


def resolve_segments(arg: str, roots=None, missing_ok: bool = False, device: str | None = None) -> list[str]:
  """Resolve `arg` to a seg-index-sorted list of rlog.zst paths.
   - an explicit rlog.zst file          -> [that file]
   - a segment / route / root directory -> its rlog.zst(s), recursive
   - a bare route name (000001xx--yyyy) -> <root>/<name>--*/rlog.zst, searched across the profile roots
     (`device` narrows to one profile; an explicit `roots` overrides both)
   - <16-hex dongle>[/|_]<route>        -> the same, in the root of the profile owning that dongle
  A bare name found under TWO roots is ambiguous (two devices, or a route copied twice) and raises
  rather than silently merging segments from different devices. Raises SystemExit if nothing
  resolves, unless missing_ok."""
  arg_x = os.path.expanduser(arg)
  if os.path.isfile(arg_x):
    return [arg_x]
  if os.path.isdir(arg_x):
    return sorted(set(glob.glob(os.path.join(arg_x, "**", "rlog.zst"), recursive=True)), key=_seg_idx)
  name = arg
  m = _DONGLE_ROUTE_RE.match(arg)
  if m:
    name = m.group(2)
    owner = device_profile.by_dongle(m.group(1))
    if owner is not None and roots is None and device in (None, "all"):
      device = owner
  search = _roots(roots, device)
  hits: dict[str, list[str]] = {}
  for root in search:
    found = glob.glob(os.path.join(os.path.expanduser(root), f"{name}--*", "rlog.zst"))
    if found:
      hits[root] = found
  if len(hits) > 1:
    raise SystemExit(f"ambiguous route {name!r}: present under {' and '.join(hits)} -- pass --device <name> " +
                     f"(profiles: {', '.join(profile_roots())})")
  segs = sorted(set(next(iter(hits.values()), [])), key=_seg_idx)
  if not segs and not missing_ok:
    raise SystemExit(f"no rlog.zst found for {arg!r} (expected under {' or '.join(search)})")
  return segs


def list_local_routes(roots=None, require_rlog: bool = True, device: str | None = None) -> list[str]:
  """Sorted unique route names under the profile roots (or `roots`), basename minus the trailing --<seg>."""
  names: set[str] = set()
  for root in _roots(roots, device):
    for d in glob.glob(os.path.join(os.path.expanduser(root), "*--*--*")):
      if require_rlog and not os.path.exists(os.path.join(d, "rlog.zst")):
        continue
      names.add(os.path.basename(d).rsplit("--", 1)[0])
  return sorted(names)


def _route_owner(route: str) -> tuple[str, str | None]:
  """(bare route name, the profile owning its dongle) for `<16-hex dongle>[/|_]<route>`; (route, None) for a bare name
  or a dongle no profile claims."""
  m = _DONGLE_ROUTE_RE.match(route)
  if not m:
    return route, None
  return m.group(2), device_profile.by_dongle(m.group(1))


def group_routes(roots=None, routes_filter=None, device: str | None = None) -> dict[str, list[str]]:
  """{route: seg-sorted rlog paths} under the profile roots (or `roots`), optionally filtered to
  `routes_filter`. A route name present under two roots raises (never merge two devices' segments).
  A filter entry may be dongle-qualified (`<16-hex dongle>[/|_]<route>`, as resolve_segments takes): it selects
  the bare route, and when neither `roots` nor a `device` narrows the search, only in the root of the profile
  owning that dongle (an unknown dongle searches every root). Keys are always bare route names."""
  wanted: dict[str, str | None] | None = None   # bare name -> the only profile to take it from (None = any root)
  if routes_filter:
    wanted = {}
    for entry in routes_filter:
      name, owner = _route_owner(entry)
      if roots is not None or device not in (None, "all"):
        owner = None                              # an explicit root / --device already narrows, as in resolve_segments
      if name in wanted and wanted[name] != owner:
        owner = None                              # named twice, differently: search every root (ambiguity still raises)
      wanted[name] = owner
  search = [(None, r) for r in roots] if roots is not None else list(profile_roots(device).items())
  out: dict[str, list[str]] = {}
  owner_root: dict[str, str] = {}
  for dev, root in search:
    for seg in glob.glob(os.path.join(os.path.expanduser(root), "*--*--*")):
      rlog = os.path.join(seg, "rlog.zst")
      if not os.path.exists(rlog):
        continue
      name = os.path.basename(seg).rsplit("--", 1)[0]
      if wanted is not None and (name not in wanted or wanted[name] not in (None, dev)):
        continue
      if owner_root.setdefault(name, root) != root:
        raise SystemExit(f"ambiguous route {name!r}: present under {owner_root[name]} and {root} -- pass --device <name>")
      out.setdefault(name, []).append(rlog)
  for name in out:
    out[name].sort(key=_seg_idx)
  return dict(sorted(out.items()))


def device_of(path: str) -> str | None:
  """The device profile whose log root holds `path` (a route's rlog or segment dir), else None (also
  None without a profile file, where the single fallback root carries no device identity)."""
  name = device_profile.device_for_path(path)
  return None if name == device_profile.FALLBACK_NAME else name


# --------------------------------------------------------------------------- provenance
def _init_fields(init) -> dict:
  return {"device_type": str(init.deviceType), "dongle_id": str(init.dongleId), "version": str(init.version),
          "git_remote": str(init.gitRemote), "git_branch": str(init.gitBranch), "git_commit": str(init.gitCommit),
          "wall_time_ns": int(init.wallTimeNanos)}


def classify_software(git_remote: str | None, fork_services) -> str:
  """'sunnypilot' when the sunnypilot services are present; else 'stock' for a commaai remote; else 'unknown'."""
  if fork_services:
    return "sunnypilot"
  if git_remote and "commaai/" in git_remote:
    return "stock"
  return "unknown"


def provenance_from(init_fields: dict | None, services_seen) -> dict:
  """Assemble a provenance record from initData fields (or None) and the set of service names seen."""
  prov: dict = dict.fromkeys(("device_type", "dongle_id", "version", "git_remote", "git_branch", "git_commit", "wall_time_ns"))
  prov.update(init_fields or {})
  fork = sorted(s for s in FORK_SERVICES if s in services_seen)
  prov["fork_services"] = fork
  prov["software"] = classify_software(prov["git_remote"], fork)
  return prov


def _decode_provenance(rlog: str) -> dict:
  from openpilot.tools.lib.logreader import LogReader
  init = None
  seen: set[str] = set()
  for msg in LogReader([rlog]):
    w = msg.which()
    seen.add(w)
    if w == "initData" and init is None:
      init = _init_fields(msg.initData)
  return provenance_from(init, seen)


def route_provenance(paths, use_cache: bool = True) -> dict:
  """Device + software provenance of a route from its FIRST segment's initData (deviceType, dongleId,
  gitRemote/Branch/Commit, wallTimeNanos) plus which sunnypilot services it logged. Cached as
  provenance.json next to that segment (keyed on the rlog's size + mtime, like signals.npz).
  Returns {} for an empty `paths`."""
  if not paths:
    return {}
  rlog = paths[0]
  cp = os.path.join(os.path.dirname(rlog), _PROV)
  st = os.stat(rlog)
  if use_cache and os.path.exists(cp):
    try:
      with open(cp) as f:
        cached = json.load(f)
      if (cached.get("schema") == PROVENANCE_SCHEMA and cached.get("rlog_size") == st.st_size
          and abs(cached.get("rlog_mtime", -1.0) - st.st_mtime) < 1e-6):
        return cached["provenance"]
    except (OSError, ValueError, KeyError):
      pass
  prov = _decode_provenance(rlog)
  if use_cache:
    try:
      tmp = cp + ".tmp"
      with open(tmp, "w") as f:
        json.dump({"schema": PROVENANCE_SCHEMA, "rlog_size": st.st_size, "rlog_mtime": st.st_mtime, "provenance": prov}, f)
      os.replace(tmp, cp)
    except OSError:
      pass   # a read-only log store must not fail the analysis
  return prov


def provenance_warning(paths, prov: dict) -> str | None:
  """A warning when the route's logged deviceType disagrees with the profile of the root it sits in
  (a drive pulled into the wrong device's root), else None."""
  if not paths or not prov or not prov.get("device_type"):
    return None
  dev = device_of(paths[0])
  want = device_profile.get(dev, "device_type") if dev else None
  if want and prov["device_type"] != want:
    return (f"route under the {dev!r} root logged deviceType={prov['device_type']!r}, but that profile is " +
            f"{want!r}: pulled into the wrong root?")
  return None


def describe_provenance(prov: dict) -> str:
  """One-line human summary, e.g. 'mici, stock openpilot (no carStateSP/onroadEventsSP)'."""
  if not prov:
    return "provenance unknown"
  dt = prov.get("device_type") or "deviceType?"
  if prov.get("software") == "sunnypilot":
    return f"{dt}, sunnypilot ({prov.get('git_branch') or '?'})"
  what = "stock openpilot" if prov.get("software") == "stock" else "not a sunnypilot route"
  return f"{dt}, {what} (no {'/'.join(FORK_SERVICES)})"


# --------------------------------------------------------------------------- alignment
def zoh_align(src_t: np.ndarray, src_vals: np.ndarray, dst_t: np.ndarray, fill=None) -> np.ndarray:
  """Zero-order hold: for each `dst_t`, the most-recent `src` sample at/at-or-before it.
   - fill is None : dst samples before the first src time CLAMP to src_vals[0] (analyze vEgo)
   - fill given   : dst samples before the first src time take `fill`           (fit latActive)
  Empty src -> zeros(len(dst)) of src dtype (clamp) or full(len(dst), fill)."""
  src_t = np.asarray(src_t)
  src_vals = np.asarray(src_vals)
  dst_t = np.asarray(dst_t)
  if len(src_t) == 0:
    if fill is None:
      return np.zeros(len(dst_t), dtype=src_vals.dtype)
    return np.full(len(dst_t), fill)
  idx = np.searchsorted(src_t, dst_t, side="right") - 1
  held = src_vals[np.clip(idx, 0, len(src_vals) - 1)]
  if fill is None:
    return held
  return np.where(idx >= 0, held, fill)


# --------------------------------------------------------------------------- extraction
def _dotted_get(obj, path: str):
  for part in path.split("."):
    obj = getattr(obj, part)
  return obj


def _flat_keys(spec: dict) -> dict[str, type]:
  """{f'{service}~{field}': dtype} for every field + a float64 '~t' per service."""
  keys: dict[str, type] = {}
  for svc, fields in spec.items():
    keys[f"{svc}~t"] = np.float64
    for field, dt in fields.items():
      keys[f"{svc}~{field}"] = dt
  return keys


def _decode_segment(rlog: str, spec: dict) -> dict[str, np.ndarray]:
  """Decode ONE segment into a flat {f'{service}~{field}': ndarray} dict (incl. '~t' in seconds)."""
  from openpilot.tools.lib.logreader import LogReader
  cols: dict[str, dict[str, list]] = {svc: {"t": [], **{f: [] for f in fields}} for svc, fields in spec.items()}
  for msg in LogReader([rlog], sort_by_time=True):
    w = msg.which()
    if w not in spec:
      continue
    sub = getattr(msg, w)
    cols[w]["t"].append(msg.logMonoTime)
    for field in spec[w]:
      cols[w][field].append(_dotted_get(sub, field))
  flat: dict[str, np.ndarray] = {}
  for svc, fields in spec.items():
    flat[f"{svc}~t"] = np.array(cols[svc]["t"], dtype=np.float64) * 1e-9
    for field, dt in fields.items():
      flat[f"{svc}~{field}"] = np.array(cols[svc][field], dtype=dt)
  return flat


def _load_cache(rlog: str, spec: dict):
  """Return the requested flat arrays if a fresh, superset-satisfying cache exists, else None."""
  sd = os.path.dirname(rlog)
  mp, npzp = os.path.join(sd, _META), os.path.join(sd, _NPZ)
  if not (os.path.exists(mp) and os.path.exists(npzp)):
    return None
  try:
    with open(mp) as f:
      meta = json.load(f)
    st = os.stat(rlog)
  except (OSError, ValueError):
    return None
  if not (meta.get("schema") == SIGNALS_SCHEMA and meta.get("rlog_size") == st.st_size
          and abs(meta.get("rlog_mtime", -1.0) - st.st_mtime) < 1e-6):
    return None
  have = meta.get("dtypes", {})
  want = _flat_keys(spec)
  if any(have.get(k) != np.dtype(dt).name for k, dt in want.items()):
    return None  # a requested field is absent or dtype-mismatched -> miss (decode superset)
  try:
    with np.load(npzp) as z:
      return {k: z[k] for k in want}
  except (OSError, ValueError, zipfile.BadZipFile):
    return None


def _write_cache(rlog: str, flat: dict[str, np.ndarray]) -> None:
  """Atomically write signals.npz + signals.meta.json, merging (never shrinking) any existing cache."""
  sd = os.path.dirname(rlog)
  npzp, mp = os.path.join(sd, _NPZ), os.path.join(sd, _META)
  merged: dict[str, np.ndarray] = {}
  if os.path.exists(npzp):
    try:
      with np.load(npzp) as z:
        merged = {k: z[k] for k in z.files}
    except (OSError, ValueError, zipfile.BadZipFile):
      merged = {}
  merged.update(flat)  # same rlog -> same data; new decode wins and adds any missing fields
  st = os.stat(rlog)
  meta = {"schema": SIGNALS_SCHEMA, "rlog_size": st.st_size, "rlog_mtime": st.st_mtime,
          "keys": sorted(merged), "dtypes": {k: merged[k].dtype.name for k in merged}}
  npz_tmp = npzp + ".tmp"
  with open(npz_tmp, "wb") as f:            # file object -> np.savez won't append ".npz"
    # ty flags **merged against savez's keyword-only `allow_pickle: bool`; every key here is a
    # "<service>~<field>" signal name, so it can never collide with that parameter.
    np.savez(f, **merged)  # ty: ignore[invalid-argument-type]
  os.replace(npz_tmp, npzp)
  meta_tmp = mp + ".tmp"
  with open(meta_tmp, "w") as f:
    json.dump(meta, f)
  os.replace(meta_tmp, mp)


def read_signals(paths, spec: dict = VTB_SIGNAL_SPEC, use_cache: bool = True) -> dict[str, dict[str, np.ndarray]]:
  """Decode segment(s) once into {service: {"t": seconds, "<field>": ndarray}}, concatenated
  across `paths`. Reads/writes the per-segment signals.npz cache when use_cache."""
  per_seg: list[dict[str, np.ndarray]] = []
  for p in paths:
    flat = _load_cache(p, spec) if use_cache else None
    if flat is None:
      flat = _decode_segment(p, spec)
      if use_cache:
        _write_cache(p, flat)
    per_seg.append(flat)
  out: dict[str, dict[str, np.ndarray]] = {}
  for svc, fields in spec.items():
    out[svc] = {}
    for field, dt in [("t", np.float64), *fields.items()]:
      fk = f"{svc}~{field}"
      arrs = [s[fk] for s in per_seg if fk in s]
      out[svc][field] = np.concatenate(arrs) if arrs else np.array([], dtype=dt)
  return out


class NotOffroadError(RuntimeError):
  """A CPU-heavy VTB tool, re-checking while it runs, found the comma no longer confirmed offroad (IsOffroad != 1)."""


def on_comma_and_not_offroad() -> bool:
  """True when running ON a comma device that is not confirmed offroad -- the CPU-heavy VTB tools must then refuse.
  Uses IsOffroad: upstream removed IsOnroad (#38205), so a guard reading it saw an empty key and could never trip.
  Fails CLOSED on the device: IsOffroad is cleared at every manager start, so unset (manager down, still building) or
  an unreadable params store counts as not offroad. Off-device (the Mac) it is always False: the tools run freely."""
  if not os.path.isfile("/AGNOS"):              # openpilot.common.hardware's own device test, without its imports
    return False
  try:
    from openpilot.common.params import Params
    return not Params().get_bool("IsOffroad")
  except Exception:
    return True


def refuse_unless_offroad(tool: str) -> None:
  """The start-up guard of the rlog-decoding VTB tools, called first in their main(): on a comma that is not confirmed
  offroad, exit before decoding anything. A full rlog decode (or a cffi compile of the safety code) competes with the
  control stack, and on a moving comma that means commIssue and a disengage. Off-device (the Mac) it does nothing."""
  if on_comma_and_not_offroad():
    raise SystemExit(f"{tool}: refusing to run on a comma that is not confirmed offroad (IsOffroad != 1) -- it may be " +
                     "MOVING. Run it offline on the Mac.")


def main() -> int:
  """Pre-warm the signals.npz cache for route(s) so a subsequent parallel report run
  (fit_steer_inertia + analyze_shadow) hits the cache instead of each decoding the rlogs."""
  refuse_unless_offroad("logio")   # a full rlog decode: never on a moving comma
  import argparse
  ap = argparse.ArgumentParser(description="Pre-warm the VTB signal cache (signals.npz).")
  ap.add_argument("routes", nargs="+", help="route names / seg dirs / rlog paths")
  ap.add_argument("--device", default=None, help="device profile whose log root to search (default: every profile root)")
  args = ap.parse_args()
  segs = 0
  for r in args.routes:
    paths = resolve_segments(r, missing_ok=True, device=args.device)
    if not paths:
      print(f"warm: no rlogs for {r!r}")
      continue
    read_signals(paths)   # decode-if-needed + write signals.npz per segment
    segs += len(paths)
  print(f"warm: cached {segs} segment(s) across {len(args.routes)} route(s)")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
