#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink per-segment sidecars: what the big model's host link did on a drive, decoded ONCE (offline) from the rlog's
logMessage (cloudlog) and written as `jetlink.jsonl` + `jetlink.meta.json` inside each segment dir, next to
transcribe_events' events.jsonl. jetlink runs openpilot's big driving model on a USB-attached host and hands back to
the small model when the link drops or the host falls behind; modelV2.big and the onroad events (transcribe_events)
say THAT it happened, the log lines here say WHY.

Records (one JSON object per line, timeline order; `t` = seconds from the route's first logged message, `mono` = raw
logMonoTime ns, both as in events.jsonl; the record's own values are under `data`):
  telemetry        jetlink's jetlinkTelemetry: the host's health, about 1 Hz while the big model drives (a host may
                   send none)
  send             jetlink's jetlinkSend: the link's send timings, about 1 Hz
  swap, demote,    this fork's own events (cloudlog jetlink_swap / jetlink_demote / jetlink_linklost / jetlink_offer
  linklost, offer,   from selfdrived, jetlink_ios_reverted from hardwared, an event only OLD routes carry): who was in
  ios_reverted       control, how long the big model had driven, the drop rate
  link_held,         hardwared's hold on the iOS device link (the effective key JetlinkLinkEffective, which it holds at
  link_released,       off while the comma's Wi-Fi clashes with the link's network): held (`why` wifi / no_subnet),
  link_clash_onroad,   released (`why` wifi_other / wifi_none), the clash seen onroad (no hold then), and
  link_state           link_state, about 5 s after each onroad start: choice, effective (None = undecided), held,
                       wifi (None when the choice is not iOS), uptime. Holds and releases are written only while
                       acknowledged offroad and loggerd runs only onroad, so they are mostly swaglog-only: the rlog
                       counts are usually 0 and are not a health signal (link_state is what a route reliably carries)
  hand_back        jetlink's reason for a hand-back: `reason` lost (the link dropped) / behind (the host fell behind) /
                   not_finite (a NaN or inf output) / not_up (a built model failed to come up), the USB port's state
                   then, and the drive's drop / lag counts so far
  fallback_frame   the frame a failed big model re-ran on the small one: total / link / demote / small-model ms
  big_failed       the big model failed mid-drive (the hand_back that follows says how)
  load_failed      jetlink could not load at all (an import or setup error): the big model never ran this drive
  joined, behind,  the big model's first frame out; a host behind (`why`, e.g. held frames); modeld dropping frames
  drop_behind,       behind it; the backoff before the next attempt; the big model's build time; a ready link waiting
  next_attempt,      for a moment with nothing in control
  built, waiting
  frame            a slow or held frame's timings (warp / data / send / wait, the host's gpu / queue / total, ms)
  owner_restart    manager restarting jetlink's owner process after it died
  error            an exception logged by this fork's jetlink glue (hardwared, UI, sunnylink card)
  note             any other line whose text starts with "jetlink", verbatim
  segment_summary  per-segment rollup (last line): record counts, hand-backs by reason, fallback-frame ms, the
                   segment's modelV2 / big frames, `unparsed` (jetlink lines that are not JSON) and `unmatched`
                   (JSON lines that mention jetlink but decode to no record, e.g. only in another field)
A record whose line carries a traceback (cloudlog.exception) also has `exc`, the traceback's last line.
logMessage only: errorLogMessage repeats the error-level lines. The line formats are jetlink's at the pinned release
(the jetlink_repo submodule); a format jetlink changes reads as `note`, never as a wrong number. Nothing is dropped
unseen: per segment, records + unparsed + unmatched == the logMessage lines that mention jetlink (transcribe_events'
`jetlink_log_lines`).

Schema 2 adds the four link_* records above and the route-level `link` readout in route_counts (see _link_readout:
whether the drive started held, and why); schema 1 sidecars are redone by the next --all.

Idempotent like transcribe_events: a route is skipped only if every segment's sidecar is current (same schema, rlog
size + mtime); otherwise the whole route is redone in one pass. Tolerant: a segment with no jetlink lines gets a
sidecar holding only its summary, a line that is not JSON is counted, never fatal.

Usage (OFFLINE, on the Mac -- on a comma it refuses unless IsOffroad == 1 and re-checks before every segment):
  .venv/bin/python openpilot/tools/sunnypilot/vtb/jetlink_events.py --routes <route> [<route> ...]
  .venv/bin/python openpilot/tools/sunnypilot/vtb/jetlink_events.py --all [--device <name>]
  .venv/bin/python openpilot/tools/sunnypilot/vtb/jetlink_events.py --routes <route> --force --json
"""
from __future__ import annotations

import argparse
import json
import os
import re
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

from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.sunnypilot.vtb import logio
from openpilot.tools.sunnypilot.vtb.live_watch import resolve_replay

SCHEMA_VERSION = 2
EXIT_NOT_OFFROAD = 3  # the comma stopped being confirmed offroad mid-run (the rest was NOT decoded)
_JSONL = "jetlink.jsonl"
_META = "jetlink.meta.json"

# structured cloudlog events -> record names: jetlink's own (modeld) and this fork's (selfdrived, hardwared)
STRUCTURED = {"jetlinkTelemetry": "telemetry", "jetlinkSend": "send", "jetlink_swap": "swap", "jetlink_demote": "demote",
              "jetlink_linklost": "linklost", "jetlink_offer": "offer", "jetlink_ios_reverted": "ios_reverted",
              "jetlink_link_held": "link_held", "jetlink_link_released": "link_released",
              "jetlink_link_clash_onroad": "link_clash_onroad", "jetlink_link_state": "link_state"}
# jetlink's demote reasons, as its log says them (jetlink/openpilot/joining.py LOST / BEHIND / BAD_OUTPUT / NOT_UP)
REASONS = {"lost jetlink": "lost", "jetlink fell behind": "behind", "jetlink output not finite": "not_finite",
           "could not bring up the large model": "not_up"}
_NUM = r"(-?\d+(?:\.\d+)?)"
# (record, pattern, field names) for jetlink's own warning lines, first match wins
LINES: tuple[tuple[str, re.Pattern, tuple[str, ...]], ...] = (
  ("hand_back", re.compile(r"^jetlink: (" + "|".join(map(re.escape, REASONS)) + r"), (.*); drop (\d+), lag (\d+) this drive$"),
   ("reason", "port", "drops", "lags")),
  ("fallback_frame", re.compile(rf"^jetlink: fallback frame {_NUM} ms: link {_NUM}, demote {_NUM}, small model {_NUM}$"),
   ("total_ms", "link_ms", "demote_ms", "small_ms")),
  ("big_failed", re.compile(r"^jetlink: large model failed mid-drive"), ()),
  ("load_failed", re.compile(r"^jetlink load failed"), ()),
  ("joined", re.compile(r"^jetlink: large model joined mid-drive"), ()),
  ("behind", re.compile(r"^jetlink: large model (.+), the small model drives from the next$"), ("why",)),
  ("drop_behind", re.compile(rf"^jetlink: modeld dropped {_NUM} % of camera frames behind the large model"), ("drop_perc",)),
  ("next_attempt", re.compile(rf"^jetlink: next attempt in {_NUM} s \(failure (\d+), link held {_NUM} s, drop (\d+), lag (\d+) this drive\)$"),
   ("delay_s", "failure", "held_s", "drops", "lags")),
  ("built", re.compile(rf"^jetlink: built the large model state in {_NUM} ms$"), ("ms",)),
  ("waiting", re.compile(r"^jetlink: link ready, waiting for a window to swap"), ()),
  ("frame", re.compile(rf"^jetlink: frame (\d+) warp {_NUM} data {_NUM} send {_NUM} wait {_NUM} ms(, held [^;]*)?; " +
                       rf"server gpu {_NUM} queue {_NUM} total {_NUM} ms"),
   ("frame", "warp_ms", "data_ms", "send_ms", "wait_ms", "held", "server_gpu_ms", "server_queue_ms", "server_total_ms")),
  ("owner_restart", re.compile(rf"^jetlinkd died {_NUM} s after it started, starting it again in {_NUM} s$"), ("ran_s", "backoff_s")),
  ("error", re.compile(r"^(?:jetlink_(?:hw|ui): |sunnylinkd\.jetlink_card)"), ()),
)


def _number(text: str):
  try:
    return int(text)
  except ValueError:
    try:
      return float(text)
    except ValueError:
      return text


def classify(msg) -> tuple[str, dict] | None:
  """A decoded cloudlog `msg` -> (record name, data), or None when it is not jetlink's."""
  if isinstance(msg, dict):
    name = msg.get("event")
    if name in STRUCTURED:
      return STRUCTURED[name], {k: v for k, v in msg.items() if k != "event"}
    return None
  if not isinstance(msg, str) or "jetlink" not in msg:
    return None
  for record, pattern, fields in LINES:
    m = pattern.match(msg)
    if m is None:
      continue
    data: dict = {}
    for field, value in zip(fields, m.groups(), strict=False):
      if field == "reason":
        data[field] = REASONS[value]
      elif field == "held":
        data[field] = value is not None
      elif field in ("port", "why"):
        data[field] = value
      else:
        data[field] = _number(value)
    if record in ("hand_back", "error", "big_failed", "load_failed"):
      data["text"] = msg
    return record, data
  if msg.startswith("jetlink"):   # jetlink's lines without the "jetlink: " prefix too (case-sensitive, like the probe)
    return "note", {"text": msg}
  return None


def _exc_tail(exc_info) -> str | None:
  """The last line of a cloudlog traceback (the exception itself), or None."""
  if not isinstance(exc_info, str):
    return None
  lines = [ln.strip() for ln in exc_info.strip().splitlines() if ln.strip()]
  return lines[-1][:300] if lines else None


def _seg_dir(rlog: str) -> str:
  return os.path.dirname(rlog)


def _seg_current(rlog: str) -> bool:
  sd = _seg_dir(rlog)
  try:
    with open(os.path.join(sd, _META)) as f:
      meta = json.load(f)
    st = os.stat(rlog)
  except (OSError, ValueError):
    return False
  return (os.path.exists(os.path.join(sd, _JSONL)) and meta.get("schema") == SCHEMA_VERSION
          and meta.get("rlog_size") == st.st_size and abs(meta.get("rlog_mtime", -1.0) - st.st_mtime) < 1e-6)


def _write_sidecar(seg_dir: str, rlog: str, records: list[dict], extra: dict) -> None:
  """Atomically write jetlink.jsonl + jetlink.meta.json (write-tmp then os.replace)."""
  path = os.path.join(seg_dir, _JSONL)
  with open(path + ".tmp", "w") as f:
    for r in records:
      f.write(json.dumps(r, separators=(",", ":"), default=str) + "\n")
  os.replace(path + ".tmp", path)
  st = os.stat(rlog)
  meta = {"schema": SCHEMA_VERSION, "rlog_size": st.st_size, "rlog_mtime": st.st_mtime, "n_records": len(records), **extra}
  path = os.path.join(seg_dir, _META)
  with open(path + ".tmp", "w") as f:
    json.dump(meta, f, default=str)
  os.replace(path + ".tmp", path)


def _ms(vals: list[float]) -> dict:
  a = np.asarray(vals, dtype=float)
  return {"n": len(a), "p50": round(float(np.percentile(a, 50)), 1) if len(a) else None,
          "max": round(float(a.max()), 1) if len(a) else None}


def _new_totals() -> dict:
  return {"counts": {}, "hand_backs": dict.fromkeys(REASONS.values(), 0), "fallback_ms": [], "model_frames": 0,
          "big_frames": 0, "unparsed": 0, "unmatched": 0}


def _add(tot: dict, seg: dict) -> None:
  for k, v in seg["counts"].items():
    tot["counts"][k] = tot["counts"].get(k, 0) + v
  for k, v in seg["hand_backs"].items():
    tot["hand_backs"][k] += v
  tot["fallback_ms"] += seg["fallback_ms"]
  for k in ("model_frames", "big_frames", "unparsed", "unmatched"):
    tot[k] += seg[k]


def _link_readout(records: list[dict]) -> dict:
  """The route's link-hold readout from its records (timeline order): `started_held` is True when the first link_state
  (about 5 s after the onroad start) says held == 'held', i.e. the clash hold (hardwared's held() is 'held' exactly when
  the choice is iOS and the effective link is off). A link the owner set off (choice off, or the refused 3) is not held,
  nor is an undecided one (held 'checking'). None when the route has no link_state (an old route). `why` is the latest
  link_held at or before that state. hardwared writes holds and releases only while acknowledged offroad and loggerd runs only
  onroad, so a link_held rarely reaches an rlog: with none before the state, `why` comes from the state's own `wifi` field
  ('link_subnet' -> wifi, 'other' -> no_subnet, the no-subnet unsure case), else the route's first link_held, else None."""
  states = [r for r in records if r["event"] == "link_state"]
  if not states:
    return {"started_held": None, "why": None}
  first = states[0]
  held = first["data"].get("held") == "held"
  holds = [r for r in records if r["event"] == "link_held"]
  before = [r for r in holds if r["mono"] <= first["mono"]]
  wifi = first["data"].get("wifi")
  why = None
  if held:
    if before:
      why = before[-1]["data"].get("why")
    else:
      why = {"link_subnet": "wifi", "other": "no_subnet"}.get(wifi) or (holds[0]["data"].get("why") if holds else None)
  return {"started_held": held, "why": why,
          "choice": first["data"].get("choice"), "wifi": wifi}


def _public(tot: dict) -> dict:
  return {**{k: v for k, v in tot.items() if k != "fallback_ms"}, "fallback_ms": _ms(tot["fallback_ms"])}


def decode_route(route: str, force: bool = False, device: str | None = None, not_offroad=None) -> dict:
  """Decode every segment of one route in one pass and write each segment's sidecar. Skips iff every segment is
  current. `not_offroad` (default logio.on_comma_and_not_offroad) is re-checked before each segment: True raises
  logio.NotOffroadError and writes nothing for this route."""
  not_offroad = not_offroad or logio.on_comma_and_not_offroad
  paths = resolve_replay(route, device)
  if not paths:
    raise SystemExit(f"no rlog.zst found for {route}")
  if not force and all(_seg_current(p) for p in paths):
    return {"route": route, "skipped": True, "n_segs": len(paths), **route_meta(route, device)}
  dev_name = logio.device_of(paths[0])
  route_t0 = None
  route_tot = _new_totals()
  outputs: list[tuple[str, str, list[dict]]] = []
  route_records: list[dict] = []
  for seg_idx, rlog in enumerate(paths):
    sd = _seg_dir(rlog)
    if not_offroad():
      raise logio.NotOffroadError(f"the comma is no longer confirmed offroad (IsOffroad != 1) -- stopped before {os.path.basename(sd)}")
    records: list[dict] = []
    seg = _new_totals()
    seg_mono0 = None
    for msg in LogReader([rlog], sort_by_time=True):
      mono = msg.logMonoTime
      w = msg.which()
      if route_t0 is None:
        route_t0 = mono
      if seg_mono0 is None and w != "initData":   # every segment's initData carries the ROUTE start
        seg_mono0 = mono
      if w == "modelV2":
        seg["model_frames"] += 1
        seg["big_frames"] += int(bool(msg.modelV2.big))
        continue
      if w != "logMessage":
        continue
      text = msg.logMessage
      if "jetlink" not in text:
        continue
      try:
        rec = json.loads(text)
      except ValueError:
        seg["unparsed"] += 1
        continue
      got = classify(rec.get("msg") if isinstance(rec, dict) else None)
      if got is None:
        seg["unmatched"] += 1                     # counted, so the probe's jetlink line count never goes missing
        continue
      name, data = got
      exc = _exc_tail(rec.get("exc_info"))
      if exc is not None:
        data["exc"] = exc
      records.append({"event": name, "t": round((mono - route_t0) / 1e9, 3), "mono": mono,
                      "level": rec.get("level"), "data": data})
      seg["counts"][name] = seg["counts"].get(name, 0) + 1
      if name == "hand_back":
        seg["hand_backs"][data["reason"]] += 1
      elif name == "fallback_frame" and isinstance(data.get("total_ms"), (int, float)):
        seg["fallback_ms"].append(float(data["total_ms"]))
    seg_t = round((seg_mono0 - route_t0) / 1e9, 3) if (seg_mono0 is not None and route_t0 is not None) else 0.0
    records.append({"event": "segment_summary", "seg": os.path.basename(sd), "seg_idx": seg_idx, "t": seg_t,
                    "mono": seg_mono0, **_public(seg)})
    route_records += records
    _add(route_tot, seg)
    outputs.append((sd, rlog, records))

  route_counts = {**_public(route_tot), "link": _link_readout(route_records)}
  for sd, rlog, records in outputs:
    _write_sidecar(sd, rlog, records, {"route": route, "seg": os.path.basename(sd), "device": dev_name,
                                       "route_counts": route_counts})
  return {"route": route, "skipped": False, "n_segs": len(paths), "device": dev_name, "route_counts": route_counts}


def route_meta(route: str, device: str | None = None) -> dict:
  """The route-level part of an already-written sidecar (its first segment's jetlink.meta.json); {} if none."""
  paths = resolve_replay(route, device)
  if not paths:
    return {}
  try:
    with open(os.path.join(_seg_dir(paths[0]), _META)) as f:
      meta = json.load(f)
  except (OSError, ValueError):
    return {}
  return {k: meta.get(k) for k in ("schema", "device", "route_counts")}


def describe(counts: dict | None) -> str:
  """One line for a route's counts."""
  if not counts:
    return "no sidecar"
  c = counts.get("counts", {})
  odd = f"unparsed {counts.get('unparsed', 0)}, unmatched {counts.get('unmatched', 0)}"
  if not c and not counts.get("big_frames"):
    return f"no jetlink records, no big-model frames ({counts.get('model_frames', 0)} modelV2; {odd})"
  link = counts.get("link") or {}
  hold = ""
  if c.get("link_held") or c.get("link_released") or c.get("link_clash_onroad") or link.get("started_held"):
    start = f"; started held ({link.get('why') or 'why unknown'})" if link.get("started_held") else ""
    hold = (f"link holds {c.get('link_held', 0)} / releases {c.get('link_released', 0)} / " +
            f"clash onroad {c.get('link_clash_onroad', 0)}{start}, ")
  hb = ", ".join(f"{k} {v}" for k, v in counts.get("hand_backs", {}).items() if v) or "none"
  fb = counts.get("fallback_ms") or {}
  return (f"big model {counts.get('big_frames', 0)}/{counts.get('model_frames', 0)} frames; swaps {c.get('swap', 0)}, " +
          f"hand-backs {hb}, {hold}link-lost {c.get('linklost', 0)}, load-failed {c.get('load_failed', 0)}, " +
          f"fallback frames {fb.get('n', 0)} (p50 {fb.get('p50')} / max {fb.get('max')} ms), " +
          f"telemetry {c.get('telemetry', 0)}, {odd}")


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description="Decode jetlink's log lines per segment into jetlink.jsonl sidecars (offline).")
  ap.add_argument("--routes", nargs="*", default=None, help="route names / seg dirs / rlog paths")
  ap.add_argument("--all", action="store_true", help="every local drive")
  ap.add_argument("--force", action="store_true", help="redo even if the sidecar is up-to-date")
  ap.add_argument("--device", default=None, help="device profile whose log root to use (default: every profile root)")
  ap.add_argument("--json", action="store_true", help="also print one JSON line per route with its counts")
  args = ap.parse_args(argv)

  # SAFETY: a full decode is CPU-heavy. Never on a MOVING comma (commIssue -> openpilot disengages).
  if logio.on_comma_and_not_offroad():
    raise SystemExit("jetlink_events: refusing to run on a comma that is not confirmed offroad (IsOffroad != 1) -- it " +
                     "may be MOVING. Run it offline on the Mac.")
  try:
    os.nice(10)
  except OSError:
    pass

  if args.all:
    routes = logio.list_local_routes(device=args.device)
  elif args.routes:
    routes = args.routes
  else:
    raise SystemExit("jetlink_events: pass --routes <route...> or --all")
  if not routes:
    raise SystemExit("jetlink_events: no routes found")

  n_done = n_skip = n_err = 0
  for route in routes:
    try:
      r = decode_route(route, force=args.force, device=args.device)
    except logio.NotOffroadError as e:
      print(f"{route}: STOPPED -- {e}", flush=True)
      print(f"\nstopped: {n_done} decoded, {n_skip} up-to-date, {n_err} skipped; this route and the rest NOT decoded", flush=True)
      return EXIT_NOT_OFFROAD
    except (SystemExit, Exception) as e:           # one bad route must not abort an --all run
      print(f"{route}: SKIP -- {e}", flush=True)
      n_err += 1
      continue
    state = "up-to-date" if r["skipped"] else "decoded"
    print(f"{route}: {r['n_segs']} seg(s) {state} -- {describe(r.get('route_counts'))}", flush=True)
    n_skip += int(r["skipped"])
    n_done += int(not r["skipped"])
    if args.json:
      print(json.dumps({"route": route, "n_segs": r["n_segs"], "device": r.get("device"),
                        "route_counts": r.get("route_counts")}, separators=(",", ":")), flush=True)
  print(f"\ndone: {n_done} decoded, {n_skip} up-to-date, {n_err} skipped", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
