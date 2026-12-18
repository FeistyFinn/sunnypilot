"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The MADS replay verdict must never read CLEAN when the monitor had nothing to read. A route recorded by
stock openpilot has no onroadEventsSP / carStateSP, so the MADS state machine never runs: zero storms
there means "no data", not "clean". Also covers the transcriber's provenance stamping of the same case.
"""
import argparse
import contextlib
import io
import json
import os
import pathlib
import tempfile
from unittest import mock

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import live_watch, transcribe_events

STOCK_REMOTE = "https://github.com/commaai/openpilot.git"
FORK_REMOTE = "https://github.com/example/sunnypilot.git"


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _ns(sec: float) -> int:
  return int(round(sec * 1e9))


def _extra(sec: float, kind: str, value):
  """carParamsSP flags, a CAN batch on the vehicle bus, an lkas tap, or a panda granting / revoking lateral"""
  if kind == "carParamsSP":
    m = messaging.new_message("carParamsSP")
    m.carParamsSP.flags = value
  elif kind == "can":
    m = messaging.new_message("can", len(value))
    for i, (addr, dat) in enumerate(value):
      m.can[i].address, m.can[i].dat, m.can[i].src = addr, dat, 1
  elif kind == "lkas":
    m = messaging.new_message("carState")
    events = m.carState.init("buttonEvents", 2)
    for be, pressed in zip(events, (True, False), strict=True):
      be.type, be.pressed = "lkas", pressed
  else:
    m = messaging.new_message("pandaStates", 1)
    m.pandaStates[0].safetyModel = "tesla"
    m.pandaStates[0].controlsAllowedLateral = kind == "grant"
  m.logMonoTime = _ns(sec)
  return m


def _route(tmp_path, name: str, fork: bool, extra=(), seg: int = 0, t0: float = 0.0) -> str:
  """A 1 s synthetic segment `seg` starting at t0: initData + the stock MADS inputs, plus onroadEventsSP/carStateSP iff
  fork, plus `extra` (sec, kind, value) messages after it (_extra)."""
  init = messaging.new_message("initData")
  init.logMonoTime = _ns(t0)
  init.initData.deviceType = "mici"
  init.initData.gitRemote = FORK_REMOTE if fork else STOCK_REMOTE
  msgs = [init]
  for i in range(10):
    t = t0 + 0.01 + i * 0.1
    ps = messaging.new_message("pandaStates", 1)
    ps.pandaStates[0].safetyModel = "tesla"
    cc = messaging.new_message("carControl")
    ss = messaging.new_message("selfdriveState")
    cs = messaging.new_message("carState")
    cs.carState.vEgo = 10.0
    batch = [ps, cc, ss, cs]
    if fork:
      batch.append(messaging.new_message("onroadEventsSP"))
      batch.append(messaging.new_message("carStateSP"))
    for k, m in enumerate(batch):
      m.logMonoTime = _ns(t + k * 0.001)
      msgs.append(m)
  msgs += [_extra(*e) for e in extra]
  sd = os.path.join(str(tmp_path), f"{name}--{seg}")
  os.makedirs(sd, exist_ok=True)
  save_log(os.path.join(sd, "rlog.zst"), [m.as_reader() for m in msgs])
  return sd


def _replay_summary(seg: str, mode: str = "mads") -> list[str]:
  args = argparse.Namespace(replay=seg, device=None, mads=mode == "mads", inertia=mode == "inertia", both=mode == "both")
  monitors = live_watch.build_monitors(args)
  services = sorted({s for m in monitors for s in m.SERVICES})
  out = io.StringIO()
  with contextlib.redirect_stdout(out):
    live_watch.run_replay(args, monitors, services)
  lines = out.getvalue().splitlines()
  return lines[lines.index(next(x for x in lines if "=== replay summary ===" in x)) + 1:]


class TestMadsVerdict(OpenpilotTestCase):
  def test_stock_route_is_no_data_not_clean(self, tmp_path):
    summary = _replay_summary(_route(tmp_path, "vtbstk01--0123456789", fork=False))
    self.assertEqual(len(summary), 1)
    line = summary[0]
    assert "MADS lkas_taps=0" in line                        # same field layout the report workflows parse
    assert "-> NO DATA (not a sunnypilot route" in line
    assert "stock openpilot" in line
    assert "CLEAN" not in line

  def test_fork_route_still_clean(self, tmp_path):
    summary = _replay_summary(_route(tmp_path, "vtbfrk01--0123456789", fork=True))
    self.assertEqual(len(summary), 1)
    self.assertTrue(summary[0].rstrip().endswith("-> CLEAN"), summary[0])
    assert "lkas_src=none ->" in summary[0]                 # no taps: the source field is still there

  def test_replay_names_the_mads_button_behind_each_tap(self, tmp_path):
    # the screen gesture (0x3DF, 5 touch points), then a right scroll-wheel tilt (0x3C2 mux 1, byte 1 0x59) on MADS
    flags = int(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER |
                TeslaFlagsSP.TILT_RIGHT_MADS)
    seg = _route(tmp_path, "vtbsrc01--0123456789", fork=True, extra=[
      (0.5, "carParamsSP", flags),
      (1.2, "can", [(0x3DF, bytes([0, 0, 0, 5, 0, 0, 0, 0]))]), (1.203, "lkas", None), (1.25, "grant", None),
      (1.5, "can", [(0x3DF, bytes(8)), (0x3C2, bytes([0x29, 0x55, 0, 0, 0, 0, 0, 0]))]),
      (1.7, "revoke", None),
      (2.0, "can", [(0x3C2, bytes([0x29, 0x59, 0, 0, 0, 0, 0, 0]))]), (2.003, "lkas", None), (2.05, "grant", None)])
    args = argparse.Namespace(replay=seg, device=None, mads=True, inertia=False, both=False)
    monitors = live_watch.build_monitors(args)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      live_watch.run_replay(args, monitors, sorted({s for m in monitors for s in m.SERVICES}))
    lines = out.getvalue().splitlines()
    self.assertEqual([ln.split("(")[1] for ln in lines if "GRANT " in ln], ["lkas/screen->pLat)", "lkas/tilt->pLat)"])
    summary = lines[-1]
    assert "MADS lkas_taps=2 " in summary, summary
    assert " lkas_src=screen:1,tilt:1 -> CLEAN" in summary, summary

  def test_a_missing_segment_forgets_the_button_levels(self, tmp_path):
    # the tilt is held at the end of segment 0. With segment 1 missing, whether it was released in between is unknown,
    # so the first frame after the gap may be the press behind the tap that follows; right after segment 0 it is the
    # same held level, no rise. transcribe_events names the tap the same way (the documented per-route parity)
    flags = int(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.TILT_RIGHT_MADS)
    tilt_on = [(0x3C2, bytes([0x29, 0x59, 0, 0, 0, 0, 0, 0]))]
    for later, source in ((2, "tilt"), (1, "unknown")):
      with self.subTest(later_segment=later):
        root, t0 = tmp_path / f"gap{later}", 60.0 * later
        _route(root, "vtbgap01--0123456789", fork=True, extra=[(0.5, "carParamsSP", flags), (0.9, "can", tilt_on)])
        seg = _route(root, "vtbgap01--0123456789", fork=True, seg=later, t0=t0,
                     extra=[(t0 + 0.5, "can", tilt_on), (t0 + 0.503, "lkas", None)])
        summary = _replay_summary(str(root))
        assert f" lkas_src={source}:1 -> " in summary[0], summary
        transcribe_events.transcribe_route(str(root))
        with open(os.path.join(seg, "events.jsonl")) as f:
          self.assertEqual([e["source"] for e in map(json.loads, f) if e["event"] == "mads_lkas"], [source])

  def test_inertia_no_data_on_stock_route(self, tmp_path):
    summary = _replay_summary(_route(tmp_path, "vtbstk02--0123456789", fork=False), mode="both")
    self.assertEqual(len(summary), 2)
    assert "NO DATA" in summary[0]
    assert "INERTIA NO DATA" in summary[1]

  def test_no_data_reason_names_missing_services_on_a_fork_route(self):
    reason = live_watch.no_data_reason(["pandaStates"], {"carStateSP", "onroadEventsSP"}, None)
    assert "missing pandaStates" in reason


class TestTranscribeProvenance(OpenpilotTestCase):
  def _meta(self, seg):
    with open(os.path.join(seg, "events.meta.json")) as f:
      return json.load(f)

  def test_stock_route_meta(self, tmp_path):
    seg = _route(tmp_path, "vtbstk03--0123456789", fork=False)
    r = transcribe_events.transcribe_route(seg)
    self.assertFalse(r["mads_monitor"])
    meta = self._meta(seg)
    self.assertEqual(meta["schema"], transcribe_events.SCHEMA_VERSION)
    self.assertFalse(meta["mads_monitor"])
    self.assertEqual(meta["provenance"]["device_type"], "mici")
    self.assertEqual(meta["provenance"]["software"], "stock")
    # idempotent: a second pass is skipped (the schema-2 sidecar is current)
    self.assertTrue(transcribe_events.transcribe_route(seg)["skipped"])

  def test_fork_route_meta(self, tmp_path):
    seg = _route(tmp_path, "vtbfrk02--0123456789", fork=True)
    r = transcribe_events.transcribe_route(seg)
    self.assertTrue(r["mads_monitor"])
    meta = self._meta(seg)
    self.assertTrue(meta["mads_monitor"])
    self.assertEqual(meta["provenance"]["software"], "sunnypilot")
    self.assertEqual(meta["provenance"]["fork_services"], ["carStateSP", "onroadEventsSP"])


class _NeverAliveSubMaster:
  """Just enough SubMaster for run_live: no service ever comes alive (the monitors print their wait banner, as they do
  offroad), and update() raises KeyboardInterrupt (the operator's Ctrl-C) after `stop_after` calls."""

  def __init__(self, services, stop_after=1000):
    self.alive = dict.fromkeys(services, False)
    self.updated = dict.fromkeys(services, False)
    self.n = 0
    self.stop_after = stop_after

  def update(self, timeout):
    if self.n >= self.stop_after:
      raise KeyboardInterrupt
    self.n += 1


class _StepClock:
  """time.monotonic stand-in that advances `step` seconds per call (0.25 is exact in binary, so no drift)."""

  def __init__(self, step=0.25):
    self.t = -step
    self.step = step

  def __call__(self):
    self.t += self.step
    return self.t


class TestLiveOffroadRecheck(OpenpilotTestCase):
  """The live watcher must not only refuse to START off a confirmed-offroad comma: a MADS watcher has nothing to read until
  the car is onroad, so a start-up check alone would let it poll a comma that has since started driving. It re-reads
  IsOffroad about once a second and stops when it is not 1."""

  def setUp(self):
    super().setUp()
    nice = mock.patch.object(live_watch.os, "nice")   # os.nice cannot be undone without privileges: never renice the runner
    nice.start()
    self.addCleanup(nice.stop)

  def _run(self, not_offroad, force=False, stop_after=1000):
    args = argparse.Namespace(mads=True, inertia=False, both=False, replay=None, device=None, timeout=100, force=force)
    monitors = live_watch.build_monitors(args)
    services = sorted({s for m in monitors for s in m.SERVICES})
    sm = self.sm = _NeverAliveSubMaster(services, stop_after)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      rc = live_watch.run_live(args, monitors, services, not_offroad=not_offroad, sm=sm, clock=_StepClock())
    return rc, sm, out.getvalue()

  def test_refuses_to_start_off_a_confirmed_offroad_comma(self):
    with self.assertRaises(SystemExit) as cm:
      self._run(mock.Mock(return_value=True))
    assert "refusing to run" in str(cm.exception)
    self.assertEqual(self.sm.n, 0)                           # never subscribed a single frame

  def test_stops_within_a_second_of_leaving_offroad(self):
    # start-up, then the re-checks at 1 s and 2 s say offroad; the one at 3 s does not
    not_offroad = mock.Mock(side_effect=[False, False, False, True])
    rc, sm, out = self._run(not_offroad)
    self.assertEqual(rc, live_watch.EXIT_NOT_OFFROAD)
    self.assertEqual(not_offroad.call_count, 4)
    self.assertEqual(sm.n, int(3.0 / 0.25))                 # stopped on the update that crossed 3 s, not later
    assert "live_watch stopped: the comma is no longer confirmed offroad" in out

  def test_rechecks_about_once_a_second_while_offroad(self):
    not_offroad = mock.Mock(return_value=False)
    rc, _, out = self._run(not_offroad, stop_after=20)       # 20 updates at 0.25 s = 5 s, then Ctrl-C
    self.assertEqual(rc, 0)
    self.assertEqual(not_offroad.call_count, 1 + 5)          # start-up + one per second
    self.assertTrue(out.rstrip().endswith("live_watch stopped"), out)

  def test_force_skips_both_checks(self):
    not_offroad = mock.Mock(return_value=True)
    rc, sm, _ = self._run(not_offroad, force=True, stop_after=20)
    self.assertEqual(rc, 0)
    self.assertEqual(sm.n, 20)
    not_offroad.assert_not_called()
