"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Timeline correctness of the events.jsonl sidecars (transcribe_events.py), found on the comma 4's first fork drive:
  - every segment's initData carries the ROUTE-start logMonoTime, so a segment_summary keyed on the first decoded
    message stamped every segment >= 1 with the route start;
  - under MADS, lateral follows selfdriveStateSP.mads.active, so a sidecar that only records selfdriveState.active
    edges misses MADS-only lateral disengages (4 of 6 on that drive, including the only steering-torque disengage).
"""
import contextlib
import io
import json
import os
import pathlib
import tempfile
from unittest import mock

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import logio, transcribe_events

ROUTE = "vtbtrn01--0123456789"


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _ns(sec: float) -> int:
  return int(round(sec * 1e9))


def _init():
  m = messaging.new_message("initData")
  m.logMonoTime = 0                      # route start, repeated in EVERY segment (as on a real device)
  m.initData.deviceType = "mici"
  m.initData.gitRemote = "https://github.com/example/sunnypilot.git"
  return m


def _at(m, sec: float):
  m.logMonoTime = _ns(sec)
  return m


def _sd(active: bool, sec: float):
  m = messaging.new_message("selfdriveState")
  m.selfdriveState.active = active
  m.selfdriveState.enabled = active
  return _at(m, sec)


def _sd_sp(mads_active: bool, sec: float):
  m = messaging.new_message("selfdriveStateSP")
  m.selfdriveStateSP.mads.active = mads_active
  m.selfdriveStateSP.mads.enabled = mads_active
  return _at(m, sec)


def _cs(sec: float, brake: bool = False, torque: float = 0.0, vego: float = 5.0):
  m = messaging.new_message("carState")
  m.carState.brakePressed = brake
  m.carState.steeringTorque = torque
  m.carState.vEgo = vego
  return _at(m, sec)


def _events(sec: float, names: list[str]):
  m = messaging.new_message("onroadEvents", len(names))
  for i, n in enumerate(names):
    m.onroadEvents[i].name = n
  return _at(m, sec)


def _events_sp(sec: float, names: list[str]):
  m = messaging.new_message("onroadEventsSP")
  evs = m.onroadEventsSP.init("events", len(names))
  for i, n in enumerate(names):
    evs[i].name = n
  return _at(m, sec)


def _write_seg(root, idx: int, msgs) -> str:
  seg = os.path.join(str(root), f"{ROUTE}--{idx}")
  os.makedirs(seg, exist_ok=True)
  save_log(os.path.join(seg, "rlog.zst"), [m.as_reader() for m in [_init(), *msgs]])
  return seg


def _read(seg: str) -> list[dict]:
  with open(os.path.join(seg, "events.jsonl")) as f:
    return [json.loads(line) for line in f]


def _mads_steps(t0: float, n: int, active_from: float, active_until: float, dt: float = 0.1):
  """Selfdrive inactive the whole time; MADS lateral active on [active_from, active_until). One 'step' = carState,
  selfdriveState, onroadEvents?, selfdriveStateSP, onroadEventsSP? in selfdrived's publish order."""
  msgs = []
  for i in range(n):
    t = round(t0 + i * dt, 6)
    msgs += [_cs(t), _sd(False, t + 0.0001), _sd_sp(active_from <= t < active_until, t + 0.0003)]
  return msgs


class TestSegmentSummaryClock(OpenpilotTestCase):
  def test_summary_t_is_each_segments_own_start(self, tmp_path):
    seg0 = _write_seg(tmp_path, 0, [_cs(0.01 + i * 0.1) for i in range(9)])
    seg1 = _write_seg(tmp_path, 1, [_cs(1.01 + i * 0.1) for i in range(9)])
    transcribe_events.transcribe_route(str(tmp_path))
    s0 = [e for e in _read(seg0) if e["event"] == "segment_summary"][0]
    s1 = [e for e in _read(seg1) if e["event"] == "segment_summary"][0]
    self.assertAlmostEqual(s0["t"], 0.01, places=3)
    self.assertAlmostEqual(s1["t"], 1.01, places=3)       # was 0.0: the segment's initData is the route start
    self.assertEqual(s1["mono"], _ns(1.01))


def _step(t: float, mads_active: bool, events=None, events_sp=None, **cs):
  """One selfdrived step in its publish order: carState, selfdriveState, onroadEvents?, selfdriveStateSP, onroadEventsSP?"""
  msgs = [_cs(t, **cs), _sd(False, t + 0.0001)]
  if events is not None:
    msgs.append(_events(t + 0.0002, events))
  msgs.append(_sd_sp(mads_active, t + 0.0003))
  if events_sp is not None:
    msgs.append(_events_sp(t + 0.0004, events_sp))
  return msgs


def _edges(evs):
  return [e for e in evs if e["event"] in ("mads_engage", "mads_disengage")]


class TestMadsLateralEdges(OpenpilotTestCase):
  def test_mads_only_engage_and_disengage_are_transcribed(self, tmp_path):
    seg = _write_seg(tmp_path, 0, _mads_steps(0.0, 10, active_from=0.2, active_until=0.6))
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    self.assertEqual([(e["event"], e["t"]) for e in _edges(evs)], [("mads_engage", 0.2), ("mads_disengage", 0.6)])
    self.assertFalse([e for e in evs if e["event"] in ("engage", "disengage")])   # selfdrive never went active

  def test_new_is_the_same_step_trigger_and_active_the_whole_set(self, tmp_path):
    msgs = [*_step(0.0, True, events=[]), *_step(0.1, True, events=["gasPressedOverride"]), *_step(0.2, True),
            *_step(0.3, False, events=["gasPressedOverride", "steerDisengage"], events_sp=["lkasDisable"]),
            *_step(0.4, False, events=["gasPressedOverride"], events_sp=["silentLkasEnable"])]  # a later step
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"]
    self.assertEqual(len(dis), 1)
    self.assertEqual(dis[0]["new"], ["lkasDisable", "steerDisengage"])                 # persistent gas override is not new
    self.assertEqual(dis[0]["active"], ["gasPressedOverride", "lkasDisable", "steerDisengage"])

  def test_soft_disable_expiry_reports_the_active_set(self, tmp_path):
    # commIssue appears, MADS soft-disables and drops ~later with NO event list published in the edge step (unchanged set)
    msgs = [*_step(0.0, True, events=[]), *_step(0.1, True, events=["commIssue"]),
            *[m for i in range(2, 6) for m in _step(i / 10, True)], *_step(0.6, False)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"][0]
    self.assertEqual(dis["new"], [])
    self.assertEqual(dis["active"], ["commIssue"])

  def test_bunched_steps_do_not_leak_neighbouring_events(self, tmp_path):
    # selfdrived lagging: steps 4 ms apart. Only the edge step's own lists may count as new.
    msgs = [*_step(0.5, True, events=[], events_sp=["pedalPressedAlertOnly"]),
            *_step(0.504, False, events=["steerDisengage"], events_sp=["lkasDisable"]),
            *_step(0.508, False, events=[], events_sp=["silentLkasEnable"])]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"][0]
    self.assertEqual(dis["new"], ["lkasDisable", "steerDisengage"])

  def test_edge_at_a_segment_boundary_keeps_the_next_segments_same_step_events(self, tmp_path):
    seg0 = _write_seg(tmp_path, 0, [m for i in range(4) for m in _step(i / 10, True)] + _step(0.4, False))
    _write_seg(tmp_path, 1, [_events_sp(0.4004, ["lkasDisable"]), *[m for i in range(5, 9) for m in _step(i / 10, False)]])
    transcribe_events.transcribe_route(str(tmp_path))
    dis = [e for e in _read(seg0) if e["event"] == "mads_disengage"]
    self.assertEqual(len(dis), 1)
    self.assertEqual(dis[0]["new"], ["lkasDisable"])                                  # logged in seg 1, same step

  def test_a_missing_segment_does_not_fake_an_edge(self, tmp_path):
    _write_seg(tmp_path, 0, [m for i in range(5) for m in _step(i / 10, True)])
    seg2 = _write_seg(tmp_path, 2, [m for i in range(5) for m in _step(120 + i / 10, False)])   # seg 1 absent
    transcribe_events.transcribe_route(str(tmp_path))
    self.assertEqual(_edges(_read(seg2)), [])

  def test_disengage_records_driver_inputs_at_the_edge(self, tmp_path):
    msgs = [*_step(0.0, True), *_step(0.1, False, brake=True, torque=-1.25, vego=7.5)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"][0]
    self.assertTrue(dis["brake"])
    self.assertAlmostEqual(dis["steer_nm"], -1.25)
    self.assertAlmostEqual(dis["vego"], 7.5)


class TestOffroadRecheck(OpenpilotTestCase):
  """On a comma the transcriber refuses to start unless IsOffroad == 1; an --all backlog then decodes for minutes, so it
  re-checks before every segment and stops the whole run (not just the route) once the comma leaves offroad."""

  def _two_segments(self, root):
    return (_write_seg(root, 0, [_cs(0.01 + i * 0.1) for i in range(9)]),
            _write_seg(root, 1, [_cs(1.01 + i * 0.1) for i in range(9)]))

  def test_route_stops_before_the_next_segment_and_writes_nothing(self, tmp_path):
    seg0, seg1 = self._two_segments(tmp_path)
    not_offroad = mock.Mock(side_effect=[False, True])       # fine before segment 0, not offroad before segment 1
    with self.assertRaises(logio.NotOffroadError) as cm:
      transcribe_events.transcribe_route(str(tmp_path), not_offroad=not_offroad)
    assert os.path.basename(seg1) in str(cm.exception)
    self.assertEqual(not_offroad.call_count, 2)
    for seg in (seg0, seg1):                                 # sidecars land only after the whole route
      self.assertFalse(os.path.exists(os.path.join(seg, "events.jsonl")))

  def test_checks_before_every_segment(self, tmp_path):
    self._two_segments(tmp_path)
    not_offroad = mock.Mock(return_value=False)
    transcribe_events.transcribe_route(str(tmp_path), not_offroad=not_offroad)
    self.assertEqual(not_offroad.call_count, 2)

  def test_main_stops_the_whole_run_with_status_3(self, tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "b").mkdir()
    seg_a = _write_seg(tmp_path / "a", 0, [_cs(0.01 + i * 0.1) for i in range(9)])
    seg_b = _write_seg(tmp_path / "b", 0, [_cs(0.01 + i * 0.1) for i in range(9)])
    # start-up check, route a's segment, then route b's segment finds the comma no longer offroad
    guard = mock.Mock(side_effect=[False, False, True])
    out = io.StringIO()
    with mock.patch.object(logio, "on_comma_and_not_offroad", guard), mock.patch.object(transcribe_events.os, "nice"), \
         contextlib.redirect_stdout(out):
      rc = transcribe_events.main(["--routes", str(tmp_path / "a"), str(tmp_path / "b")])
    self.assertEqual(rc, transcribe_events.EXIT_NOT_OFFROAD)
    self.assertTrue(os.path.exists(os.path.join(seg_a, "events.jsonl")))
    self.assertFalse(os.path.exists(os.path.join(seg_b, "events.jsonl")))
    assert "STOPPED" in out.getvalue()                 # not a per-route SKIP that would carry on
    assert "SKIP" not in out.getvalue()
    assert "stopped: 1 transcribed" in out.getvalue()
