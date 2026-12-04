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
import json
import os
import pathlib
import tempfile

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import transcribe_events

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


class TestMadsLateralEdges(OpenpilotTestCase):
  def test_mads_only_engage_and_disengage_are_transcribed(self, tmp_path):
    seg = _write_seg(tmp_path, 0, _mads_steps(0.0, 10, active_from=0.2, active_until=0.6))
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    mads = [(e["event"], e["t"]) for e in evs if e["event"] in ("mads_engage", "mads_disengage")]
    self.assertEqual(mads, [("mads_engage", 0.2), ("mads_disengage", 0.6)])   # t is rounded to ms like every event
    self.assertFalse([e for e in evs if e["event"] in ("engage", "disengage")])   # selfdrive never went active

  def test_disengage_cause_includes_the_same_step_onroad_events(self, tmp_path):
    # onroadEvents is published BEFORE selfdriveStateSP in a step, onroadEventsSP AFTER it: both belong to the edge.
    msgs = _mads_steps(0.0, 10, active_from=0.2, active_until=0.6)
    msgs += [_events(0.6002, ["steerDisengage"]), _events_sp(0.6004, ["lkasDisable"]),
             _events_sp(0.9004, ["silentLkasEnable"])]                            # a later step: not part of the edge
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"]
    self.assertEqual(len(dis), 1)
    self.assertEqual(dis[0]["cause"], ["lkasDisable", "steerDisengage"])

  def test_edge_at_a_segment_boundary_survives_the_next_segments_events(self, tmp_path):
    # the edge's same-step cause window is still open when seg 0 ends; seg 1's first onroadEvents must not trip on it
    _write_seg(tmp_path, 0, _mads_steps(0.0, 5, active_from=0.0, active_until=0.4))
    seg1 = _write_seg(tmp_path, 1, [_events_sp(0.4004, ["lkasDisable"]), *_mads_steps(0.5, 5, active_from=9, active_until=9)])
    transcribe_events.transcribe_route(str(tmp_path))
    self.assertTrue(_read(seg1))

  def test_disengage_records_driver_inputs_at_the_edge(self, tmp_path):
    msgs = [_cs(0.0), _sd(False, 0.0001), _sd_sp(True, 0.0003),
            _cs(0.1, brake=True, torque=-1.25, vego=7.5), _sd(False, 0.1001), _sd_sp(False, 0.1003)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"][0]
    self.assertTrue(dis["brake"])
    self.assertAlmostEqual(dis["steer_nm"], -1.25)
    self.assertAlmostEqual(dis["vego"], 7.5)
