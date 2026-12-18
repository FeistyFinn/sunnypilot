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

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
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


# --- schema 4: the big driving model, SP events by number, the alert history, model / DM rollups ---------------------

LINK_LOST_RAW = 26      # the fork's bigModelLinkLost ordinal: set by number, so these logs build on any tree's schema


def _model(sec: float, big: bool, exec_ms: float = 30.0, drop: float = 0.0):
  m = messaging.new_message("modelV2")
  m.modelV2.big = big
  m.modelV2.modelExecutionTime = exec_ms / 1e3
  m.modelV2.frameDropPerc = drop
  return _at(m, sec)


def _dm(sec: float):
  return _at(messaging.new_message("driverStateV2"), sec)


def _sp_raw(sec: float, raws: list[int]):
  m = messaging.new_message("onroadEventsSP")
  evs = m.onroadEventsSP.init("events", len(raws))
  for i, r in enumerate(raws):
    evs[i].name = r
  return _at(m, sec)


def _sd_full(sec: float, enabled: bool = False, alert: str = "", text1: str = ""):
  m = messaging.new_message("selfdriveState")
  m.selfdriveState.enabled = enabled
  m.selfdriveState.active = enabled
  m.selfdriveState.alertType = alert
  m.selfdriveState.alertText1 = text1
  return _at(m, sec)


def _mads(sec: float, enabled: bool, active: bool, state: str):
  m = messaging.new_message("selfdriveStateSP")
  m.selfdriveStateSP.mads.enabled = enabled
  m.selfdriveStateSP.mads.active = active
  m.selfdriveStateSP.mads.state = state
  return _at(m, sec)


def _log(sec: float, text: str):
  return _at(messaging.new_message(None, valid=True, logMessage=text), sec)


class TestBigModelEvents(OpenpilotTestCase):
  def test_big_model_edges_carry_who_was_in_control(self, tmp_path):
    msgs = [_cs(0.0, vego=12.0), _mads(0.001, True, True, "enabled"), _model(0.05, False, 25.0),
            _model(0.10, True, 48.0, 0.5),                                     # swap in under MADS lateral
            _mads(0.12, True, False, "paused"), _model(0.15, False, 26.0)]     # hand back while MADS waits paused
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    edges = [e for e in _read(seg) if e["event"].startswith("big_model_o")]
    self.assertEqual([e["event"] for e in edges], ["big_model_on", "big_model_off"])
    on, off = edges
    self.assertTrue(on["engaged"])
    self.assertTrue(on["in_control"])
    self.assertEqual(on["mads"], "enabled")
    self.assertAlmostEqual(on["vego"], 12.0)
    self.assertAlmostEqual(on["exec_ms"], 48.0, places=1)
    self.assertAlmostEqual(on["drop_perc"], 0.5, places=2)
    self.assertFalse(off["engaged"])          # paused MADS: not steering...
    self.assertTrue(off["in_control"])        # ...but still in control, the rule the swap waits on
    self.assertEqual(off["mads"], "paused")

  def test_a_route_that_starts_big_is_an_edge_but_a_missing_segment_is_not(self, tmp_path):
    seg0 = _write_seg(tmp_path, 0, [_model(0.05, True), _model(0.10, True)])
    seg2 = _write_seg(tmp_path, 2, [_model(120.05, False), _model(120.10, False)])   # seg 1 absent
    transcribe_events.transcribe_route(str(tmp_path))
    self.assertEqual([e["event"] for e in _read(seg0) if e["event"].startswith("big_model_o")], ["big_model_on"])
    self.assertEqual([e for e in _read(seg2) if e["event"].startswith("big_model_o")], [])

  def test_a_first_local_segment_after_0_seeds_the_big_state_from_its_first_frame(self, tmp_path):
    # segments 0-2 were never pulled: the big model may have taken over in one of them, so its first big frame here is
    # the state the route was already in, not a take-over; the hand-back later in the same segment is a real edge
    seg3 = _write_seg(tmp_path, 3, [_model(180.05, True), _model(180.10, True), _model(180.15, False)])
    transcribe_events.transcribe_route(str(tmp_path))
    self.assertEqual([e["event"] for e in _read(seg3) if e["event"].startswith("big_model_o")], ["big_model_off"])
    with open(os.path.join(seg3, "events.meta.json")) as f:
      big = json.load(f)["big_model"]
    self.assertEqual((big["edges"], big["off"]), (1, 1))

  def test_a_first_local_segment_after_0_does_not_fake_event_onsets(self, tmp_path):
    seg3 = _write_seg(tmp_path, 3, [_events(180.1, ["bigModelLoading"]), _events(181.1, [])])
    transcribe_events.transcribe_route(str(tmp_path))
    names = [e["event"] for e in _read(seg3) if e["event"].startswith("big_model")]
    self.assertEqual(names, ["big_model_loading_end"])          # held since before this segment: an end, no onset
    self.assertEqual([e for e in _read(seg3) if e["event"] == "segment_summary"][0]["big_model"]["big_model_loading"], 0)

  def test_link_lost_by_number_with_its_end_and_raw_sp_history(self, tmp_path):
    msgs = [_mads(0.0, True, True, "enabled"), _sp_raw(0.1, []), _sp_raw(0.2, [LINK_LOST_RAW]),
            _mads(0.25, False, False, "disabled"), _sp_raw(5.2, [])]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    lost = [e for e in evs if e["event"] == "big_model_link_lost"]
    self.assertEqual(len(lost), 1)
    self.assertTrue(lost[0]["in_control"])
    end = [e for e in evs if e["event"] == "big_model_link_lost_end"]
    self.assertEqual(len(end), 1)
    self.assertAlmostEqual(end[0]["dur_s"], 5.0, places=3)
    hist = [e for e in evs if e["event"] == "sp_events"]
    self.assertEqual([h["raw"] for h in hist], [[LINK_LOST_RAW], []])
    self.assertEqual(hist[0]["names"], ["bigModelLinkLost"])
    summary = [e for e in evs if e["event"] == "segment_summary"][0]
    self.assertEqual(summary["big_model"]["big_model_link_lost"], 1)

  def test_an_sp_number_this_tree_does_not_name_is_kept_not_fatal(self, tmp_path):
    # a drive logged by a newer tree: str(e.name) raises on this number. Every MADS service is logged first, so the
    # storm check (which reads each SP event's name) runs over it too
    alive = [_at(messaging.new_message("pandaStates", 1), 0.01), _cs(0.02), _at(messaging.new_message("carControl"), 0.03),
             _sd(False, 0.04), _events_sp(0.05, [])]
    msgs = [*alive, _mads(0.06, True, True, "enabled"), _sp_raw(0.1, [999, 1])]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    with open(os.path.join(seg, "events.meta.json")) as f:
      self.assertTrue(json.load(f)["mads_monitor"])
    hist = [e for e in _read(seg) if e["event"] == "sp_events"]
    self.assertEqual(hist[0]["raw"], [1, 999])
    self.assertEqual(hist[0]["names"], ["lkasDisable", "sp999"])

  def test_native_big_model_events_and_their_ends(self, tmp_path):
    msgs = [_events(0.1, []), _events(0.2, ["bigModelLoading"]), _events(5.2, []),
            _events(6.0, ["bigModelFailed"]), _sp_raw(6.5, []), _events_sp(7.0, ["bigModelReady"]), _events_sp(7.01, [])]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    names = [e["event"] for e in evs if e["event"].startswith(("big_model", "modeld"))]
    self.assertEqual(names, ["big_model_loading", "big_model_loading_end", "big_model_failed", "big_model_ready"])
    self.assertAlmostEqual([e for e in evs if e["event"] == "big_model_loading_end"][0]["dur_s"], 5.0, places=3)
    self.assertEqual([e for e in evs if e["event"] == "segment_summary"][0]["big_model"],
                     {"big_model_loading": 1, "big_model_failed": 1, "modeld_lagging": 0, "big_model_ready": 1,
                      "big_model_link_lost": 0})

  def test_alert_history_records_the_devices_own_alert_names(self, tmp_path):
    msgs = [_sd_full(0.0), _sd_full(0.1, True, "bigModelLinkLost/softDisable", "Big Model Link Lost"),
            _sd_full(0.2, True, "bigModelLinkLost/softDisable", "Big Model Link Lost"), _sd_full(3.1)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    alerts = [(e["type"], e["text1"]) for e in _read(seg) if e["event"] == "alert"]
    self.assertEqual(alerts, [("bigModelLinkLost/softDisable", "Big Model Link Lost"), ("", "")])

  def test_alert_history_restarts_after_a_missing_segment(self, tmp_path):
    lost = ("bigModelLinkLost/softDisable", "Big Model Link Lost")
    _write_seg(tmp_path, 0, [_sd_full(0.0), _sd_full(0.1, True, *lost)])
    # seg 1 absent: the alert may have ended and come back in it, so the one in force at seg 2's start is written again
    seg2 = _write_seg(tmp_path, 2, [_sd_full(120.0, True, *lost), _sd_full(120.1, True, *lost), _sd_full(121.0)])
    seg4 = _write_seg(tmp_path, 4, [_sd_full(240.0), _sd_full(240.1)])      # seg 3 absent: no alert is state too
    transcribe_events.transcribe_route(str(tmp_path))
    alerts = [(e["type"], e["text1"], e["t"]) for e in _read(seg2) if e["event"] == "alert"]
    self.assertEqual(alerts, [(*lost, 120.0), ("", "", 121.0)])
    self.assertEqual([(e["type"], e["t"]) for e in _read(seg4) if e["event"] == "alert"], [("", 240.0)])

  def test_mads_edge_keeps_the_sp_numbers(self, tmp_path):
    msgs = [*_step(0.0, True, events=[]), _sp_raw(0.05, [LINK_LOST_RAW]), *_step(0.1, False)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    dis = [e for e in _read(seg) if e["event"] == "mads_disengage"][0]
    self.assertEqual(dis["active_sp_raw"], [LINK_LOST_RAW])
    assert "bigModelLinkLost" in dis["active"], dis


class TestModelAndDmSummary(OpenpilotTestCase):
  def test_model_timing_splits_big_and_small_and_dm_cadence(self, tmp_path):
    models = [_model(0.05 * i, i >= 10, 50.0 if i >= 10 else 20.0, float(i % 3)) for i in range(20)]
    dm_times = [0.05 * i for i in range(20) if i != 7]          # one missed driverStateV2: a 100 ms gap
    seg = _write_seg(tmp_path, 0, [*models, *[_dm(t) for t in dm_times]])
    transcribe_events.transcribe_route(seg)
    s = [e for e in _read(seg) if e["event"] == "segment_summary"][0]
    self.assertEqual(s["model"]["n"], 20)
    self.assertEqual(s["model"]["big"], 10)
    self.assertAlmostEqual(s["model"]["exec_ms"]["big"]["p50"], 50.0, places=1)
    self.assertAlmostEqual(s["model"]["exec_ms"]["small"]["p99"], 20.0, places=1)
    self.assertEqual(s["model"]["drop"]["max"], 2.0)
    self.assertEqual(s["dm"]["n"], 19)
    self.assertAlmostEqual(s["dm"]["max_gap_ms"], 100.0, places=1)
    self.assertAlmostEqual(s["dm"]["hz"], 18 / 0.95, places=1)

  def test_a_segment_without_model_or_dm_reads_as_none(self, tmp_path):
    seg = _write_seg(tmp_path, 0, [_cs(0.01)])
    transcribe_events.transcribe_route(seg)
    s = [e for e in _read(seg) if e["event"] == "segment_summary"][0]
    self.assertEqual(s["model"]["n"], 0)
    self.assertIsNone(s["model"]["exec_ms"]["big"]["p50"])
    self.assertEqual(s["dm"], {"n": 0, "hz": None, "max_gap_ms": None})


class TestBigModelProvenance(OpenpilotTestCase):
  def test_meta_counts_the_route_and_json_prints_it(self, tmp_path):
    seg0 = _write_seg(tmp_path, 0, [_model(0.05, False), _model(0.10, True), _log(0.2, '{"msg": "jetlink: link ready"}'),
                                    _log(0.3, '{"msg": "unrelated"}')])
    _write_seg(tmp_path, 1, [_model(60.05, True), _sp_raw(60.1, [LINK_LOST_RAW]), _model(60.2, False)])
    transcribe_events.transcribe_route(str(tmp_path))
    with open(os.path.join(seg0, "events.meta.json")) as f:
      meta = json.load(f)
    self.assertEqual(meta["schema"], 5)
    self.assertEqual(meta["big_model"], {"model_frames": 4, "frames": 2, "edges": 2, "off": 1, "off_in_control": 0,
                                         "off_engaged": 0, "loading": 0, "failed": 0, "link_lost": 1,
                                         "jetlink_log_lines": 1})
    out = io.StringIO()
    with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=False), \
         mock.patch.object(transcribe_events.os, "nice"), contextlib.redirect_stdout(out):
      rc = transcribe_events.main(["--routes", str(tmp_path), "--json"])
    self.assertEqual(rc, 0)
    line = json.loads([ln for ln in out.getvalue().splitlines() if ln.startswith("{")][0])
    self.assertEqual(line["big_model"]["frames"], 2)
    self.assertEqual(line["schema"], 5)
    self.assertEqual([e["event"] for e in line["big_model_events"]], ["big_model_on", "big_model_link_lost", "big_model_off"])
    self.assertEqual(line["big_model_events_more"], 0)
    evs, more = transcribe_events.route_big_model_events(str(tmp_path), limit=1)
    self.assertEqual((len(evs), more), (1, 2))

  def test_hand_back_counts_stay_exact_past_the_record_cap(self, tmp_path):
    # a flaky link: every cycle writes several big_model_* records, so the --json list caps long before the cycles end
    msgs = [_cs(0.0, vego=20.0), _mads(0.001, True, True, "enabled")]
    for i in range(40):
      t0 = 1.0 + i
      msgs += [_model(t0, True), _model(t0 + 0.05, True)]
      if i % 2:
        msgs += [_mads(t0 + 0.1, True, False, "paused"), _model(t0 + 0.15, False), _mads(t0 + 0.2, True, True, "enabled")]
      elif i % 4 == 0:
        msgs += [_mads(t0 + 0.1, False, False, "disabled"), _model(t0 + 0.15, False), _mads(t0 + 0.2, True, True, "enabled")]
      else:
        msgs += [_model(t0 + 0.15, False)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    bm = transcribe_events.route_meta(seg)["big_model"]
    self.assertEqual((bm["edges"], bm["off"]), (80, 40))
    self.assertEqual(bm["off_in_control"], 30)      # 20 paused (in control, not steering) + 10 engaged
    self.assertEqual(bm["off_engaged"], 10)
    evs, more = transcribe_events.route_big_model_events(seg, limit=50)
    self.assertEqual((len(evs), more), (50, 30))
    self.assertLess(sum(e["event"] == "big_model_off" and e["in_control"] for e in evs), bm["off_in_control"])

  def test_an_older_schema_sidecar_is_redone(self, tmp_path):
    seg = _write_seg(tmp_path, 0, [_cs(0.01)])
    transcribe_events.transcribe_route(seg)
    rlog = os.path.join(seg, "rlog.zst")
    self.assertTrue(transcribe_events._seg_current(rlog))
    with open(os.path.join(seg, "events.meta.json")) as f:
      meta = json.load(f)
    meta["schema"] = 4
    with open(os.path.join(seg, "events.meta.json"), "w") as f:
      json.dump(meta, f)
    self.assertFalse(transcribe_events._seg_current(rlog))


# --- schema 5: the MADS button behind each lkas tap (the screen gesture or a right scroll-wheel tilt) -------------------

FLAGS_TILT_RIGHT_MADS = (TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER |
                         TeslaFlagsSP.TILT_LEFT_PERSONALITY | TeslaFlagsSP.TILT_RIGHT_MADS)
TOUCH_0, TOUCH_5 = bytes([0, 0, 0, 0, 0, 0, 0, 0]), bytes([0, 0, 0, 5, 0, 0, 0, 0])
# VCLEFT_switchStatus as the car sends it: byte 0 = 0x29 at rest on mux 1; byte 1 0x55 all OFF, 0x59 tilt right ON,
# 0x56 tilt left ON. The same 0x56 on mux 0 is the seat moving back
SWITCH_OFF, TILT_RIGHT_ON, TILT_LEFT_ON = (bytes([0x29, b, 0, 0, 0, 0, 0, 0]) for b in (0x55, 0x59, 0x56))
SEAT_BACK = bytes([0x00, 0x56, 0, 0, 0, 0, 0, 0])


def _can(sec: float, frames: list[tuple[int, bytes]], bus: int = 1):
  m = messaging.new_message("can", len(frames))
  for i, (addr, dat) in enumerate(frames):
    m.can[i].address = addr
    m.can[i].dat = dat
    m.can[i].src = bus
  return _at(m, sec)


def _cs_press(sec: float, button: str = "lkas"):
  m = messaging.new_message("carState")
  events = m.carState.init("buttonEvents", 2)
  for be, pressed in zip(events, (True, False), strict=True):
    be.type = button
    be.pressed = pressed
  return _at(m, sec)


def _car_params_sp(sec: float, flags: int):
  m = messaging.new_message("carParamsSP")
  m.carParamsSP.flags = int(flags)
  return _at(m, sec)


def _panda(sec: float, lateral: bool):
  m = messaging.new_message("pandaStates", 1)
  m.pandaStates[0].safetyModel = "tesla"
  m.pandaStates[0].controlsAllowed = lateral
  m.pandaStates[0].controlsAllowedLateral = lateral
  return _at(m, sec)


def _mads_alive():
  return [_panda(0.01, False), _cs(0.02), _at(messaging.new_message("carControl"), 0.03), _sd(False, 0.04), _events_sp(0.05, [])]


class TestLkasSource(OpenpilotTestCase):
  def test_each_tap_names_its_mads_button(self, tmp_path):
    msgs = [*_mads_alive(), _car_params_sp(0.06, FLAGS_TILT_RIGHT_MADS), _can(0.1, [(0x3DF, TOUCH_0), (0x3C2, SWITCH_OFF)]),
            _can(1.0, [(0x3DF, TOUCH_5)]), _cs_press(1.003), _panda(1.05, True), _panda(1.5, False),   # the screen gesture
            _can(1.6, [(0x3DF, TOUCH_0)]),
            _can(2.0, [(0x3C2, TILT_RIGHT_ON)]), _cs_press(2.003), _can(2.1, [(0x3C2, SWITCH_OFF)]),  # the tilt on MADS
            _can(2.5, [(0x3C2, TILT_LEFT_ON)]), _cs_press(2.503, "gapAdjustCruise"),                    # Personality
            _can(3.0, [(0x3C2, SEAT_BACK)]), _cs_press(3.003)]   # an lkas with only a seat frame before it
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    self.assertEqual([(e["t"], e["n"], e["source"]) for e in evs if e["event"] == "mads_lkas"],
                     [(1.003, 1, "screen"), (2.003, 1, "tilt"), (3.003, 1, "unknown")])
    grant = [e for e in evs if e["event"] == "mads_grant"]
    self.assertEqual([(g["kind"], g["source"]) for g in grant], [("lkas", "screen")])
    timeout = [e for e in evs if e["event"] == "mads_grant_timeout"]
    self.assertEqual([(e["kind"], e["source"]) for e in timeout], [("lkas", "tilt")])   # never granted: no panda in the log
    mads = [e for e in evs if e["event"] == "segment_summary"][0]["mads"]
    self.assertEqual(mads["lkas_taps"], 3)
    self.assertEqual(mads["lkas_sources"], {"screen": 1, "tilt": 1, "unknown": 1})

  def test_a_drive_before_the_tilt_credits_only_the_screen(self, tmp_path):
    # flags with no tilt mapped: a tilt frame before an lkas tap is not its source
    flags = TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER
    msgs = [*_mads_alive(), _car_params_sp(0.06, flags), _can(1.0, [(0x3C2, TILT_RIGHT_ON), (0x3DF, TOUCH_5)]), _cs_press(1.003),
            _can(2.0, [(0x3C2, SWITCH_OFF), (0x3DF, TOUCH_0)]), _can(3.0, [(0x3C2, TILT_RIGHT_ON)]), _cs_press(3.003)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    self.assertEqual([e["source"] for e in _read(seg) if e["event"] == "mads_lkas"], ["screen", "unknown"])

  def test_frames_on_another_bus_are_not_a_source(self, tmp_path):
    msgs = [*_mads_alive(), _car_params_sp(0.06, FLAGS_TILT_RIGHT_MADS), _can(1.0, [(0x3DF, TOUCH_5)], bus=0), _cs_press(1.003)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    self.assertEqual([e["source"] for e in _read(seg) if e["event"] == "mads_lkas"], ["unknown"])

  def test_taps_before_the_mads_services_are_alive_are_not_written(self, tmp_path):
    # the lkas count is gated on the MADS services like every MADS counter, so mads_lkas and lkas_taps always agree
    msgs = [_can(1.0, [(0x3DF, TOUCH_5)]), _cs_press(1.003)]
    seg = _write_seg(tmp_path, 0, msgs)
    transcribe_events.transcribe_route(seg)
    evs = _read(seg)
    self.assertEqual([e for e in evs if e["event"] == "mads_lkas"], [])
    self.assertEqual([e for e in evs if e["event"] == "segment_summary"][0]["mads"]["lkas_sources"], {})

  def test_a_missing_segment_forgets_the_levels(self, tmp_path):
    # the tilt is held at the end of segment 0 and segment 1 is missing: whether it was released in between is unknown,
    # so the first frame after the gap may be the press behind the tap that follows it
    _write_seg(tmp_path, 0, [*_mads_alive(), _car_params_sp(0.06, FLAGS_TILT_RIGHT_MADS), _can(1.0, [(0x3C2, TILT_RIGHT_ON)])])
    seg2 = _write_seg(tmp_path, 2, [*_mads_alive(), _can(120.0, [(0x3C2, TILT_RIGHT_ON)]), _cs_press(120.003)])
    transcribe_events.transcribe_route(str(tmp_path))
    self.assertEqual([e["source"] for e in _read(seg2) if e["event"] == "mads_lkas"], ["tilt"])
