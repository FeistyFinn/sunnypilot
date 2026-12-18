"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

device_health is per hardware: each route's initData.deviceType picks its thermal bands (96 C ok edge on
the 3X, 100 C on the comma 4), worst-case stats are never pooled across device types, the comma 4's
ambient (intake) sensor is reported, and route dates prefer the first GPS fix over a possibly-unset
device clock.
"""
import contextlib
import io
import os
import pathlib
import tempfile
from unittest import mock

import numpy as np

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import device_health as dh
from openpilot.tools.sunnypilot.vtb.vtb_constants import DEVICE_HW, device_hw

GPS_MS = 1_780_000_000_000      # a valid (post-2020) GPS timestamp


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _segment(tmp_path, name, device_type, temps, gps=True, intake=30.0) -> str:
  init = messaging.new_message("initData")
  init.logMonoTime = 0
  init.initData.deviceType = device_type
  init.initData.wallTimeNanos = 1_600_000_000 * 10**9     # a "wrong clock" that GPS must override
  msgs = [init]
  for i, temp in enumerate(temps):
    m = messaging.new_message("deviceState")
    m.logMonoTime = int((i + 1) * 0.5e9)
    m.deviceState.started = True
    m.deviceState.maxTempC = temp
    m.deviceState.intakeTempC = intake
    m.deviceState.cpuTempC = [temp]
    m.deviceState.cpuUsagePercent = [20]
    msgs.append(m)
  if gps:
    g = messaging.new_message("gpsLocationExternal")
    g.logMonoTime = int(0.7e9)
    g.gpsLocationExternal.hasFix = True
    g.gpsLocationExternal.unixTimestampMillis = GPS_MS
    msgs.append(g)
  seg = os.path.join(str(tmp_path), f"{name}--0")
  os.makedirs(seg, exist_ok=True)
  rlog = os.path.join(seg, "rlog.zst")
  save_log(rlog, [m.as_reader() for m in msgs])
  return rlog


def _summary(rlog):
  name, seg, path, arrays, events, manager, ident, err = dh._worker(rlog)
  assert err is None, err
  return dh._route_summary(name, [{"seg": seg, "rlog": path, "arrays": arrays, "events": events,
                                   "manager": manager, "ident": ident, "err": err}])


class TestDeviceHealth(OpenpilotTestCase):
  def test_device_hw_table(self):
    self.assertEqual(device_hw("mici")["ok_max_c"], 100.0)
    self.assertEqual(device_hw("tizi")["ok_max_c"], 96.0)
    self.assertTrue(device_hw("mici")["has_ambient"])
    self.assertFalse(device_hw("tizi")["has_ambient"])
    self.assertIs(device_hw(None), DEVICE_HW["tizi"])            # routes without initData predate the comma 4
    self.assertIs(device_hw("unknown"), DEVICE_HW["tizi"])

  def test_decode_ident_and_cache_roundtrip(self, tmp_path):
    rlog = _segment(tmp_path, "vtbhlt01--0123456789", "mici", [60.0, 70.0])
    arrays, _, _, ident = dh._decode_segment(rlog)
    self.assertEqual(ident["device_type"], "mici")
    self.assertEqual(ident["gps_ms"], GPS_MS)
    self.assertEqual(list(arrays["intakeTempC"]), [30.0, 30.0])
    dh._worker(rlog)                                              # writes the cache
    cached = dh._load_seg_cache(rlog)
    self.assertIsNotNone(cached)
    self.assertEqual(cached[3]["device_type"], "mici")

  def test_report_groups_per_device_type(self, tmp_path):
    mici = _summary(_segment(tmp_path, "vtbhlt02--0123456789", "mici", [97.0, 99.0]))
    tizi = _summary(_segment(tmp_path, "vtbhlt03--0123456789", "tizi", [80.0, 85.0], gps=False))
    self.assertEqual(mici["device_type"], "mici")
    self.assertEqual(mici["date_src"], "gps")
    self.assertEqual(tizi["date_src"], "clock")                  # no GPS fix: the device clock, flagged
    self.assertEqual(mici["intake_p95"], 30.0)
    self.assertNotEqual(tizi["intake_p95"], tizi["intake_p95"])   # NaN: the 3X has no ambient sensor
    rep = dh.build_report([mici, tizi], float("nan"))
    self.assertEqual(set(rep["by_device"]), {"mici", "tizi"})
    self.assertEqual(rep["by_device"]["mici"]["ok_max_c"], 100.0)
    self.assertEqual(rep["by_device"]["tizi"]["ok_max_c"], 96.0)
    # the 99 C comma 4 peak is never reported as the 3X's worst
    self.assertEqual(rep["by_device"]["tizi"]["worst_peak"], 85.0)
    self.assertEqual(rep["by_device"]["mici"]["worst_peak"], 99.0)
    note = dh.build_note(rep)
    assert "100 °C ok→overheated edge" in note
    assert "96 °C ok→overheated edge" in note
    assert "(clock?)" in note


LINK_LOST_RAW = 26   # the fork's bigModelLinkLost ordinal, set by number so the log builds on any tree's schema


def _perf_segment(tmp_path, name, log_name="rlog.zst") -> str:
  """20 s of a drive: 8-core deviceState at 2 Hz (core 7 at 20..58 %), driverStateV2 at 20 Hz with one 3-frame hole at
  15 s (past segment 0's start window), modelV2 at 20 Hz handing over small -> big at 10 s, modeldLagging once and the
  big model's link lost once."""
  init = messaging.new_message("initData")
  init.logMonoTime = 0
  init.initData.deviceType = "mici"
  msgs = [init]
  for i in range(40):
    m = messaging.new_message("deviceState")
    m.logMonoTime = int((i + 1) * 0.5e9)
    m.deviceState.started = True
    m.deviceState.maxTempC = 60.0
    m.deviceState.cpuUsagePercent = [10, 10, 10, 10, 10, 10, 10, 20 + i]
    msgs.append(m)
  for i in range(400):
    if i in (300, 301, 302):                       # a 200 ms hole in driver monitoring, 15 s in
      continue
    m = messaging.new_message("driverStateV2")
    m.logMonoTime = int(i * 0.05e9) + 1
    msgs.append(m)
  for i in range(400):
    m = messaging.new_message("modelV2")
    m.logMonoTime = int(i * 0.05e9) + 2
    big = i >= 200
    m.modelV2.big = big
    m.modelV2.modelExecutionTime = 0.045 if big else 0.020
    m.modelV2.frameDropPerc = 1.0 if i == 300 else 0.0
    msgs.append(m)
  for sec, names in ((1.0, []), (2.0, ["modeldLagging"]), (3.0, [])):
    m = messaging.new_message("onroadEvents", len(names))
    for j, n in enumerate(names):
      m.onroadEvents[j].name = n
    m.logMonoTime = int(sec * 1e9)
    msgs.append(m)
  for sec, raws in ((1.0, []), (15.0, [LINK_LOST_RAW]), (16.0, [LINK_LOST_RAW]), (17.0, [])):
    m = messaging.new_message("onroadEventsSP")
    evs = m.onroadEventsSP.init("events", len(raws))
    for j, r in enumerate(raws):
      evs[j].name = r
    m.logMonoTime = int(sec * 1e9)
    msgs.append(m)
  seg = os.path.join(str(tmp_path), f"{name}--0")
  os.makedirs(seg, exist_ok=True)
  path = os.path.join(seg, log_name)
  save_log(path, [m.as_reader() for m in msgs])
  return path


class TestDeviceHealthPerformance(OpenpilotTestCase):
  def test_cache_schema_3_keeps_the_new_series(self, tmp_path):
    rlog = _perf_segment(tmp_path, "vtbhlt04--0123456789")
    dh._worker(rlog)
    arrays, events, _, ident = dh._load_seg_cache(rlog)
    self.assertEqual(arrays["cpu_cores"].shape, (40, dh.N_CORES))
    self.assertEqual(int(arrays["model_big"].sum()), 200)
    self.assertEqual(len(arrays["dm_t"]), 397)
    self.assertFalse(ident["qlog"])
    self.assertEqual(events["bigModelLinkLost"]["edges"], 1)

  def test_route_performance(self, tmp_path):
    s = _summary(_perf_segment(tmp_path, "vtbhlt05--0123456789"))
    self.assertAlmostEqual(s["cpu7_p50"], float(np.percentile(np.arange(20, 60), 50)), places=3)
    self.assertAlmostEqual(s["cpu7_p95"], float(np.percentile(np.arange(20, 60), 95)), places=3)
    self.assertNotEqual(s["cpu_core_p95"][0], s["cpu7_p95"])
    self.assertAlmostEqual(s["dm_max_gap_ms"], 200.0, places=1)
    self.assertAlmostEqual(s["dm_hz"], 396 / 19.95, places=2)
    self.assertEqual(s["dm_n"], 396)
    self.assertAlmostEqual(s["big_share"], 0.5)
    self.assertAlmostEqual(s["model_big_p50_ms"], 45.0, places=3)
    self.assertAlmostEqual(s["model_small_p99_ms"], 20.0, places=3)
    self.assertAlmostEqual(s["model_drop_max"], 1.0)
    self.assertEqual(s["events"]["modeldLagging"]["edges"], 1)
    self.assertEqual(s["events"]["bigModelLinkLost"], {"edges": 1, "secs": 2.0})

  def test_report_flags_the_dm_gap_and_the_link_loss(self, tmp_path):
    s = _summary(_perf_segment(tmp_path, "vtbhlt06--0123456789"))
    with mock.patch.object(dh, "DM_GAP_MAX_MS", 150.0):
      rep = dh.build_report([s], float("nan"))
    anomalies = "\n".join(rep["anomalies"])
    assert "driver monitoring gap 200 ms" in anomalies, anomalies
    assert "bigModelLinkLost x1" in anomalies, anomalies
    assert "modeldLagging x1" in anomalies, anomalies
    self.assertTrue(rep["by_device"]["mici"]["any_big"])
    note = dh.build_note(rep)
    assert "## Per-route performance" in note
    assert "| DM max gap (ms) | DM start gap (ms) |" in note, note
    assert "| vtbhlt06--0123456789 | 19.8 | 200 | 50 | 40/57 | 50 | 20.0/20.0 | 45.0/45.0 | 0.0/1.0 |" in note, note
    assert "shown as the start gap" in note, note                  # the method says segment 0's start is set apart
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      dh.print_terminal(rep)
    assert "core 7 p50/p95" in out.getvalue()

  def test_a_qlog_has_no_dm_cadence(self, tmp_path):
    s = _summary(_perf_segment(tmp_path, "vtbhlt07--0123456789", log_name="qlog.zst"))
    self.assertTrue(np.isnan(s["dm_hz"]))
    self.assertTrue(np.isnan(s["dm_max_gap_ms"]))
    rep = dh.build_report([s], float("nan"))
    assert not [a for a in rep["anomalies"] if "driver monitoring" in a]


def _dm_segment(tmp_path, name, seg, hole_at_s, hole_frames=7, seconds=20) -> str:
  """`seconds` of driverStateV2 at 20 Hz in segment `seg`, with one gap of hole_frames missing frames (7: 400 ms) starting
  at hole_at_s, and deviceState at 2 Hz"""
  init = messaging.new_message("initData")
  init.logMonoTime = 0
  init.initData.deviceType = "mici"
  msgs = [init]
  for i in range(seconds * 2):
    m = messaging.new_message("deviceState")
    m.logMonoTime = int((i + 1) * 0.5e9)
    m.deviceState.started = True
    m.deviceState.maxTempC = 60.0
    msgs.append(m)
  i0 = round(hole_at_s / 0.05)
  for i in range(seconds * 20):
    if i0 < i < i0 + hole_frames + 1:
      continue
    m = messaging.new_message("driverStateV2")
    m.logMonoTime = int(i * 0.05e9) + 1
    msgs.append(m)
  sd = os.path.join(str(tmp_path), f"{name}--{seg}")
  os.makedirs(sd, exist_ok=True)
  path = os.path.join(sd, "rlog.zst")
  save_log(path, [m.as_reader() for m in msgs])
  return path


class TestDeviceHealthDmStartGap(OpenpilotTestCase):
  """Every drive shows one ~400 ms driver-monitoring gap about 3 s into segment 0, as driver monitoring comes up onroad.
  It is reported as the start gap, so the DM_GAP_MAX_MS check sees only the gaps after segment 0's start window."""

  @staticmethod
  def _dm_anomalies(s):
    return [a for a in dh.build_report([s], float("nan"))["anomalies"] if "driver monitoring" in a]

  def test_segment_0_start_gap_is_reported_not_flagged(self, tmp_path):
    s = _summary(_dm_segment(tmp_path, "vtbhlt08--0123456789", 0, 3.0))
    self.assertAlmostEqual(s["dm_start_gap_ms"], 400.0, places=1)
    self.assertAlmostEqual(s["dm_max_gap_ms"], 50.0, places=1)
    self.assertEqual(s["dm_n"], 392)                              # the rate still counts every frame
    self.assertEqual(self._dm_anomalies(s), [])
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      dh.print_terminal(dh.build_report([s], float("nan")))
    assert "max gap 50 ms start gap 400 ms" in out.getvalue(), out.getvalue()

  def test_the_same_gap_in_a_later_segment_is_flagged(self, tmp_path):
    s = _summary(_dm_segment(tmp_path, "vtbhlt09--0123456789", 1, 3.0))
    self.assertAlmostEqual(s["dm_max_gap_ms"], 400.0, places=1)
    self.assertTrue(np.isnan(s["dm_start_gap_ms"]))               # no segment 0: no start window
    anomalies = self._dm_anomalies(s)
    self.assertEqual(len(anomalies), 1, anomalies)
    assert "driver monitoring gap 400 ms" in anomalies[0], anomalies

  def test_a_segment_0_gap_after_the_start_window_is_flagged(self, tmp_path):
    s = _summary(_dm_segment(tmp_path, "vtbhlt10--0123456789", 0, 15.0))
    self.assertAlmostEqual(s["dm_max_gap_ms"], 400.0, places=1)
    self.assertAlmostEqual(s["dm_start_gap_ms"], 50.0, places=1)
    assert "driver monitoring gap 400 ms" in "\n".join(self._dm_anomalies(s))

  def test_a_long_start_gap_is_a_dm_outage(self, tmp_path):
    # a 5 s gap in segment 0's start window is no start-up transient (408-441 ms on every drive): driver monitoring was
    # out. Over a minute the rate stays above DM_HZ_MIN, so only the start-gap bound sees it
    s = _summary(_dm_segment(tmp_path, "vtbhlt12--0123456789", 0, 2.0, hole_frames=99, seconds=60))
    self.assertGreater(s["dm_hz"], dh.DM_HZ_MIN)
    self.assertAlmostEqual(s["dm_start_gap_ms"], 5000.0, places=1)
    self.assertAlmostEqual(s["dm_max_gap_ms"], 50.0, places=1)
    anomalies = self._dm_anomalies(s)
    self.assertEqual(len(anomalies), 1, anomalies)
    assert "driver monitoring start gap 5000 ms > 1000 ms (segment 0's first 10 s)" in anomalies[0], anomalies

  def test_a_gap_crossing_the_window_edge_is_a_start_gap(self, tmp_path):
    # starts inside the window (9.8 s), ends after it: still the start-up, so it is the start gap
    s = _summary(_dm_segment(tmp_path, "vtbhlt11--0123456789", 0, 9.8))
    self.assertAlmostEqual(s["dm_start_gap_ms"], 400.0, places=1)
    self.assertAlmostEqual(s["dm_max_gap_ms"], 50.0, places=1)
