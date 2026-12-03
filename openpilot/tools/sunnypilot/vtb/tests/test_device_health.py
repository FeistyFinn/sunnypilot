"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

device_health is per hardware: each route's initData.deviceType picks its thermal bands (96 C ok edge on
the 3X, 100 C on the comma 4), worst-case stats are never pooled across device types, the comma 4's
ambient (intake) sensor is reported, and route dates prefer the first GPS fix over a possibly-unset
device clock.
"""
import os
import pathlib
import tempfile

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
