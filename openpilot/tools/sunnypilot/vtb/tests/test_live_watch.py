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


def _route(tmp_path, name: str, fork: bool) -> str:
  """A 1 s synthetic segment: initData + the stock MADS inputs, plus onroadEventsSP/carStateSP iff fork."""
  init = messaging.new_message("initData")
  init.logMonoTime = 0
  init.initData.deviceType = "mici"
  init.initData.gitRemote = FORK_REMOTE if fork else STOCK_REMOTE
  msgs = [init]
  for i in range(10):
    t = 0.01 + i * 0.1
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
  seg = os.path.join(str(tmp_path), f"{name}--0")
  os.makedirs(seg, exist_ok=True)
  save_log(os.path.join(seg, "rlog.zst"), [m.as_reader() for m in msgs])
  return seg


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
