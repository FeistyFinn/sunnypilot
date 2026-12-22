"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink_events turns the rlog's jetlink log lines into per-segment jetlink.jsonl sidecars. The line formats below are
jetlink's own (jetlink_repo at the pinned release): each is formatted here the way cloudlog formats it and must parse
to the right record, and when the submodule is checked out each format must still be in jetlink's source -- a bump
that rewords one fails here instead of silently turning its records into `note`.
"""
import contextlib
import io
import json
import os
import pathlib
import tempfile
import unittest
from unittest import mock

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import jetlink_events as je, logio

ROUTE = "vtbjl001--0123456789"
JETLINK = pathlib.Path(__file__).resolve().parents[5] / "jetlink_repo" / "jetlink" / "openpilot"

# (source file, the format as jetlink logs it -- its first string literal where the source splits one -- sample args,
#  expected record, expected data subset)
FORMATS = (
  ("joining.py", "jetlink: %s, %s; drop %d, lag %d this drive", ("lost jetlink", "port sees no host (cc 0)", 2, 1),
   "hand_back", {"reason": "lost", "port": "port sees no host (cc 0)", "drops": 2, "lags": 1}),
  ("joining.py", "jetlink: %s, %s; drop %d, lag %d this drive", ("jetlink fell behind", "port sees a host (cc 1)", 0, 3),
   "hand_back", {"reason": "behind", "drops": 0, "lags": 3}),
  ("joining.py", "jetlink: %s, %s; drop %d, lag %d this drive", ("jetlink output not finite", "port state unknown", 0, 1),
   "hand_back", {"reason": "not_finite"}),
  ("joining.py", "jetlink: %s, %s; drop %d, lag %d this drive", ("could not bring up the large model", "port state unknown", 1, 0),
   "hand_back", {"reason": "not_up"}),
  ("joining.py", "jetlink: fallback frame %.0f ms: link %.0f, demote %.0f, small model %.0f", (73.4, 41.2, 2.1, 30.0),
   "fallback_frame", {"total_ms": 73, "link_ms": 41, "demote_ms": 2, "small_ms": 30}),
  ("joining.py", "jetlink: large model failed mid-drive, back to the small model", (), "big_failed", {}),
  ("joining.py", "jetlink: large model joined mid-drive, modelV2.big is now true", (), "joined", {}),
  ("joining.py", "jetlink: large model %s, the small model drives from the next", ("held 5 frames in a row",),
   "behind", {"why": "held 5 frames in a row"}),
  ("joining.py", "jetlink: modeld dropped %.2f %% of camera frames behind the large model, ", (0.91,), "drop_behind",
   {"drop_perc": 0.91}),
  ("joining.py", "jetlink: next attempt in %.0f s (failure %d, link held %.0f s, drop %d, lag %d this drive)", (5.0, 4, 61.7, 2, 1),
   "next_attempt", {"delay_s": 5, "failure": 4, "held_s": 62, "drops": 2, "lags": 1}),
  ("joining.py", "jetlink: built the large model state in %.0f ms", (812.4,), "built", {"ms": 812}),
  ("joining.py", "jetlink: link ready, waiting for a window to swap", (), "waiting", {}),
  ("__init__.py", "jetlink load failed", (), "load_failed", {"text": "jetlink load failed"}),
  ("model_state.py", "jetlink: frame %d warp %.1f data %.1f send %.1f wait %.1f ms%s; ", (42, 3.1, 0.4, 1.2, 38.0, ", held (2 so far)"),
   "frame", {"frame": 42, "warp_ms": 3.1, "wait_ms": 38.0, "held": True}),
)
SERVER = "server gpu %.1f queue %.1f total %.1f ms; ffs maxima prepare %.1f read_wait %.1f handoff %.1f ms%s"


def _line(fmt: str, args: tuple) -> str:
  text = fmt % args if args else fmt
  if text.startswith("jetlink: frame "):
    text += SERVER % (20.5, 1.0, 22.0, 0.3, 0.2, 0.1, "")
  return text


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _ns(sec: float) -> int:
  return int(round(sec * 1e9))


def _init():
  m = messaging.new_message("initData")
  m.logMonoTime = 0
  return m


def _log(sec: float, msg, level: str = "WARNING", raw: str | None = None):
  text = raw if raw is not None else json.dumps({"msg": msg, "ctx": {}, "level": level, "levelnum": 30})
  m = messaging.new_message(None, valid=True, logMessage=text)
  m.logMonoTime = _ns(sec)
  return m


def _model(sec: float, big: bool):
  m = messaging.new_message("modelV2")
  m.modelV2.big = big
  m.logMonoTime = _ns(sec)
  return m


def _write_seg(root, idx: int, msgs) -> str:
  seg = os.path.join(str(root), f"{ROUTE}--{idx}")
  os.makedirs(seg, exist_ok=True)
  save_log(os.path.join(seg, "rlog.zst"), [m.as_reader() for m in [_init(), *msgs]])
  return seg


def _read(seg: str) -> list[dict]:
  with open(os.path.join(seg, "jetlink.jsonl")) as f:
    return [json.loads(line) for line in f]


class TestClassify(unittest.TestCase):
  def test_every_jetlink_line_parses_to_its_record(self):
    for _src, fmt, args, record, want in FORMATS:
      with self.subTest(fmt=fmt, args=args):
        got = je.classify(_line(fmt, args))
        assert got is not None, _line(fmt, args)
        name, data = got
        self.assertEqual(name, record)
        for k, v in want.items():
          self.assertEqual(data[k], v, k)

  @unittest.skipUnless(JETLINK.is_dir(), "jetlink_repo is not checked out")
  def test_the_formats_are_still_jetlinks(self):
    for src, fmt, _, _, _ in FORMATS:
      with self.subTest(fmt=fmt):
        assert f'"{fmt}"' in (JETLINK / src).read_text(), fmt
    joining = (JETLINK / "joining.py").read_text()
    for said in je.REASONS:
      assert f"'{said}'" in joining, said
    model_state = (JETLINK / "model_state.py").read_text()
    assert f'"{SERVER}"' in model_state
    for name in ("jetlinkTelemetry", "jetlinkSend"):
      assert f'"{name}"' in model_state, name

  def test_structured_events(self):
    self.assertEqual(je.classify({"event": "jetlinkTelemetry", "dead": False, "gpu_temp": 51.0}),
                     ("telemetry", {"dead": False, "gpu_temp": 51.0}))
    self.assertEqual(je.classify({"event": "jetlink_linklost", "error": True, "big_s": 42.5, "drop_perc": 0.2}),
                     ("linklost", {"error": True, "big_s": 42.5, "drop_perc": 0.2}))
    self.assertEqual(je.classify({"event": "jetlink_ios_reverted", "link_from": 2, "link_to": 1}),
                     ("ios_reverted", {"link_from": 2, "link_to": 1}))
    self.assertIsNone(je.classify({"event": "somethingElse"}))

  def test_link_hold_events(self):
    for event, data, record in (
      ("jetlink_link_held", {"why": "wifi"}, "link_held"), ("jetlink_link_held", {"why": "no_subnet"}, "link_held"),
      ("jetlink_link_released", {"why": "wifi_other"}, "link_released"), ("jetlink_link_released", {"why": "wifi_none"}, "link_released"),
      ("jetlink_link_clash_onroad", {}, "link_clash_onroad"),
      ("jetlink_link_state", {"choice": "ios", "effective": "off", "held": "held", "wifi": "link_subnet", "uptime": 5.1}, "link_state"),
      ("jetlink_link_state", {"choice": "usb", "effective": None, "held": None, "wifi": None, "uptime": 5.0}, "link_state"),
    ):
      with self.subTest(event=event, data=data):
        self.assertEqual(je.classify({"event": event, **data}), (record, data))

  def test_other_lines(self):
    self.assertEqual(je.classify("jetlink: a line jetlink added later"), ("note", {"text": "jetlink: a line jetlink added later"}))
    self.assertEqual(je.classify("jetlink load failed"), ("load_failed", {"text": "jetlink load failed"}))
    self.assertEqual(je.classify("jetlink could not start, no prefix"), ("note", {"text": "jetlink could not start, no prefix"}))
    self.assertIsNone(je.classify("manager: starting jetlinkd"))      # mentions jetlink mid-text: counted as unmatched
    self.assertEqual(je.classify("jetlink_hw: alert failed"), ("error", {"text": "jetlink_hw: alert failed"}))
    self.assertEqual(je.classify("jetlinkd died 1.2 s after it started, starting it again in 5 s"),
                     ("owner_restart", {"ran_s": 1.2, "backoff_s": 5}))
    self.assertIsNone(je.classify("modeld: unrelated"))
    self.assertIsNone(je.classify(None))


class TestDecodeRoute(OpenpilotTestCase):
  def _route(self, root):
    seg0 = _write_seg(root, 0, [
      _model(0.05, False), _log(1.0, {"event": "jetlink_swap", "in_control": False, "small_s": None}, "INFO"),
      _model(1.05, True), _log(2.0, {"event": "jetlinkTelemetry", "dead": False}, "INFO"),
      _log(2.5, "not json", raw="{jetlink but not json"), _log(2.6, "unrelated line")])
    seg1 = _write_seg(root, 1, [
      _model(60.05, True), _log(61.0, _line(*FORMATS[4][1:3])),
      _log(61.1, _line(*FORMATS[0][1:3])),
      _log(61.2, {"event": "jetlink_linklost", "error": True, "big_s": 60.0, "drop_perc": 0.0}, "ERROR"),
      _model(61.25, False)])
    seg2 = _write_seg(root, 2, [_model(120.05, False)])
    return seg0, seg1, seg2

  def test_sidecars_per_segment_on_the_route_clock(self, tmp_path):
    seg0, seg1, seg2 = self._route(tmp_path)
    r = je.decode_route(str(tmp_path))
    self.assertFalse(r["skipped"])
    recs0 = _read(seg0)
    self.assertEqual([x["event"] for x in recs0], ["swap", "telemetry", "segment_summary"])
    self.assertAlmostEqual(recs0[0]["t"], 1.0, places=3)
    self.assertEqual(recs0[0]["data"], {"in_control": False, "small_s": None})
    self.assertEqual(recs0[-1]["unparsed"], 1)
    recs1 = _read(seg1)
    self.assertEqual([x["event"] for x in recs1], ["fallback_frame", "hand_back", "linklost", "segment_summary"])
    self.assertAlmostEqual(recs1[0]["t"], 61.0, places=3)
    self.assertEqual(recs1[1]["data"]["reason"], "lost")
    s1 = recs1[-1]
    self.assertEqual(s1["hand_backs"]["lost"], 1)
    self.assertEqual(s1["fallback_ms"], {"n": 1, "p50": 73.0, "max": 73.0})
    self.assertEqual((s1["model_frames"], s1["big_frames"]), (2, 1))
    self.assertEqual([x["event"] for x in _read(seg2)], ["segment_summary"])     # nothing jetlink: summary only
    with open(os.path.join(seg2, "jetlink.meta.json")) as f:
      meta = json.load(f)
    self.assertEqual(meta["schema"], je.SCHEMA_VERSION)
    self.assertEqual(meta["route_counts"]["counts"], {"swap": 1, "telemetry": 1, "fallback_frame": 1, "hand_back": 1, "linklost": 1})
    self.assertEqual(meta["route_counts"]["big_frames"], 2)

  def test_link_hold_readout(self, tmp_path):
    state = {"event": "jetlink_link_state", "choice": "ios", "effective": "off", "held": "held", "wifi": "link_subnet", "uptime": 5.0}
    _write_seg(tmp_path, 0, [_model(0.05, False), _log(1.0, {"event": "jetlink_link_held", "why": "wifi"}, "INFO"),
                             _log(5.0, state, "INFO")])
    _write_seg(tmp_path, 1, [_log(70.0, {"event": "jetlink_link_released", "why": "wifi_other"}, "INFO"),
                             _log(71.0, {"event": "jetlink_link_clash_onroad"}, "INFO")])
    r = je.decode_route(str(tmp_path))
    counts = r["route_counts"]
    self.assertEqual(counts["counts"], {"link_held": 1, "link_state": 1, "link_released": 1, "link_clash_onroad": 1})
    self.assertEqual(counts["link"], {"started_held": True, "why": "wifi", "choice": "ios", "wifi": "link_subnet"})
    text = je.describe(counts)
    self.assertTrue("link holds 1 / releases 1 / clash onroad 1; started held (wifi)" in text, text)

  def test_link_hold_readout_not_held_and_absent(self):
    def rec(choice, eff, held, mono=1):
      return {"event": "link_state", "mono": mono, "data": {"choice": choice, "effective": eff, "held": held, "wifi": "other"}}
    hold = lambda why, mono: {"event": "link_held", "mono": mono, "data": {"why": why}}  # noqa: E731
    self.assertEqual(je._link_readout([]), {"started_held": None, "why": None})
    self.assertFalse(je._link_readout([rec("ios", "ios", None)])["started_held"])
    self.assertFalse(je._link_readout([rec("ios", None, "checking")])["started_held"])   # undecided is not held
    self.assertFalse(je._link_readout([rec("off", "off", None)])["started_held"])        # the owner's own off is not a hold
    self.assertFalse(je._link_readout([rec("wifi", "off", None)])["started_held"])       # nor the refused choice 3
    self.assertTrue(je._link_readout([rec("ios", "off", "held")])["started_held"])
    self.assertEqual(je._link_readout([rec("ios", "off", "held")])["why"], "no_subnet")  # wifi 'other', no link_held logged
    sub = {"event": "link_state", "mono": 1, "data": {"choice": "ios", "effective": "off", "held": "held", "wifi": "link_subnet"}}
    self.assertEqual(je._link_readout([sub])["why"], "wifi")
    unknown = {"event": "link_state", "mono": 1, "data": {"choice": "ios", "effective": "off", "held": "held", "wifi": None}}
    self.assertIsNone(je._link_readout([unknown])["why"])
    self.assertEqual(je._link_readout([unknown, hold("wifi", 9)])["why"], "wifi")         # no hold before: the route's first
    self.assertIsNone(je._link_readout([rec("ios", "ios", None), hold("wifi", 0)])["why"])  # not held: no why
    self.assertEqual(je._link_readout([hold("wifi", 0), rec("ios", "off", "held", 5), hold("no_subnet", 9)])["why"], "wifi")

  def test_no_jetlink_line_goes_missing(self, tmp_path):
    # jetlink's own exception when it cannot load at all: no "jetlink: " prefix, a traceback in exc_info
    load = json.dumps({"msg": "jetlink load failed", "ctx": {}, "level": "ERROR", "levelnum": 40,
                       "exc_info": "Traceback (most recent call last):\n  File \"x.py\", line 1\nImportError: no module named foo\n"})
    lines = [_log(1.0, None, raw=load),
             _log(1.1, "manager: starting the owner", raw=json.dumps({"msg": "manager: starting jetlinkd", "level": "INFO"})),
             _log(1.2, None, raw=json.dumps({"msg": "plain", "ctx": {"daemon": "jetlinkd"}, "level": "INFO"})),
             _log(1.3, None, raw="{jetlink but not json"),
             _log(1.4, "jetlink: free text"), _log(1.5, "unrelated line")]
    seg = _write_seg(tmp_path, 0, [_model(0.05, False), *lines])
    r = je.decode_route(str(tmp_path))
    recs = _read(seg)
    self.assertEqual([x["event"] for x in recs], ["load_failed", "note", "segment_summary"])
    self.assertEqual(recs[0]["data"], {"text": "jetlink load failed", "exc": "ImportError: no module named foo"})
    self.assertEqual(recs[0]["level"], "ERROR")
    s = recs[-1]
    self.assertEqual((s["unparsed"], s["unmatched"]), (1, 2))
    mention = sum("jetlink" in m.logMessage for m in lines)
    self.assertEqual(len(recs) - 1 + s["unparsed"] + s["unmatched"], mention)
    self.assertEqual(r["route_counts"]["counts"], {"load_failed": 1, "note": 1})
    assert "load-failed 1" in je.describe(r["route_counts"]), je.describe(r["route_counts"])
    assert "unmatched 2" in je.describe(r["route_counts"])

  def test_idempotent(self, tmp_path):
    seg0, _, _ = self._route(tmp_path)
    je.decode_route(str(tmp_path))
    r = je.decode_route(str(tmp_path))
    self.assertTrue(r["skipped"])
    self.assertEqual(r["route_counts"]["hand_backs"]["lost"], 1)
    os.utime(os.path.join(seg0, "rlog.zst"), (1, 1))                 # a re-pulled segment
    self.assertFalse(je.decode_route(str(tmp_path))["skipped"])
    self.assertFalse(je.decode_route(str(tmp_path), force=True)["skipped"])

  def test_stops_before_the_next_segment_and_writes_nothing(self, tmp_path):
    seg0, seg1, _ = self._route(tmp_path)
    not_offroad = mock.Mock(side_effect=[False, True])
    with self.assertRaises(logio.NotOffroadError):
      je.decode_route(str(tmp_path), not_offroad=not_offroad)
    for seg in (seg0, seg1):
      self.assertFalse(os.path.exists(os.path.join(seg, "jetlink.jsonl")))

  def test_main_prints_a_line_and_json_per_route(self, tmp_path):
    self._route(tmp_path)
    out = io.StringIO()
    with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=False), mock.patch.object(je.os, "nice"), \
         contextlib.redirect_stdout(out):
      rc = je.main(["--routes", str(tmp_path), "--json"])
    self.assertEqual(rc, 0)
    text = out.getvalue()
    assert "hand-backs lost 1" in text, text
    line = json.loads([ln for ln in text.splitlines() if ln.startswith("{")][0])
    self.assertEqual(line["route_counts"]["counts"]["linklost"], 1)

  def test_main_refuses_on_a_comma_not_offroad(self, tmp_path):
    with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=True), self.assertRaises(SystemExit):
      je.main(["--routes", str(tmp_path)])


if __name__ == "__main__":
  unittest.main()
