"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

storm_desync_replay feeds a route's MADS button frames (the screen gesture's 0x3DF and the right scroll-wheel tilt's
0x3C2) to carstate_ext and to the panda safety (libsafety), each set up from the route's car start or an override, and
flags every openpilot MADS toggle the panda saw no rising edge for. Checked on a synthetic drive: the route's mapping is
honored (a tilt on Personality is no MADS button, a seat-switch frame is no tilt), an override re-runs the car start
for both sides, and a panda that ignores the tilt (stale firmware) is caught.
"""
import contextlib
import io
import os
import pathlib
import tempfile
from unittest import mock

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import storm_desync_replay

ROUTE = "vtbdsy01--0123456789"
FLAGS_SCREEN_5 = TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER
SAFETY_SCREEN_5 = TeslaSafetyFlagsSP.HAS_VEHICLE_BUS | TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER
FLAGS_TILTS = FLAGS_SCREEN_5 | TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.TILT_LEFT_PERSONALITY | TeslaFlagsSP.TILT_RIGHT_MADS
SAFETY_TILTS = SAFETY_SCREEN_5 | TeslaSafetyFlagsSP.MADS_TILT_RIGHT
# VCLEFT_switchStatus as the car sends it: mux 1 byte 0 = 0x29 at rest; byte 1 0x55 all OFF, 0x59 tilt right ON, 0x56 tilt
# left ON. The same 0x56 on mux 0 is the seat moving back
SWITCH = {"off": bytes([0x29, 0x55, 0, 0, 0, 0, 0, 0]), "right": bytes([0x29, 0x59, 0, 0, 0, 0, 0, 0]),
          "left": bytes([0x29, 0x56, 0, 0, 0, 0, 0, 0]), "seat": bytes([0x00, 0x56, 0, 0, 0, 0, 0, 0])}
SWITCH_AT = {50: "right", 60: "right", 100: "left", 125: "seat"}   # 10 ms ticks: a tilt right, a tilt left, the seat
TOUCH_AT = {150: 5, 200: 5}                                       # a five-finger press, held over two frames


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _at(m, tick: float):
  m.logMonoTime = int(round(tick * 1e7))
  return m


def write_drive(root, flags: int | None, safety: int, switch_len: int = 8) -> str:
  """3 s of a drive at 100 Hz: one CAN batch then one carState per 10 ms tick; 0x3C2 mux 1 at 10 Hz (switch_len bytes),
  0x3DF at 2 Hz"""
  cp = messaging.new_message("carParams")
  cp.carParams.carFingerprint = "TESLA_MODEL_3"
  cp.carParams.init("safetyConfigs", 1)
  cp.carParams.safetyConfigs[0].safetyModel = "tesla"
  msgs = [_at(cp, 0.1)]
  if flags is not None:
    sp = messaging.new_message("carParamsSP")
    sp.carParamsSP.flags = int(flags)
    sp.carParamsSP.safetyParam = int(safety)
    msgs.append(_at(sp, 0.2))
  for tick in range(1, 300):
    frames = []
    if tick % 10 == 0 or tick in SWITCH_AT:
      frames.append((0x3C2, SWITCH[SWITCH_AT.get(tick, "off")][:switch_len]))
    if tick % 50 == 0:
      frames.append((0x3DF, bytes([0, 0, 0, TOUCH_AT.get(tick, 0), 0, 0, 0, 0])))
    can = messaging.new_message("can", len(frames))
    for i, (addr, dat) in enumerate(frames):
      can.can[i].address, can.can[i].dat, can.can[i].src = addr, dat, 1
    msgs += [_at(can, tick), _at(messaging.new_message("carState"), tick + 0.2)]
  seg = os.path.join(str(root), f"{ROUTE}--0")
  os.makedirs(seg, exist_ok=True)
  save_log(os.path.join(seg, "rlog.zst"), [m.as_reader() for m in msgs])
  return seg


def run(seg: str, **overrides) -> storm_desync_replay.ReplayResult:
  res = storm_desync_replay.run([seg], **overrides)
  assert res is not None, "no carParams in the drive"
  return res


class TestStormDesyncReplay(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    # the panda model is a process global: leave it with MADS off and no safety mode, as the next test expects
    safety = libsafety_py.libsafety
    self.addCleanup(safety.set_safety_hooks, CarParams.SafetyModel.noOutput, 0)
    self.addCleanup(safety.set_current_safety_param_sp, 0)
    self.addCleanup(safety.set_mads_params, False, False, False)

  def tearDown(self):
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)
    super().tearDown()

  def counts(self, res):
    return res.lkas, res.personality, res.panda_edges, len(res.lockstep_violations), res.worst_desync

  def test_the_routes_mapping_runs_on_both_sides(self, tmp_path):
    seg = write_drive(tmp_path, FLAGS_TILTS, SAFETY_TILTS)
    res = run(seg)
    assert "screen 5+ fingers, tilt left personality, tilt right mads [from the route" in res.mapping, res.mapping
    # the tilt right (MADS) and the screen press toggle MADS; the tilt left steps the personality; the seat frame is nothing
    self.assertEqual(self.counts(res), (2, 1, 2, 0, 0))
    with contextlib.redirect_stdout(io.StringIO()):
      self.assertEqual(storm_desync_replay.report(res), 0)

  def test_an_override_reruns_the_car_start_for_both_sides(self, tmp_path):
    seg = write_drive(tmp_path, FLAGS_SCREEN_5, SAFETY_SCREEN_5)   # a drive from before the tilt, 0x3C2 on its bus
    self.assertEqual(self.counts(run(seg)), (1, 0, 1, 0, 0))
    res = run(seg, tilt_right="mads")
    assert "tilt right mads [override" in res.mapping, res.mapping
    self.assertEqual(self.counts(res), (2, 0, 2, 0, 0))
    res = run(seg, fingers=0, tilt_left="personality")
    self.assertEqual(self.counts(res), (0, 1, 0, 0, 0))

  def test_a_panda_that_ignores_the_tilt_is_caught(self, tmp_path):
    # stale panda firmware: openpilot toggles MADS on the tilt, the panda never sees a MADS button there
    seg = write_drive(tmp_path, FLAGS_TILTS, SAFETY_TILTS)
    setup = storm_desync_replay.setup_panda
    stale = mock.patch.object(storm_desync_replay, "setup_panda",
                              side_effect=lambda sp, param: setup(sp & ~TeslaSafetyFlagsSP.MADS_TILT_RIGHT, param))
    with stale:
      res = run(seg)
    self.assertEqual(res.lkas, 2)
    self.assertEqual(res.panda_edges, 1)
    self.assertEqual([lkas - edges for _, lkas, edges in res.lockstep_violations], [1])
    self.assertGreaterEqual(res.worst_desync, storm_desync_replay.DESYNC_FAIL_FRAMES)   # 1 s denied until the screen press
    with contextlib.redirect_stdout(io.StringIO()) as out:
      self.assertEqual(storm_desync_replay.report(res), 2)
    assert "LOCKSTEP BROKEN" in out.getvalue()

  def test_a_route_without_carparamssp_replays_the_screen_at_3_fingers(self, tmp_path):
    seg = write_drive(tmp_path, None, 0)
    res = run(seg)
    assert res.mapping.startswith("screen 3+ fingers, tilt left off, tilt right off"), res.mapping
    self.assertEqual(self.counts(res), (1, 0, 1, 0, 0))

  def test_a_short_switch_status_maps_no_tilt(self, tmp_path):
    # the car start sets HAS_SWC_STATUS only for an 8-byte 0x3C2 (and the panda's RX check matches on that length), so
    # a tilt override on a 7-byte switch status maps nothing: replaying it as a MADS tilt would invent a storm
    seg = write_drive(tmp_path, FLAGS_SCREEN_5, SAFETY_SCREEN_5, switch_len=7)
    res = run(seg, tilt_right="mads")
    assert "tilt right off" in res.mapping, res.mapping
    self.assertEqual(self.counts(res), (1, 0, 1, 0, 0))

  def test_no_vehicle_bus_is_not_tested(self, tmp_path):
    # carstate_ext reads no MADS button without HAS_VEHICLE_BUS (no Bus.adas parser), under any override
    seg = write_drive(tmp_path, TeslaFlagsSP.COOP_STEERING, 0)
    for overrides in ({}, {"tilt_right": "mads", "fingers": 5}):
      with self.subTest(**overrides):
        res = run(seg, **overrides)
        assert res.not_tested.startswith("no vehicle bus at car start"), res.not_tested
        self.assertEqual(self.counts(res), (0, 0, 0, 0, 0))
        with contextlib.redirect_stdout(io.StringIO()) as out:
          self.assertEqual(storm_desync_replay.report(res), 1)
        assert "NOT TESTED: no vehicle bus at car start" in out.getvalue(), out.getvalue()
        assert "CLEAN" not in out.getvalue()
