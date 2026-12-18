"""Tests for the shared VTB log-parse + signal-cache layer (openpilot/tools/sunnypilot/vtb/logio.py).

Unlike test_fit_steer_inertia.py (which mocks at the numpy-dict level), these exercise the real
rlog -> arrays path: a synthetic rlog is built with save_log()/new_message() and read back through
resolve_segments -> read_signals -> signals.npz cache, plus the fit/analyze_shadow load_route adapters.
"""
import importlib
import inspect
import json
import os
import pathlib
import sys
import tempfile
from unittest import mock

import numpy as np

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.tools.lib.logreader import save_log
from openpilot.tools.sunnypilot.vtb import device_profile, logio
from openpilot.tools.sunnypilot.vtb import fit_steer_inertia as fit
from openpilot.tools.sunnypilot.vtb import analyze_shadow as shadow

# Synthetic carState frames at 100 Hz (t in seconds); tau/rate/angle/vego/pressed known per frame.
_CS_T = [0.00, 0.01, 0.02, 0.03]
_TAU = [1.0, 2.0, 3.0, 4.0]
_RATE = [10.0, 20.0, 30.0, 40.0]
_ANGLE = [5.0, 6.0, 7.0, 8.0]
_VEGO = [11.0, 12.0, 13.0, 14.0]
_PRESSED = [False, True, False, True]
# carControl frames (latActive) and carStateSP frames on their own clocks.
_CC_T = [0.005, 0.025]
_CC_LAT = [True, False]
_SP_T = [0.012, 0.022, 0.032]
_SP_COOP = [True, True, False]
_SP_ALPHA = [0.1, 0.2, 0.3]
_SP_TAUI = [0.4, 0.5, 0.6]
_SP_TAUINT = [0.7, 0.8, 0.9]


def tmp_path():
  with tempfile.TemporaryDirectory() as d:
    yield pathlib.Path(d)


def _ns(sec: float) -> int:
  return int(round(sec * 1e9))


def _write_profile(tmp_path, roots: dict, dongles: dict | None = None, types: dict | None = None) -> str:
  """A synthetic device-profile file {name: root}; the first name is the default."""
  devs = {}
  for n, r in roots.items():
    devs[n] = {"log_root": str(r), "dongle_id": (dongles or {}).get(n), "device_type": (types or {}).get(n)}
  path = os.path.join(str(tmp_path), "devices.json")
  with open(path, "w") as f:
    json.dump({"default": next(iter(roots)), "devices": devs}, f)
  return path


def _init_msg(device_type="mici", git_remote="https://github.com/commaai/openpilot.git"):
  m = messaging.new_message("initData")
  m.logMonoTime = 0
  m.initData.deviceType = device_type
  m.initData.gitRemote = git_remote
  m.initData.gitBranch = "test-branch"
  m.initData.dongleId = "0123456789abcdef"
  m.initData.wallTimeNanos = 1_700_000_000 * 10**9
  return m


def _build_route(tmp_path, route="vtbtest01--0123456789", seg=0, extra=None, sp=True) -> str:
  """Write a synthetic <route>--<seg>/rlog.zst under tmp_path; return the segment dir.
  extra = more messages to include; sp=False drops the sunnypilot-only carStateSP frames."""
  msgs = list(extra or [])
  for t, tau, rate, angle, v, pressed in zip(_CS_T, _TAU, _RATE, _ANGLE, _VEGO, _PRESSED, strict=True):
    m = messaging.new_message("carState")
    m.logMonoTime = _ns(t)
    m.carState.steeringTorque = tau
    m.carState.steeringRateDeg = rate
    m.carState.steeringAngleDeg = angle
    m.carState.vEgo = v
    m.carState.steeringPressed = pressed
    msgs.append(m)
  for t, lat in zip(_CC_T, _CC_LAT, strict=True):
    m = messaging.new_message("carControl")
    m.logMonoTime = _ns(t)
    m.carControl.latActive = lat
    msgs.append(m)
  for t, coop, al, ti, tint in zip(_SP_T, _SP_COOP, _SP_ALPHA, _SP_TAUI, _SP_TAUINT, strict=True):
    if not sp:
      break
    m = messaging.new_message("carStateSP")
    m.logMonoTime = _ns(t)
    m.carStateSP.coopSteering.coopActive = coop
    m.carStateSP.coopSteering.shadowActive = coop
    m.carStateSP.coopSteering.alphaFilt = al
    m.carStateSP.coopSteering.tauInertia = ti
    m.carStateSP.coopSteering.tauIntent = tint
    msgs.append(m)
  # Emit deliberately OUT of time order to exercise LogReader(sort_by_time=True).
  msgs = msgs[::-1]
  seg_dir = os.path.join(str(tmp_path), f"{route}--{seg}")
  os.makedirs(seg_dir, exist_ok=True)
  save_log(os.path.join(seg_dir, "rlog.zst"), [m.as_reader() for m in msgs])
  return seg_dir


class TestLogio(OpenpilotTestCase):
  def test_resolvers(self, tmp_path):
    seg_dir = _build_route(tmp_path)
    rlog = os.path.join(seg_dir, "rlog.zst")
    # explicit file, seg dir, and route-name-under-root all resolve to the same rlog
    assert logio.resolve_segments(rlog) == [rlog]
    assert logio.resolve_segments(seg_dir) == [rlog]
    assert logio.resolve_segments("vtbtest01--0123456789", roots=(str(tmp_path),)) == [rlog]
    assert logio.list_local_routes(roots=(str(tmp_path),)) == ["vtbtest01--0123456789"]
    assert logio.group_routes(roots=(str(tmp_path),)) == {"vtbtest01--0123456789": [rlog]}
    with self.assertRaises(SystemExit):
      logio.resolve_segments("nope--nope", roots=(str(tmp_path),))
    assert logio.resolve_segments("nope--nope", roots=(str(tmp_path),), missing_ok=True) == []

  def test_read_signals_values_dtypes(self, tmp_path):
    paths = logio.resolve_segments(_build_route(tmp_path))
    sig = logio.read_signals(paths, use_cache=False)
    cs = sig["carState"]
    assert np.all(np.diff(cs["t"]) > 0)                                    # sorted despite reversed emit
    np.testing.assert_allclose(cs["t"], _CS_T)
    np.testing.assert_allclose(cs["steeringTorque"], _TAU)
    np.testing.assert_allclose(cs["vEgo"], _VEGO)
    assert cs["steeringPressed"].dtype == np.bool_
    np.testing.assert_array_equal(cs["steeringPressed"], _PRESSED)
    assert sig["carControl"]["latActive"].dtype == np.bool_
    # dotted nested extraction
    np.testing.assert_allclose(sig["carStateSP"]["coopSteering.alphaFilt"], _SP_ALPHA)
    assert sig["carStateSP"]["coopSteering.coopActive"].dtype == np.bool_
    np.testing.assert_array_equal(sig["carStateSP"]["coopSteering.coopActive"], _SP_COOP)

  def test_cache_hit_miss_and_subset(self, tmp_path, monkeypatch):
    paths = logio.resolve_segments(_build_route(tmp_path))
    fresh = logio.read_signals(paths, use_cache=True)                      # miss -> decode + write cache
    sd = os.path.dirname(paths[0])
    assert os.path.exists(os.path.join(sd, "signals.npz"))
    assert os.path.exists(os.path.join(sd, "signals.meta.json"))

    calls = []
    orig = logio._decode_segment
    monkeypatch.setattr(logio, "_decode_segment", lambda *a, **k: (calls.append(1), orig(*a, **k))[1])
    cached = logio.read_signals(paths, use_cache=True)                     # hit -> NO decode
    assert calls == []
    for svc in fresh:
      for k in fresh[svc]:
        np.testing.assert_array_equal(fresh[svc][k], cached[svc][k])
        assert fresh[svc][k].dtype == cached[svc][k].dtype

    # a subset spec still hits the superset cache (no decode)
    sub = logio.read_signals(paths, spec={"carState": {"vEgo": np.float64}}, use_cache=True)
    assert calls == []
    np.testing.assert_allclose(sub["carState"]["vEgo"], _VEGO)

    # bumping the rlog mtime invalidates the cache -> decode runs again
    st = os.stat(paths[0])
    os.utime(paths[0], (st.st_atime, st.st_mtime + 5.0))
    logio.read_signals(paths, use_cache=True)
    assert calls == [1]

  def test_zoh_align(self):
    src_t = np.array([1.0, 3.0])
    src_v = np.array([10.0, 30.0])
    dst = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    # clamp mode (fill=None): pre-start takes src[0]
    np.testing.assert_array_equal(logio.zoh_align(src_t, src_v, dst, fill=None), [10, 10, 10, 30, 30])
    # fill mode: pre-start takes the fill value
    np.testing.assert_array_equal(logio.zoh_align(src_t, np.array([True, False]), dst, fill=False),
                                  [False, True, True, False, False])
    # empty src
    assert logio.zoh_align(np.array([]), np.array([], dtype=float), dst, fill=None).tolist() == [0] * 5
    assert logio.zoh_align(np.array([]), np.array([], dtype=bool), dst, fill=False).tolist() == [False] * 5

  def test_load_route_adapters(self, tmp_path):
    """fit.load_route + analyze_shadow.load_route through the synthetic rlog == hand-computed."""
    seg_dir = _build_route(tmp_path)
    rlog = os.path.join(seg_dir, "rlog.zst")

    d = fit.load_route(seg_dir)          # resolve_segments accepts a seg-dir path
    np.testing.assert_allclose(d["t"], _CS_T)
    np.testing.assert_allclose(d["tau"], _TAU)
    assert d["pressed"].dtype == bool
    # lat = ZOH of carControl onto carState clock, fill=False before the first carControl sample
    #   cc_t=[.005,.025] lat=[T,F] ; cs_t=[0,.01,.02,.03] -> [F, T, T, F]
    np.testing.assert_array_equal(d["lat"], [False, True, True, False])

    s = shadow.load_route([rlog])
    np.testing.assert_allclose(s["t"], _SP_T)
    np.testing.assert_array_equal(s["coop"], _SP_COOP)
    np.testing.assert_allclose(s["tau_raw"], np.array(_SP_TAUINT) + np.array(_SP_TAUI))
    # vego = ZOH of carState.vEgo onto carStateSP clock (clamp): sp_t=[.012,.022,.032] -> cs idx [1,2,3]
    np.testing.assert_allclose(s["vego"], [_VEGO[1], _VEGO[2], _VEGO[3]])


class TestLogioMultiRoot(OpenpilotTestCase):
  """Device-profile roots: resolution across roots, ambiguity, dongle-qualified names, --device."""

  def _profile(self, tmp_path, **kw):
    roots = {"new": tmp_path / "new", "old": tmp_path / "old"}
    for r in roots.values():
      r.mkdir()
    path = _write_profile(tmp_path, roots, **kw)
    patcher = mock.patch.dict(os.environ, {device_profile.PROFILE_ENV: path})
    patcher.start()
    self.addCleanup(patcher.stop)
    return roots

  def test_resolves_across_roots_default_first(self, tmp_path):
    roots = self._profile(tmp_path)
    old = _build_route(roots["old"], route="vtbold01--0123456789")
    new = _build_route(roots["new"], route="vtbnew01--0123456789")
    assert logio.resolve_segments("vtbold01--0123456789") == [os.path.join(old, "rlog.zst")]
    assert logio.resolve_segments("vtbnew01--0123456789") == [os.path.join(new, "rlog.zst")]
    assert list(logio.profile_roots()) == ["new", "old"]
    assert logio.list_local_routes() == ["vtbnew01--0123456789", "vtbold01--0123456789"]
    assert logio.list_local_routes(device="old") == ["vtbold01--0123456789"]
    assert set(logio.group_routes()) == {"vtbnew01--0123456789", "vtbold01--0123456789"}
    assert logio.device_of(old) == "old"
    # --device narrows the search: the old route is not under the new root
    assert logio.resolve_segments("vtbold01--0123456789", device="new", missing_ok=True) == []

  def test_same_name_in_two_roots_is_ambiguous(self, tmp_path):
    roots = self._profile(tmp_path)
    _build_route(roots["old"], route="vtbdup01--0123456789")
    new = _build_route(roots["new"], route="vtbdup01--0123456789")
    with self.assertRaises(SystemExit) as cm:
      logio.resolve_segments("vtbdup01--0123456789")
    assert "ambiguous" in str(cm.exception)
    with self.assertRaises(SystemExit):
      logio.group_routes()
    assert logio.resolve_segments("vtbdup01--0123456789", device="new") == [os.path.join(new, "rlog.zst")]

  def test_dongle_qualified_name_picks_the_owning_root(self, tmp_path):
    roots = self._profile(tmp_path, dongles={"new": "0123456789abcdef", "old": "fedcba9876543210"})
    route = "abcdef12--0123456789"   # route-shaped, but not a real-drive counter (0000xxxx)
    _build_route(roots["new"], route=route)
    old = _build_route(roots["old"], route=route)
    for sep in "/|_":
      assert logio.resolve_segments(f"fedcba9876543210{sep}{route}") == [os.path.join(old, "rlog.zst")]
    with self.assertRaises(SystemExit):                     # an unknown dongle falls back to every root
      logio.resolve_segments(f"ffffffffffffffff/{route}")

  def test_group_routes_takes_dongle_qualified_names(self, tmp_path):
    # the report workflows hand analyze_shadow (-> group_routes) the same <dongle>/<route> form live_watch and the fit
    # resolve: it must select that route in the owning profile's root, not report "no rlog.zst found"
    roots = self._profile(tmp_path, dongles={"new": "0123456789abcdef", "old": "fedcba9876543210"})
    route = "abcdef12--0123456789"
    new = [os.path.join(_build_route(roots["new"], route=route), "rlog.zst")]
    old = [os.path.join(_build_route(roots["old"], route=route), "rlog.zst")]
    for sep in "/|_":
      assert logio.group_routes(routes_filter=[f"fedcba9876543210{sep}{route}"]) == {route: old}
    assert logio.group_routes(routes_filter=[f"0123456789abcdef/{route}"]) == {route: new}
    assert shadow.find_routes(None, [f"fedcba9876543210/{route}"]) == {route: old}
    with self.assertRaises(SystemExit):                     # bare: under both roots
      logio.group_routes(routes_filter=[route])
    with self.assertRaises(SystemExit):                     # an unknown dongle searches every root, like resolve_segments
      logio.group_routes(routes_filter=[f"ffffffffffffffff/{route}"])
    # an explicit --device or root still decides where to look
    assert logio.group_routes(routes_filter=[f"fedcba9876543210/{route}"], device="new") == {route: new}
    assert logio.group_routes(roots=(str(roots["new"]),), routes_filter=[f"fedcba9876543210/{route}"]) == {route: new}
    # a filter on one route leaves the other routes out
    _build_route(roots["old"], route="abcdef13--0123456789")
    assert set(logio.group_routes(routes_filter=[f"fedcba9876543210/{route}"])) == {route}

  def test_route_provenance_stock_route(self, tmp_path, monkeypatch):
    roots = self._profile(tmp_path, types={"new": "mici", "old": "tizi"})
    seg = _build_route(roots["new"], route="vtbstk01--0123456789", extra=[_init_msg()], sp=False)
    paths = logio.resolve_segments(seg)
    prov = logio.route_provenance(paths)
    assert prov["device_type"] == "mici"
    assert prov["software"] == "stock"
    assert prov["fork_services"] == []
    assert prov["git_branch"] == "test-branch"
    assert "stock openpilot" in logio.describe_provenance(prov)
    assert os.path.exists(os.path.join(seg, "provenance.json"))
    calls = []
    monkeypatch.setattr(logio, "_decode_provenance", lambda *a: calls.append(1))
    assert logio.route_provenance(paths) == prov            # cache hit: no decode
    assert calls == []
    assert logio.provenance_warning(paths, prov) is None    # mici route under the mici root

  def test_route_provenance_fork_route_and_wrong_root(self, tmp_path):
    roots = self._profile(tmp_path, types={"new": "mici", "old": "tizi"})
    fork_remote = "https://github.com/example/sunnypilot.git"
    seg = _build_route(roots["old"], route="vtbfrk01--0123456789", extra=[_init_msg("mici", fork_remote)])
    paths = logio.resolve_segments(seg)
    prov = logio.route_provenance(paths, use_cache=False)
    assert prov["software"] == "sunnypilot"
    assert prov["fork_services"] == ["carStateSP"]
    assert not os.path.exists(os.path.join(seg, "provenance.json"))
    warn = logio.provenance_warning(paths, prov)            # a mici route sitting in the tizi root
    assert warn is not None and "wrong root" in warn

  def test_provenance_without_initdata(self):
    prov = logio.provenance_from(None, {"carState"})
    assert prov["device_type"] is None
    assert prov["software"] == "unknown"
    assert logio.route_provenance([]) == {}


class TestShadowTable(OpenpilotTestCase):
  """analyze_shadow --table: the compact per-route rows the consolidated report reads instead of the prose blocks."""

  def test_rows_header_and_footer(self, tmp_path):
    seg = _build_route(tmp_path, route="vtbtab01--0123456789")
    r = shadow.analyze(shadow.load_route(logio.resolve_segments(seg)), "vtbtab01--0123456789")
    r["device"] = None
    idle = {"label": "vtbtab02--0123456789", "n": 0, "n_coop": 0, "n_shadow": 0, "n_comp_live": 0, "n_nudge": 0,
            "guard_violations": 0, "guard_checked": 0, "j_used": [], "device": "c4"}
    lines = shadow.table_lines([r, idle])
    assert lines[0].split("\t") == list(shadow.TABLE_COLS)
    assert lines[-1] == "rows: 2 of 2 routes (min_shadow=0)"
    row = dict(zip(shadow.TABLE_COLS, lines[1].split("\t"), strict=True))
    assert row["route"] == "vtbtab01--0123456789" and row["device"] == "-"
    assert int(row["n_shadow"]) == r["n_shadow"] == 2
    assert row["tauI_p95"] == f"{r['tauI_p95']:.4f}" and row["guard_violations"] == str(r["guard_violations"])
    idle_row = dict(zip(shadow.TABLE_COLS, lines[2].split("\t"), strict=True))
    assert idle_row["device"] == "c4" and idle_row["dur_min"] == "0.0000"
    assert idle_row["tauI_max"] == idle_row["cf_delta_max"] == "-"   # no nudge / counterfactual frames: absent, not 0
    # --min-shadow drops the idle route, and the footer still counts what was scanned
    kept = shadow.table_lines([r, idle], min_shadow=1)
    assert len(kept) == 3 and kept[-1] == "rows: 1 of 2 routes (min_shadow=1)"


class TestOnCommaOffroadGuard(OpenpilotTestCase):
  """The CPU-heavy VTB tools (live_watch live mode, transcribe_events) must refuse on a comma that is not confirmed
  offroad. The old guard read IsOnroad, which upstream removed (#38205): it saw an empty key and could never trip."""

  def _guard(self, on_device: bool, is_offroad):
    params = mock.MagicMock()
    if isinstance(is_offroad, Exception):
      params.get_bool.side_effect = is_offroad
    else:
      params.get_bool.side_effect = lambda key: {"IsOffroad": is_offroad}[key]   # per key: any other key raises
    with mock.patch("os.path.isfile", side_effect=lambda p: on_device if p == "/AGNOS" else os.path.exists(p)), \
         mock.patch("openpilot.common.params.Params", return_value=params):
      return logio.on_comma_and_not_offroad()

  def test_off_device_never_refuses(self):
    self.assertFalse(self._guard(False, False))
    self.assertFalse(self._guard(False, RuntimeError("no params store")))

  def test_on_device_refuses_unless_offroad(self):
    self.assertFalse(self._guard(True, True))                     # IsOffroad == 1 -> allowed
    self.assertTrue(self._guard(True, False))                     # onroad, or IsOffroad cleared at manager start
    self.assertTrue(self._guard(True, RuntimeError("params")))   # unreadable on the device -> fail closed


# Every rlog-decoding VTB tool whose main() starts with logio.refuse_unless_offroad. live_watch, transcribe_events and
# jetlink_events carry their own guard, re-checked while they run (TestLiveOffroadRecheck and their own tests).
GUARDED_TOOLS = ("analyze_shadow", "device_health", "diagnose_inertia_id", "eval_inertia_physics", "eval_integrated",
                 "fit_steer_inertia", "logio", "model_reset_replay", "storm_button_replay", "storm_desync_replay",
                 "storm_epas_dump", "storm_event_dump", "storm_state_dump")


class TestRefuseUnlessOffroad(OpenpilotTestCase):
  """An rlog decode on a moving comma steals CPU from the control stack (commIssue, then a disengage), so each tool
  refuses before it parses anything unless the comma is confirmed offroad; off-device it runs freely."""

  def test_the_helper(self):
    with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=False):
      self.assertIsNone(logio.refuse_unless_offroad("tool"))
    with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=True):
      with self.assertRaises(SystemExit) as cm:
        logio.refuse_unless_offroad("tool")
    assert str(cm.exception.code).startswith("tool: refusing to run on a comma that is not confirmed offroad"), cm.exception.code

  def test_every_rlog_tool_refuses_first(self):
    for name in GUARDED_TOOLS:
      with self.subTest(tool=name):
        main = importlib.import_module(f"openpilot.tools.sunnypilot.vtb.{name}").main
        # --help / no segments: a main() that parsed or decoded before the guard exits some other way, quickly
        args = ([],) if inspect.signature(main).parameters else ()
        with mock.patch.object(logio, "on_comma_and_not_offroad", return_value=True), \
             mock.patch.object(sys, "argv", [name, "--help"]), self.assertRaises(SystemExit) as cm:
          main(*args)
        assert str(cm.exception.code).startswith(f"{name}: refusing to run"), cm.exception.code
