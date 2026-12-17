"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tests for the VTB device-profile loader + identity guard (openpilot/tools/sunnypilot/vtb/device_profile.py).
Every test points $VTB_DEVICES_FILE at a synthetic profile (or a missing path), so the result never
depends on a private profile file being present in the checkout.
"""
import contextlib
import io
import json
import os
import re
import tempfile
import unittest
from unittest import mock

from openpilot.tools.sunnypilot.vtb import device_profile as dp

PROFILE = {
  "_comment": "ignored",
  "default": "new",
  "devices": {
    "new": {"label": "new device", "model": "comma mici", "device_type": "mici", "dongle_id": "0123456789abcdef",
            "hostname": "host-new", "hosts": {"wifi": "dev@new-wifi"}, "log_root": "ROOT_NEW",
            "disable_updates": True},
    "old": {"label": "old device", "model": "comma tizi", "device_type": "tizi", "log_root": "ROOT_OLD",
            "retired": True, "hosts": {}},
  },
}
GOOD_PROBE = ("model=comma mici\ndongle=0123456789abcdef\ndisable_updates=1\ndisable_updates_hex=31\noffroad=1\n" +
              "manager=1\nhostname=host-new\n" +
              "origin=https://example.invalid/fork\nagnos=20.6\n")
# A made-up guarded param on documentation-only networks (RFC 5737): the guard is generic and names no feature.
GUARD = {"param": "WidgetMode", "warn": ["2"], "refuse": ["3"], "home_cidr": "198.51.100.0/24", "why": "example clash"}
AWAY_WLAN = "wlan0=203.0.113.7/24\n"
HOME_WLAN = "wlan0=198.51.100.23/24\n"


def guarded_probe(value: str, wlan: str = AWAY_WLAN) -> str:
  return GOOD_PROBE + wlan + f"p.WidgetMode={value}\n"


class TestDeviceProfile(unittest.TestCase):
  def setUp(self):
    self._td = tempfile.TemporaryDirectory()
    self.addCleanup(self._td.cleanup)
    self.root_new = os.path.join(self._td.name, "new", "realdata")
    self.root_old = os.path.join(self._td.name, "old", "realdata")
    prof = json.loads(json.dumps(PROFILE))
    prof["devices"]["new"]["log_root"] = self.root_new
    prof["devices"]["old"]["log_root"] = self.root_old
    self.prof = prof
    self.path = os.path.join(self._td.name, "devices.json")
    self._write_profile()
    patcher = mock.patch.dict(os.environ, {dp.PROFILE_ENV: self.path})
    patcher.start()
    self.addCleanup(patcher.stop)
    os.environ.pop(dp.DEVICE_ENV, None)     # the runner's shell may export it; patch.dict restores it on stop

  def _write_profile(self, guards=None):
    prof = json.loads(json.dumps(self.prof))
    if guards is not None:
      prof["devices"]["new"]["param_guards"] = guards
    with open(self.path, "w") as f:
      json.dump(prof, f)

  def _guarded(self, guards=None):
    return dict(dp.device("new"), param_guards=[GUARD] if guards is None else guards)

  def _has(self, needle, haystack, msg=None):
    self.assertTrue(needle in haystack, msg or f"{needle!r} not in {haystack!r}")

  def _cli(self, *argv, stdin=""):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err), mock.patch("sys.stdin", io.StringIO(stdin)):
      rc = dp._main(["device_profile.py", *argv])
    return rc, out.getvalue(), err.getvalue()

  def test_fallback_without_profile_file(self):
    with mock.patch.dict(os.environ, {dp.PROFILE_ENV: os.path.join(self._td.name, "missing.json")}):
      self.assertEqual(dp.log_roots(), {dp.FALLBACK_NAME: dp.FALLBACK_ROOT})
      self.assertEqual(dp.roots_tuple(), (dp.FALLBACK_ROOT,))
      self.assertEqual(dp.default_name(), dp.FALLBACK_NAME)

  def test_load_order_and_fields(self):
    cfg = dp.load()
    self.assertEqual(cfg["default"], "new")
    self.assertEqual(dp.names(cfg), ["new", "old"])                  # default first
    self.assertEqual(list(dp.log_roots()), ["new", "old"])
    self.assertEqual(dp.log_roots("old"), {"old": self.root_old})
    self.assertEqual(dp.get("new", "hosts.wifi"), "dev@new-wifi")
    self.assertIsNone(dp.get("new", "hosts.lte"))
    with self.assertRaises(dp.ProfileError):
      dp.log_roots("nope")

  def test_malformed_profile_is_loud(self):
    with open(self.path, "w") as f:
      f.write("{not json")
    with self.assertRaises(dp.ProfileError):
      dp.load()
    with open(self.path, "w") as f:
      json.dump({"default": "ghost", "devices": {"a": {"log_root": "x"}}}, f)
    with self.assertRaises(dp.ProfileError):
      dp.load()

  def test_host_refuses_retired_device(self):
    self.assertEqual(dp.host("new"), "dev@new-wifi")
    with self.assertRaises(dp.ProfileError):
      dp.host("old")
    with self.assertRaises(dp.ProfileError):
      dp.host("new", "lte")

  def test_device_for_path_and_dongle(self):
    seg = os.path.join(self.root_old, "abc--0", "rlog.zst")
    self.assertEqual(dp.device_for_path(seg), "old")
    self.assertEqual(dp.device_for_path(os.path.join(self.root_new, "x--1")), "new")
    self.assertIsNone(dp.device_for_path(os.path.join(self._td.name, "elsewhere")))
    self.assertEqual(dp.by_dongle("0123456789abcdef"), "new")
    self.assertIsNone(dp.by_dongle("ffffffffffffffff"))

  def test_identity_check_pass(self):
    problems, warnings = dp.identity_check(dp.device("new"), dp.parse_probe(GOOD_PROBE), require_offroad=True)
    self.assertEqual(problems, [])
    self.assertEqual(warnings, [])

  def test_identity_check_wrong_device(self):
    probe = dp.parse_probe(GOOD_PROBE.replace("comma mici", "comma tizi").replace("0123456789abcdef", "fedcba9876543210"))
    problems, _ = dp.identity_check(dp.device("new"), probe)
    self.assertEqual(len(problems), 2)
    self.assertTrue(any("model" in p for p in problems))
    self.assertTrue(any("DongleId" in p for p in problems))

  def test_identity_check_disable_updates_and_onroad(self):
    probe = dp.parse_probe(GOOD_PROBE.replace("disable_updates=1\n", "disable_updates=\n")
                           .replace("disable_updates_hex=31", "disable_updates_hex=").replace("offroad=1", "offroad=0"))
    problems, _ = dp.identity_check(dp.device("new"), probe)
    self.assertEqual(len(problems), 1)                                  # offroad only matters when required
    assert "DisableUpdates" in problems[0]
    problems, _ = dp.identity_check(dp.device("new"), probe, require_offroad=True)
    self.assertEqual(len(problems), 2)
    self.assertTrue(any("OFFROAD" in p for p in problems))

  def test_offroad_guard_fails_closed(self):
    # IsOffroad is the only offroad signal (upstream removed IsOnroad in #38205, so a guard on IsOnroad read an empty
    # file and could never trip). Only an explicit "1" passes: unset means manager is down/still building or the key
    # was cleared at manager start -- not confirmed offroad.
    for value in ("0", "", "true", " 1x"):
      probe = dp.parse_probe(GOOD_PROBE.replace("offroad=1", f"offroad={value}"))
      problems, _ = dp.identity_check(dp.device("new"), probe, require_offroad=True)
      self.assertTrue(any("OFFROAD" in p for p in problems), value)
    probe = dp.parse_probe(GOOD_PROBE.replace("offroad=1\n", ""))
    problems, _ = dp.identity_check(dp.device("new"), probe, require_offroad=True)
    self.assertTrue(any("OFFROAD" in p for p in problems))
    self.assertEqual(dp.identity_check(dp.device("new"), dp.parse_probe(GOOD_PROBE), require_offroad=True)[0], [])

  def test_stale_offroad_without_manager_warns(self):
    # IsOffroad is CLEAR_ON_MANAGER_START and only manager writes it, so while openpilot is down, still building or wedged
    # the file holds the LAST session's value (usually "1"). That still passes --offroad (the wedge recovery paths need
    # it), but the guard must say the 1 is stale.
    stale = dp.parse_probe(GOOD_PROBE.replace("manager=1", "manager=0"))
    problems, warnings = dp.identity_check(dp.device("new"), stale, require_offroad=True)
    self.assertEqual(problems, [])
    self.assertEqual(len(warnings), 1)
    self.assertTrue("stale" in warnings[0])
    self.assertTrue("manager" in warnings[0])
    # a running manager, a probe from before the field existed, or a not-offroad value: no stale warning
    for probe in (GOOD_PROBE, GOOD_PROBE.replace("manager=1\n", ""), GOOD_PROBE.replace("manager=1", "manager=0").replace("offroad=1", "offroad=0")):
      _, warnings = dp.identity_check(dp.device("new"), dp.parse_probe(probe))
      self.assertEqual(warnings, [], probe)
    # a stale "0" (power lost while onroad, openpilot not back up) refuses, and says why it cannot clear by itself
    stale0 = dp.parse_probe(GOOD_PROBE.replace("manager=1", "manager=0").replace("offroad=1", "offroad=0"))
    problems, _ = dp.identity_check(dp.device("new"), stale0, require_offroad=True)
    self.assertTrue(any("OFFROAD" in p and "manager is NOT running" in p for p in problems))
    problems, _ = dp.identity_check(dp.device("new"), dp.parse_probe(GOOD_PROBE.replace("offroad=1", "offroad=0")), require_offroad=True)
    self.assertFalse(any("manager is NOT running" in p for p in problems))
    rc, out, err = self._cli("check", "new", "--offroad", stdin=GOOD_PROBE.replace("manager=1", "manager=0"))
    self.assertEqual(rc, 0)
    self.assertTrue("manager=0" in out)
    self.assertTrue("stale" in err)

  def test_manager_probe_cannot_match_itself(self):
    # pgrep -f matches the probe's own shell too, whose command line carries the pattern. The bracketed pattern must
    # match the manager launch_chffrplus.sh starts (./manager.py) but never the probe text itself.
    m = re.search(r"pgrep -f '([^']+)'", dp.PROBE_CMD)
    assert m is not None, "the manager probe must use pgrep -f '<pattern>'"
    pattern = re.compile(m.group(1))
    self.assertIsNone(pattern.search(dp.PROBE_CMD))
    for cmdline in ("python3 ./manager.py", "/usr/local/venv/bin/python /data/openpilot/openpilot/system/manager/manager.py"):
      self.assertIsNotNone(pattern.search(cmdline), cmdline)
    for cmdline in ("python3 ./build.py", "vim manager.pyc", "python3 -m openpilot.selfdrive.pandad.pandad"):
      self.assertIsNone(pattern.search(cmdline), cmdline)

  def test_disable_updates_with_trailing_newline_fails(self):
    # `echo 1 > DisableUpdates` writes "1\n": $(cat) strips the newline so the text field still reads "1", but
    # Params.get_bool compares the raw file to "1" and returns False -- the updater would run. Only the raw bytes tell.
    probe = dp.parse_probe(GOOD_PROBE.replace("disable_updates_hex=31", "disable_updates_hex=310a"))
    problems, _ = dp.identity_check(dp.device("new"), probe)
    self.assertTrue(any("DisableUpdates" in p and "310a" in p for p in problems))
    probe = dp.parse_probe(GOOD_PROBE.replace("disable_updates_hex=31\n", ""))
    problems, _ = dp.identity_check(dp.device("new"), probe)
    self.assertTrue(any("DisableUpdates" in p for p in problems))       # no raw bytes -> not confirmed

  def test_identity_check_empty_probe_and_retired(self):
    problems, _ = dp.identity_check(dp.device("new"), {})
    self.assertTrue(problems)
    problems, _ = dp.identity_check(dp.device("old"), dp.parse_probe(GOOD_PROBE.replace("comma mici", "comma tizi")))
    self.assertTrue(any("retired" in p for p in problems))

  def test_identity_check_fails_closed_without_identity(self):
    # The log-root-only fallback (profile file missing) and a profile without model/dongle must REFUSE, or any
    # device answering an ad-hoc hotspot address would pass the guard.
    alien = dp.parse_probe(GOOD_PROBE.replace("comma mici", "comma tizi").replace("0123456789abcdef", "ffffffffffffffff"))
    problems, _ = dp.identity_check(dp._fallback()["devices"][dp._fallback()["default"]], alien)
    self.assertTrue(any("no identity on file" in p for p in problems))
    problems, _ = dp.identity_check({"label": "bare", "disable_updates": True}, dp.parse_probe(GOOD_PROBE))
    self.assertTrue(any("no identity on file" in p for p in problems))

  def test_cli_check_refuses_without_profile_file(self):
    with mock.patch.dict(os.environ, {dp.PROFILE_ENV: os.path.join(self._td.name, "missing.json")}):
      rc, _, _ = self._cli("check", dp.FALLBACK_NAME, "--offroad", stdin=GOOD_PROBE)
    self.assertEqual(rc, 1)

  def test_hostname_mismatch_is_only_a_warning(self):
    problems, warnings = dp.identity_check(dp.device("new"), dp.parse_probe(GOOD_PROBE.replace("host-new", "host-x")))
    self.assertEqual(problems, [])
    self.assertEqual(len(warnings), 1)

  def test_parse_probe_strips_nul_and_ignores_noise(self):
    probe = dp.parse_probe("garbage\nmodel=comma mici\x00\n\nk=v=w\n")
    self.assertEqual(probe["model"], "comma mici")
    self.assertEqual(probe["k"], "v=w")

  def test_probe_cmd_is_read_only(self):
    for forbidden in ("git status", "git diff", "capnp", " > ", "rm ", "reboot"):
      assert forbidden not in dp.PROBE_CMD
    for key in ("model=", "dongle=", "disable_updates=", "disable_updates_hex=", "offroad=", "manager=", "agnos=", "wlan0="):
      assert key in dp.PROBE_CMD
    assert "IsOffroad" in dp.PROBE_CMD and "IsOnroad" not in dp.PROBE_CMD

  # ------------------------------------------------------------------------- param guards
  def test_probe_cmd_adds_guarded_params(self):
    cmd = dp.probe_cmd(self._guarded())
    self.assertTrue(cmd.startswith(dp.PROBE_CMD + "; "))
    self._has("printf 'p.WidgetMode=%s\\n' \"$(cat /data/params/d/WidgetMode 2>/dev/null)\"", cmd)
    for forbidden in (" > ", "rm ", "reboot"):
      self.assertNotIn(forbidden, cmd)
    self.assertEqual(dp.probe_cmd(dp.device("new")), dp.PROBE_CMD)          # no guards: exactly the base probe
    self.assertEqual(dp.probe_cmd(None), dp.PROBE_CMD)
    # a guard name cannot make the manager probe match its own shell (names carry no '.', the pattern needs manager.py)
    m = re.search(r"pgrep -f '([^']+)'", cmd)
    assert m is not None
    self.assertIsNone(re.compile(m.group(1)).search(dp.probe_cmd(self._guarded([dict(GUARD, param="manager")]))))
    # wlan0 is read with `ip` (whose -o 4th column is "<ipv4>/<prefix>"), not with a pgrep that could match itself
    self._has("ip -4 -o addr show dev wlan0 2>/dev/null | awk '{print $4; exit}'", dp.PROBE_CMD)

  def test_probe_cmd_cli_selects_the_profile(self):
    self._write_profile([GUARD])
    for argv, env in ((("probe-cmd", "new"), {}), (("probe-cmd",), {}), (("probe-cmd",), {dp.DEVICE_ENV: "new"})):
      with mock.patch.dict(os.environ, env):
        rc, out, _ = self._cli(*argv)
      self.assertEqual(rc, 0, argv)
      self._has("p.WidgetMode=", out, argv)
    rc, out, _ = self._cli("probe-cmd", "old")                               # the named profile has no guards
    self.assertEqual((rc, out.strip()), (0, dp.PROBE_CMD))
    with mock.patch.dict(os.environ, {dp.DEVICE_ENV: "old"}):
      self.assertEqual(self._cli("probe-cmd")[1].strip(), dp.PROBE_CMD)
    # never an empty command (ssh would open a login shell): an unknown profile prints the base probe, check then refuses
    rc, out, err = self._cli("probe-cmd", "ghost")
    self.assertEqual((rc, out.strip()), (0, dp.PROBE_CMD))
    self._has("ghost", err)
    self.assertEqual(self._cli("probe-cmd", "new", "extra")[0], 2)

  def test_guard_names_are_validated(self):
    for bad in ("Widget;reboot", "Widget\n", "", "a.b", "../x", "Widget Mode", 5, None):
      with self.assertRaises(dp.ProfileError, msg=repr(bad)):
        dp.param_guards(self._guarded([dict(GUARD, param=bad)]))
      problems, _ = dp.identity_check(self._guarded([dict(GUARD, param=bad)]), dp.parse_probe(guarded_probe("1")))
      self.assertTrue(any("param_guards[0]" in p for p in problems), repr(bad))
    self._write_profile([dict(GUARD, param="Widget;reboot")])
    rc, out, err = self._cli("probe-cmd")
    self.assertEqual((rc, out.strip()), (0, dp.PROBE_CMD))                   # never the unvalidated name
    self._has("param_guards[0]", err)

  def test_guard_config_errors_are_loud(self):
    bad_guards = (
      "not a list",
      ["not an object"],
      [dict(GUARD, warn=[], refuse=[])],                                     # guards nothing
      [dict(GUARD, warn=["2"], refuse=["2"])],                               # ambiguous
      [dict(GUARD, warn="2")],
      [dict(GUARD, refuse=[True])],
      [dict(GUARD, home_cidr="not-a-network")],
      [dict(GUARD, home_cidr=24)],
      [dict(GUARD, why=["x"])],
      [GUARD, GUARD],                                                        # guarded twice
    )
    for guards in bad_guards:
      with self.assertRaises(dp.ProfileError, msg=repr(guards)):
        dp.param_guards(self._guarded(guards))
    ok = dp.param_guards(self._guarded([{"param": "WidgetMode", "refuse": [3]}]))
    self.assertEqual(ok, [{"param": "WidgetMode", "warn": (), "refuse": ("3",), "home_cidr": None, "why": ""}])

  def test_guard_rest_value_is_clean(self):
    for value in ("1", "0", ""):
      problems, warnings = dp.identity_check(self._guarded(), dp.parse_probe(guarded_probe(value, HOME_WLAN)), require_offroad=True)
      self.assertEqual((problems, warnings), ([], []), value)

  def test_guard_refuse_value_fails_and_guard_fix_downgrades(self):
    probe = dp.parse_probe(guarded_probe("3"))
    problems, _ = dp.identity_check(self._guarded(), probe, require_offroad=True)
    self.assertEqual(len(problems), 1)
    self._has("WidgetMode='3'", problems[0])
    self._has("--guard-fix WidgetMode", problems[0])
    self._has(GUARD["why"], problems[0])
    problems, warnings = dp.identity_check(self._guarded(), probe, require_offroad=True, guard_fix=["WidgetMode"])
    self.assertEqual(problems, [])
    self.assertTrue(any("WidgetMode='3'" in w and "--guard-fix" in w for w in warnings))
    # --guard-fix downgrades only the named param's guard, never the identity or the offroad check
    other = self._guarded([GUARD, dict(GUARD, param="GadgetMode")])
    both = dp.parse_probe(guarded_probe("3") + "p.GadgetMode=3\n")
    problems, _ = dp.identity_check(other, both, guard_fix=["WidgetMode"])
    self.assertEqual(len(problems), 1)
    self._has("GadgetMode", problems[0])
    onroad = dp.parse_probe(guarded_probe("3").replace("offroad=1", "offroad=0").replace("comma mici", "comma tizi"))
    problems, _ = dp.identity_check(self._guarded(), onroad, require_offroad=True, guard_fix=["WidgetMode"])
    self.assertTrue(any("OFFROAD" in p for p in problems))
    self.assertTrue(any("model" in p for p in problems))
    _, warnings = dp.identity_check(self._guarded(), dp.parse_probe(guarded_probe("1")), guard_fix=["NoSuchParam"])
    self.assertTrue(any("NoSuchParam" in w for w in warnings))

  def test_guard_warn_value_says_clash_now_inside_home_cidr(self):
    problems, warnings = dp.identity_check(self._guarded(), dp.parse_probe(guarded_probe("2", HOME_WLAN)), require_offroad=True)
    self.assertEqual(problems, [])
    self.assertEqual(len(warnings), 1)
    self.assertTrue(warnings[0].startswith("CLASH NOW"))
    self._has("198.51.100.23/24", warnings[0])
    for wlan, says in ((AWAY_WLAN, "203.0.113.7/24"), ("wlan0=\n", "without an IPv4 address"), ("", "not probed"),
                       ("wlan0=garbage\n", "unreadable")):
      problems, warnings = dp.identity_check(self._guarded(), dp.parse_probe(guarded_probe("2", wlan)))
      self.assertEqual(problems, [], wlan)
      self.assertEqual(len(warnings), 1, wlan)
      self.assertNotIn("CLASH NOW", warnings[0])
      self._has("WidgetMode='2'", warnings[0])
      self._has(says, warnings[0])
    # no home_cidr: a plain warning wherever the device is
    _, warnings = dp.identity_check(self._guarded([dict(GUARD, home_cidr=None)]), dp.parse_probe(guarded_probe("2", HOME_WLAN)))
    self.assertEqual(len(warnings), 1)
    self.assertNotIn("CLASH NOW", warnings[0])
    # a refused value is a refusal even on the home network, never just a CLASH warning
    problems, _ = dp.identity_check(self._guarded(), dp.parse_probe(guarded_probe("3", HOME_WLAN)))
    self.assertEqual(len(problems), 1)

  def test_unprobed_guard_fails_closed_when_it_refuses(self):
    probe = dp.parse_probe(GOOD_PROBE + AWAY_WLAN)                        # e.g. a probe made for another profile
    problems, _ = dp.identity_check(self._guarded(), probe)
    self.assertTrue(any("not probed" in p for p in problems))
    problems, warnings = dp.identity_check(self._guarded(), probe, guard_fix=["WidgetMode"])
    self.assertEqual(problems, [])
    self.assertTrue(any("not probed" in w for w in warnings))
    problems, warnings = dp.identity_check(self._guarded([dict(GUARD, refuse=[])]), probe)
    self.assertEqual(problems, [])
    self.assertTrue(any("not probed" in w for w in warnings))

  def test_cli_check_with_guards(self):
    self._write_profile([GUARD])
    rc, out, err = self._cli("check", "new", "--offroad", stdin=guarded_probe("1"))
    self.assertEqual((rc, err), (0, ""))
    self._has("WidgetMode=1", out)
    rc, _, err = self._cli("check", "new", "--offroad", stdin=guarded_probe("3"))
    self.assertEqual(rc, 1)
    self._has("refusing", err)
    rc, out, err = self._cli("check", "new", "--offroad", "--guard-fix", "WidgetMode", stdin=guarded_probe("3"))
    self.assertEqual(rc, 0)
    self._has("WidgetMode=3", out)
    self._has("warn:", err)
    rc, _, err = self._cli("check", "new", "--guard-fix", "WidgetMode", "--offroad", stdin=guarded_probe("2", HOME_WLAN))
    self.assertEqual(rc, 0)
    self._has("CLASH NOW", err)
    rc, _, _ = self._cli("check", "new", "--offroad", stdin=GOOD_PROBE)    # probe without the guarded param
    self.assertEqual(rc, 1)

  def test_cli_check_options_are_strict(self):
    # a mistyped --offroad used to be ignored, letting a guarded step run onroad; any unknown option is now a usage error
    for extra in (("--ofroad",), ("--guard-fix",), ("--guard-fix", "--offroad"), ("--guard-fix", "a;b"), ("stray",)):
      rc, _, err = self._cli("check", "new", *extra, stdin=GOOD_PROBE)
      self.assertEqual(rc, 2, extra)
      self._has("usage", err, extra)
    self.assertEqual(self._cli("check", "new", stdin=GOOD_PROBE)[0], 0)
    self.assertEqual(self._cli("check", "new", "--offroad", "--offroad", stdin=GOOD_PROBE)[0], 0)

  def test_cli(self):
    self.assertEqual(self._cli("default")[1].strip(), "new")
    self.assertEqual(self._cli("host", "new")[1].strip(), "dev@new-wifi")
    rc, _, err = self._cli("host", "old")
    self.assertEqual(rc, 1)
    assert "retired" in err
    rc, out, _ = self._cli("roots", "--json")
    self.assertEqual(rc, 0)
    self.assertEqual([r["device"] for r in json.loads(out)], ["new", "old"])
    self.assertEqual(self._cli("root", "old")[1].strip(), self.root_old)
    self.assertEqual(self._cli("get", "new", "hosts.lte")[0], 1)
    self.assertEqual(self._cli("check", "new", "--offroad", stdin=GOOD_PROBE)[0], 0)
    rc, _, err = self._cli("check", "new", stdin=GOOD_PROBE.replace("comma mici", "comma tizi"))
    self.assertEqual(rc, 1)
    assert "refusing" in err
    self.assertEqual(self._cli("bogus")[0], 2)


if __name__ == "__main__":
  unittest.main()
