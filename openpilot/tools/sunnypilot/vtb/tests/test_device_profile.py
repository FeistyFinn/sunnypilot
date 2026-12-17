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


class TestDeviceProfile(unittest.TestCase):
  def setUp(self):
    self._td = tempfile.TemporaryDirectory()
    self.addCleanup(self._td.cleanup)
    self.root_new = os.path.join(self._td.name, "new", "realdata")
    self.root_old = os.path.join(self._td.name, "old", "realdata")
    prof = json.loads(json.dumps(PROFILE))
    prof["devices"]["new"]["log_root"] = self.root_new
    prof["devices"]["old"]["log_root"] = self.root_old
    self.path = os.path.join(self._td.name, "devices.json")
    with open(self.path, "w") as f:
      json.dump(prof, f)
    patcher = mock.patch.dict(os.environ, {dp.PROFILE_ENV: self.path})
    patcher.start()
    self.addCleanup(patcher.stop)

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
    for key in ("model=", "dongle=", "disable_updates=", "disable_updates_hex=", "offroad=", "manager=", "agnos="):
      assert key in dp.PROBE_CMD
    assert "IsOffroad" in dp.PROBE_CMD and "IsOnroad" not in dp.PROBE_CMD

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
