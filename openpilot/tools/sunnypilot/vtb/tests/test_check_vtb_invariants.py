"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

check_vtb_invariants.py runs in CI's lint job on every push. Each check is exercised on a small fake repository that
satisfies every invariant, then broken one way at a time: the check must name the break, and nothing else may fire.
"""
import contextlib
import io
import os
import subprocess
import tempfile
import unittest

from openpilot.tools.sunnypilot.vtb import check_vtb_invariants as inv

GIT = ["git", "-c", "user.name=t", "-c", "user.email=t@example.com", "-c", "commit.gpgsign=false",
       "-c", "core.hooksPath=/dev/null", "-c", "init.defaultBranch=main"]

RUNNER = '''from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
IGNORED = (
  ROOT / "openpilot/selfdrive/test/process_replay/test_processes.py",
  ROOT / "openpilot/tools/sim",
)
'''
GOOD_TEST = '''import unittest


class TestGood(unittest.TestCase):
  def test_one(self):
    pass


class Helper:
  def setup(self):
    pass
'''
PARAMS = '''inline static std::unordered_map<std::string, ParamKeyAttributes> keys = {
    {"AdbEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"TeslaMadsScreenButton", {PERSISTENT | BACKUP, INT, "0"}},
    {"TeslaRightScrollTiltLeft", {PERSISTENT | BACKUP, INT, "1"}},
    {"TeslaRightScrollTiltRight", {PERSISTENT | BACKUP, INT, "2"}},
};
'''
GITMODULES = '[submodule "opendbc"]\n  path = opendbc_repo\n  url = https://example.com/opendbc.git\n'
EFFECTIVE = '    {"JetlinkLinkEffective", {CLEAR_ON_MANAGER_START, INT}},\n'
JETLINK_MODULE = '[submodule "jetlink"]\n  path = jetlink_repo\n  url = https://example.com/jetlink.git\n'


def _write(root, rel, text):
  path = os.path.join(root, rel)
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, "w", encoding="utf-8") as f:
    f.write(text)


def _read(root, rel):
  path = os.path.join(root, rel)
  if not os.path.exists(path):
    return ""
  with open(path, encoding="utf-8") as f:
    return f.read()


def _comment(rel):
  return "# " if rel.endswith(".py") else "// "


def _good_tree(root):
  _write(root, "tools/test_runner.py", RUNNER)
  for name in inv.ROOT_TOOLS:
    if name != "test_runner.py":
      _write(root, f"tools/{name}", "")
  _write(root, "openpilot/__init__.py", "")
  _write(root, "openpilot/selfdrive/foo/tests/test_good.py", GOOD_TEST)
  _write(root, "openpilot/selfdrive/test/process_replay/test_processes.py", "def test_process():\n  pass\n")  # runner-ignored
  _write(root, inv.PARAMS_KEYS, PARAMS)
  _write(root, ".gitmodules", GITMODULES)
  _write(root, "opendbc_repo/opendbc/__init__.py", "")
  for rel in inv.DIVERGENCE_FILES:
    _write(root, rel, f"{_comment(rel)}{inv.DIVERGENCE_MARKER} from upstream\n")
  for rel, pin in (*inv.DIVERGENCE_PINS, *inv.TEXT_PINS):   # as comments, so each fake .py still parses
    _write(root, rel, _read(root, rel) + _comment(rel) + pin + "\n")


def _commit(root):
  if not os.path.isdir(os.path.join(root, ".git")):
    subprocess.run([*GIT, "init", "-q", root], check=True)
  subprocess.run([*GIT, "-C", root, "add", "-A"], check=True)
  subprocess.run([*GIT, "-C", root, "commit", "-q", "--allow-empty", "-m", "t"], check=True)


def _replace(root, rel, old, new):
  src = _read(root, rel)
  assert old in src, (rel, old)
  _write(root, rel, src.replace(old, new))


class TestCheckVtbInvariants(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = tmp.name
    _good_tree(self.root)
    _commit(self.root)

  def failures(self):
    _commit(self.root)
    return {name: errs for name, errs in inv.run_checks(self.root).items() if errs}

  def assertOnly(self, check, needle):
    fails = self.failures()
    self.assertEqual(list(fails), [check], fails)
    self.assertTrue(any(needle in e for e in fails[check]), fails[check])

  def test_good_tree_passes(self):
    self.assertEqual(self.failures(), {})

  def test_main_exit_status(self):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      self.assertEqual(inv.main(["--root", self.root]), 0)
    _write(self.root, "openpilot/selfdrive/foo/tests/test_bare.py", "def test_x():\n  pass\n")
    _commit(self.root)
    with contextlib.redirect_stdout(out):
      self.assertEqual(inv.main(["--root", self.root]), 1)
    self.assertTrue("FAIL silent-zero: openpilot/selfdrive/foo/tests/test_bare.py:1" in out.getvalue(), out.getvalue())

  # --- silent-zero
  def test_module_level_test_function(self):
    _write(self.root, "openpilot/selfdrive/foo/tests/test_bare.py", "async def test_x():\n  pass\n")
    self.assertOnly("silent-zero tests", "module-level `def test_x`")

  def test_class_without_a_base(self):
    for i, head in enumerate(("class TestX:", "class TestX(object):", "class Checks:")):
      with self.subTest(head=head):
        _write(self.root, f"openpilot/selfdrive/foo/tests/test_cls{i}.py", f"{head}\n  def test_a(self):\n    pass\n")
        self.assertOnly("silent-zero tests", "has no TestCase base")
        os.remove(os.path.join(self.root, f"openpilot/selfdrive/foo/tests/test_cls{i}.py"))

  def test_mixins_are_not_flagged(self):
    _write(self.root, "openpilot/selfdrive/foo/tests/test_mixin.py",
           "import unittest\n\nfrom openpilot.common.test import OpenpilotTestCase\n\n\n" +
           "class Shared:\n  def test_a(self):\n    pass\n\n\n" +
           "class SharedTestsMixin:\n  def test_b(self):\n    pass\n\n\n" +
           "class TestUses(Shared, SharedTestsMixin, unittest.TestCase):\n  pass\n\n\n" +
           # transitively: Deep -> Mid -> a module TestCase class whose own base is OpenpilotTestCase
           "class Deep:\n  def test_c(self):\n    pass\n\n\n" +
           "class Mid(Deep):\n  pass\n\n\n" +
           "class Base(OpenpilotTestCase):\n  pass\n\n\n" +
           "class TestDeep(Mid, Base):\n  pass\n")
    self.assertEqual(self.failures(), {})

  def test_a_mixin_no_testcase_inherits_is_flagged(self):
    cases = {
      # the hole: Shared is subclassed, but TestUses has no TestCase base, so test_a loads as zero tests
      "subclass without a TestCase base": "class Shared:\n  def test_a(self):\n    pass\n\n\n" +
                                          "class TestUses(Shared):\n  pass\n",
      "through a chain": "class Shared:\n  def test_a(self):\n    pass\n\n\n" +
                         "class Mid(Shared):\n  pass\n\n\nclass TestUses(Mid):\n  pass\n",
      "a *Mixin name alone": "class SharedTestsMixin:\n  def test_a(self):\n    pass\n",
      "a base-less class named *TestCase": "class BaseTestCase:\n  def test_a(self):\n    pass\n\n\n" +
                                           "class TestUses(BaseTestCase):\n  pass\n",
    }
    for i, (why, src) in enumerate(cases.items()):
      with self.subTest(why=why):
        rel = f"openpilot/selfdrive/foo/tests/test_mixin{i}.py"
        _write(self.root, rel, src)
        self.assertOnly("silent-zero tests", "has no TestCase base")
        os.remove(os.path.join(self.root, rel))

  def test_runner_ignored_paths_and_non_test_files_are_skipped(self):
    _write(self.root, "openpilot/tools/sim/tests/test_sim.py", "def test_x():\n  pass\n")
    _write(self.root, "openpilot/selfdrive/foo/helpers.py", "def test_like_helper():\n  pass\n")
    self.assertEqual(self.failures(), {})

  def test_unreadable_runner_fails_closed(self):
    _write(self.root, "tools/test_runner.py", "IGNORED = None\n")
    self.assertOnly("silent-zero tests", "cannot read the IGNORED tuple")

  # --- no pytest
  def test_pytest_import(self):
    for i, line in enumerate(("import pytest", "from pytest import raises", "import os, pytest", "from _pytest import fixtures")):
      with self.subTest(line=line):
        _write(self.root, f"openpilot/selfdrive/foo/mod{i}.py", f"def f():\n  {line}\n")
        self.assertOnly("no pytest", "imports pytest")
        os.remove(os.path.join(self.root, f"openpilot/selfdrive/foo/mod{i}.py"))

  # --- params_keys.h
  def test_duplicate_key(self):
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', '    {"TeslaMadsScreenButton", {PERSISTENT, INT, "3"}},\n    {"AdbEnabled"')
    self.assertOnly("params_keys.h", "TeslaMadsScreenButton is registered 2 times")

  def test_missing_screen_button_key(self):
    _replace(self.root, inv.PARAMS_KEYS, '"TeslaMadsScreenButton"', '"TeslaMadsScreenButtonX"')
    self.assertOnly("params_keys.h", "TeslaMadsScreenButton is not registered")

  def test_missing_tilt_key(self):
    for key in ("TeslaRightScrollTiltLeft", "TeslaRightScrollTiltRight"):
      with self.subTest(key=key):
        _replace(self.root, inv.PARAMS_KEYS, f'"{key}"', f'"{key}X"')
        self.assertOnly("params_keys.h", f"{key} is not registered")
        _replace(self.root, inv.PARAMS_KEYS, f'"{key}X"', f'"{key}"')

  def test_jetlink_link_param(self):
    _write(self.root, ".gitmodules", GITMODULES + JETLINK_MODULE)
    self.assertOnly("params_keys.h", "JetlinkLink is not registered")
    jetlink = '    // JetlinkLink is not BACKUP\n    {"JetlinkLink", {PERSISTENT, INT, "2"}},\n'
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', jetlink + '    {"AdbEnabled"')
    self.assertOnly("params_keys.h", "JetlinkLinkEffective is not registered")
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', EFFECTIVE + '    {"AdbEnabled"')
    self.assertEqual(self.failures(), {})                       # the comment mentioning it is not a second key
    _replace(self.root, inv.PARAMS_KEYS, '{"JetlinkLink", {PERSISTENT, INT', '{"JetlinkLink", {PERSISTENT | BACKUP, INT')
    self.assertOnly("params_keys.h", "JetlinkLink carries BACKUP")
    _replace(self.root, inv.PARAMS_KEYS, "PERSISTENT | BACKUP, INT, \"2\"}},\n    {\"JetlinkLinkEffective\"", "PERSISTENT, INT, \"2\"}},\n    {\"JetlinkLinkEffective\"")
    _write(self.root, ".gitmodules", JETLINK_MODULE + GITMODULES)
    self.assertOnly("params_keys.h", "not the last submodule")

  def _with_jetlink(self):
    _write(self.root, ".gitmodules", GITMODULES + JETLINK_MODULE)
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', '    {"JetlinkLink", {PERSISTENT, INT, "2"}},\n' + EFFECTIVE + '    {"AdbEnabled"')
    self.assertEqual(self.failures(), {})

  def test_jetlink_link_default_is_ios(self):
    self._with_jetlink()
    for default in ('"0"', '"1"', '"3"'):
      with self.subTest(default=default):
        _replace(self.root, inv.PARAMS_KEYS, '{"JetlinkLink", {PERSISTENT, INT, "2"}}', '{"JetlinkLink", {PERSISTENT, INT, %s}}' % default)
        self.assertOnly("params_keys.h", 'JetlinkLink default is not "2"')
        _replace(self.root, inv.PARAMS_KEYS, '{"JetlinkLink", {PERSISTENT, INT, %s}}' % default, '{"JetlinkLink", {PERSISTENT, INT, "2"}}')
    _replace(self.root, inv.PARAMS_KEYS, '{"JetlinkLink", {PERSISTENT, INT, "2"}}', '{"JetlinkLink", {PERSISTENT, INT}}')
    self.assertOnly("params_keys.h", 'JetlinkLink default is not "2"')

  def test_jetlink_effective_param(self):
    self._with_jetlink()
    good = '{"JetlinkLinkEffective", {CLEAR_ON_MANAGER_START, INT}}'
    for bad, needle in (('{"JetlinkLinkEffective", {PERSISTENT, INT}}', "is not CLEAR_ON_MANAGER_START"),
                        ('{"JetlinkLinkEffective", {CLEAR_ON_MANAGER_START | PERSISTENT, INT}}', "carries PERSISTENT or BACKUP"),
                        ('{"JetlinkLinkEffective", {CLEAR_ON_MANAGER_START | BACKUP, INT}}', "carries PERSISTENT or BACKUP"),
                        ('{"JetlinkLinkEffective", {BACKUP, INT}}', "is not CLEAR_ON_MANAGER_START")):
      with self.subTest(bad=bad):
        _replace(self.root, inv.PARAMS_KEYS, good, bad)
        self.assertOnly("params_keys.h", needle)
        _replace(self.root, inv.PARAMS_KEYS, bad, good)
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', EFFECTIVE + '    {"AdbEnabled"')
    self.assertOnly("params_keys.h", "JetlinkLinkEffective is registered 2 times")
    _replace(self.root, inv.PARAMS_KEYS, EFFECTIVE + '    {"AdbEnabled"', '    {"AdbEnabled"')
    _replace(self.root, inv.PARAMS_KEYS, good, '{"JetlinkLinkEffectiveX", {CLEAR_ON_MANAGER_START, INT}}')
    self.assertOnly("params_keys.h", "JetlinkLinkEffective is not registered")

  def test_retired_alert_in_production_code(self):
    alert = 'Offroad_JetlinkIosReverted'
    # allowed: tests asserting its absence, the old EVENT's name, anything outside openpilot/ (notes, docs)
    _write(self.root, "openpilot/sunnypilot/foo/tests/test_gone.py", f'assert "{alert}" not in keys\n')
    _write(self.root, "openpilot/sunnypilot/foo/test_other.py", f'assert "{alert}" not in keys\n')
    _write(self.root, "openpilot/tools/foo/jetlink_events.py", 'STRUCTURED = {"jetlink_ios_reverted": "ios_reverted"}\n')
    _write(self.root, "notes/runbook.md", f"{alert} was retired\n")
    self.assertEqual(self.failures(), {})
    for rel in ("openpilot/sunnypilot/system/hardware/jetlink_hw.py", "openpilot/common/other_keys.h",
                "openpilot/sunnypilot/sunnylink/settings_ui.json", "openpilot/sunnypilot/sunnylink/rules.yaml"):
      with self.subTest(rel=rel):
        _write(self.root, rel, f'x = "{alert}"\n')
        self.assertOnly("jetlink alert", f"{rel}:1 names {alert}")
        os.remove(os.path.join(self.root, rel))
        _commit(self.root)

  def test_the_adapter_alone_means_the_tree_carries_jetlink(self):
    # a resolution that takes upstream's .gitmodules and drops the JetlinkLink line must not read as a pre-jetlink tree
    _write(self.root, inv.JETLINK_ADAPTER, '"""the adapter"""\n')
    fails = self.failures()
    self.assertEqual(list(fails), ["params_keys.h"], fails)
    self.assertTrue(any("does not declare jetlink_repo" in e for e in fails["params_keys.h"]), fails)
    self.assertTrue(any("JetlinkLink is not registered" in e for e in fails["params_keys.h"]), fails)
    _replace(self.root, inv.PARAMS_KEYS, '    {"AdbEnabled"', '    {"JetlinkLink", {PERSISTENT, INT, "2"}},\n' + EFFECTIVE + '    {"AdbEnabled"')
    self.assertOnly("params_keys.h", "does not declare jetlink_repo")
    _write(self.root, ".gitmodules", GITMODULES + JETLINK_MODULE)
    self.assertEqual(self.failures(), {})
    # --no-git reads the adapter off the disk the same way
    self.assertEqual(inv.check_params(self.root), [])
    _write(self.root, ".gitmodules", GITMODULES)
    self.assertEqual(len(inv.check_params(self.root)), 1)

  # --- MADS divergence
  def test_divergence_marker_removed(self):
    _replace(self.root, "opendbc_repo/opendbc/sunnypilot/car/tesla/carstate_ext.py", inv.DIVERGENCE_MARKER, "NOTE")
    self.assertOnly("MADS divergence", "carstate_ext.py lost its")

  def test_ge_match_reverted_to_eq(self):
    _replace(self.root, "opendbc_repo/opendbc/safety/modes/tesla.h", "data[3] >=", "data[3] ==")
    self.assertOnly("MADS divergence", "tesla.h no longer has")

  def test_tilt_lockstep_line_dropped(self):
    # each side of the scroll-wheel tilt MADS button: a resolution that takes upstream's side drops it without a conflict
    for rel, old, new in ((inv.TESLA_SAFETY, "safety.tesla_mads_screen_pressed || safety.tesla_mads_tilt_pressed",
                           "safety.tesla_mads_screen_pressed"),
                          (inv.CARSTATE_EXT, "if int(index) != 1:", "if False:"),
                          # the openpilot twin of the panda's OR: taking the gesture's events alone drops it silently
                          (inv.CARSTATE_EXT, "(gesture_events or tilt_mads_presses)", "gesture_events")):
      with self.subTest(rel=rel):
        _replace(self.root, rel, old, new)
        self.assertOnly("MADS divergence", f"{rel} no longer has")
        _replace(self.root, rel, new, old)

  def test_vtb_panda_tests_dropped(self):
    # the tilt's panda tests live in a VTB-only module (a pin alone would pass once the file is gone), and the 0x118
    # gas RX test sits in upstream's test_tesla.py base class
    os.remove(os.path.join(self.root, inv.TESLA_VTB_TESTS))
    fails = self.failures()
    self.assertEqual(fails, {"MADS divergence": [f"divergence: {inv.TESLA_VTB_TESTS} is missing"]})
    _good_tree(self.root)
    _replace(self.root, inv.TESLA_TESTS, "def test_gas_pedal_rx_checked(", "def test_gas_pedal(")
    self.assertOnly("MADS divergence", f"{inv.TESLA_TESTS} no longer has `def test_gas_pedal_rx_checked(`")

  def test_upstream_eq_test_taken(self):
    _replace(self.root, inv.TESLA_TESTS, "def test_mads_screen_button_finger_count_ge_match(",
             "def test_mads_screen_button_finger_count_match(self):\n  pass\ndef test_mads_screen_button_finger_count_ge_match(")
    self.assertOnly("MADS divergence", "upstream's test_mads_screen_button_finger_count_match")

  def test_opendbc_not_checked_out_fails_closed(self):
    os.remove(os.path.join(self.root, "opendbc_repo/opendbc/__init__.py"))
    self.assertOnly("MADS divergence", "opendbc_repo is not checked out")

  # --- relocation
  def test_file_at_a_pre_move_root(self):
    _write(self.root, "selfdrive/controls/stray.py", "")
    _write(self.root, "common/version.h", "")                   # upstream's compat entry: allowed
    self.assertOnly("relocation", "selfdrive/controls/stray.py is tracked at a pre-move root")

  def test_root_tools_entries(self):
    _write(self.root, "tools/sunnypilot/vtb/tool.py", "")
    self.assertOnly("relocation", "non-upstream entries ['sunnypilot']")

  def test_openpilot_symlink_farm(self):
    os.symlink("../tools", os.path.join(self.root, "openpilot", "tools_link"))
    self.assertOnly("relocation", "openpilot/ holds symlinks ['openpilot/tools_link']")

  # --- text pins
  def test_dropped_vtb_line(self):
    _replace(self.root, "openpilot/tools/joystick/joystickd.py", 'CP.brand == "tesla" or ', "")
    self.assertOnly("text pins", "joystickd.py no longer has the VTB line")

  def test_reflowed_line_still_matches(self):
    _write(self.root, "openpilot/selfdrive/controls/controlsd.py",
           'def f(self, CC):\n' +
           '  long_on_gas = self.CP.brand == "tesla"\n' +
           '  CC.longActive = CC.enabled and \\\n' +
           '                  (long_on_gas or   not override_longitudinal) and x\n' +
           '  g(freeze_integrator=override_longitudinal)\n')
    self.assertEqual(self.failures(), {})

  def test_no_git_mode_skips_relocation(self):
    _write(self.root, "selfdrive/stray.py", "")
    self.assertEqual({k: v for k, v in inv.run_checks(self.root, use_git=False).items() if v}, {})


class TestRealTree(unittest.TestCase):
  def test_this_tree_holds_every_invariant(self):
    if not os.path.exists(os.path.join(inv.REPO, "opendbc_repo", "opendbc", "__init__.py")):
      self.skipTest("opendbc_repo is not checked out")
    if not os.path.exists(os.path.join(inv.REPO, ".git")):
      self.skipTest("not a git checkout")
    self.assertEqual({k: v for k, v in inv.run_checks(inv.REPO).items() if v}, {})
