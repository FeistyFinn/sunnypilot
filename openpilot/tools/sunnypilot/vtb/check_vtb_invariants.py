#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Build-less invariants of the VTB fork, checked on every push (CI's lint job) with the standard library only. Each one
guards a failure that an upstream sync has produced SILENTLY before -- CI green, tree wrong:

  silent-zero tests   tools/test_runner.py loads unittest.TestCase classes only, so a module-level `def test_*`, or a
                      class with no base that defines test methods, loads ZERO tests and reports no error. Such a
                      class is a mixin (exempt) only when a class of the same module that subclasses it, directly or
                      through others, also has a TestCase base (unittest.TestCase, *TestCase, OpenpilotTestCase).
  no pytest           upstream removed pytest from this repo: an `import pytest` under openpilot/ fails its module.
  params_keys.h       no key registered twice (a sync once auto-merged a second TeslaMadsScreenButton: it compiled, and
                      the map kept an unspecified one); exactly one TeslaMadsScreenButton, TeslaRightScrollTiltLeft and
                      TeslaRightScrollTiltRight (the MADS button params); and, once the tree carries
                      jetlink (its adapter, or the submodule in .gitmodules), exactly one JetlinkLink, never BACKUP (a
                      restore must not re-arm the link), default "2" (the iOS device link), with the jetlink entry
                      declared, and kept last, in .gitmodules; exactly one JetlinkLinkEffective (what jetlink runs,
                      written by hardwared), CLEAR_ON_MANAGER_START and never PERSISTENT or BACKUP (a hold must never
                      outlive a manager start, nor be restored).
  jetlink alert       no `Offroad_JetlinkIosReverted` in production code: hardwared holds the link instead of reverting
                      the owner's choice, so that alert is gone. PRODUCTION code = the tracked source files under
                      openpilot/ (.py .h .cc .json .yaml .yml .capnp .sh .js) outside tests: a `tests/` directory and
                      `test_*` / `*_test.py` files may name it (to assert it is absent), and so may the
                      `jetlink_ios_reverted` EVENT old routes carry (a different string) and files outside openpilot/ (not scanned).
  MADS divergence     the `>=` touch-point match (a VTB DIVERGENCE from upstream's `==`, confirmed on the car) in the
                      opendbc safety mode, its carstate twin and the panda test, the tests that lock it present and
                      upstream's `==` test absent. Taking upstream's side of that conflict reverts the storm fix. Also
                      the right scroll-wheel tilt as a second MADS button, which must change together on both sides:
                      the panda's mux 1 filter and its screen-OR-tilt button level, and carstate_ext's mux 1 filter, its
                      OR of the clicks mapped to MADS and its screen-and-tilt combination (the twin of the panda's OR).
                      And the VTB panda tests that lock them: the tilt's (test_tesla_vtb.py, which must exist) and the
                      0x118 gas RX check.
  relocation          nothing tracked at a pre-`openpilot/` root path, the root tools/ directory holds upstream's
                      entries only, and openpilot/ is a real tree: files left behind by the directory move drop out of
                      lint and tests instead of failing them.
  text pins           the VTB lines in controlsd, longcontrol, joystickd and selfdrived (events, helpers): a conflict
                      resolution that takes upstream's side merges cleanly and silently drops them.

  python3 -I openpilot/tools/sunnypilot/vtb/check_vtb_invariants.py            # the repo this file is in
  python3 -I openpilot/tools/sunnypilot/vtb/check_vtb_invariants.py --root DIR [--no-git]

--no-git checks an exported tree (no repository): files are listed from disk and the relocation check is skipped.
Exit status 0 when every invariant holds, 1 otherwise (each broken one printed as "FAIL <check>: ...").
"""
from __future__ import annotations

import argparse
import ast
import collections
import os
import re
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))

# --- silent-zero tests -----------------------------------------------------------------------------------------------
RUNNER = "tools/test_runner.py"   # its IGNORED tuple lists what the runner skips; read it rather than copy it

# --- params_keys.h -----------------------------------------------------------------------------------------------------
PARAMS_KEYS = "openpilot/common/params_keys.h"
PARAM_RE = re.compile(r'^\s*\{"([^"]+)",\s*\{([^}]*)\}', re.MULTILINE)
EXACTLY_ONE = ("TeslaMadsScreenButton", "TeslaRightScrollTiltLeft", "TeslaRightScrollTiltRight")
JETLINK_PATH = "jetlink_repo"
JETLINK_PARAM = "JetlinkLink"
JETLINK_EFFECTIVE = "JetlinkLinkEffective"
JETLINK_DEFAULT = '"2"'                       # the owner's choice defaults to the iOS device link
RETIRED_ALERT = "Offroad_JetlinkIosReverted"
ALERT_SUFFIXES = (".py", ".h", ".cc", ".json", ".yaml", ".yml", ".capnp", ".sh", ".js")
# the adapter: a tree that has it carries jetlink, whatever a conflict resolution left in .gitmodules
JETLINK_ADAPTER = "openpilot/sunnypilot/jetlink_adapter/__init__.py"

# --- MADS screen-button divergence (the opendbc_repo submodule) --------------------------------------------------------
DIVERGENCE_MARKER = "VTB DIVERGENCE"
DIVERGENCE_FILES = (
  "opendbc_repo/opendbc/safety/modes/tesla.h",
  "opendbc_repo/opendbc/sunnypilot/car/tesla/carstate_ext.py",
  "opendbc_repo/opendbc/safety/tests/test_tesla.py",
  "openpilot/selfdrive/ui/sunnypilot/mici/layouts/tesla.py",
)
TESLA_TESTS = "opendbc_repo/opendbc/safety/tests/test_tesla.py"
# the tilt's panda tests, in a VTB-only module so an upstream append at the end of test_tesla.py cannot drop them
TESLA_VTB_TESTS = "opendbc_repo/opendbc/safety/tests/test_tesla_vtb.py"
TESLA_SAFETY = "opendbc_repo/opendbc/safety/modes/tesla.h"
CARSTATE_EXT = "opendbc_repo/opendbc/sunnypilot/car/tesla/carstate_ext.py"
DIVERGENCE_PINS = (
  (TESLA_SAFETY, "msg->data[3] >= safety_setup.tesla_mads_screen_button_fingers"),
  (CARSTATE_EXT, "touch_points >= self.mads_screen_button_fingers"),
  # the right scroll-wheel tilt, a second MADS button: each side reads mux 1 frames only (mux 0 reuses the bits for the
  # seat switches) and ORs the clicks mapped to MADS; the panda's button is the screen level OR the tilt level
  (TESLA_SAFETY, "safety.mads_button_press = (safety.tesla_mads_screen_pressed || safety.tesla_mads_tilt_pressed)"),
  (TESLA_SAFETY, "if ((msg->data[0] & 0x03U) == 1U) {"),
  (TESLA_SAFETY, "safety.tesla_mads_tilt_pressed = (safety_setup.tesla_mads_tilt_left && (tilt_left == 2U)) ||"),
  (CARSTATE_EXT, "if int(index) != 1:"),
  (CARSTATE_EXT, "tilt_level = ((self.tilt_left_function == ScrollTiltFunction.MADS and left_pressed) or"),
  # openpilot's twin of the panda's screen-OR-tilt level: an update raises at most one lkas event once the screen is
  # involved, and only when both levels were low at its start (else the panda's OR may not have risen)
  (CARSTATE_EXT, "elif not (screen_start or tilt_start) and (gesture_events or tilt_mads_presses):"),
  (TESLA_TESTS, "def test_mads_screen_button_finger_count_ge_match("),
  (TESLA_TESTS, "def test_mads_screen_button_overshoot_pressed("),
  # gas is upstream's 0x118 pedal position again: the VTB test in upstream's base class that keeps 0x118 RX checked
  (TESLA_TESTS, "def test_gas_pedal_rx_checked("),
  # the tilt's panda tests (the 0x3C2 RX table per safety param, the lag that exits controls, the two-source edges)
  (TESLA_VTB_TESTS, "class TestTeslaVehicleBusTiltSafety(test_tesla.TestTeslaVehicleBusSafety):"),
  (TESLA_VTB_TESTS, "def test_rx_checks_per_param_sp("),
)
UPSTREAM_EQ_TEST = re.compile(r"def test_mads_screen_button_finger_count_match\b")

# --- relocation (the upstream move of every tree under openpilot/) ----------------------------------------------------
OLD_ROOTS = ("selfdrive", "system", "common", "cereal", "sunnypilot", "third_party")
OLD_ROOT_COMPAT = ("system/hardware/tici/agnos.json", "common/version.h")   # upstream's own compat symlinks
# upstream's root tools/ entries (the rest of tools/ moved to openpilot/tools/). If upstream adds one, add it here.
ROOT_TOOLS = ("Brewfile", "CTF.md", "README.md", "car_porting", "lfs.sh", "op.sh", "release", "scripts", "setup.sh",
              "setup_dependencies.sh", "test_runner.py")

# --- text pins on the VTB lines in upstream files ----------------------------------------------------------------------
# Matched after joining backslash-continued lines and collapsing whitespace, so a reflow does not trip them.
TEXT_PINS = (
  ("openpilot/selfdrive/controls/controlsd.py", 'long_on_gas = self.CP.brand == "tesla"'),
  ("openpilot/selfdrive/controls/controlsd.py", "CC.longActive = CC.enabled and (long_on_gas or not override_longitudinal)"),
  ("openpilot/selfdrive/controls/controlsd.py", "freeze_integrator=override_longitudinal"),
  ("openpilot/selfdrive/controls/lib/longcontrol.py",
   "def update(self, active, CS, a_target, should_stop, accel_limits, freeze_integrator=False):"),
  ("openpilot/selfdrive/controls/lib/longcontrol.py", "feedforward=a_target, freeze_integrator=freeze_integrator)"),
  ("openpilot/tools/joystick/joystickd.py",
   "CC.longActive = CC.enabled and (CP.brand == \"tesla\" or not any(e.overrideLongitudinal for e in sm['onroadEvents']))"),
  ("openpilot/selfdrive/selfdrived/events.py",
   "EventName.invalidLkasSetting: { ET.PERMANENT: invalid_lkas_setting_alert, ET.SOFT_DISABLE: invalid_lkas_setting_alert,"),
  ("openpilot/selfdrive/selfdrived/helpers.py",
   "self._long_no_gas_counter = self._long_no_gas_counter + 1 if sm['carControl'].longActive and not CS.gasPressed else 0"),
  # the device's own HAS_SWC_STATUS capability: without the assignment CAPABILITY_DEFAULTS reports False, and sunnylink's
  # MADS-limited macros treat a car with a tilt on MADS and the screen button Off as limited (the device does not)
  ("openpilot/sunnypilot/sunnylink/capabilities.py",
   'caps["tesla_has_swc_status"] = bool(CP_SP.flags & TeslaFlagsSP.HAS_SWC_STATUS)'),
)


def normalize(text: str) -> str:
  return " ".join(text.replace("\\\n", " ").split())


def _read(root: str, rel: str) -> str | None:
  try:
    with open(os.path.join(root, rel), encoding="utf-8") as f:
      return f.read()
  except FileNotFoundError:
    return None


def _git(root: str, *args: str) -> str:
  return subprocess.run(["git", "-C", root, *args], capture_output=True, text=True, check=True).stdout


def list_files(root: str, use_git: bool, prefix: str = "openpilot") -> list[str]:
  """Repo-relative paths under `prefix`: the tracked files, or (no git) everything on disk."""
  if use_git:
    return [p for p in _git(root, "ls-files", "-z", "--", prefix).split("\0") if p]
  out = []
  for dirpath, dirnames, filenames in os.walk(os.path.join(root, prefix)):
    dirnames[:] = [d for d in dirnames if d not in (".git", "__pycache__")]
    out += [os.path.relpath(os.path.join(dirpath, f), root) for f in filenames]
  return sorted(out)


def _parse(root: str, rel: str, errors: list[str], check: str) -> ast.Module | None:
  try:
    with open(os.path.join(root, rel), "rb") as f:   # bytes: ast follows a file's own coding declaration
      src = f.read()
  except FileNotFoundError:
    return None
  try:
    return ast.parse(src, rel)
  except (SyntaxError, ValueError) as e:
    errors.append(f"{check}: {rel} does not parse ({e})")
    return None


def runner_ignored(root: str) -> list[str] | None:
  """The repo-relative paths in tools/test_runner.py's IGNORED tuple (`ROOT / "<path>"` entries), or None if absent."""
  src = _read(root, RUNNER)
  if src is None:
    return None
  for node in ast.parse(src, RUNNER).body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "IGNORED" for t in node.targets):
      if isinstance(node.value, ast.Tuple):
        return [e.right.value for e in node.value.elts
                if isinstance(e, ast.BinOp) and isinstance(e.right, ast.Constant) and isinstance(e.right.value, str)]
  return None


def _test_methods(cls: ast.ClassDef) -> list[str]:
  return [n.name for n in cls.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name.startswith("test")]


def _base_name(base: ast.expr) -> str | None:
  """`X` for a base written `X`, `mod.X` or `X[...]`; None for anything else (a call, an expression)."""
  if isinstance(base, ast.Subscript):
    base = base.value
  if isinstance(base, ast.Name):
    return base.id
  if isinstance(base, ast.Attribute):
    return base.attr
  return None


def _mixins_in_use(classes: dict[str, ast.ClassDef]) -> set[str]:
  """Names of the module's classes that some TestCase class of the same module inherits, directly or through other
  module classes. A TestCase class: a base named *TestCase (unittest.TestCase, OpenpilotTestCase, ...) or a module
  class that is one; a module class counts by what it inherits, never by its name (a base-less `class BaseTestCase:`
  is not one). A class inherited only by non-TestCase classes is NOT in use: its tests still load as zero."""
  bases = {name: [b for b in map(_base_name, cls.bases) if b is not None] for name, cls in classes.items()}
  testcase: set[str] = set()
  changed = True
  while changed:                                     # fixpoint: a TestCase base may itself be a module class
    changed = False
    for name, names in bases.items():
      if name not in testcase and any(b in testcase if b in classes else b.endswith("TestCase") for b in names):
        testcase.add(name)
        changed = True
  used: set[str] = set()
  todo = [b for name in testcase for b in bases[name] if b in classes]
  while todo:                                        # every module class a TestCase class inherits, transitively
    name = todo.pop()
    if name not in used:
      used.add(name)
      todo += [b for b in bases[name] if b in classes]
  return used


def check_silent_zero(root: str, files: list[str]) -> list[str]:
  ignored = runner_ignored(root)
  if ignored is None:
    return [f"silent-zero: cannot read the IGNORED tuple from {RUNNER}"]
  errors: list[str] = []
  for rel in files:
    if not (rel.endswith(".py") and os.path.basename(rel).startswith("test_")):
      continue
    if any(rel == i or rel.startswith(i.rstrip("/") + "/") for i in ignored):
      continue
    tree = _parse(root, rel, errors, "silent-zero")
    if tree is None:
      continue
    # a base-less class is a mixin only when a TestCase class of this module inherits it (its tests then run there); a
    # name (*Mixin) or a subclass without a TestCase base does not make it one: `class TestUses(Shared):` loads zero
    in_use = _mixins_in_use({n.name: n for n in tree.body if isinstance(n, ast.ClassDef)})
    for node in tree.body:
      if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith("test"):
        errors.append(f"silent-zero: {rel}:{node.lineno} module-level `def {node.name}` loads no test: " +
                      "put it on a unittest.TestCase (or OpenpilotTestCase)")
      elif isinstance(node, ast.ClassDef) and all(isinstance(b, ast.Name) and b.id == "object" for b in node.bases):
        if node.name in in_use:
          continue
        tests = _test_methods(node)
        if tests:
          errors.append(f"silent-zero: {rel}:{node.lineno} class {node.name} has no TestCase base, so its " +
                        f"{len(tests)} test method(s) load as zero tests (a mixin needs a TestCase class of this " +
                        "module that inherits it)")
  return errors


def check_no_pytest(root: str, files: list[str]) -> list[str]:
  errors: list[str] = []
  for rel in files:
    if not rel.endswith(".py"):
      continue
    tree = _parse(root, rel, errors, "no-pytest")
    if tree is None:
      continue
    for node in ast.walk(tree):
      if isinstance(node, ast.Import):
        mods = [a.name for a in node.names]
      elif isinstance(node, ast.ImportFrom):
        mods = [node.module or ""]
      else:
        continue
      if any(m == "pytest" or m.startswith(("pytest.", "_pytest")) for m in mods):
        errors.append(f"no-pytest: {rel}:{node.lineno} imports pytest (removed from this repo; use unittest)")
  return errors


def gitmodules_sections(root: str) -> list[tuple[str, str]]:
  """[(name, path)] for each [submodule "<name>"] section of .gitmodules, in file order."""
  out: list[tuple[str, str]] = []
  for line in (_read(root, ".gitmodules") or "").splitlines():
    m = re.match(r'\s*\[submodule "([^"]+)"\]', line)
    if m:
      out.append((m.group(1), ""))
    m = re.match(r"\s*path\s*=\s*(\S+)", line)
    if m and out:
      out[-1] = (out[-1][0], m.group(1))
  return out


def check_params(root: str) -> list[str]:
  src = _read(root, PARAMS_KEYS)
  if src is None:
    return [f"params: {PARAMS_KEYS} is missing"]
  entries = PARAM_RE.findall(src)
  if not entries:
    return [f"params: no {{\"Key\", {{...}}}} entries found in {PARAMS_KEYS}"]
  counts = collections.Counter(k for k, _ in entries)
  errors = [f"params: {k} is registered {n} times in {PARAMS_KEYS}" for k, n in sorted(counts.items()) if n > 1]
  for key in EXACTLY_ONE:
    if counts[key] == 0:
      errors.append(f"params: {key} is not registered in {PARAMS_KEYS}")
  sections = gitmodules_sections(root)
  jetlink = [i for i, (_, path) in enumerate(sections) if path == JETLINK_PATH]
  adapter = _read(root, JETLINK_ADAPTER) is not None
  if adapter and not jetlink:
    errors.append(f"params: {JETLINK_ADAPTER} is here but .gitmodules does not declare {JETLINK_PATH} (a conflict " +
                  "resolution took upstream's .gitmodules?)")
  if jetlink or adapter:
    if counts[JETLINK_PARAM] == 0:
      errors.append(f"params: the tree carries jetlink but {JETLINK_PARAM} is not registered in {PARAMS_KEYS}")
    if jetlink and jetlink[-1] != len(sections) - 1:
      errors.append(f"params: the {JETLINK_PATH} entry is not the last submodule in .gitmodules (keep it last)")
    if counts[JETLINK_EFFECTIVE] == 0:
      errors.append(f"params: the tree carries jetlink but {JETLINK_EFFECTIVE} is not registered in {PARAMS_KEYS}")
  for key, attrs in entries:
    if key == JETLINK_PARAM and "BACKUP" in attrs:
      errors.append(f"params: {JETLINK_PARAM} carries BACKUP in {PARAMS_KEYS}: a settings restore could re-arm the link")
    if key == JETLINK_PARAM and attrs.split(",")[-1].strip() != JETLINK_DEFAULT:
      errors.append(f"params: {JETLINK_PARAM} default is not {JETLINK_DEFAULT} (the iOS device link) in {PARAMS_KEYS}")
    if key == JETLINK_EFFECTIVE:
      flags = {f.strip() for f in attrs.split(",")[0].split("|")}
      if "CLEAR_ON_MANAGER_START" not in flags:
        errors.append(f"params: {JETLINK_EFFECTIVE} is not CLEAR_ON_MANAGER_START in {PARAMS_KEYS}: a hold would outlive a manager start")
      if flags & {"PERSISTENT", "BACKUP"}:
        errors.append(f"params: {JETLINK_EFFECTIVE} carries PERSISTENT or BACKUP in {PARAMS_KEYS}: a hold must not be stored or restored")
  return errors


def _is_test_file(rel: str) -> bool:
  name = os.path.basename(rel)
  return "/tests/" in rel or name.startswith("test_") or name.endswith("_test.py")


def check_jetlink_alert(root: str, files: list[str]) -> list[str]:
  """No production file under openpilot/ names the retired Offroad_JetlinkIosReverted alert (scope: the module docstring)."""
  errors: list[str] = []
  for rel in files:
    if not rel.endswith(ALERT_SUFFIXES) or _is_test_file(rel) or rel.endswith("/check_vtb_invariants.py"):
      continue
    try:
      with open(os.path.join(root, rel), encoding="utf-8", errors="ignore") as f:
        for n, line in enumerate(f, 1):
          if RETIRED_ALERT in line:
            errors.append(f"jetlink alert: {rel}:{n} names {RETIRED_ALERT}, which hardwared no longer raises (it holds the link)")
    except OSError:
      continue
  return errors


def check_divergence(root: str) -> list[str]:
  errors: list[str] = []
  if _read(root, "opendbc_repo/opendbc/__init__.py") is None:
    return ["divergence: opendbc_repo is not checked out (git submodule update --init opendbc_repo)"]
  for rel in DIVERGENCE_FILES:
    src = _read(root, rel)
    if src is None:
      errors.append(f"divergence: {rel} is missing")
    elif DIVERGENCE_MARKER not in src:
      errors.append(f"divergence: {rel} lost its '{DIVERGENCE_MARKER}' comment")
  for rel, pin in DIVERGENCE_PINS:
    src = _read(root, rel)
    if src is None:   # a pinned file must exist: a pin alone would pass on a deleted or renamed file
      errors.append(f"divergence: {rel} is missing")
    elif normalize(pin) not in normalize(src):
      errors.append(f"divergence: {rel} no longer has `{pin}`")
  tests = _read(root, TESLA_TESTS)
  if tests is not None and UPSTREAM_EQ_TEST.search(tests):
    errors.append(f"divergence: {TESLA_TESTS} has upstream's test_mads_screen_button_finger_count_match (the `==` " +
                  "match): resolve that conflict to OUR `>=` tests, not upstream's")
  return sorted(set(errors), key=errors.index)   # a missing pinned file is reported once, not once per pin


def check_relocation(root: str, rev: str = "HEAD") -> list[str]:
  errors: list[str] = []
  for path in _git(root, "ls-tree", "-r", "--name-only", rev).splitlines():
    if path.split("/", 1)[0] in OLD_ROOTS and path not in OLD_ROOT_COMPAT:
      errors.append(f"relocation: {path} is tracked at a pre-move root (it belongs under openpilot/)")
  tools = sorted(os.path.basename(p) for p in _git(root, "ls-tree", "--name-only", rev, "tools/").splitlines())
  extra, missing = sorted(set(tools) - set(ROOT_TOOLS)), sorted(set(ROOT_TOOLS) - set(tools))
  if extra:
    errors.append(f"relocation: root tools/ has non-upstream entries {extra} (fork tools live under openpilot/tools/; if " +
                  "upstream added them, extend ROOT_TOOLS)")
  if missing:
    errors.append(f"relocation: root tools/ lacks {missing} (if upstream removed them, update ROOT_TOOLS)")
  top = _git(root, "ls-tree", rev, "openpilot").split()
  if top[:2] != ["040000", "tree"]:
    errors.append("relocation: openpilot/ is not a tree in git")
  links = [line.split("\t", 1)[1] for line in _git(root, "ls-tree", rev, "openpilot/").splitlines() if line.startswith("120000 ")]
  if links:
    errors.append(f"relocation: openpilot/ holds symlinks {links}: it must be a real tree, not a symlink farm")
  return errors


def check_text_pins(root: str) -> list[str]:
  errors: list[str] = []
  cache: dict[str, str | None] = {}
  for rel, pin in TEXT_PINS:
    if rel not in cache:
      src = _read(root, rel)
      cache[rel] = None if src is None else normalize(src)
    text = cache[rel]
    if text is None:
      errors.append(f"pins: {rel} is missing")
    elif normalize(pin) not in text:
      errors.append(f"pins: {rel} no longer has the VTB line `{pin}`")
  return sorted(set(errors), key=errors.index)


def run_checks(root: str, use_git: bool = True) -> dict[str, list[str]]:
  files = list_files(root, use_git)
  results = {
    "silent-zero tests": check_silent_zero(root, files),
    "no pytest": check_no_pytest(root, files),
    "params_keys.h": check_params(root),
    "jetlink alert": check_jetlink_alert(root, files),
    "MADS divergence": check_divergence(root),
    "text pins": check_text_pins(root),
  }
  if use_git:
    results["relocation"] = check_relocation(root)
  return results


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(description="Check the VTB fork's build-less invariants.")
  ap.add_argument("--root", default=REPO, help="repository (or exported tree) to check (default: this file's repo)")
  ap.add_argument("--no-git", action="store_true", help="an exported tree: list files from disk, skip the relocation check")
  args = ap.parse_args(argv)
  root = os.path.abspath(args.root)
  try:
    results = run_checks(root, use_git=not args.no_git)
  except (subprocess.CalledProcessError, OSError) as e:
    print(f"FAIL setup: {e}", file=sys.stderr)
    return 1
  failed = 0
  for name, errors in results.items():
    print(f"{'ok  ' if not errors else 'FAIL'} {name}")
    for err in errors:
      print(f"FAIL {err}")
    failed += len(errors)
  print(f"{failed} invariant violation(s)" if failed else "all VTB invariants hold")
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
