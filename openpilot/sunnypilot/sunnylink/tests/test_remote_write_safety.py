"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Remote-write safety for the Tesla params that are keyed ONCE per drive.

sunnylinkd.saveParams writes any key outside BLOCKED_PARAMS at any time. The sunnylink page grays out
TeslaCoopSteering / TeslaCoopSteeringInertiaJ / TeslaMadsScreenButton while driving, but that gate lives in the
web frontend only, so the device itself must make a mid-drive write harmless. It does so by reading these keys
only at car start:

  card Car.__init__ -> initialize_params -> opendbc setup_interfaces -> CarParamsSP.flags (carstate_ext's
  finger count, the coop controller) + CarParamsSP.safetyParam (the panda's finger count); pandad reads
  CarParamsSP once per onroad transition. selfdrived's MADS reads the screen-button state once, in __init__.

Both halves of the MADS screen-button match therefore re-key together at the next offroad->onroad transition.
A live reader on only one side is exactly the openpilot/panda finger-count desync behind the historical MADS
"TAKE CONTROL" storms (controlsMismatchLateral), so the tests below fail if one appears:

  * TestRemoteCyclePremise   -- nothing remote can force that transition mid-drive (the premise behind
                                needs_onroad_cycle on these items), and sunnylink's other writer, the backup
                                restore, only runs offroad.
  * TestInitTimeReaders      -- static: every reference to these keys on the control path (openpilot minus the
                                display/analysis trees, plus the opendbc package) sits in a function that only
                                car-start code can reach, and opendbc cannot read Params at all.
  * TestMidDriveRemoteWrite  -- dynamic: start a drive, saveParams a new value, run the periodic param refresher,
                                check nothing moved, then start the next drive and check both halves moved
                                together.

Limits: the static walk resolves calls by name (so it over-approximates callers, which only makes it stricter),
cannot see keys built at runtime (f-strings, concatenation), and leaves out the display trees (selfdrive/ui,
system/ui) and offline tools on purpose -- a settings page or HUD reading these keys cannot steer. Within one car
start, card reads TeslaMadsScreenButton before selfdrived's MADS does, so a write landing in that sub-second window
can leave selfdrived's MADS-limited decision differing from the alternativeExperience card handed the panda. The
finger count cannot split that way (both halves come from the one CarParamsSP), and the brake-mode split can only
make openpilot stricter than the panda: card persists Disengage for a limited car before selfdrived reads it.

jetlink's keys are the opposite case, and TestJetlinkRemoteWrite holds them: jetlink re-reads JetlinkLink every half
second, onroad too, so a remote write while driving would hand the big model back (a soft-disable while openpilot or
MADS steers), and a restore could bring the iOS device link up while the comma's Wi-Fi uses jetlink's iOS link subnet. So sunnylinkd refuses
every jetlink key, and none is BACKUP.
"""
import ast
import base64
import json
import os
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import yaml

import opendbc
import openpilot
import openpilot.cereal.messaging as messaging
from opendbc.car import gen_empty_fingerprint
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.interfaces import setup_interfaces as opendbc_setup_interfaces
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.cereal import custom
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params, ParamKeyFlag, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake, set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.sunnypilot.sunnylink.backups.manager import BackupManagerSP
from openpilot.system.manager.process_config import managed_processes

INIT_TIME_KEYS = frozenset({"TeslaCoopSteering", "TeslaCoopSteeringInertiaJ", "TeslaMadsScreenButton"})

# Functions that run once per process / per drive: car start (card's Car.__init__, selfdrived's MADS __init__),
# a one-shot context entry (opendbc's PandaRunner), and manager_init (params migration, before any onroad).
INIT_ROOTS = frozenset({"__init__", "__enter__", "manager_init"})

OPENPILOT_DIR = Path(openpilot.__file__).parent
OPENDBC_DIR = Path(opendbc.__file__).parent

# Trees that read params to SHOW or analyze them, never to actuate: settings pages and HUDs, offline tools,
# process-replay harnesses, and vendored code.
NON_CONTROL_DIRS = ("selfdrive/ui", "system/ui", "tools", "selfdrive/test", "third_party", "cereal/gen")
NATIVE_EXTS = (".c", ".cc", ".cpp", ".h", ".hpp")
NATIVE_ALLOWED = frozenset({"openpilot/common/params_keys.h"})  # the registration itself

FINGERS = {
  MadsScreenButtonType.OFF: 0,
  MadsScreenButtonType.THREE_FINGER: 3,
  MadsScreenButtonType.FOUR_FINGER: 4,
  MadsScreenButtonType.FIVE_FINGER: 5,
}
PANDA_FINGER_BITS = {
  TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER: 3,
  TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER: 4,
  TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER: 5,
}


def _b64(value) -> str:
  return base64.b64encode(str(value).encode()).decode()


def _source_files(base: Path, label: str, exts: tuple[str, ...], skip_dirs: tuple[str, ...] = ()):
  for root, dirs, files in os.walk(base):
    rel_root = Path(root).relative_to(base).as_posix()
    rel_root = "" if rel_root == "." else rel_root + "/"
    dirs[:] = sorted(d for d in dirs if d not in ("__pycache__", "tests", "test") and f"{rel_root}{d}" not in skip_dirs)
    for name in sorted(files):
      if name.endswith(exts) and not name.startswith("test_"):
        yield f"{label}/{rel_root}{name}", Path(root) / name


def _control_path_python():
  yield from _source_files(OPENPILOT_DIR, "openpilot", (".py",), NON_CONTROL_DIRS)
  yield from _source_files(OPENDBC_DIR, "opendbc", (".py",))


class _KeyAndCallIndex(ast.NodeVisitor):
  """Per module: where each key literal appears (innermost def; lambdas are transparent) and every call site
  (callee by name, through `from m import f as g` aliases)."""

  def __init__(self, rel: str):
    self.rel = rel
    self.scope: list[str] = []
    self.aliases: dict[str, str] = {}
    self.key_sites: list[tuple[str, str, int]] = []  # (function, key, line)
    self.calls: list[tuple[str, str, int]] = []  # (callee, caller function, line)

  def _where(self) -> str:
    return self.scope[-1] if self.scope else "<module>"

  def visit_ImportFrom(self, node: ast.ImportFrom):
    for alias in node.names:
      if alias.asname:
        self.aliases[alias.asname] = alias.name

  def _visit_def(self, node: ast.FunctionDef | ast.AsyncFunctionDef):
    self.scope.append(node.name)
    self.generic_visit(node)
    self.scope.pop()

  visit_FunctionDef = _visit_def
  visit_AsyncFunctionDef = _visit_def

  def visit_Constant(self, node: ast.Constant):
    if isinstance(node.value, str) and node.value in INIT_TIME_KEYS:
      self.key_sites.append((self._where(), node.value, node.lineno))

  def visit_Call(self, node: ast.Call):
    func = node.func
    callee = None
    if isinstance(func, ast.Name):
      callee = self.aliases.get(func.id, func.id)
    elif isinstance(func, ast.Attribute):
      callee = func.attr
    if callee is not None:
      self.calls.append((callee, self._where(), node.lineno))
    self.generic_visit(node)


def _index_control_path():
  key_sites: list[tuple[str, str, str, int]] = []  # (file, function, key, line)
  callers: dict[str, list[tuple[str, str, int]]] = {}  # callee -> [(file, caller function, line)]
  for rel, path in _control_path_python():
    index = _KeyAndCallIndex(rel)
    index.visit(ast.parse(path.read_text(encoding="utf-8"), filename=str(path)))
    key_sites += [(rel, fn, key, line) for fn, key, line in index.key_sites]
    for callee, caller, line in index.calls:
      callers.setdefault(callee, []).append((rel, caller, line))
  return key_sites, callers


MAX_REPORTED_PATHS = 5


def _live_paths(func: str, callers: dict[str, list[tuple[str, str, int]]], memo: dict[str, list[str]],
                visiting: set[str] | None = None) -> list[str]:
  """Caller chains from `func` that do NOT end at an INIT_ROOTS function (capped). Empty == init-time only.
  Memoized per function, so a reader dropped into a hot, widely-called function fails fast instead of walking
  every path."""
  if func in INIT_ROOTS:
    return []
  if func in memo:
    return memo[func]
  visiting = set() if visiting is None else visiting
  if func in visiting:
    return [f"{func}  (recursion)"]
  visiting.add(func)
  sites = callers.get(func, [])
  result = [] if sites else [f"{func}  (no caller: a callback/thread target, or an entry point)"]
  for rel, caller, line in sites:
    if len(result) >= MAX_REPORTED_PATHS:
      break
    if caller == "<module>":
      result.append(f"{func} <- module level of {rel}:{line}")
    else:
      result += [f"{func} <- {path}" for path in _live_paths(caller, callers, memo, visiting)]
  visiting.discard(func)
  memo[func] = result[:MAX_REPORTED_PATHS]
  return memo[func]


def _car_start(params: Params):
  """card's Car.__init__ init chain for a vehicle-bus Model 3, minus CAN fingerprinting (get_car's body)."""
  fingerprint = gen_empty_fingerprint()
  fingerprint[1][0x3DF] = 8  # UI_status2 on the vehicle bus -> HAS_VEHICLE_BUS (the screen-button gesture exists)
  CP = CarInterface.get_params(CAR.TESLA_MODEL_3, fingerprint, [], False, False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.TESLA_MODEL_3, fingerprint, [], False, False, docs=False)
  opendbc_setup_interfaces(CarInterface, CP, CP_SP, initialize_params(params))
  CI = CarInterface(CP, CP_SP)

  CP.alternativeExperience = 0
  set_alternative_experience(CP, CP_SP, params)
  set_car_specific_params(CP, CP_SP, params)
  params.put("CarParamsSP", convert_to_capnp(CP_SP).to_bytes(), block=True)  # what pandad configures safety from
  return CI


def _selfdrived_mads(params: Params, CP) -> ModularAssistiveDrivingSystem:
  """selfdrived's MADS, built from the CarParamsSP card just wrote, as selfdrived does."""
  CP_SP = messaging.log_from_bytes(params.get("CarParamsSP"), custom.CarParamsSP)
  selfdrive = SimpleNamespace(CP=CP, CP_SP=CP_SP, params=params, events=Events(), events_sp=EventsSP(),
                              state_machine=mock.MagicMock(), enabled_prev=False)
  return ModularAssistiveDrivingSystem(selfdrive)


def _panda_fingers(params: Params) -> int:
  """The finger count pandad hands the panda: decoded from the safetyParam of the stored CarParamsSP."""
  safety_param = messaging.log_from_bytes(params.get("CarParamsSP"), custom.CarParamsSP).safetyParam
  matched = [fingers for bit, fingers in PANDA_FINGER_BITS.items() if safety_param & bit]
  assert len(matched) <= 1, f"more than one finger-count bit set in safetyParam {safety_param:#x}"
  return matched[0] if matched else 0


def _gesture_fires(CS, touch_points: int) -> bool:
  CS.mads_gesture_button_events(0)  # all fingers lifted re-arms the gesture
  return bool(CS.mads_gesture_button_events(touch_points))


def _snapshot(CI, params: Params, mads: ModularAssistiveDrivingSystem) -> dict:
  return {
    "carstate_ext_fingers": CI.CS.mads_screen_button_fingers,
    "cp_sp_flags": int(CI.CP_SP.flags),
    "cp_sp_safety_param": int(CI.CP_SP.safetyParam),
    "inertia_j": CI.CP_SP.teslaCoopSteeringInertiaJ,
    "alternative_experience": int(CI.CP.alternativeExperience),
    "car_params_sp_bytes": params.get("CarParamsSP"),
    "mads_steering_mode_on_brake": mads.steering_mode_on_brake,
  }


class TestRemoteCyclePremise(OpenpilotTestCase):
  def test_onroad_cycle_request_is_remotely_blocked(self, monkeypatch):
    """needs_onroad_cycle on the Tesla items is only safe because nothing remote can cycle the device: if
    sunnylink could set OnroadCycleRequested, a mid-drive save would drop openpilot out of onroad."""
    params = Params()
    monkeypatch.setattr(sunnylinkd, "params", params)
    assert "OnroadCycleRequested" in sunnylinkd.BLOCKED_PARAMS
    sunnylinkd.saveParams({"OnroadCycleRequested": _b64(1)})
    assert not params.get_bool("OnroadCycleRequested")

  def test_no_other_remote_cycle_param(self):
    """Tripwire: a new cycle param (e.g. a device-side consumer for a 'pending remote cycle') must re-open the
    needs_onroad_cycle decision in settings_ui_src/pages/vehicle.yaml before it ships."""
    keys = {k.decode() for k in Params().all_keys() if b"OnroadCycle" in k}
    assert keys == {"OnroadCycleRequested"}

  def test_force_offroad_is_grayed_while_engaged(self):
    """OffroadMode is NOT a cycle request but has the same effect: hardwared drops onroad on its next tick, and
    sunnylinkd does not refuse the key while driving (it is not in BLOCKED_PARAMS). The device's own button refuses
    while engaged, so the remote page must at least gray it out while engaged."""
    assert "OffroadMode" not in sunnylinkd.BLOCKED_PARAMS, "now refused device-side: tighten this test"
    page = yaml.safe_load((Path(openpilot.__file__).parent / "sunnypilot/sunnylink/settings_ui_src/pages/device.yaml").read_text())
    items = [i for sec in page.get("sections", []) for i in sec.get("items", [])] + page.get("items", [])
    item = next(i for i in items if i.get("key") == "OffroadMode")
    assert {"$ref": "#/macros/not_engaged"} in item.get("enablement", []), "Force Offroad must be grayed while engaged"

  def test_backup_restore_never_runs_onroad(self):
    """The restore path (backups/manager.py _apply_config) also writes these BACKUP params, but only offroad."""
    params = Params()
    params.put_bool("SunnylinkEnabled", True, block=True)
    params.put("SunnylinkDongleId", "0123456789abcdef", block=True)
    backup_manager = managed_processes["backup_manager"]
    assert backup_manager.should_run(False, params, None), "sunnylink-ready fixture is wrong: restore never runs at all"
    assert not backup_manager.should_run(True, params, None)


def _jetlink_keys(params: Params) -> set[str]:
  return {k.decode() for k in params.all_keys() if b"Jetlink" in k}


class TestJetlinkRemoteWrite(OpenpilotTestCase):
  def test_every_jetlink_key_is_refused_remotely(self, monkeypatch):
    params = Params()
    monkeypatch.setattr(sunnylinkd, "params", params)
    keys = sorted(jetlink_adapter.REMOTE_BLOCKED)
    assert "JetlinkLink" in keys
    assert set(keys) == _jetlink_keys(params), "every declared jetlink key is refused, and every refused one declared"
    assert set(keys) <= sunnylinkd.BLOCKED_PARAMS

    before, remote = {}, {}
    for key in keys:
      if params.get_type(key) == ParamKeyType.INT:
        before[key], remote[key] = 1, _b64(2)
      else:
        before[key], remote[key] = {"kept": True}, _b64(json.dumps({"kept": False}))
      params.put(key, before[key], block=True)
    params.put_bool("ShowDebugInfo", False, block=True)

    sunnylinkd.saveParams({**remote, "ShowDebugInfo": _b64(1)})
    assert {key: params.get(key) for key in keys} == before
    assert params.get_bool("ShowDebugInfo"), "saveParams wrote nothing at all, so the refusals above prove nothing"

  def test_no_jetlink_key_is_backed_up(self):
    params = Params()
    backed_up = {k.decode() for k in params.all_keys(ParamKeyFlag.BACKUP)}
    assert "IsMetric" in backed_up, "the BACKUP listing is broken"
    assert "JetlinkLink" in _jetlink_keys(params)
    assert not _jetlink_keys(params) & backed_up

  def test_a_restore_leaves_the_link_alone(self):
    """BackupManagerSP._apply_config restores only BACKUP keys; built without its PubMaster and API."""
    params = Params()
    params.put("JetlinkLink", 1, block=True)
    params.put_bool("IsMetric", False, block=True)
    BackupManagerSP._apply_config(SimpleNamespace(params=params), {"JetlinkLink": _b64(2), "IsMetric": _b64(1)})  # ty: ignore[invalid-argument-type]
    assert params.get("JetlinkLink") == 1
    assert params.get_bool("IsMetric"), "the restore restored nothing, so the link staying put proves nothing"


class TestInitTimeReaders(OpenpilotTestCase):
  def test_keys_are_read_only_at_car_start(self):
    key_sites, callers = _index_control_path()
    assert {key for _, _, key, _ in key_sites} == INIT_TIME_KEYS, "the index lost a key; the walk is broken"

    memo: dict[str, list[str]] = {}
    violations = []
    for rel, func, key, line in key_sites:
      if func == "<module>":
        violations.append(f"{rel}:{line} {key} at module level -- keep the literal inside the car-start reader")
        continue
      violations += [f"{rel}:{line} {key}: {path}" for path in _live_paths(func, callers, memo)]
    header = ("a control-path reader of a once-per-drive Tesla key is reachable from outside car start; a mid-drive " +
              "sunnylink write would then change it on one side only (openpilot vs panda finger-count desync):")
    assert not violations, "\n  ".join([header, *violations])

  def test_opendbc_cannot_read_params(self):
    """opendbc gets these values only as the params list handed to get_car(); it must never import Params."""
    offenders = []
    for rel, path in _source_files(OPENDBC_DIR, "opendbc", (".py",)):
      for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"), filename=str(path))):
        if isinstance(node, ast.ImportFrom) and node.module is not None:
          module, names = node.module, {a.name for a in node.names}
        elif isinstance(node, ast.Import):
          module, names = "", {a.name for a in node.names}
        else:
          continue
        targets = {module} | {f"{module}.{n}" if module else n for n in names}
        if any(t == "openpilot.common.params" or t.startswith("openpilot.common.params.") for t in targets):
          offenders.append(f"{rel}:{node.lineno}")
    assert not offenders, f"opendbc imports openpilot Params: {offenders}"

  def test_no_native_reader(self):
    """pandad and the other native daemons read CarParamsSP, never these keys."""
    offenders = []
    for rel, path in _source_files(OPENPILOT_DIR, "openpilot", NATIVE_EXTS, NON_CONTROL_DIRS):
      if rel in NATIVE_ALLOWED:
        continue
      text = path.read_text(encoding="utf-8", errors="replace")
      offenders += [f"{rel}: {key}" for key in INIT_TIME_KEYS if f'"{key}"' in text]
    assert not offenders, offenders


class TestMidDriveRemoteWrite(OpenpilotTestCase):
  @parameterized.expand([
    (MadsScreenButtonType.FIVE_FINGER, True, MadsScreenButtonType.OFF, False),
    (MadsScreenButtonType.OFF, False, MadsScreenButtonType.THREE_FINGER, True),
    (MadsScreenButtonType.THREE_FINGER, True, MadsScreenButtonType.FIVE_FINGER, True),
  ], names=["button_before", "coop_before", "button_after", "coop_after"])
  def test_write_waits_for_next_onroad_cycle(self, monkeypatch, button_before, coop_before, button_after, coop_after):
    params = Params()
    monkeypatch.setattr(sunnylinkd, "params", params)
    params.put_bool("Mads", True, block=True)
    params.put("TeslaMadsScreenButton", button_before, block=True)
    params.put_bool("TeslaCoopSteering", coop_before, block=True)
    params.put("TeslaCoopSteeringInertiaJ", 0.1, block=True)

    # drive 1 starts: card, then selfdrived
    CI = _car_start(params)
    mads = _selfdrived_mads(params, CI.CP)
    self._assert_in_lockstep(CI, params, mads, button_before, coop_before)
    before = _snapshot(CI, params, mads)
    fires_before = {n: _gesture_fires(CI.CS, n) for n in (3, 4, 5)}

    # mid-drive remote write: the device accepts it (the offroad gate is the frontend's alone)
    sunnylinkd.saveParams({
      "TeslaMadsScreenButton": _b64(button_after),
      "TeslaCoopSteering": _b64(int(coop_after)),
      "TeslaCoopSteeringInertiaJ": _b64(0.05),
    })
    assert params.get("TeslaMadsScreenButton") == button_after
    assert params.get_bool("TeslaCoopSteering") == coop_after
    assert params.get("TeslaCoopSteeringInertiaJ") == 0.05

    # selfdrived's periodic refresher runs mid-drive; nothing may pick the new values up
    mads.read_params()
    assert _snapshot(CI, params, mads) == before
    assert {n: _gesture_fires(CI.CS, n) for n in (3, 4, 5)} == fires_before
    assert _panda_fingers(params) == FINGERS[button_before]

    # drive 2 (the next offroad->onroad transition): both halves re-key together
    CI = _car_start(params)
    mads = _selfdrived_mads(params, CI.CP)
    self._assert_in_lockstep(CI, params, mads, button_after, coop_after)
    assert CI.CP_SP.teslaCoopSteeringInertiaJ == (0.05 if coop_after else 0.0)

  def test_off_persists_limited_mads_settings(self):
    """What the TeslaMadsScreenButton description promises: Off forces Disengage-on-brake + UEM on at the next
    drive, and a finger count chosen afterwards does not restore the earlier choice."""
    params = Params()
    params.put_bool("Mads", True, block=True)
    params.put("MadsSteeringMode", MadsSteeringModeOnBrake.REMAIN_ACTIVE, block=True)
    params.put_bool("MadsUnifiedEngagementMode", False, block=True)
    params.put("TeslaMadsScreenButton", MadsScreenButtonType.OFF, block=True)
    _car_start(params)
    params.put("TeslaMadsScreenButton", MadsScreenButtonType.FIVE_FINGER, block=True)
    CI = _car_start(params)
    assert params.get("MadsSteeringMode") == MadsSteeringModeOnBrake.DISENGAGE
    assert params.get_bool("MadsUnifiedEngagementMode")
    assert _selfdrived_mads(params, CI.CP).steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE

  def _assert_in_lockstep(self, CI, params: Params, mads: ModularAssistiveDrivingSystem, button: int, coop: bool):
    fingers = FINGERS[button]
    # the MADS screen button: carstate_ext and the panda decode the same count
    assert CI.CS.mads_screen_button_fingers == fingers
    assert _panda_fingers(params) == fingers
    assert _gesture_fires(CI.CS, fingers) if fingers else not _gesture_fires(CI.CS, 5)
    if fingers > 3:
      assert not _gesture_fires(CI.CS, fingers - 1), "the count is a floor: fewer fingers must not fire"
    # cooperative steering: the controller reads the very CarParamsSP that was keyed at start
    assert bool(CI.CP_SP.flags & TeslaFlagsSP.COOP_STEERING) == coop
    assert CI.CC.CP_SP is CI.CP_SP
    # brake behavior: selfdrived's MADS agrees with the alternativeExperience the panda was given
    alt = CI.CP.alternativeExperience
    assert (mads.steering_mode_on_brake == MadsSteeringModeOnBrake.DISENGAGE) == bool(alt & ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE)
    assert (mads.steering_mode_on_brake == MadsSteeringModeOnBrake.PAUSE) == bool(alt & ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
