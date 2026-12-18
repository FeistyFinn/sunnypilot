#!/usr/bin/env python3
"""
Cross-layer regression proof for the Tesla MADS button: the openpilot <-> panda lockstep.

`storm_button_replay.py` proves the *openpilot* side (the gesture no longer thrashes). This script
proves the thing that actually caused the second storm: the **openpilot <-> panda desync**. The
`controlsMismatchLateral` "TAKE CONTROL IMMEDIATELY" alert fires when openpilot goes MADS-active
(lateral) but the panda has NOT granted `controls_allowed_lateral` for ~2.0 s. The original panda
matched the infotainment touch count with an exact `== 3`, while openpilot fires on `>= N`; the touch
signal is noisy and skips integer values (a "3-finger" tap can register as 4, or jump straight to 5),
so the two layers disagreed and stormed -- *even with the menu set to 3*.

A Tesla on the vehicle bus has two MADS buttons: the multi-finger screen gesture (UI_status2, 0x3DF) and a right
scroll-wheel tilt mapped to MADS (VCLEFT_switchStatus, 0x3C2 mux 1); the panda's button is the OR of the two levels.
This replays a recorded route's frames of both through BOTH layers, each running its real code:
  - openpilot: opendbc CarStateExt.vehicle_bus_button_events over the CANParser carstate_ext builds, fed the frames of
               each carState as one batch (as card reads them) -> each lkas event toggles MADS lateral
  - panda:     the real libsafety Tesla model, fed the same frames one by one in logged order -> its MADS button's
               rising edges and controls_allowed_lateral
and reports:
  - lockstep violations: a carState batch in which openpilot raised more lkas events than the panda's button rose.
    That is an openpilot MADS toggle the panda never saw, the storm's precondition (extra panda edges are harmless:
    the panda exits on the heartbeat)
  - desync windows: every carState where openpilot wants lateral but the panda has NOT granted it

Both sides are set up from the route's own car start: its CarParamsSP flags (openpilot) and safetyParam (panda), and
its CarParams safetyParam. --fingers N and --tilt-left / --tilt-right {off,personality,mads} replay another mapping
instead: they re-run the car start's own init (opendbc/sunnypilot/car/interfaces.py) with those params, so the flags
and the panda bits change together, as on the device. A tilt needs an 8-byte 0x3C2 on the route's vehicle bus. A route without
CarParamsSP replays the screen gesture at --fingers (default 3). A route whose car start saw no vehicle bus (no 0x3DF on
bus 1) has no MADS button to replay, under any override: it reads NOT TESTED (exit 1), never CLEAN. The panda is never
ticked, so its RX-check lag and heartbeat exits are not modeled.

Build/deps: the safety lib compiles on the fly (cffi + cc), in the superproject venv or opendbc's:
  .venv/bin/python openpilot/tools/sunnypilot/vtb/storm_desync_replay.py <seg> [<seg> ...]
  .venv/bin/python openpilot/tools/sunnypilot/vtb/storm_desync_replay.py <seg> --fingers 5 --tilt-right mads
On a comma it refuses unless IsOffroad == 1 (a full rlog decode plus the safety compile must never compete with a moving
comma's control stack), so run it on the Mac against pulled drives.
"""
from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass, field

from opendbc.car import Bus, structs
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car import interfaces as sp_interfaces
from opendbc.sunnypilot.car.tesla.carstate_ext import TILT_FLAGS, CarStateExt, tilt_function
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP, TeslaSafetyFlagsSP

from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.sunnypilot.vtb import logio
from openpilot.tools.sunnypilot.vtb.mads_events import SOURCE_ADDRS, SWITCH_ADDR, VEHICLE_BUS

ButtonType = structs.CarState.ButtonEvent.Type

# A sustained openpilot-active-but-panda-denied window this long would let the 200-frame
# (~2.0 s @ 100 Hz) controlsMismatchLateral counter fire. Well under that is the pass bar.
DESYNC_FAIL_FRAMES = 50
MADS_EDGE_RISING = 1

FINGERS = {0: MadsScreenButtonType.OFF, 3: MadsScreenButtonType.THREE_FINGER, 4: MadsScreenButtonType.FOUR_FINGER,
           5: MadsScreenButtonType.FIVE_FINGER}
SCREEN_FLAGS = ((TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, 3), (TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, 4),
                (TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, 5))
SCREEN_SAFETY_BITS = (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER | TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER |
                      TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER)
TILT_SAFETY_BITS = TeslaSafetyFlagsSP.MADS_TILT_LEFT | TeslaSafetyFlagsSP.MADS_TILT_RIGHT
TILT_FUNCTIONS = {"off": ScrollTiltFunction.OFF, "personality": ScrollTiltFunction.PERSONALITY, "mads": ScrollTiltFunction.MADS}
TILT_NAMES = {v: k for k, v in TILT_FUNCTIONS.items()}


@dataclass
class RouteCarStart:
  fingerprint: str
  safety_param: int        # CarParams.safetyConfigs[-1].safetyParam
  flags: int | None        # CarParamsSP.flags; None: the route logged no CarParamsSP
  sp_safety_param: int     # CarParamsSP.safetyParam (0 without CarParamsSP)
  has_switch_status: bool  # an 8-byte 0x3C2 on the vehicle bus: the car start's HAS_SWC_STATUS test


@dataclass
class ReplayResult:
  mapping: str
  carstates: int = 0
  lkas: int = 0
  personality: int = 0
  panda_edges: int = 0
  lockstep_violations: list = field(default_factory=list)   # (t, openpilot lkas, panda edges) per batch
  desync_windows: list = field(default_factory=list)        # [start_t, frames, lkas presses so far]
  not_tested: str = ""      # why nothing was replayed (zero counts there mean no data, not clean)

  @property
  def worst_desync(self) -> int:
    return max((w[1] for w in self.desync_windows), default=0)


def read_car_start(seg_paths: list[str]) -> RouteCarStart | None:
  fingerprint: str | None = None
  flags: int | None = None
  safety_param = sp_safety_param = 0
  has_switch_status = False
  for p in seg_paths:
    for msg in LogReader(os.path.join(p, "rlog.zst")):
      w = msg.which()
      if w == "carParams" and fingerprint is None:
        fingerprint = msg.carParams.carFingerprint
        configs = msg.carParams.safetyConfigs
        safety_param = int(configs[-1].safetyParam) if len(configs) else 0
      elif w == "carParamsSP" and flags is None:
        flags, sp_safety_param = int(msg.carParamsSP.flags), int(msg.carParamsSP.safetyParam)
      elif w == "can" and not has_switch_status:
        has_switch_status = any(c.address == SWITCH_ADDR and c.src == VEHICLE_BUS and len(c.dat) == 8 for c in msg.can)
      if fingerprint is not None and flags is not None and has_switch_status:
        return RouteCarStart(fingerprint, safety_param, flags, sp_safety_param, True)
  if fingerprint is None:
    return None
  return RouteCarStart(fingerprint, safety_param, flags, sp_safety_param, has_switch_status)


def mapping_params(flags: int) -> dict[str, int]:
  """The car start's MADS button params that the flags encode"""
  fingers = next((n for flag, n in SCREEN_FLAGS if flags & flag), 0)
  return {"TeslaMadsScreenButton": FINGERS[fingers],
          "TeslaRightScrollTiltLeft": tilt_function(flags, TeslaFlagsSP.TILT_LEFT_PERSONALITY, TeslaFlagsSP.TILT_LEFT_MADS),
          "TeslaRightScrollTiltRight": tilt_function(flags, TeslaFlagsSP.TILT_RIGHT_PERSONALITY, TeslaFlagsSP.TILT_RIGHT_MADS)}


def describe(flags: int) -> str:
  params = mapping_params(flags)
  fingers = next((n for n, ordinal in FINGERS.items() if ordinal == params["TeslaMadsScreenButton"]), 0)
  return (f"screen {f'{fingers}+ fingers' if fingers else 'off'}, tilt left {TILT_NAMES[params['TeslaRightScrollTiltLeft']]}, " +
          f"tilt right {TILT_NAMES[params['TeslaRightScrollTiltRight']]}")


def car_start(route: RouteCarStart, fingers: int | None = None, tilt_left: str | None = None,
              tilt_right: str | None = None) -> tuple[structs.CarParams, structs.CarParamsSP]:
  """The car start both sides replay: the route's own, or the route's mapping with the overrides applied, re-run
  through the car start's own init so the openpilot flags and the panda bits move together"""
  CP = structs.CarParams()
  CP.carFingerprint = route.fingerprint
  CP.brand = "tesla"
  CP_SP = structs.CarParamsSP()
  if route.flags is None:   # no CarParamsSP logged: the vehicle bus, and the screen gesture at the old default
    CP_SP.flags, CP_SP.safetyParam = TeslaFlagsSP.HAS_VEHICLE_BUS.value, TeslaSafetyFlagsSP.HAS_VEHICLE_BUS
    fingers = 3 if fingers is None else fingers
  else:
    CP_SP.flags, CP_SP.safetyParam = route.flags, route.sp_safety_param
  if fingers is None and tilt_left is None and tilt_right is None:
    return CP, CP_SP

  params = mapping_params(CP_SP.flags)
  if fingers is not None:
    params["TeslaMadsScreenButton"] = FINGERS[fingers]
  if tilt_left is not None:
    params["TeslaRightScrollTiltLeft"] = TILT_FUNCTIONS[tilt_left]
  if tilt_right is not None:
    params["TeslaRightScrollTiltRight"] = TILT_FUNCTIONS[tilt_right]
  screen_flags = sum(flag.value for flag, _ in SCREEN_FLAGS)
  CP_SP.flags = (CP_SP.flags & ~(screen_flags | TILT_FLAGS.value)) | (TeslaFlagsSP.HAS_SWC_STATUS.value if route.has_switch_status else 0)
  CP_SP.safetyParam &= ~(SCREEN_SAFETY_BITS | TILT_SAFETY_BITS)
  params_dict = {k: str(v) for k, v in params.items()}
  sp_interfaces._initialize_tesla_mads_screen_button(CP, CP_SP, params_dict)
  sp_interfaces._initialize_tesla_scroll_tilt(CP, CP_SP, params_dict)
  return CP, CP_SP


def setup_panda(sp_safety_param: int, safety_param: int):
  safety = libsafety_py.libsafety
  safety.set_current_safety_param_sp(sp_safety_param)
  if safety.set_safety_hooks(CarParams.SafetyModel.tesla, safety_param) != 0:
    raise RuntimeError(f"the tesla safety mode refused safetyParam {safety_param}")
  safety.init_tests()
  safety.set_mads_params(True, False, False)  # MADS enabled, as it is on the road
  return safety


def run(seg_paths: list[str], fingers: int | None = None, tilt_left: str | None = None,
        tilt_right: str | None = None) -> ReplayResult | None:
  route = read_car_start(seg_paths)
  if route is None:
    return None
  CP, CP_SP = car_start(route, fingers, tilt_left, tilt_right)
  overridden = fingers is not None or tilt_left is not None or tilt_right is not None
  res = ReplayResult(mapping=f"{describe(CP_SP.flags)} [{'override' if overridden else 'from the route'}; " +
                     f"flags=0x{CP_SP.flags:x}, panda safetyParam=0x{CP_SP.safetyParam:x}]")
  if not CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
    # the car start maps neither the gesture nor a tilt without the vehicle bus, and carstate_ext's parser has no
    # Bus.adas then: nothing to replay
    res.not_tested = "no vehicle bus at car start (no 0x3DF on bus 1): no MADS button to replay"
    return res
  ext = CarStateExt(CP, CP_SP)
  cp_adas = CarStateExt.get_parser(CP, CP_SP)[Bus.adas]
  safety = setup_panda(CP_SP.safetyParam, route.safety_param)

  batch: list = []            # the CAN since the last carState, as card reads it: (logMonoTime, frames) per can message
  batch_edges = 0             # the panda MADS button's rising edges in those frames
  op_active = False           # openpilot MADS lateral intent (lkas toggles it)
  desync_run = 0              # consecutive carStates of op-active-but-panda-denied

  for p in seg_paths:
    for msg in LogReader(os.path.join(p, "rlog.zst"), sort_by_time=True):
      w = msg.which()
      if w == "can":
        frames = [(c.address, bytes(c.dat), c.src) for c in msg.can if c.src == VEHICLE_BUS and c.address in SOURCE_ADDRS]
        for address, dat, bus in frames:
          safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, dat))
          batch_edges += safety.safety_a.state.m_mads_state.mads_button.transition == MADS_EDGE_RISING
        batch.append((msg.logMonoTime, frames))
      elif w == "carState":
        res.carstates += 1
        t = msg.logMonoTime / 1e9
        cp_adas.update(batch)
        events = ext.vehicle_bus_button_events(cp_adas)
        lkas = sum(1 for e in events if e.pressed and e.type == ButtonType.lkas)
        res.lkas += lkas
        res.personality += sum(1 for e in events if e.pressed and e.type == ButtonType.gapAdjustCruise)
        res.panda_edges += batch_edges
        if lkas > batch_edges:
          res.lockstep_violations.append((round(t, 2), lkas, batch_edges))
        batch, batch_edges = [], 0
        for _ in range(lkas):
          op_active = not op_active

        if op_active and not safety.get_controls_allowed_lateral():
          if desync_run == 0:
            res.desync_windows.append([round(t, 2), 0, res.lkas])
          desync_run += 1
          res.desync_windows[-1][1] = desync_run
        else:
          desync_run = 0
  return res


def report(res: ReplayResult) -> int:
  print(f"MADS buttons              : {res.mapping}")
  if res.not_tested:
    print("\n=== VERDICT ===")
    print(f"  NOT TESTED: {res.not_tested}")
    return 1
  print(f"carState frames           : {res.carstates}")
  print(f"openpilot lkas events     : {res.lkas}   (driving personality steps: {res.personality})")
  print(f"panda MADS rising edges   : {res.panda_edges}")
  print(f"lockstep violations (openpilot lkas the panda saw no edge for): {len(res.lockstep_violations)}")
  for t, lkas, edges in res.lockstep_violations[:20]:
    print(f"    @ {t:8.2f}s  openpilot lkas={lkas}  panda edges={edges}")
  print(f"desync windows (op-active & panda-denied): {len(res.desync_windows)}")
  for start_t, frames, lkas in res.desync_windows[:20]:
    print(f"    @ {start_t:8.2f}s  {frames:4d} frames  (after lkas event #{lkas})")
  worst = res.worst_desync
  print(f"worst sustained desync    : {worst} frames  (storm fires at 200; fail bar {DESYNC_FAIL_FRAMES})")

  print("\n=== VERDICT ===")
  if res.lockstep_violations:
    print(f"  LOCKSTEP BROKEN: {len(res.lockstep_violations)} openpilot MADS toggle(s) with no panda edge -> storm risk.")
    return 2
  if worst == 0:
    print("  CLEAN: openpilot and panda agree on every frame -- no storm precondition.")
    return 0
  if worst < DESYNC_FAIL_FRAMES:
    print(f"  OK-ish: brief {worst}-frame desync (socket-skew tier), below the {DESYNC_FAIL_FRAMES}-frame bar.")
    return 0
  print(f"  DESYNC: sustained {worst}-frame window -> would storm. The panda is not honoring the MADS button mapping.")
  return 2


def main(argv: list[str]) -> int:
  logio.refuse_unless_offroad("storm_desync_replay")   # a full rlog decode: never on a moving comma
  ap = argparse.ArgumentParser(description="Replay a route's MADS button frames through openpilot and the panda safety.")
  # segments are required: the old fallback named one historical route's on-device paths
  ap.add_argument("segs", nargs="+", help="segment directories (each holding rlog.zst), in order")
  ap.add_argument("--fingers", type=int, choices=sorted(FINGERS), help="replay this screen-gesture minimum (0 = off)")
  ap.add_argument("--tilt-left", choices=sorted(TILT_FUNCTIONS), help="replay this right scroll-wheel tilt-left function")
  ap.add_argument("--tilt-right", choices=sorted(TILT_FUNCTIONS), help="replay this right scroll-wheel tilt-right function")
  args = ap.parse_args(argv)
  res = run(args.segs, args.fingers, args.tilt_left, args.tilt_right)
  if res is None:
    print("FATAL: no carParams in segments")
    return 1
  return report(res)


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
