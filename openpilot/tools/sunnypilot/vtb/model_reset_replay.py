#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Offline replay of the stock driving model across a recurrent-state reset.

When a second driving model (for example one on a USB-attached accelerator) hands control back to the stock small
model, and the small model did not run in the meantime, its recurrent state is reset first. This tool measures, on
real logged frames, how far the freshly reset model's steering output departs from the same model running warm.

For each segment it replays the stock driving model over the logged road + wide-road frame pairs, with the inputs
modeld fed it on the device (calibration, desire, traffic convention, action_t, v_ego), as several lanes in step:
  warm   never reset: the reference, validated against the logged modelV2
  reset  at every --period seconds after --skip: both buffers of every recurrent state pair, the packed host inputs
         and the desire edge are zeroed, then it runs on (what a both-halves reset leaves)
  stale  the same instants, but only the buffer a one-half reset captured is zeroed, so the model reads its own state
         from --stale-age seconds earlier (a one-half reset at odd frame parity)
  hold   no model: follows the warm plan made at the reset instant (a stand-in for holding the last plan)

Per reset it reports curvature, lateral-acceleration, path and steering-angle deltas over --window seconds, the peak
inside --alert-window seconds, the settle time into the warm run's own frame-to-frame band, and an open-loop executed
path through controlsd's curvature limits and the car's angle-steering limits.

Each segment directory needs rlog.zst (or rlog.bz2), fcamera.hevc and ecamera.hevc, and ffmpeg / ffprobe on PATH.
The model is this tree's own stock ModelState (openpilot.selfdrive.modeld.modeld), so its compiled tinygrad pickles
must be built (scons). On macOS it runs on Metal: main() defaults DEV=METAL HCQ_RUNTIME_DEV=CPU:CLANG before tinygrad
is first imported (about 9 ms a frame on an Apple silicon Mac).

Usage:
  model_reset_replay.py /path/to/<route>--<seg> [/path/to/<route>--<seg> ...] --out /tmp/reset_replay
"""
import argparse
import importlib
import json
import math
import os
import subprocess
import sys
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_delta_vm
from opendbc.car.vehicle_model import VehicleModel
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, curv_from_psis
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.tools.lib.logreader import LogReader
from openpilot.tools.sunnypilot.vtb import logio

LAT_SMOOTH_SECONDS = 0.0  # modeld.py
LONG_SMOOTH_SECONDS = 0.3  # modeld.py
TURN_REPULSE = 98  # DesireHelper.turn_repulse
BAND_FLOOR_ACCEL = 0.05  # m/s^2, floor of the warm run's frame-to-frame band
BAND_FLOOR_CURV = 1e-4  # 1/m
SETTLE_HOLD = 1.0  # s a lane must stay inside the band to count as settled
T_IDXS = np.array(ModelConstants.T_IDXS)

SERIES = ('carState', 'carControl', 'controlsState', 'lateralDelay', 'driverMonitoringState', 'extrinsicsCalibration',
          'vehicleParameters')


# *** log parsing ***

@dataclass
class Step:
  t: float  # s since the segment's first model frame (run start, log clock)
  main_idx: int  # fcamera.hevc frame index
  extra_idx: int  # ecamera.hevc frame index
  v_ego: float
  lat_action_t: float
  long_action_t: float
  is_rhd: bool
  desire: int
  rpy_calib: tuple[float, float, float]
  lat_active: bool
  controls_curvature: float
  roll: float
  steer_ratio: float
  stiffness: float
  lane_change_state: int
  logged_curvature: float
  logged_y: tuple[float, float]  # logged modelV2.position.y at 1 s and 2 s


@dataclass
class Segment:
  name: str
  path: str
  CP: Any  # car.CarParams reader
  device_type: str
  sensor: str
  steps: list[Step]
  t0_ns: int
  car_t: np.ndarray  # carState time (s, same clock as Step.t) and vEgo, for the 100 Hz executed path
  car_v: np.ndarray
  skipped_steps: int = 0


def _series(msgs: list, which: str):
  return np.array([m.logMonoTime for m in msgs], dtype=np.int64), [getattr(m, which) for m in msgs]


def _latest(series, t_ns: int):
  times, values = series
  if not len(times):
    return None
  return values[max(int(np.searchsorted(times, t_ns, side='right')) - 1, 0)]


def _desire_from_meta(lane_change_state: int, lane_change_direction: int, turn_direction: int, turn_frames: int) -> tuple[int, int]:
  # DesireHelper.update's desire, from what it logged into modelV2.meta and modelDataV2SP
  if turn_direction != 0:  # TurnDirection.none
    turn_frames += 1
    if turn_frames % TURN_REPULSE == 0:
      return log.Desire.none, turn_frames
    return (log.Desire.turnLeft if turn_direction == 1 else log.Desire.turnRight), turn_frames
  if lane_change_state == log.LaneChangeState.laneChangeStarting:
    if lane_change_direction == log.LaneChangeDirection.left:
      return log.Desire.laneChangeLeft, 0
    if lane_change_direction == log.LaneChangeDirection.right:
      return log.Desire.laneChangeRight, 0
  return log.Desire.none, 0


def load_segment(path: str) -> Segment:
  rlog = next((os.path.join(path, f) for f in ('rlog.zst', 'rlog.bz2', 'rlog') if os.path.isfile(os.path.join(path, f))), None)
  if rlog is None:
    raise FileNotFoundError(f"no rlog in {path}")
  by: dict[str, list] = {}
  for m in LogReader(rlog, sort_by_time=True):
    by.setdefault(m.which(), []).append(m)

  CP = by['carParams'][0].carParams
  device_type = str(by['deviceState'][0].deviceState.deviceType)
  sensor = str(by['narrowRoadCameraState'][0].narrowRoadCameraState.sensor)
  enc_main = {m.narrowRoadEncodeIdx.frameId: m.narrowRoadEncodeIdx.segmentId for m in by['narrowRoadEncodeIdx']}
  enc_extra = {m.wideRoadEncodeIdx.frameId: m.wideRoadEncodeIdx.segmentId for m in by['wideRoadEncodeIdx']}
  series = {w: _series(by.get(w, []), w) for w in SERIES}
  for w in ('carState', 'extrinsicsCalibration'):
    if not len(series[w][0]):
      raise ValueError(f"{path}: no {w} in the log")

  models = by['modelV2']
  sp_times, sp_msgs = _series(by.get('modelDataV2SP', []), 'modelDataV2SP')
  long_delay = CP.longitudinalActuatorDelay + LONG_SMOOTH_SECONDS
  frame_delay, action_delay = DT_MDL, DT_MDL / 2  # modeld.py

  steps: list[Step] = []
  skipped = 0
  desire, turn_frames = log.Desire.none, 0
  t0_ns = None
  for mv_msg in models:
    mv = mv_msg.modelV2
    t_ns = mv_msg.logMonoTime - int(mv.modelExecutionTime * 1e9)  # the inputs modeld read before this run
    main_idx, extra_idx = enc_main.get(mv.frameId), enc_extra.get(mv.frameIdExtra)
    if main_idx is not None and extra_idx is not None:
      t0_ns = t_ns if t0_ns is None else t0_ns
      cs = _latest(series['carState'], t_ns)
      cc = _latest(series['carControl'], t_ns)
      ctl = _latest(series['controlsState'], t_ns)
      ld = _latest(series['lateralDelay'], t_ns)
      dm = _latest(series['driverMonitoringState'], t_ns)
      cal = _latest(series['extrinsicsCalibration'], t_ns)
      vp = _latest(series['vehicleParameters'], t_ns)
      lat_delay = (ld.lateralDelay if ld is not None else CP.steerActuatorDelay) + LAT_SMOOTH_SECONDS
      steps.append(Step(
        t=(t_ns - t0_ns) / 1e9, main_idx=main_idx, extra_idx=extra_idx, v_ego=max(cs.vEgo, 0.),
        lat_action_t=lat_delay + frame_delay + action_delay, long_action_t=long_delay + frame_delay + action_delay,
        is_rhd=bool(dm.isRHD) if dm is not None else False, desire=int(desire), rpy_calib=tuple(cal.rpyCalib),
        lat_active=bool(cc.latActive) if cc is not None else False,
        controls_curvature=float(ctl.curvature) if ctl is not None else 0.,
        roll=float(vp.roll) if vp is not None else 0., steer_ratio=float(vp.steerRatio) if vp is not None else CP.steerRatio,
        stiffness=float(vp.stiffnessFactor) if vp is not None else 1.,
        lane_change_state=mv.meta.laneChangeState.raw, logged_curvature=float(mv.action.desiredCurvature),
        logged_y=tuple(np.interp([1., 2.], T_IDXS, np.array(mv.position.y))) if len(mv.position.y) == len(T_IDXS) else (np.nan, np.nan),
      ))
    else:
      skipped += 1

    # the desire the next frame runs with is what DesireHelper set after this one
    j = int(np.searchsorted(sp_times, mv_msg.logMonoTime, side='left'))
    turn_direction = sp_msgs[j].laneTurnDirection.raw if j < len(sp_msgs) else 0
    desire, turn_frames = _desire_from_meta(mv.meta.laneChangeState.raw, mv.meta.laneChangeDirection.raw, turn_direction, turn_frames)

  if not steps or t0_ns is None:
    raise ValueError(f"{path}: no modelV2 frame pair is in this segment's video")
  car_times, car_states = series['carState']
  return Segment(name=os.path.basename(os.path.normpath(path)), path=path, CP=CP, device_type=device_type, sensor=sensor,
                 steps=steps, t0_ns=t0_ns, car_t=(car_times - t0_ns) / 1e9, car_v=np.array([max(c.vEgo, 0.) for c in car_states]),
                 skipped_steps=skipped)


# *** frames ***

class NV12Stream:
  """Decodes a segment's hevc in order, into the padded NV12 layout camerad hands modeld."""
  def __init__(self, fn: str, w: int, h: int):
    self.w, self.h = w, h
    self.raw_size = w * h * 3 // 2
    stride, y_height, uv_height, _ = get_nv12_info(w, h)
    self.padded = np.zeros(stride * (y_height + uv_height), dtype=np.uint8)
    self.y = self.padded[:stride * h].reshape(h, stride)[:, :w]
    uv_start = stride * y_height
    self.uv = self.padded[uv_start:uv_start + stride * (h // 2)].reshape(h // 2, stride)[:, :w]
    self.idx = -1
    self.proc = subprocess.Popen(["ffmpeg", "-v", "error", "-threads", "0", "-c:v", "hevc", "-vsync", "0", "-f", "hevc", "-flags2", "showall",
                                  "-i", fn, "-f", "rawvideo", "-pix_fmt", "nv12", "pipe:1"], stdout=subprocess.PIPE, bufsize=self.raw_size * 4)
    assert self.proc.stdout is not None
    self.stdout = self.proc.stdout

  def get(self, idx: int) -> np.ndarray:
    assert idx >= self.idx, "frames are read in order"
    while self.idx < idx:
      raw = self.stdout.read(self.raw_size)  # a buffered pipe read returns the whole frame unless the video ended
      if len(raw) < self.raw_size:
        raise EOFError(f"video ended before frame {idx}")
      self.idx += 1
      if self.idx == idx:
        frame = np.frombuffer(raw, dtype=np.uint8)
        self.y[:] = frame[:self.w * self.h].reshape(self.h, self.w)
        self.uv[:] = frame[self.w * self.h:].reshape(self.h // 2, self.w)
    return self.padded

  def close(self) -> None:
    self.proc.kill()
    self.proc.wait()


def video_size(fn: str) -> tuple[int, int]:
  out = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries", "stream=width,height", "-of", "csv=p=0", fn])
  w, h = (int(x) for x in out.decode().strip().split(','))
  return w, h


# *** model lanes ***

def _modeld():
  return importlib.import_module('openpilot.selfdrive.modeld.modeld')


class Lane:
  """One stock ModelState with modeld's per-frame action handling."""
  def __init__(self, name: str, cam_w: int, cam_h: int):
    self.name = name
    self.model = _modeld().ModelState(cam_w, cam_h, False)
    self.model.warmup()
    self.prev_action = log.ModelDataV2.Action()
    self.reset_id: int | None = None
    self.until = -math.inf
    self.rec: dict[str, list] = {}

  def pairs(self):
    return [(self.model.input_queues[name], self.model.outputs[next_name]) for name, next_name in self.model.state_pairs.items()]

  def reset_both_halves(self) -> None:
    # both buffers of each recurrent pair (modeld swaps them every frame), the packed host inputs and the desire edge
    from tinygrad.tensor import Tensor
    Tensor.realize(*(q.assign(0) for pair in self.pairs() for q in pair))
    self.model.packed_input.fill(0)
    self.model.prev_desire.fill(0)

  def reset_one_half(self, stale: dict[str, np.ndarray]) -> None:
    # a one-half reset at odd frame parity: the buffer it captured is now the write half, so it zeroes that one, and
    # the read half keeps the state the model left there when it last ran (`stale`)
    from tinygrad.device import Buffer
    from tinygrad.tensor import Tensor
    Tensor.realize(*(out.assign(0) for _, out in self.pairs()))
    for name in self.model.state_pairs:
      src = np.ascontiguousarray(stale[name])
      self.model.input_queues[name]._buffer().copy_from(Buffer('NPY', src.nbytes, opaque=memoryview(bytearray(src.tobytes()))))
    self.model.packed_input.fill(0)
    self.model.prev_desire.fill(0)

  def snapshot(self) -> dict[str, np.ndarray]:
    # what the next frame reads: run() swapped next_state into input_queues
    return {name: self.model.input_queues[name].numpy().copy() for name in self.model.state_pairs}

  def start(self, reset_id: int, until: float, prev_action) -> None:
    self.reset_id, self.until = reset_id, until
    self.prev_action = log.ModelDataV2.Action(desiredCurvature=prev_action.desiredCurvature,
                                              desiredAcceleration=prev_action.desiredAcceleration, shouldStop=prev_action.shouldStop)
    self.rec = {k: [] for k in ('i', 'curvature', 'accel', 'y1', 'y2')}

  def run(self, i: int, step: Step, bufs, transforms, inputs, keep_plan: bool = False) -> None:
    out = self.model.run(bufs, transforms, {k: v.copy() for k, v in inputs.items()})
    if not step.lat_active:
      self.prev_action.desiredCurvature = step.controls_curvature
    action = _modeld().get_action_from_model(out, self.prev_action, step.lat_action_t, step.long_action_t, step.v_ego)
    self.prev_action = action
    plan = out['plan'][0]
    y1, y2 = np.interp([1., 2.], T_IDXS, plan[:, Plan.POSITION][:, 1])
    self.rec['i'].append(i)
    self.rec['curvature'].append(action.desiredCurvature)
    self.rec['accel'].append(float(out['action'][0, 0]) if 'action' in out else action.desiredCurvature * max(2.5, step.v_ego) ** 2)
    self.rec['y1'].append(y1)
    self.rec['y2'].append(y2)
    if keep_plan:
      self.rec.setdefault('yaw', []).append(plan[:, Plan.T_FROM_CURRENT_EULER][:, 2].copy())
      self.rec.setdefault('yaw_rate', []).append(plan[:, Plan.ORIENTATION_RATE][:, 2].copy())


# *** steering ***

def _limits(CP):
  # the car's angle-steering limits (AngleSteeringLimitsVM) and the vehicle model its car controller limits with
  try:
    params = importlib.import_module(f'opendbc.car.{CP.brand}.values').CarControllerParams
    limits_ok = hasattr(params, 'ANGLE_LIMITS') and hasattr(params.ANGLE_LIMITS, 'MAX_LATERAL_JERK')
  except (ImportError, AttributeError):
    params, limits_ok = None, False
  if not limits_ok:
    return None, None
  try:
    safety_cp = importlib.import_module(f'opendbc.car.{CP.brand}.carcontroller').get_safety_CP()
  except (ImportError, AttributeError):
    safety_cp = CP
  return params, VehicleModel(safety_cp)


class Steering:
  def __init__(self, CP):
    self.CP = CP
    self.VM = VehicleModel(CP)
    self.params, self.VM_limits = _limits(CP)

  def update(self, step: Step) -> None:
    self.VM.update_params(max(step.stiffness, .1), max(step.steer_ratio, .1))

  def angle(self, curvature: float, v: float, roll: float = 0.) -> float:
    # latcontrol_angle, without the angle offset (it cancels in every difference)
    return math.degrees(self.VM.get_steer_from_curvature(-curvature, v, roll))

  def curvature(self, angle: float, v: float, roll: float = 0.) -> float:
    return -self.VM.calc_curvature(math.radians(angle), v, roll)

  def rate_limit(self, v: float) -> float:
    # deg/s the car controller lets the commanded angle move at this speed
    if self.params is None:
      return math.inf
    lim = self.params.ANGLE_LIMITS
    delta = min(get_max_angle_delta_vm(max(v, 1.), self.VM_limits, self.params), lim.MAX_ANGLE_RATE)
    return delta / (DT_CTRL * self.params.STEER_STEP)

  def execute(self, t_model: np.ndarray, curv_model: np.ndarray, car_t: np.ndarray, car_v: np.ndarray, roll: float,
              curv0: float, duration: float) -> dict[str, np.ndarray]:
    """Open-loop: the model's curvature, held between frames, through controlsd's clip_curvature and the car
    controller's angle limits at 100 Hz. Returns the commanded angle and the curvature the car would drive."""
    n = round(duration / DT_CTRL)
    t = t_model[0] + np.arange(n) * DT_CTRL
    v = np.interp(t, car_t, car_v)
    idx = np.clip(np.searchsorted(t_model, t + 1e-6, side='right') - 1, 0, len(t_model) - 1)
    desired, angle_des, apply_angle, executed = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n)
    prev_curv = curv0
    apply_last = self.angle(curv0, v[0], roll)
    for k in range(n):
      prev_curv, _ = clip_curvature(v[k], prev_curv, float(curv_model[idx[k]]), roll)
      desired[k] = prev_curv
      angle_des[k] = self.angle(prev_curv, v[k], roll)
      if self.params is not None:
        if k % self.params.STEER_STEP == 0:
          apply_last = apply_steer_angle_limits_vm(angle_des[k], apply_last, v[k], 0., True, self.params, self.VM_limits)
      else:
        apply_last = angle_des[k]
      apply_angle[k] = apply_last
      executed[k] = self.curvature(apply_last, v[k], roll)
    return {'t': t - t[0], 'v': v, 'desired': desired, 'angle_des': angle_des, 'angle': apply_angle, 'executed': executed}


# *** metrics ***

def _band(values: np.ndarray, floor: float) -> float:
  d = np.abs(np.diff(values))
  return max(float(np.percentile(d, 95)) if len(d) else floor, floor)


def _settle(t: np.ndarray, err: np.ndarray, band: float, track_end: float) -> float | None:
  # earliest time after which the error stays inside the band to the end of the tracked window, held >= SETTLE_HOLD
  outside = np.nonzero(err > band)[0]
  if not len(outside):
    return 0.
  j = outside[-1] + 1
  if j >= len(t) or track_end - t[j] < SETTLE_HOLD:
    return None
  return float(t[j] - t[0])


def _open_loop_drift(t: np.ndarray, v: np.ndarray, dcurv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  # heading (rad) and lateral offset (m) a curvature error drives, small angles, nothing correcting it
  heading = np.concatenate(([0.], np.cumsum(v[:-1] * dcurv[:-1] * np.diff(t))))
  return heading, np.concatenate(([0.], np.cumsum(v[:-1] * heading[:-1] * np.diff(t))))


def lane_metrics(seg: Segment, steer: Steering, warm: dict, lane_idx: np.ndarray, lane: dict, t_reset: float, args) -> dict:
  steps = seg.steps
  i0 = int(lane_idx[0])
  t = np.array([steps[i].t for i in lane_idx]) - t_reset
  v = np.array([steps[i].v_ego for i in lane_idx])
  wk, lk = warm['curvature'][lane_idx], np.asarray(lane['curvature'])
  dk = np.abs(lk - wk)
  da = dk * v ** 2
  dy1 = np.abs(np.asarray(lane['y1']) - warm['y1'][lane_idx])
  dy2 = np.abs(np.asarray(lane['y2']) - warm['y2'][lane_idx])
  win, alert = t < args.window, t < args.alert_window

  steer.update(steps[i0])
  roll = steps[i0].roll
  ang_lane = np.array([steer.angle(k, max(vv, .1)) for k, vv in zip(lk, v, strict=True)])
  ang_warm = np.array([steer.angle(k, max(vv, .1)) for k, vv in zip(wk, v, strict=True)])
  prev_warm_curv = warm['curvature'][i0 - 1] if i0 > 0 else wk[0]
  prev_angle = steer.angle(prev_warm_curv, max(v[0], .1))
  dt = np.diff(np.concatenate(([t[0] - DT_MDL], t)))
  rate_lane = np.abs(np.diff(np.concatenate(([prev_angle], ang_lane)))) / np.maximum(dt, 1e-3)
  rate_warm = np.abs(np.diff(np.concatenate(([prev_angle], ang_warm)))) / np.maximum(dt, 1e-3)
  limit = np.array([steer.rate_limit(vv) for vv in v])

  # the warm run's own frame-to-frame band, around the reset
  t_all = np.array([s.t for s in steps])
  near = (t_all >= t_reset - 5.) & (t_all <= t_reset + args.track)
  warm_a = warm['curvature'][near] * np.array([s.v_ego for s in steps])[near] ** 2
  band_a = _band(warm_a, BAND_FLOOR_ACCEL)
  band_k = _band(warm['curvature'][near], BAND_FLOOR_CURV)

  t_model = np.array([steps[i].t for i in lane_idx])
  ex_lane = steer.execute(t_model, lk, seg.car_t, seg.car_v, roll, prev_warm_curv, args.window)
  ex_warm = steer.execute(t_model, wk, seg.car_t, seg.car_v, roll, prev_warm_curv, args.window)
  ex_dk = ex_lane['executed'] - ex_warm['executed']
  ex_t = ex_lane['t']
  ex_alert = ex_t < args.alert_window
  heading, offset = _open_loop_drift(ex_t, ex_lane['v'], ex_dk)
  settle_a = _settle(t, da, band_a, args.track)
  t_settle = min(settle_a if settle_a is not None else math.inf, args.alert_window)

  def at(x, ts):
    return float(abs(np.interp(ts, ex_t, x)))

  def limited(ex):
    return float(np.mean(np.abs(ex['angle_des'] - ex['angle'])[ex_alert] > 0.1))

  def peak(x, mask):
    return float(np.max(x[mask])) if np.any(mask) else float('nan')

  return {
    'first_dcurv': float(dk[0]), 'first_daccel': float(da[0]), 'first_dangle': float(abs(ang_lane[0] - ang_warm[0])),
    'dcurv_max': peak(dk, win), 'dcurv_p95': float(np.percentile(dk[win], 95)),
    'daccel_max': peak(da, win), 'daccel_p95': float(np.percentile(da[win], 95)),
    'dy1_max': peak(dy1, win), 'dy2_max': peak(dy2, win),
    'dangle_max': peak(np.abs(ang_lane - ang_warm), win),
    'peak3_dcurv': peak(dk, alert), 'peak3_daccel': peak(da, alert), 'peak3_dy1': peak(dy1, alert), 'peak3_dy2': peak(dy2, alert),
    'peak3_dangle': peak(np.abs(ang_lane - ang_warm), alert),
    'peak3_rate': peak(rate_lane, alert), 'peak3_rate_warm': peak(rate_warm, alert), 'rate_limit': float(np.min(limit[alert])),
    'peak3_rate_over_limit': peak(rate_lane / limit, alert), 'peak3_rate_warm_over_limit': peak(rate_warm / limit, alert),
    'band_accel': band_a, 'band_curv': band_k,
    'settle_accel': settle_a, 'settle_curv': _settle(t, dk, band_k, args.track),
    'exec_peak3_dangle': peak(np.abs(ex_lane['angle'] - ex_warm['angle']), ex_alert),
    'exec_peak3_daccel': peak(np.abs(ex_dk) * ex_lane['v'] ** 2, ex_alert),
    'exec_peak3_heading_deg': math.degrees(peak(np.abs(heading), ex_alert)),
    'exec_offset_1s': at(offset, 1.), 'exec_offset_2s': at(offset, 2.), 'exec_offset_3s': at(offset, args.alert_window),
    'exec_offset_settle': at(offset, t_settle),
    'exec_limited_frac3': limited(ex_lane), 'exec_limited_frac3_warm': limited(ex_warm),
  }


def hold_curvature(seg: Segment, warm: dict, i0: int, lane_idx: np.ndarray) -> np.ndarray:
  # follow the plan made at i0 open-loop: at tau into it, the curvature get_curvature_from_plan would give from
  # the plan re-based to tau (yaw relative to the yaw at tau, yaw rate at tau)
  yaw, yaw_rate = warm['yaw'][i0], warm['yaw_rate'][i0]
  out = []
  for i in lane_idx:
    s = seg.steps[i]
    tau = s.t - seg.steps[i0].t
    psi = np.interp(tau + s.lat_action_t, T_IDXS, yaw) - np.interp(tau, T_IDXS, yaw)
    out.append(float(curv_from_psis(psi, np.interp(tau, T_IDXS, yaw_rate), s.v_ego, s.lat_action_t)))
  return np.array(out)


def validation(seg: Segment, warm: dict, skip: float) -> dict:
  t = np.array([s.t for s in seg.steps])
  v = np.array([s.v_ego for s in seg.steps])
  m = t >= skip
  logged = np.array([s.logged_curvature for s in seg.steps])
  ly = np.array([s.logged_y for s in seg.steps])
  moving = m & (v > 1.)
  err = warm['curvature'] - logged
  res = {
    'n': int(m.sum()),
    'curv_corr': float(np.corrcoef(warm['curvature'][m], logged[m])[0, 1]) if m.sum() > 2 and np.std(logged[m]) > 0 else float('nan'),
    'curv_rmse': float(np.sqrt(np.mean(err[m] ** 2))), 'curv_rms_logged': float(np.sqrt(np.mean(logged[m] ** 2))),
    'curv_p95_abs_err': float(np.percentile(np.abs(err[m]), 95)),
    'accel_rmse_moving': float(np.sqrt(np.mean((err[moving] * v[moving] ** 2) ** 2))) if moving.any() else float('nan'),
    'accel_rms_logged_moving': float(np.sqrt(np.mean((logged[moving] * v[moving] ** 2) ** 2))) if moving.any() else float('nan'),
  }
  for j, name in enumerate(('y1', 'y2')):
    ok = m & np.isfinite(ly[:, j])
    res[f'{name}_corr'] = float(np.corrcoef(warm[name][ok], ly[ok, j])[0, 1]) if ok.sum() > 2 else float('nan')
    res[f'{name}_rmse'] = float(np.sqrt(np.mean((warm[name][ok] - ly[ok, j]) ** 2))) if ok.any() else float('nan')
  # cold start of the warm lane itself: how long until it tracks the device, which ran warm into this segment
  res['cold_start_curv_rmse_first5s'] = float(np.sqrt(np.mean(err[t < 5.] ** 2)))
  return res


# *** replay ***

@dataclass
class Variant:
  name: str
  lanes: list[Lane] = field(default_factory=list)


def replay_segment(seg: Segment, args, foreign_state: dict | None = None) -> tuple[dict, dict, dict | None]:
  fcam, ecam = os.path.join(seg.path, 'fcamera.hevc'), os.path.join(seg.path, 'ecamera.hevc')
  cam_w, cam_h = video_size(fcam)
  assert video_size(ecam) == (cam_w, cam_h), "road and wide-road video sizes differ"
  dc = DEVICE_CAMERAS[(seg.device_type, seg.sensor)]
  steer = Steering(seg.CP)

  steps = seg.steps
  t_steps = np.array([s.t for s in steps])
  t_end = t_steps[-1]
  resets = []
  r_t = args.skip
  while r_t + args.window <= t_end + 1e-6:
    resets.append(int(np.searchsorted(t_steps, r_t - 1e-6)))
    r_t += args.period
  reset_of = {i0: r for r, i0 in enumerate(resets)}
  n_lanes = max(1, math.ceil(args.track / args.period))
  variants = [Variant('reset'), Variant('stale')] + ([Variant('foreign')] if foreign_state is not None else [])
  warm = Lane('warm', cam_w, cam_h)
  for var in variants:
    var.lanes = [Lane(f'{var.name}{k}', cam_w, cam_h) for k in range(n_lanes)]

  stale_at = {}
  for r, i0 in enumerate(resets):
    t_snap = t_steps[i0] - args.stale_age
    if t_snap >= args.skip:
      stale_at.setdefault(int(np.searchsorted(t_steps, t_snap - 1e-6)), []).append(r)
  snapshots: dict[int, dict] = {}
  results: dict[tuple[int, str], tuple[np.ndarray, dict]] = {}

  main, extra = NV12Stream(fcam, cam_w, cam_h), NV12Stream(ecam, cam_w, cam_h)
  warm.start(-1, math.inf, warm.prev_action)
  last_state = None
  st = time.monotonic()
  try:
    for i, step in enumerate(steps):
      bufs = {'img': main.get(step.main_idx), 'big_img': extra.get(step.extra_idx)}
      calib = np.array(step.rpy_calib, dtype=np.float32)
      transforms = {'img': get_warp_matrix(calib, dc.narrow_road.intrinsics, False).astype(np.float32),
                    'big_img': get_warp_matrix(calib, dc.wide_road.intrinsics, True).astype(np.float32)}
      vec_desire = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
      if 0 <= step.desire < ModelConstants.DESIRE_LEN:
        vec_desire[step.desire] = 1
      traffic = np.zeros(2, dtype=np.float32)
      traffic[int(step.is_rhd)] = 1
      inputs = {'desire_pulse': vec_desire, 'traffic_convention': traffic,
                'action_t': np.array([step.lat_action_t, step.long_action_t], dtype=np.float32)}

      if i in reset_of:
        r = reset_of[i]
        for var in variants:
          lane = var.lanes[r % n_lanes]
          if lane.reset_id is not None:
            results[(lane.reset_id, var.name)] = (np.array(lane.rec['i']), lane.rec)
            lane.reset_id = None
          if var.name == 'reset':
            lane.reset_both_halves()
          elif var.name == 'stale':
            if r not in snapshots:
              continue
            lane.reset_one_half(snapshots.pop(r))
          elif var.name == 'foreign':
            assert foreign_state is not None
            lane.reset_one_half(foreign_state)
          lane.start(r, step.t + args.track, warm.prev_action)

      for var in variants:
        for lane in var.lanes:
          if lane.reset_id is not None and step.t < lane.until:
            lane.run(i, step, bufs, transforms, inputs)
          elif lane.reset_id is not None:
            results[(lane.reset_id, var.name)] = (np.array(lane.rec['i']), lane.rec)
            lane.reset_id = None
      warm.run(i, step, bufs, transforms, inputs, keep_plan=True)
      for r in stale_at.get(i, []):
        snapshots[r] = warm.snapshot()
      if i == len(steps) - 1:
        last_state = warm.snapshot()
      if args.verbose and i % 200 == 0:
        print(f"  {seg.name}: frame {i}/{len(steps)} t={step.t:.1f}s {time.monotonic() - st:.0f}s", flush=True)
  finally:
    main.close()
    extra.close()
  for var in variants:
    for lane in var.lanes:
      if lane.reset_id is not None:
        results[(lane.reset_id, var.name)] = (np.array(lane.rec['i']), lane.rec)

  warm_arr = {k: np.asarray(v) for k, v in warm.rec.items()}
  out = {'segment': seg.name, 'frames': len(steps), 'skipped_frames': seg.skipped_steps, 'duration': float(t_end),
         'brand': str(seg.CP.brand), 'steer_control': str(seg.CP.steerControlType), 'replay_s': time.monotonic() - st,
         'validation': validation(seg, warm_arr, args.skip), 'resets': []}
  arrays = {'t': t_steps, 'v': np.array([s.v_ego for s in steps]), 'logged_curvature': np.array([s.logged_curvature for s in steps]),
            'logged_y': np.array([s.logged_y for s in steps]), 'lat_active': np.array([s.lat_active for s in steps]),
            'warm_curvature': warm_arr['curvature'], 'warm_accel': warm_arr['accel'], 'warm_y1': warm_arr['y1'], 'warm_y2': warm_arr['y2'],
            'resets': np.array(resets)}

  for r, i0 in enumerate(resets):
    s0 = steps[i0]
    win = (t_steps >= s0.t) & (t_steps < s0.t + args.window)
    entry = {'index': r, 't': float(s0.t), 'v_ego': float(s0.v_ego), 'v_mean': float(np.mean(arrays['v'][win])),
             'lat_active': s0.lat_active, 'lane_change_state': s0.lane_change_state, 'desire': s0.desire,
             'warm_curv_abs_max': float(np.max(np.abs(warm_arr['curvature'][win]))),
             'warm_accel_abs_max': float(np.max(np.abs(warm_arr['curvature'][win] * arrays['v'][win] ** 2)))}
    for name in ('reset', 'stale', 'foreign'):
      if (r, name) in results:
        idx, rec = results[(r, name)]
        entry[name] = lane_metrics(seg, steer, warm_arr, idx, rec, s0.t, args)
        arrays[f'r{r}_{name}_i'] = idx
        arrays[f'r{r}_{name}_curvature'] = np.asarray(rec['curvature'])
    hold_idx = np.nonzero((t_steps >= s0.t) & (t_steps < s0.t + args.track))[0]
    hold = {'curvature': hold_curvature(seg, warm_arr, i0, hold_idx), 'y1': warm_arr['y1'][hold_idx] * np.nan,
            'y2': warm_arr['y2'][hold_idx] * np.nan}
    entry['hold'] = lane_metrics(seg, steer, warm_arr, hold_idx, hold, s0.t, args)
    arrays[f'r{r}_hold_i'] = hold_idx
    arrays[f'r{r}_hold_curvature'] = hold['curvature']
    out['resets'].append(entry)
  return out, arrays, last_state


def summarize(results: list[dict]) -> None:
  rows = []
  for res in results:
    val = res['validation']
    print(f"{res['segment']}: {res['frames']} frames, warm vs logged curvature r={val['curv_corr']:.4f} rmse={val['curv_rmse']:.2e} " +
          f"(logged rms {val['curv_rms_logged']:.2e}), lat-accel rmse {val['accel_rmse_moving']:.3f} m/s^2")
    rows += res['resets']
  for name in ('reset', 'stale', 'foreign', 'hold'):
    ent = [r[name] for r in rows if name in r and r['v_mean'] > 5.]
    if not ent:
      continue
    def q(key, ent=ent):
      return '/'.join(f"{np.nanpercentile([e[key] for e in ent], p):.2f}" for p in (50, 95, 100))
    settled = [e['settle_accel'] for e in ent if e['settle_accel'] is not None]
    parts = [f"{name:8s} n={len(ent):3d} (v>5 m/s), p50/p95/max:", f"peak3 dlat-accel {q('peak3_daccel')} m/s^2",
             f"exec dlat-accel {q('exec_peak3_daccel')} m/s^2", f"offset@settle {q('exec_offset_settle')} m",
             f"settled {len(settled)}/{len(ent)} p50 {np.median(settled) if settled else float('nan'):.2f}s"]
    print("  ".join(parts))


def _metal_defaults() -> None:
  # tinygrad reads these at its first import (the model lanes import modeld lazily): Metal for the model, the CPU for
  # the host-side runtime. Here rather than at import, so importing this module changes no process environment
  if sys.platform == 'darwin':
    os.environ.setdefault('DEV', 'METAL')
    os.environ.setdefault('HCQ_RUNTIME_DEV', 'CPU:CLANG')


def main():
  logio.refuse_unless_offroad("model_reset_replay")   # a full rlog decode: never on a moving comma
  _metal_defaults()
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('segments', nargs='+', help='segment directories (<route>--<seg>) holding rlog + fcamera/ecamera.hevc')
  parser.add_argument('--out', required=True, help='output directory (one json + npz per segment)')
  parser.add_argument('--skip', type=float, default=10., help='s before the first reset; the warm lane starts cold too')
  parser.add_argument('--period', type=float, default=5., help='s between resets')
  parser.add_argument('--window', type=float, default=5., help='s after each reset the metrics cover')
  parser.add_argument('--alert-window', type=float, default=3., help='s of the soft-disable window the peaks cover')
  parser.add_argument('--track', type=float, default=8., help='s each reset lane runs (settle time is censored here)')
  parser.add_argument('--stale-age', type=float, default=10., help='s between the stale state and the reset (one-half variant)')
  parser.add_argument('--foreign', action='store_true', help='also reset one half onto the previous segment\'s final state')
  parser.add_argument('-v', '--verbose', action='store_true')
  args = parser.parse_args()
  assert args.track >= args.window >= args.alert_window, "--track >= --window >= --alert-window"

  os.makedirs(args.out, exist_ok=True)
  results, foreign = [], None
  for path in args.segments:
    st = time.monotonic()
    seg = load_segment(path)
    res, arrays, last_state = replay_segment(seg, args, foreign if args.foreign else None)
    foreign = last_state
    with open(os.path.join(args.out, f'{seg.name}.json'), 'w') as f:
      json.dump(res, f, indent=1)
    np.savez_compressed(os.path.join(args.out, f'{seg.name}.npz'), **arrays)
    results.append(res)
    print(f"{seg.name}: {len(res['resets'])} resets in {time.monotonic() - st:.0f}s", flush=True)
  summarize(results)


if __name__ == "__main__":
  main()
