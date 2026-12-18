"""Centralized VTB offline-analysis constants — pure literals, no heavy imports.

Single source of truth for the thresholds shared across the VTB tools
(fit_steer_inertia, analyze_shadow, live_watch, transcribe_events, logio, device_health, eval_integrated). Kept
deliberately import-light (stdlib only — no cereal / opendbc / raylib) so headless
tools like live_watch can import it without a display or car toolchain on PATH. Its one
import, device_profile, is stdlib-only too.

NOTE: DT_LAT_CTRL is intentionally NOT here — it derives from opendbc
`CarControllerParams.STEER_STEP` + `common.realtime.DT_CTRL`, which would drag opendbc
onto this pure-constants path. It stays defined once in fit_steer_inertia.py.

The VTB_* fit/FF thresholds mirror the DevUI's
selfdrive/ui/sunnypilot/onroad/developer_ui/vtb_fit.py — if you retune them there,
mirror the change here (that module can't be imported headless: it pulls in raylib).
"""

from openpilot.tools.sunnypilot.vtb import device_profile

# steering-torque thresholds (mirror opendbc coop_steering.py)
DEADZONE_NM = 0.5              # STEER_OVERRIDE_MIN_TORQUE — hands-off torque gate
ALPHA_FLOOR = 5.0             # rad/s^2 — min |alpha| excitation for a usable legacy-ID sample
DEFAULT_RC = 0.04            # STEER_ALPHA_FILTER_RC — causal-alpha LPF time constant
GAP_S = 0.05                # carState spacing above this starts a new contiguous run

# inertia-J literature plausibility band (kg*m^2)
J_LIT_LO, J_LIT_HI = 0.05, 0.15

# fit / FF gates
# VTB_FIT_SAMPLES is the live FIT meter's "ready" floor (2.0 s of usable samples at 100 Hz), NOT a fit gate: the v2
# fit_steer_inertia estimator has no sample-count gate. It labels a fit DATA-INFORMED (observability > 1, the data
# moved J off the prior) or PRIOR-DOMINATED (exit 2, the normal result of a drive without excitation).
VTB_FIT_SAMPLES = 200        # live FIT meter "ready" floor (= 2.0 s at 100 Hz); a floor, not "trustworthy"
VTB_FF_LIMIT = 2.5          # Nm — inertia FF clamp (STEER_INERTIA_TORQUE_LIMIT)

# transcribe FF-engaged Schmitt trigger + deadzone-guard canary epsilon
FF_ON_NM = 0.05             # |tauInertia| above this -> ff_engaged
FF_OFF_NM = 0.01            # |tauInertia| below this -> ff_idle (hysteresis)
GUARD_EPS = 1e-6           # a deadzone-guard violation is |tauInertia| > this while in-deadzone

# segment 0's first seconds: the onroad start-up, when driver monitoring comes up (a ~400 ms driverStateV2 gap about 3 s
# in) and the panda's RX checks settle (safetyRxChecksInvalid, hence controlsMismatch, about 6-7 s in on some drives).
# device_health and eval_integrated report what falls in it on its own instead of judging it against mid-drive limits.
ONROAD_START_WINDOW_S = 10.0

# Local rlog roots, one per device profile (device_profile.py), default device first; historical
# roots stay readable. Without a profile file this is the single historical root, exactly as before.
# logio resolves lazily through device_profile (so --device and $VTB_DEVICES_FILE take effect);
# this import-time tuple is kept for callers that only print it.
LOCAL_LOG_ROOTS = device_profile.roots_tuple()

# Per-hardware facts keyed by InitData.DeviceType (public: derivable from any rlog's initData).
# Thermal bands mirror openpilot/system/hardware/hardwared.py THERMAL_BANDS; fan_offset mirrors
# fan_controller.py OFFSET (the fan setpoint is raised 5 C on tici/tizi); has_ambient = the
# deviceState carries a real intakeTempC (the mici thermal config defines intake/exhaust zones).
DEVICE_HW: dict[str, dict] = {
  "tici": {"label": "comma three", "ok_max_c": 96.0, "overheated_c": (88.0, 107.0), "critical_c": 94.0,
           "has_ambient": False, "fan_offset": 5, "ui": "big"},
  "tizi": {"label": "comma 3X", "ok_max_c": 96.0, "overheated_c": (88.0, 107.0), "critical_c": 94.0,
           "has_ambient": False, "fan_offset": 5, "ui": "big"},
  "mici": {"label": "comma 4", "ok_max_c": 100.0, "overheated_c": (92.0, 107.0), "critical_c": 98.0,
           "has_ambient": True, "fan_offset": 0, "ui": "mici"},
}
DEFAULT_DEVICE_TYPE = "tizi"   # routes with no initData predate the comma 4: treat them as 3X


def device_hw(device_type: str | None) -> dict:
  """DEVICE_HW row for a deviceType string, falling back to the 3X row for unknown/missing types."""
  return DEVICE_HW.get(device_type or DEFAULT_DEVICE_TYPE, DEVICE_HW[DEFAULT_DEVICE_TYPE])
