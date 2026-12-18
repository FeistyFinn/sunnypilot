"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable

from openpilot.common.params import Params
from opendbc.car import structs
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP


MADS_NO_ACC_MAIN_BUTTON = ("rivian", "tesla")


class MadsSteeringModeOnBrake:
  REMAIN_ACTIVE = 0
  PAUSE = 1
  DISENGAGE = 2


def tesla_has_vehicle_bus(CP_SP: structs.CarParamsSP | None) -> bool:
  """True when the car exposes the VEHICLE bus (the deprecated Tesla harness), which is what carries the
  multi-finger screen-button signal. CP_SP is None in the UI until a car has been seen once."""
  return CP_SP is not None and bool(CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS)


def tesla_manual_fingerprint(bundle) -> bool:
  """True when the owner picked a Tesla platform by hand (CarPlatformBundle). A manual fingerprint is the fallback for
  when a Tesla software update breaks FW fingerprinting, so it must not leave Tesla settings unreachable."""
  return isinstance(bundle, dict) and bundle.get("brand") == "tesla" and bool(bundle.get("platform"))


def tesla_screen_button_configurable(CP_SP: structs.CarParamsSP | None, bundle) -> bool:
  """THE predicate for showing the MADS screen-button picker (comma 4 + comma 3X panels; sunnylink mirrors it in
  settings_ui_src/pages/vehicle.yaml, for that picker and the two right scroll-wheel tilt pickers alike, locked by
  mads/tests/test_screen_button_visibility_parity.py).

  Shown when the car start detected the vehicle bus, OR a manual Tesla fingerprint is selected -- then the choice is
  stored ahead of the car start. Safety-neutral either way: TeslaMadsScreenButton is read only at car start and applied
  only if HAS_VEHICLE_BUS is detected there (opendbc _initialize_tesla_mads_screen_button), and the panda and
  carstate_ext both take N from that same CP_SP. Without the vehicle bus a stored count simply has no effect."""
  return tesla_has_vehicle_bus(CP_SP) or tesla_manual_fingerprint(bundle)


def tesla_tilt_mads(CP_SP: structs.CarParamsSP | None) -> bool:
  """True when the car start mapped a right scroll-wheel tilt click to MADS: the EFFECTIVE CP_SP flags, not the stored
  params. opendbc _initialize_tesla_scroll_tilt sets TILT_*_MADS only with the vehicle bus AND VCLEFT_switchStatus
  detected, together with the panda's MADS tilt bits, so this is a MADS button the car really has."""
  return CP_SP is not None and bool(CP_SP.flags & (TeslaFlagsSP.TILT_LEFT_MADS | TeslaFlagsSP.TILT_RIGHT_MADS))


def tesla_tilt_mads_selected(tilt_left: int | None, tilt_right: int | None) -> bool:
  """True when either stored tilt param (TeslaRightScrollTiltLeft / TeslaRightScrollTiltRight) selects MADS: what a
  settings page sees before the car start. Only the exact ScrollTiltFunction.MADS ordinal counts, since opendbc treats
  an out-of-range or unparsable value as Off."""
  return ScrollTiltFunction.MADS in (tilt_left, tilt_right)


def tesla_has_swc_status(CP_SP: structs.CarParamsSP | None) -> bool:
  """True when the car start detected VCLEFT_switchStatus (an 8-byte 0x3C2) on the vehicle bus: HAS_SWC_STATUS, without
  which opendbc maps no right scroll-wheel tilt click at all. CP_SP is None in the UI until a car has been seen once."""
  return CP_SP is not None and bool(CP_SP.flags & TeslaFlagsSP.HAS_SWC_STATUS)


def tesla_tilt_mads_configured(CP_SP: structs.CarParamsSP | None, tilt_left: int | None, tilt_right: int | None) -> bool:
  """The settings pages' answer to "is a right scroll-wheel tilt click a MADS button": a stored tilt param on MADS
  (tesla_tilt_mads_selected) on a car whose last start detected VCLEFT_switchStatus (tesla_has_swc_status). Where
  is_mads_limited reads the tilt (a vehicle-bus Tesla), it gives the car start's tesla_tilt_mads_at_car_start answer over
  every input: with MADS on, opendbc sets TILT_*_MADS only with HAS_SWC_STATUS, and with MADS off the car start reads the
  same stored selection behind the same bit (mads/tests/test_mads_limited_parity.py runs opendbc's own mapping to pin
  it). sunnylink mirrors it through the tesla_has_swc_status capability.

  Caveat, a transition window on the comma 3X panel: a CarParamsSPPersistent written by a tree older than the tilt
  buttons lacks HAS_SWC_STATUS. If the screen button is switched to Off after that tree's last full car start, the panel
  forces Disengage-on-brake and UEM on, which the next car start (an 8-byte 0x3C2, MADS on, a tilt on MADS) would not
  have forced, and does not undo. It lasts only until the first car start on a tree with the tilt buttons. The comma 4
  has no MADS panel, and sunnylink only disables the controls (no write)."""
  return tesla_has_swc_status(CP_SP) and tesla_tilt_mads_selected(tilt_left, tilt_right)


def tesla_tilt_mads_at_car_start(CP_SP: structs.CarParamsSP | None, params: Params) -> bool:
  """The car start's answer to "is a right scroll-wheel tilt click a MADS button": the EFFECTIVE CP_SP flags
  (tesla_tilt_mads). With MADS off, opendbc _initialize_tesla_scroll_tilt maps no click to MADS (there is no MADS to
  toggle, and the panda would RX check 0x3C2 for it), so there the flags cannot tell; the stored selection on a car
  whose start detected VCLEFT_switchStatus (HAS_SWC_STATUS) stands in. That click is the car's MADS button as soon as
  MADS is on, and a drive with MADS off must not persist the limited set's writes it would then never undo."""
  if tesla_tilt_mads(CP_SP):
    return True
  if not tesla_has_swc_status(CP_SP) or params.get_bool("Mads"):
    return False
  return tesla_tilt_mads_selected(params.get("TeslaRightScrollTiltLeft", return_default=True),
                                  params.get("TeslaRightScrollTiltRight", return_default=True))


def is_mads_limited(brand: str, has_vehicle_bus: bool, screen_button: Callable[[], int], tilt_mads: Callable[[], bool]) -> bool:
  """THE MADS-limited predicate: True when the car only supports the limited MADS subset (Disengage-on-brake,
  UEM forced on, the MADS sub-settings locked).

  Pure, so every Python caller shares one definition: get_mads_limited_brands() (the device, at car start) and
  the MADS settings panel (MadsSettingsLayout._mads_limited_settings). Each caller keeps its own BRAND
  resolution; the decision itself must never be re-inlined. The sunnylink remote page cannot call Python,
  so settings_ui_src/_macros.yaml re-expresses this as mads_limited_platforms / mads_full_platforms;
  openpilot/sunnypilot/mads/tests/test_mads_limited_parity.py evaluates those rules against this function over
  the full input cross-product, so a change here fails that test until the YAML is changed to match.

  screen_button is a lazy getter returning the TeslaMadsScreenButton ordinal (MadsScreenButtonType). It is
  read only for a vehicle-bus Tesla: rivian returns first, and test_rivian_forced_to_disengage asserts
  params.get is never called for it. tilt_mads is a lazy getter returning True when a right scroll-wheel tilt click
  is a MADS button, read only for a vehicle-bus Tesla whose screen button is Off. The car start passes the effective
  CP_SP flags (tesla_tilt_mads_at_car_start), the settings pages the stored params gated on the last car start's
  HAS_SWC_STATUS (tesla_tilt_mads_configured); the two agree over every input.
  """
  if brand == "rivian":
    return True
  if brand == "tesla":
    if not has_vehicle_bus:
      return True
    # A vehicle-bus Tesla toggles MADS with the screen-button gesture or a right scroll-wheel tilt click mapped to
    # MADS. With neither (the gesture Off and no tilt on MADS) it has no way to toggle MADS, so it re-enters the
    # limited set, or the MADS settings stay visible with no way to toggle MADS at all.
    if int(screen_button()) != MadsScreenButtonType.OFF:
      return False
    return not tilt_mads()
  return False


def get_mads_limited_brands(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params) -> bool:
  # The tilt comes from the car start's EFFECTIVE flags, not the tilt params: a tilt param on MADS maps nothing on a
  # car without VCLEFT_switchStatus, and must not lift the limit there (MADS would then have no button at all). The one
  # exception is MADS off, where the car start maps no click to MADS at all (tesla_tilt_mads_at_car_start).
  return is_mads_limited(CP.brand, tesla_has_vehicle_bus(CP_SP),
                         lambda: params.get("TeslaMadsScreenButton", return_default=True),
                         lambda: tesla_tilt_mads_at_car_start(CP_SP, params))


def read_steering_mode_param(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
  if get_mads_limited_brands(CP, CP_SP, params):
    return MadsSteeringModeOnBrake.DISENGAGE

  return params.get("MadsSteeringMode", return_default=True)


def set_alternative_experience(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
  enabled = params.get_bool("Mads")
  steering_mode = read_steering_mode_param(CP, CP_SP, params)

  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ENABLE_MADS

    if steering_mode == MadsSteeringModeOnBrake.DISENGAGE:
      CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE
    elif steering_mode == MadsSteeringModeOnBrake.PAUSE:
      CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE


def set_car_specific_params(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
  if CP.brand == "hyundai":
    # TODO-SP: This should be separated from MADS module for future implementations
    #          Use "HyundaiLongitudinalMainCruiseToggleable" param
    hyundai_cruise_main_toggleable = True
    if hyundai_cruise_main_toggleable:
      CP_SP.flags |= HyundaiFlagsSP.LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE.value
      CP_SP.safetyParam |= HyundaiSafetyFlagsSP.LONG_MAIN_CRUISE_TOGGLEABLE

  # MADS Partial Support
  # MADS is currently partially supported for these platforms due to lack of consistent states to engage controls
  # Only MadsSteeringModeOnBrake.DISENGAGE is supported for these platforms
  # TODO-SP: To enable MADS full support for Rivian and most Tesla, identify consistent signals for MADS toggling
  mads_partial_support = get_mads_limited_brands(CP, CP_SP, params)
  if mads_partial_support:
    params.put("MadsSteeringMode", 2, block=True)
    params.put_bool("MadsUnifiedEngagementMode", True, block=True)

  # no ACC MAIN button for these brands
  if CP.brand in MADS_NO_ACC_MAIN_BUTTON:
    params.remove("MadsMainCruiseAllowed")


def detect_hold_and_tap(a: bool, b: bool, b_prev: bool, tap_pending: bool) -> tuple[bool, bool]:
  b_rise = (not b_prev) and b
  b_fall = b_prev and (not b)

  if a and b_rise:
    tap_pending = True

  if not a:
    tap_pending = False

  if b_fall and tap_pending:
    tap_pending = False
    return True, tap_pending

  return False, tap_pending
