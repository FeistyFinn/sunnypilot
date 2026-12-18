"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/selfdrive/car/tests/test_card_smoke.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

card's 100 Hz path end to end on the car this fork drives, with its flags set: a Tesla Model 3 whose car start saw the
vehicle bus (0x3DF on bus 1, so HAS_VEHICLE_BUS) and its steering wheel switches (0x3C2, so HAS_SWC_STATUS), with
cooperative steering on, the five-finger MADS screen button, and the right scroll-wheel tilts on their defaults (left
Personality, right MADS), so carstate_ext's tilt parser runs on every frame.
state_update, state_publish and controls_update run into CI.apply, fed carControl and carControlSP over msgq, with
openpilot longitudinal both on and off. A merge that leaves card, the sunnypilot car interfaces or the Tesla carcontroller
calling something that no longer exists, or a type error only a real frame reaches, fails here instead of on every frame
of a drive (ty cannot see capnp attributes).
"""
import time
from unittest import mock

from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla.values import CANBUS
from opendbc.sunnypilot.car.interfaces import setup_interfaces as setup_opendbc_interfaces_sp
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, ScrollTiltFunction, TeslaFlagsSP
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

PLATFORM = "TESLA_MODEL_3"
FRAMES = 100
ENGAGE_FRAME = 20
VTB_FLAGS = (TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER |
             TeslaFlagsSP.HAS_SWC_STATUS | TeslaFlagsSP.TILT_LEFT_PERSONALITY | TeslaFlagsSP.TILT_RIGHT_MADS)


def _fingerprints() -> dict[int, dict[int, int]]:
  fingerprints: dict[int, dict[int, int]] = {bus: {} for bus in range(7)}
  fingerprints[CANBUS.vehicle][0x3DF] = 8          # UI_status2 on the vehicle bus: HAS_VEHICLE_BUS (the MADS screen button)
  fingerprints[CANBUS.vehicle][0x3C2] = 8          # VCLEFT_switchStatus: HAS_SWC_STATUS (the right scroll-wheel tilt)
  fingerprints[CANBUS.party][0x054] = 8            # DI_autonomyHealth: the 3-bit steering-control firmware (not dashcam-only)
  fingerprints[CANBUS.autopilot_party][0x293] = 8  # DAS_settings present
  return fingerprints


class TestTeslaCardSmoke(OpenpilotTestCase):
  @parameterized.expand([(False,), (True,)], names=["alpha_long"])
  def test_card_controls_update_runs(self, alpha_long):
    from openpilot.selfdrive.car.card import Car

    params = Params()   # block=True: a plain put is persisted asynchronously, and the reads below come at once
    params.put_bool("OpenpilotEnabledToggle", True, block=True)
    params.put_bool("TeslaCoopSteering", True, block=True)
    params.put("TeslaMadsScreenButton", MadsScreenButtonType.FIVE_FINGER, block=True)
    params.put("TeslaRightScrollTiltLeft", ScrollTiltFunction.PERSONALITY, block=True)
    params.put("TeslaRightScrollTiltRight", ScrollTiltFunction.MADS, block=True)

    # what car_helpers.get_car does after fingerprinting, with this fork's params read as card reads them
    CarInterface = interfaces[PLATFORM]
    fingerprints = _fingerprints()
    CP = CarInterface.get_params(PLATFORM, fingerprints, [], alpha_long=alpha_long, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, PLATFORM, fingerprints, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
    setup_opendbc_interfaces_sp(CarInterface, CP, CP_SP, sunnypilot_interfaces.initialize_params(params))
    CI = CarInterface(CP, CP_SP)
    sunnypilot_interfaces.setup_interfaces(CI, params)
    self.assertEqual(CI.CP_SP.flags & VTB_FLAGS, VTB_FLAGS)
    self.assertEqual(CI.CP.openpilotLongitudinalControl, alpha_long)

    pm = messaging.PubMaster(['can', 'carControl', 'carControlSP', 'onroadEvents'])
    card = Car(CI, CarInterface.RadarInterface(CI.CP, CI.CP_SP))
    self.assertFalse(card.CP.passive)

    with mock.patch.object(card.CI, 'apply', wraps=card.CI.apply) as apply:
      for frame in range(FRAMES):
        engaged = frame > ENGAGE_FRAME
        pm.send('can', messaging.new_message('can', 0))
        cc = messaging.new_message('carControl')
        cc.valid = True
        cc.carControl.enabled = cc.carControl.latActive = engaged
        cc.carControl.longActive = engaged and alpha_long
        pm.send('carControl', cc)
        cc_sp = messaging.new_message('carControlSP')
        cc_sp.valid = True
        cc_sp.carControlSP.mads.available = True
        cc_sp.carControlSP.mads.enabled = cc_sp.carControlSP.mads.active = engaged
        pm.send('carControlSP', cc_sp)
        pm.send('onroadEvents', messaging.new_message('onroadEvents', 0))
        time.sleep(0.01)
        card.step()

    self.assertGreater(apply.call_count, FRAMES // 2)
