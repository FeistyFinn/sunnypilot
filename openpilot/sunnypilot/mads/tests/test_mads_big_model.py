"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

MADS around a big model on this fork (state.py's VTB DIVERGENCE lines), on the real state machines:
- turned on while a big model loads (bigModelLoading: jetlink's hold after a swap-in), MADS waits in paused and resumes
  when the load ends, but only when the load is the sole refusal;
- a big model link loss (bigModelLinkLost) cannot be paused through, soft-disables MADS on its own, and ends a paused
  MADS, so nothing steers again until the driver engages.
"""
import types
import unittest

from opendbc.car import structs
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME
from openpilot.selfdrive.selfdrived.state import StateMachine as OpenpilotStateMachine
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.state import GEARS_ALLOW_PAUSED, StateMachine
from openpilot.sunnypilot.mads.tests import test_mads_state_machine
from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_car_state, make_mads
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_bridge import OpenpilotStateEvents

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
OpenpilotState = log.SelfdriveState.OpenpilotState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
ButtonType = structs.CarState.ButtonEvent.Type

SOFT_DISABLE_TICKS = int(SOFT_DISABLE_TIME / DT_CTRL)
ALL_STATES = tuple(State.schema.enumerants.values())


class MadsTestCase(unittest.TestCase):
  """MADS's state machine over a selfdrived with openpilot's real state machine, its real event lists and the bridge."""

  def setUp(self):
    self.selfdrive = types.SimpleNamespace(enabled=False, events=Events(), events_sp=EventsSP(), state_machine=OpenpilotStateMachine())
    self.events, self.events_sp = self.selfdrive.events, self.selfdrive.events_sp
    self.events_state = OpenpilotStateEvents(self.events, self.events_sp)
    self.mads = StateMachine(types.SimpleNamespace(selfdrive=self.selfdrive))

  def tick(self, main=(), sp=(), openpilot=False):
    """One selfdrived tick: the lists refilled, then (with `openpilot`) openpilot's state machine on the bridge, then
    MADS's, in selfdrived.step()'s order."""
    self.events.clear()
    self.events_sp.clear()
    for e in main:
      self.events.add(e)
    for e in sp:
      self.events_sp.add(e)
    if openpilot:
      self.selfdrive.enabled, _ = self.selfdrive.state_machine.update(self.events_state)
    else:
      self.selfdrive.state_machine.update(self.events)  # disabled: only its soft-disable timer counts down
    return self.mads.update()

  @property
  def alert_types(self):
    return self.selfdrive.state_machine.current_alert_types


class TestABigModelLoad(MadsTestCase):
  def test_it_pauses_mads_turned_on_during_the_load(self):
    self.tick(main=[EventName.bigModelLoading], sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, State.paused)
    self.assertTrue(ET.NO_ENTRY in self.alert_types, self.alert_types)

  def test_paused_mads_waits_for_the_load_then_resumes(self):
    self.tick(main=[EventName.bigModelLoading], sp=[EventNameSP.lkasEnable])
    for _ in range(int(5. / DT_CTRL)):
      enabled, active = self.tick(main=[EventName.bigModelLoading], sp=[EventNameSP.silentLkasEnable])
      self.assertEqual(self.mads.state, State.paused)
      self.assertTrue(enabled)
      self.assertFalse(active)
      self.assertTrue(ET.NO_ENTRY in self.alert_types, self.alert_types)
    enabled, active = self.tick(sp=[EventNameSP.silentLkasEnable])
    self.assertEqual(self.mads.state, State.enabled)
    self.assertTrue(enabled and active)

  def test_a_load_with_another_refusal_is_refused(self):
    # the sole-cause guard: the press is not held over for a resume that would wait on calibration or a fault
    for main, sp in (([EventName.calibrationIncomplete], []), ([EventName.commIssue], []),
                     ([], [EventNameSP.controlsMismatchLateral]), ([], [EventNameSP.bigModelLinkLost])):
      with self.subTest(main=main, sp=sp):
        self.mads.state = State.disabled
        self.tick(main=[EventName.bigModelLoading, *main], sp=[EventNameSP.lkasEnable, *sp])
        self.assertEqual(self.mads.state, State.disabled)
        self.assertTrue(ET.NO_ENTRY in self.alert_types, self.alert_types)

  def test_the_load_is_not_a_gear_pause(self):
    # it pauses through the sole-cause guard alone, never the unconditional list
    self.assertNotIn(EventName.bigModelLoading, GEARS_ALLOW_PAUSED)

  def test_a_load_does_not_end_engaged_mads(self):
    self.mads.state = State.enabled
    for _ in range(2 * SOFT_DISABLE_TICKS):
      self.tick(main=[EventName.bigModelLoading])
    self.assertEqual(self.mads.state, State.enabled)


class TestABigModelLinkLoss(MadsTestCase):
  def test_it_cannot_be_paused_through(self):
    self.tick(sp=[EventNameSP.lkasEnable, EventNameSP.bigModelLinkLost])
    self.assertEqual(self.mads.state, State.disabled)
    self.assertTrue(ET.NO_ENTRY in self.alert_types, self.alert_types)

  def test_it_soft_disables_mads_alone(self):
    self.mads.state = State.enabled
    for tick in range(SOFT_DISABLE_TICKS):
      enabled, active = self.tick(sp=[EventNameSP.bigModelLinkLost])
      with self.subTest(tick=tick):
        self.assertEqual(self.mads.state, State.softDisabling)
        self.assertTrue(ET.SOFT_DISABLE in self.alert_types, self.alert_types)
        self.assertTrue(enabled and active)
    self.tick(sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.mads.state, State.disabled)

  def test_it_ends_overriding_mads_alone(self):
    self.mads.state = State.overriding
    self.tick(main=[EventName.steerOverride], sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.mads.state, State.softDisabling)
    for _ in range(SOFT_DISABLE_TICKS):
      self.tick(main=[EventName.steerOverride], sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.mads.state, State.disabled)

  def test_openpilot_and_mads_end_on_the_same_tick(self):
    self.selfdrive.state_machine.state = OpenpilotState.enabled
    self.selfdrive.enabled = True
    self.mads.state = State.enabled
    for tick in range(SOFT_DISABLE_TICKS):
      self.tick(sp=[EventNameSP.bigModelLinkLost], openpilot=True)
      with self.subTest(tick=tick):
        self.assertEqual(self.selfdrive.state_machine.state, OpenpilotState.softDisabling)
        self.assertEqual(self.mads.state, State.softDisabling)
    self.tick(sp=[EventNameSP.bigModelLinkLost], openpilot=True)
    self.assertEqual(self.selfdrive.state_machine.state, OpenpilotState.disabled)
    self.assertEqual(self.mads.state, State.disabled)

  def test_it_ends_paused_mads(self):
    # paused counts as in control: a loss must not let it resume by itself onto the restarting small model
    for sp in ([EventNameSP.bigModelLinkLost], [EventNameSP.bigModelLinkLost, EventNameSP.silentLkasEnable]):
      with self.subTest(sp=sp):
        self.mads.state = State.paused
        enabled, active = self.tick(sp=sp)
        self.assertEqual(self.mads.state, State.disabled)
        self.assertFalse(enabled or active)
        # and says so out loud: pausing and resuming are silent, so the end would otherwise pass unnoticed
        self.assertTrue(ET.NO_ENTRY in self.alert_types, self.alert_types)
        alerts = self.events_sp.create_alerts(self.alert_types, [None, None, None, True, 0, None])
        (refused,) = [a for a in alerts if a.alert_type == 'bigModelLinkLost/noEntry']
        self.assertEqual(refused.audible_alert, log.SelfdriveState.AudibleAlert.refuse)
        self.assertTrue("Big Model Link Lost" in (refused.alert_text_1, refused.alert_text_2), (refused.alert_text_1, refused.alert_text_2))
        # once it is gone, MADS stays off: the paused resume is no longer there to bring it back
        for _ in range(10):
          self.tick()
          self.assertFalse(ET.NO_ENTRY in self.alert_types, self.alert_types)
        self.assertEqual(self.mads.state, State.disabled)

  def test_only_a_paused_mads_ending_on_its_own_chimes(self):
    # an engaged MADS soft-disables with the SOFT_DISABLE alert; with openpilot engaged, openpilot's alerts speak
    self.mads.state = State.enabled
    self.tick(sp=[EventNameSP.bigModelLinkLost])
    self.assertFalse(ET.NO_ENTRY in self.alert_types, self.alert_types)
    self.mads.state = State.paused
    self.selfdrive.enabled = True
    self.tick(sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.mads.state, State.disabled)
    self.assertFalse(ET.NO_ENTRY in self.alert_types, self.alert_types)

  def test_a_link_loss_that_clears_in_time_lets_mads_stay(self):
    self.mads.state = State.enabled
    for _ in range(SOFT_DISABLE_TICKS // 2):
      self.tick(sp=[EventNameSP.bigModelLinkLost])
    self.tick()
    self.assertEqual(self.mads.state, State.enabled)


class TestSoftDisable(MadsTestCase):
  """What upstream's test_soft_disable means to check (its assert reads `(state == disabled) if ... else 3`, always
  true), with real events: a soft-disable event from either list, in every state."""

  def test_every_state(self):
    cases = {'commIssue': ([EventName.commIssue], [], {State.disabled: State.disabled, State.paused: State.paused}),
             'bigModelLinkLost': ([], [EventNameSP.bigModelLinkLost], {State.disabled: State.disabled, State.paused: State.disabled})}
    checked = 0
    for name, (main, sp, kept) in cases.items():
      for state in ALL_STATES:
        with self.subTest(event=name, state=state):
          self.setUp()
          self.selfdrive.state_machine.soft_disable_timer = SOFT_DISABLE_TICKS
          self.mads.state = state
          self.tick(main=main, sp=sp)
          self.assertEqual(self.mads.state, kept.get(state, State.softDisabling))
          checked += 1
    self.assertEqual(checked, 2 * len(ALL_STATES))
    self.assertEqual(len(ALL_STATES), 5)


class TestMadsOverABigModelLoad(OpenpilotTestCase):
  """The whole of MADS (ModularAssistiveDrivingSystem, the LKAS button to the state machine) over openpilot's real
  state machine on the bridge, in selfdrived.step()'s order."""

  def make(self, mocker, steering_mode=MadsSteeringModeOnBrake.REMAIN_ACTIVE, unified=False):
    mads, sd = make_mads(mocker, steering_mode)
    mads.unified_engagement_mode = unified
    sd.state_machine = OpenpilotStateMachine()
    mads.state_machine.ss_state_machine = sd.state_machine
    sd.events_state = OpenpilotStateEvents(sd.events, sd.events_sp)
    return mads, sd

  @staticmethod
  def step(mads, sd, cs, main=(), sp=()):
    sd.events.clear()
    sd.events_sp.clear()
    for e in main:
      sd.events.add(e)
    for e in sp:
      sd.events_sp.add(e)
    sd.enabled, _ = sd.state_machine.update(sd.events_state)
    mads.update(cs)
    sd.CS_prev = cs

  @staticmethod
  def lkas_press(**kwargs):
    cs = make_car_state(**kwargs)
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)]
    return cs

  def test_a_press_during_the_load_resumes_after_it(self, mocker):
    mads, sd = self.make(mocker)
    self.step(mads, sd, self.lkas_press(), main=[EventName.bigModelLoading])
    self.assertEqual(mads.state_machine.state, State.paused)
    for _ in range(int(5. / DT_CTRL)):
      self.step(mads, sd, make_car_state(), main=[EventName.bigModelLoading])
      self.assertEqual(mads.state_machine.state, State.paused)
      self.assertFalse(mads.active)
    self.step(mads, sd, make_car_state())
    self.assertEqual(mads.state_machine.state, State.enabled)
    self.assertTrue(mads.active)

  def test_a_second_press_cancels_the_resume(self, mocker):
    mads, sd = self.make(mocker)
    self.step(mads, sd, self.lkas_press(), main=[EventName.bigModelLoading])
    self.step(mads, sd, make_car_state(), main=[EventName.bigModelLoading])
    self.step(mads, sd, self.lkas_press(), main=[EventName.bigModelLoading])
    self.assertEqual(mads.state_machine.state, State.disabled)
    for _ in range(10):
      self.step(mads, sd, make_car_state())
    self.assertEqual(mads.state_machine.state, State.disabled)

  def test_unified_engagement_resumes_lateral_only(self, mocker):
    # a cruise engage during the load: openpilot is refused, MADS pauses, and only lateral comes back after it
    mads, sd = self.make(mocker, unified=True)
    self.step(mads, sd, make_car_state(), main=[EventName.bigModelLoading, EventName.pcmEnable])
    self.assertEqual(sd.state_machine.state, OpenpilotState.disabled)
    self.assertTrue(ET.NO_ENTRY in sd.state_machine.current_alert_types, sd.state_machine.current_alert_types)
    self.assertEqual(mads.state_machine.state, State.paused)
    for _ in range(int(5. / DT_CTRL)):
      self.step(mads, sd, make_car_state(), main=[EventName.bigModelLoading])
    self.step(mads, sd, make_car_state())
    self.assertEqual(mads.state_machine.state, State.enabled)
    self.assertEqual(sd.state_machine.state, OpenpilotState.disabled)
    self.assertFalse(sd.enabled)

  def test_pause_mode_with_the_brake_held_waits_for_the_release(self, mocker):
    mads, sd = self.make(mocker, MadsSteeringModeOnBrake.PAUSE)
    self.step(mads, sd, self.lkas_press(), main=[EventName.bigModelLoading])
    self.assertEqual(mads.state_machine.state, State.paused)
    held = make_car_state(brake_pressed=True, standstill=True)
    for _ in range(50):
      self.step(mads, sd, held, main=[EventName.bigModelLoading])
    for _ in range(50):
      self.step(mads, sd, held)
      self.assertEqual(mads.state_machine.state, State.paused)
    self.step(mads, sd, make_car_state(standstill=True))
    self.assertEqual(mads.state_machine.state, State.enabled)

  def test_a_link_loss_while_paused_for_the_load_ends_mads(self, mocker):
    mads, sd = self.make(mocker)
    self.step(mads, sd, self.lkas_press(), main=[EventName.bigModelLoading])
    self.assertEqual(mads.state_machine.state, State.paused)
    self.step(mads, sd, make_car_state(), sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(mads.state_machine.state, State.disabled)
    for _ in range(10):
      self.step(mads, sd, make_car_state())
    self.assertEqual(mads.state_machine.state, State.disabled)


class TestTheUpstreamSuiteLeavesEventsSPAlone(unittest.TestCase):
  """test_mads_state_machine.make_event() overwrites EVENTS_SP[0] (lkasEnable) for its alert types; the runner reuses
  its workers, so it must put it back."""

  def test_lkas_enable_is_put_back(self):
    original = EVENTS_SP[EventNameSP.lkasEnable]
    self.addCleanup(EVENTS_SP.__setitem__, EventNameSP.lkasEnable, original)
    self.assertEqual(EventNameSP.lkasEnable, 0)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(test_mads_state_machine.TestMADSStateMachine)
    result = unittest.TestResult()
    suite.run(result)
    self.assertEqual(result.testsRun, 10)
    self.assertTrue(result.wasSuccessful(), result.errors + result.failures)
    self.assertIs(EVENTS_SP[EventNameSP.lkasEnable], original)


if __name__ == '__main__':
  unittest.main()
