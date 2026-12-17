"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

events_bridge on openpilot's real state machine: a bridged SP event disengages and refuses openpilot itself, and no
other SP event ever reaches it.
"""
import unittest

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME, StateMachine
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_bridge import BRIDGED_SP, OpenpilotStateEvents

State = log.SelfdriveState.OpenpilotState
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName

SOFT_DISABLE_TICKS = int(SOFT_DISABLE_TIME / DT_CTRL)
ALL_TYPES = (ET.ENABLE, ET.PRE_ENABLE, ET.OVERRIDE_LATERAL, ET.OVERRIDE_LONGITUDINAL, ET.NO_ENTRY, ET.WARNING, ET.USER_DISABLE,
             ET.SOFT_DISABLE, ET.IMMEDIATE_DISABLE, ET.PERMANENT)


class BridgeTestCase(unittest.TestCase):
  def setUp(self):
    self.events = Events()
    self.events_sp = EventsSP()
    self.view = OpenpilotStateEvents(self.events, self.events_sp)
    self.sm = StateMachine()

  def tick(self, events, main=(), sp=()):
    """One selfdrived tick: the lists cleared and refilled, then openpilot's state machine run on `events`."""
    self.events.clear()
    self.events_sp.clear()
    for e in main:
      self.events.add(e)
    for e in sp:
      self.events_sp.add(e)
    return self.sm.update(events)


class TestTheBridgedLinkLoss(BridgeTestCase):
  def test_it_soft_disables_engaged_openpilot(self):
    self.assertEqual(SOFT_DISABLE_TICKS, 300)
    self.sm.state = State.enabled
    for tick in range(SOFT_DISABLE_TICKS):
      enabled, active = self.tick(self.view, sp=[EventNameSP.bigModelLinkLost])
      with self.subTest(tick=tick):
        self.assertEqual(self.sm.state, State.softDisabling)
        self.assertTrue(ET.SOFT_DISABLE in self.sm.current_alert_types, self.sm.current_alert_types)
        self.assertTrue(enabled and active)
    enabled, active = self.tick(self.view, sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.sm.state, State.disabled)
    self.assertFalse(enabled or active)

  def test_without_the_bridge_openpilot_stays_engaged(self):
    # what selfdrived did before the bridge: the main machine never sees an SP event
    self.sm.state = State.enabled
    for _ in range(2 * SOFT_DISABLE_TICKS):
      self.tick(self.events, sp=[EventNameSP.bigModelLinkLost])
      self.assertEqual(self.sm.state, State.enabled)

  def test_it_ends_an_override_too(self):
    self.sm.state = State.overriding
    self.tick(self.view, main=[EventName.steerOverride], sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.sm.state, State.softDisabling)
    for _ in range(SOFT_DISABLE_TICKS):
      self.tick(self.view, main=[EventName.steerOverride], sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.sm.state, State.disabled)

  def test_it_refuses_an_engagement(self):
    self.tick(self.view, main=[EventName.buttonEnable], sp=[EventNameSP.bigModelLinkLost])
    self.assertEqual(self.sm.state, State.disabled)
    self.assertTrue(ET.NO_ENTRY in self.sm.current_alert_types, self.sm.current_alert_types)
    self.assertNotIn(ET.ENABLE, self.sm.current_alert_types)
    # and once it is gone, the same press engages
    self.tick(self.view, main=[EventName.buttonEnable])
    self.assertEqual(self.sm.state, State.enabled)

  def test_engageable_reads_it(self):
    # selfdriveState.engageable is `not <view>.contains(NO_ENTRY)`
    self.events_sp.add(EventNameSP.bigModelLinkLost)
    self.assertTrue(self.view.contains(ET.NO_ENTRY))
    self.assertFalse(self.events.contains(ET.NO_ENTRY))

  def test_a_link_loss_that_clears_in_time_lets_openpilot_stay(self):
    self.sm.state = State.enabled
    for _ in range(SOFT_DISABLE_TICKS // 2):
      self.tick(self.view, sp=[EventNameSP.bigModelLinkLost])
    self.tick(self.view)
    self.assertEqual(self.sm.state, State.enabled)


class TestTheOtherSPEvents(BridgeTestCase):
  def test_only_the_bridged_events_reach_openpilot(self):
    unbridged = [e for e in EVENTS_SP if e not in BRIDGED_SP]
    self.assertGreater(len(unbridged), 20)
    for e in unbridged:
      for et in ALL_TYPES:
        with self.subTest(event=e, event_type=et):
          self.events_sp.clear()
          self.events_sp.add(e)
          self.assertFalse(self.view.contains(et))

  def test_an_unbridged_disable_leaves_engaged_openpilot_alone(self):
    for e in (EventNameSP.controlsMismatchLateral, EventNameSP.lkasDisable, EventNameSP.silentWrongGear):
      with self.subTest(event=e):
        self.sm = StateMachine()
        self.sm.state = State.enabled
        for _ in range(SOFT_DISABLE_TICKS + 1):
          self.tick(self.view, sp=[e])
        self.assertEqual(self.sm.state, State.enabled)

  def test_an_unbridged_no_entry_does_not_refuse_openpilot(self):
    self.tick(self.view, main=[EventName.buttonEnable], sp=[EventNameSP.silentWrongGear])
    self.assertEqual(self.sm.state, State.enabled)

  def test_selfdriveds_own_events_still_count(self):
    self.sm.state = State.enabled
    self.tick(self.view, main=[EventName.commIssue])
    self.assertEqual(self.sm.state, State.softDisabling)
    self.tick(self.view, main=[EventName.pcmDisable])
    self.assertEqual(self.sm.state, State.disabled)

  def test_the_view_holds_no_events_of_its_own(self):
    self.events.add(EventName.commIssue)
    self.events_sp.add(EventNameSP.bigModelLinkLost)
    self.assertEqual(len(self.view), 0)
    self.assertEqual(self.view.names, [])


if __name__ == '__main__':
  unittest.main()
