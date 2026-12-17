"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink_events: jetlink's swap events into this fork's onroad events, driven through jetlink's real swap tracker (the
joining model's state handed in, as the runtime record would on the device) and, at the end, through openpilot's and
MADS's real state machines.
"""
import threading
import types
import unittest
from collections.abc import Mapping
from typing import Any, cast
from unittest import mock

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.parameterized import parameterized
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine as OpenpilotStateMachine
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.mads.state import StateMachine as MadsStateMachine
from openpilot.sunnypilot.selfdrive.selfdrived import jetlink_events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_bridge import OpenpilotStateEvents
from openpilot.sunnypilot.selfdrive.selfdrived.jetlink_events import REFILL_HOLD_S, SWAP_IN_HOLD_S, JetlinkEvents

from jetlink.openpilot import hooks as jl_hooks

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
OpenpilotState = log.SelfdriveState.OpenpilotState
MadsState = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState

SECOND = round(1. / DT_CTRL)
LOADING = 'bigModelLoading'
READY = 'bigModelReady'
LOST = 'bigModelLinkLost'


class FakeSM:
  """selfdrived's SubMaster as jetlink_events reads it: modelV2 (a real message) and its seen/alive/valid. as_sm()
  hands it over as the SubMaster it stands in for."""

  def __init__(self):
    self.model = messaging.new_message('modelV2').modelV2
    self.seen = {'modelV2': True}
    self.alive = {'modelV2': True}
    self.valid = {'modelV2': True}

  def __getitem__(self, service):
    if service != 'modelV2':
      raise KeyError(service)
    return self.model

  def as_sm(self) -> messaging.SubMaster:
    return cast(messaging.SubMaster, self)


class JetlinkEventsTestCase(unittest.TestCase):
  def setUp(self):
    # a fresh hooks object of jetlink's, put back after: this process's hooks are a module global
    patch = mock.patch.object(jetlink_adapter, '_hooks', None)
    patch.start()
    self.addCleanup(patch.stop)
    threads = threading.active_count()
    self.addCleanup(lambda: self.assertEqual(threading.active_count(), threads, threading.enumerate()))
    log_patch = mock.patch.object(jetlink_events.cloudlog, 'event')
    self.cloudlog_event = log_patch.start()
    self.addCleanup(log_patch.stop)

    self.jl = JetlinkEvents()
    self.assertIsInstance(self.jl.swap, jl_hooks.SwapTracker, "not jetlink's own tracker: is jetlink importable?")
    self.sm = FakeSM()
    self.k = 0   # the tick, from the start of the drive; time is k * DT_CTRL, exact at whole seconds

  def tick(self, big=False, state='joining', in_control=False) -> set[str]:
    """One selfdrived tick; what jetlink_events raised, by name."""
    self.sm.model.big = big
    events, events_sp = Events(), EventsSP()
    self.jl.update(self.sm.as_sm(), in_control, events, events_sp, now=self.k * DT_CTRL, state=state)
    self.k += 1
    return {events.get_event_name(e) for e in events.names} | {events_sp.get_event_name(e) for e in events_sp.names}

  def run_for(self, ticks: int, **kwargs) -> list[set[str]]:
    return [self.tick(**kwargs) for _ in range(ticks)]

  def logged(self, name: str) -> list[Mapping[str, Any]]:
    return [c.kwargs for c in self.cloudlog_event.call_args_list if c.args == (name,)]


class TestASwapIn(JetlinkEventsTestCase):
  def test_it_holds_entry_then_chimes_once(self):
    self.assertEqual(SWAP_IN_HOLD_S, 5.)
    self.assertEqual(self.run_for(10 * SECOND, state='ready'), [set()] * (10 * SECOND))
    swapped = self.run_for(10 * SECOND, big=True, state='running')
    self.assertEqual(swapped, [{LOADING}] * (5 * SECOND) + [{READY}] + [set()] * (5 * SECOND - 1))
    self.assertTrue(self.jl.running)
    self.assertEqual(len(self.logged('jetlink_swap')), 1)
    self.assertEqual(self.logged('jetlink_swap')[0]['in_control'], False)

  def test_it_settles_for_jetlinks_second(self):
    self.run_for(SECOND, state='ready')
    self.assertFalse(self.jl.settling)
    settling = []
    for _ in range(SECOND + 5):
      self.tick(big=True, state='running')
      settling.append(self.jl.settling)
    self.assertEqual(settling, [True] * SECOND + [False] * 5)

  def test_a_hand_back_inside_the_hold_cancels_the_chime(self):
    self.run_for(SECOND, state='ready')
    self.assertEqual(self.run_for(2 * SECOND, big=True, state='running'), [{LOADING}] * (2 * SECOND))
    after = self.run_for(10 * SECOND, state='retrying')
    # no chime, ever: the refill hold refuses entry instead, then nothing
    self.assertEqual(after, [{LOST}] * (5 * SECOND) + [set()] * (5 * SECOND))
    self.assertFalse(self.jl.running)
    (demote,) = self.logged('jetlink_demote')
    self.assertEqual((demote['in_hold'], demote['in_control'], demote['big_s']), (True, False, 2.0))
    self.assertEqual(self.logged('jetlink_linklost'), [])

  def test_a_swap_in_while_in_control_raises_no_link_loss(self):
    # jetlink swaps in only out of control; were selfdrived to see it otherwise, it still only holds entry
    self.run_for(SECOND, state='ready')
    self.assertEqual(self.run_for(SECOND, big=True, state='running', in_control=True), [{LOADING}] * SECOND)


class TestAHandBack(JetlinkEventsTestCase):
  def drive_big(self):
    """The big model swapped in out of control, past its hold, then engaged."""
    self.run_for(SECOND, state='ready')
    self.run_for(10 * SECOND, big=True, state='running')
    self.run_for(SECOND, big=True, state='running', in_control=True)

  def test_in_control_it_is_a_link_loss_for_as_long_as_it_lasts(self):
    self.drive_big()
    self.assertEqual(REFILL_HOLD_S, 5.)
    # in control through the 3 s soft-disable, then disengaged
    during = self.run_for(3 * SECOND, state='retrying', in_control=True) + self.run_for(7 * SECOND, state='retrying')
    self.assertEqual(during, [{LOST}] * (5 * SECOND) + [set()] * (5 * SECOND))
    (lost,) = self.logged('jetlink_linklost')
    self.assertEqual(lost['big_s'], 11.0)
    (demote,) = self.logged('jetlink_demote')
    self.assertEqual((demote['in_control'], demote['in_hold']), (True, False))

  def test_jetlinks_own_link_loss_alone_raises_it(self):
    # the flag jetlink raises while in control, even past the refill hold
    self.drive_big()
    with mock.patch.object(jetlink_events, 'REFILL_HOLD_S', 0.):
      during = self.run_for(6 * SECOND, state='retrying', in_control=True)
    self.assertEqual(during, [{LOST}] * (5 * SECOND) + [set()] * SECOND)

  def test_out_of_control_it_refuses_entry_while_the_small_model_refills(self):
    self.run_for(SECOND, state='ready')
    self.run_for(10 * SECOND, big=True, state='running')
    self.assertEqual(self.run_for(10 * SECOND, state='retrying'), [{LOST}] * (5 * SECOND) + [set()] * (5 * SECOND))
    self.assertEqual(self.logged('jetlink_linklost'), [])

  def test_a_dead_model_reads_as_a_hand_back(self):
    # modelV2 alive and valid alone says the big model drives, as jetlink counts it
    self.drive_big()
    self.sm.alive['modelV2'] = False
    self.assertEqual(self.tick(big=True, state='running', in_control=True), {LOST})
    self.assertFalse(self.jl.running)

  def test_it_swaps_in_again_after_the_refill(self):
    self.drive_big()
    self.run_for(6 * SECOND, state='retrying')
    self.assertEqual(self.run_for(6 * SECOND, big=True, state='running'), [{LOADING}] * (5 * SECOND) + [{READY}] + [set()] * (SECOND - 1))
    self.assertEqual(len(self.logged('jetlink_swap')), 2)
    self.assertEqual(self.logged('jetlink_swap')[1]['small_s'], 6.0)


class TestNothingSwitching(JetlinkEventsTestCase):
  def test_no_swap_no_event(self):
    for in_control in (False, True):
      for state in ('none', 'joining', 'retrying', 'unavailable', 'ready'):
        with self.subTest(in_control=in_control, state=state):
          self.assertEqual(self.run_for(2 * SECOND, state=state, in_control=in_control), [set()] * (2 * SECOND))
    self.assertFalse(self.jl.running)
    self.assertEqual([c for c in self.cloudlog_event.call_args_list if c.args != ('jetlink_offer',)], [])

  def test_an_offer_is_logged_only(self):
    # ready while in control: jetlink offers the switch, for the driver to re-engage; this fork raises nothing
    self.assertEqual(self.run_for(10 * SECOND, state='ready', in_control=True), [set()] * (10 * SECOND))
    self.assertEqual(len(self.logged('jetlink_offer')), 1)

  def test_a_chestnuts_big_model_is_not_jetlinks(self):
    # modelV2.big with the joining model's state none: a native big model, whose events are selfdrived's own
    self.assertEqual(self.run_for(10 * SECOND, big=True, state='none', in_control=True), [set()] * (10 * SECOND))
    self.assertEqual(self.run_for(10 * SECOND, state='none', in_control=True), [set()] * (10 * SECOND))
    self.assertFalse(self.jl.running)


class TestAStaleTick(JetlinkEventsTestCase):
  """A tick whose modelV2 is unseen, dead or invalid is not fresh: jetlink holds the state it last read fresh."""

  def stale(self, flag: str, stale: bool) -> None:
    getattr(self.sm, flag)['modelV2'] = not stale

  @parameterized.expand(['seen', 'alive', 'valid'])
  def test_a_stale_ready_neither_offers_nor_rearms_the_offer(self, flag):
    # ready while in control, but stale: no offer, and nothing raised
    self.stale(flag, True)
    self.assertEqual(self.run_for(10 * SECOND, state='ready', in_control=True), [set()] * (10 * SECOND))
    self.assertEqual(self.logged('jetlink_offer'), [])
    # offered once fresh; a stale tick that is not ready does not end that readiness, so ready again offers nothing new
    self.stale(flag, False)
    self.assertEqual(self.run_for(SECOND, state='ready', in_control=True), [set()] * SECOND)
    self.assertEqual(len(self.logged('jetlink_offer')), 1)
    self.stale(flag, True)
    self.run_for(SECOND, state='joining', in_control=True)
    self.stale(flag, False)
    self.assertEqual(self.run_for(10 * SECOND, state='ready', in_control=True), [set()] * (10 * SECOND))
    self.assertEqual(len(self.logged('jetlink_offer')), 1)


class TestWithoutAUsableJetlink(unittest.TestCase):
  def test_it_is_inert(self):
    with mock.patch.object(jetlink_adapter, '_hooks', jetlink_adapter._Off()):
      jl = JetlinkEvents()
    self.assertIsNone(jl.swap)
    sm = FakeSM()
    events, events_sp = Events(), EventsSP()
    for k in range(20 * SECOND):
      sm.model.big = (k // (2 * SECOND)) % 2 == 1
      jl.update(sm.as_sm(), k % 3 == 0, events, events_sp, now=k * DT_CTRL, state='running')
    self.assertEqual((events.names, events_sp.names), ([], []))
    self.assertFalse(jl.settling)
    self.assertFalse(jl.running)

  def test_it_lists_the_owner_as_optional(self):
    self.assertEqual(JetlinkEvents.OPTIONAL_PROCESSES, frozenset({'jetlinkd'}))


class TestOnTheRealStateMachines(JetlinkEventsTestCase):
  """A hand-back through jetlink_events, the bridge and both state machines, in selfdrived.step()'s order."""

  def setUp(self):
    super().setUp()
    self.events, self.events_sp = Events(), EventsSP()
    self.selfdrive = types.SimpleNamespace(enabled=False, events=self.events, events_sp=self.events_sp, state_machine=OpenpilotStateMachine())
    self.op = self.selfdrive.state_machine
    self.mads = MadsStateMachine(types.SimpleNamespace(selfdrive=self.selfdrive))
    self.view = OpenpilotStateEvents(self.events, self.events_sp)

  def step(self, big, state, sp=()):
    self.events.clear()
    self.events_sp.clear()
    for e in sp:
      self.events_sp.add(e)
    in_control = self.selfdrive.enabled or self.mads.state != MadsState.disabled
    self.sm.model.big = big
    self.jl.update(self.sm.as_sm(), in_control, self.events, self.events_sp, now=self.k * DT_CTRL, state=state)
    self.k += 1
    self.selfdrive.enabled, _ = self.op.update(self.view)
    self.mads.update()

  def test_a_hand_back_ends_mads_alone_and_refuses_it_until_the_refill_is_done(self):
    for _ in range(SECOND):
      self.step(False, 'ready')
    for _ in range(6 * SECOND):
      self.step(True, 'running')
    self.step(True, 'running', sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, MadsState.enabled)
    for _ in range(SECOND - 1):
      self.step(True, 'running')
    # the hand-back, 8 s in: MADS soft-disables for 3 s
    for tick in range(3 * SECOND):
      self.step(False, 'retrying')
      with self.subTest(tick=tick):
        self.assertEqual(self.mads.state, MadsState.softDisabling)
    self.step(False, 'retrying')
    self.assertEqual(self.mads.state, MadsState.disabled)
    self.assertEqual(self.op.state, OpenpilotState.disabled)
    # then refused until 5 s after the hand-back, and engages from there
    self.step(False, 'retrying', sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, MadsState.disabled)
    self.assertTrue(ET.NO_ENTRY in self.op.current_alert_types, self.op.current_alert_types)
    for _ in range(2 * SECOND - 3):
      self.step(False, 'retrying')
    self.step(False, 'retrying', sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, MadsState.disabled, "engaged inside the refill")
    self.step(False, 'retrying', sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, MadsState.enabled)

  def test_a_hand_back_while_mads_waits_on_the_swap_in_ends_it(self):
    for _ in range(SECOND):
      self.step(False, 'ready')
    self.step(True, 'running')
    self.step(True, 'running', sp=[EventNameSP.lkasEnable])
    self.assertEqual(self.mads.state, MadsState.paused)
    self.step(False, 'retrying', sp=[EventNameSP.silentLkasEnable])
    self.assertEqual(self.mads.state, MadsState.disabled)
    for _ in range(10 * SECOND):
      self.step(False, 'retrying')
    self.assertEqual(self.mads.state, MadsState.disabled)

  def test_openpilot_engaged_after_the_chime_is_soft_disabled_by_a_hand_back(self):
    for _ in range(SECOND):
      self.step(False, 'ready')
    for _ in range(6 * SECOND):
      self.step(True, 'running')
    self.op.state = OpenpilotState.enabled
    self.selfdrive.enabled = True
    self.step(True, 'running')
    self.assertEqual(self.op.state, OpenpilotState.enabled)
    for _ in range(3 * SECOND):
      self.step(False, 'retrying')
      self.assertEqual(self.op.state, OpenpilotState.softDisabling)
    self.step(False, 'retrying')
    self.assertEqual(self.op.state, OpenpilotState.disabled)


class TestInSelfdriveD(OpenpilotTestCase):
  """selfdrived built for real: the tracker in place, asked once a tick with MADS counted, and a link loss it raises
  handed to openpilot's state machine and made into selfdrived's alerts."""

  def setUp(self):
    super().setUp()
    patch = mock.patch.object(jetlink_adapter, '_hooks', None)
    patch.start()
    self.addCleanup(patch.stop)
    from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
    CP = car.CarParams.new_message()
    CP.brand = 'toyota'
    self.sd = SelfdriveD(CP, custom.CarParamsSP.new_message())

  def test_it_is_built_with_the_tracker_and_the_bridge(self):
    self.assertIsInstance(self.sd.jetlink_events, JetlinkEvents)
    self.assertIsInstance(self.sd.jetlink_events.swap, jl_hooks.SwapTracker)
    self.assertTrue('jetlinkd' in self.sd.ignored_processes, self.sd.ignored_processes)
    self.assertIsInstance(self.sd.events_state, OpenpilotStateEvents)
    for _ in range(5):
      self.sd.step()   # link off: the tracker reads no runtime record, and raises nothing
    self.assertNotIn(EventNameSP.bigModelLinkLost, self.sd.events_sp.names)

  def test_a_link_loss_reaches_openpilots_state_machine_and_selfdriveds_alerts(self):
    # with this harness's empty bus selfdrived raises plenty of its own events, so what is checked here is the wiring:
    # the bridge's effect on the state machine is test_events_bridge's
    asked, seen = [], []

    def link_lost(sm, in_control, events, events_sp, now=None, state=None):
      asked.append(in_control)
      events_sp.add(EventNameSP.bigModelLinkLost)

    update = self.sd.state_machine.update

    def spy(events):
      seen.append((events is self.sd.events_state, EventNameSP.bigModelLinkLost in self.sd.events_sp.names))
      return update(events)

    self.sd.jetlink_events.update = link_lost
    self.sd.state_machine.update = spy
    self.sd.initialized = True
    self.sd.mads.enabled = True   # MADS alone counts as in control
    self.sd.step()
    self.assertEqual(asked, [True])
    self.assertEqual(seen, [(True, True)])
    self.assertTrue('bigModelLinkLost/permanent' in self.sd.AM.alerts, self.sd.AM.alerts)


if __name__ == '__main__':
  unittest.main()
