"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

sunnypilot's onroad events (EVENTS_SP), held as openpilot's test_alerts.py holds EVENTS: an SP event raised without an
alert definition is a KeyError in create_alerts, which takes selfdrived down the first time it is raised.
"""
import os
import re
import unittest
from pathlib import Path

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.state import SOFT_DISABLE_TIME
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP, big_model_link_lost_alert
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET, Alert, ImmediateDisableAlert, SoftDisableAlert

AlertSize = log.SelfdriveState.AlertSize
EventNameSP = custom.OnroadEventSP.EventName

OPENPILOT = Path(__file__).resolve().parents[4]

# enumerants with no alert definition, because nothing raises them: each must stay unraised (checked below)
NEVER_RAISED = {'hyundaiRadarTracksConfirmed'}

# every word the link-lost alerts may use. Nothing else: no "restart the car" (the link rejoins by itself), and no
# host's name, which has no place in onroad text
LINK_LOST_WORDS = {'TAKE', 'CONTROL', 'IMMEDIATELY', 'openpilot', 'Unavailable', 'Big', 'Model', 'Link', 'Lost', 'Small', 'model', 'restarting'}


def callback_alert(callback, soft_disable_time: int) -> Alert:
  return callback(None, None, None, True, soft_disable_time, None)


class TestEventsSP(unittest.TestCase):
  def test_every_event_has_an_alert_definition(self):
    enumerants = EventNameSP.schema.enumerants
    checked = 0
    for name, e in enumerants.items():
      if name.endswith('DEPRECATED') or name in NEVER_RAISED:
        continue
      with self.subTest(event=name):
        self.assertTrue(e in EVENTS_SP, f"{name} @{e} not in EVENTS_SP")
      checked += 1
    self.assertGreater(checked, 20)
    self.assertTrue('bigModelLinkLost' in enumerants, enumerants)

  def test_the_events_without_a_definition_are_never_raised(self):
    for name in NEVER_RAISED:
      with self.subTest(event=name):
        self.assertNotIn(EventNameSP.schema.enumerants[name], EVENTS_SP, f"{name} has a definition now: drop it from NEVER_RAISED")
    # raised by attribute (EventNameSP.<name>), the only way this tree raises an SP event by name
    raised = re.compile(r'\.(' + '|'.join(NEVER_RAISED) + r')\b')
    uses, scanned = [], 0
    for root, dirs, files in os.walk(OPENPILOT):
      dirs[:] = [d for d in dirs if not d.startswith('.') and d != '__pycache__']
      for f in files:
        if f.endswith('.py'):
          path = Path(root, f)
          uses += [f"{path.relative_to(OPENPILOT)}: {m.group(1)}" for m in raised.finditer(path.read_text(errors='ignore'))]
          scanned += 1
    self.assertGreater(scanned, 500)
    self.assertEqual(uses, [], "an event in NEVER_RAISED is raised: give it an EVENTS_SP entry")

  def test_alert_sanity_check(self):
    # openpilot's test_alerts.py's sanity check, for the SP alerts
    checked = 0
    for event, event_types in EVENTS_SP.items():
      for event_type, a in event_types.items():
        if not isinstance(a, Alert):
          continue  # a callback; the link-lost one is checked below
        with self.subTest(event=event, event_type=event_type):
          if a.alert_size == AlertSize.none:
            self.assertEqual(len(a.alert_text_1), 0)
            self.assertEqual(len(a.alert_text_2), 0)
          elif a.alert_size == AlertSize.small:
            self.assertGreater(len(a.alert_text_1), 0)
            self.assertEqual(len(a.alert_text_2), 0)
          elif a.alert_size == AlertSize.mid:
            self.assertGreater(len(a.alert_text_1), 0)
            self.assertGreater(len(a.alert_text_2), 0)
          else:
            self.assertGreater(len(a.alert_text_1), 0)
          self.assertGreaterEqual(a.duration, 0.)
          if event_type not in (ET.WARNING, ET.PERMANENT, ET.PRE_ENABLE):
            self.assertEqual(a.creation_delay, 0.)
        checked += 1
    self.assertGreater(checked, 20)


class TestBigModelLinkLost(unittest.TestCase):
  """jetlink's big model left while something was in control, or the small model is still refilling after it left."""

  def setUp(self):
    self.definition = EVENTS_SP[EventNameSP.bigModelLinkLost]

  def test_it_soft_disables_refuses_entry_and_says_why(self):
    self.assertEqual(set(self.definition), {ET.SOFT_DISABLE, ET.NO_ENTRY, ET.PERMANENT})

  def test_its_text_never_says_restart_nor_names_a_host(self):
    alerts = [a for a in self.definition.values() if isinstance(a, Alert)]
    alerts += [callback_alert(self.definition[ET.SOFT_DISABLE], t) for t in (int(SOFT_DISABLE_TIME / DT_CTRL), 0)]
    self.assertEqual(len(alerts), 4)
    for a in alerts:
      text = f"{a.alert_text_1}\n{a.alert_text_2}"
      with self.subTest(text=text):
        self.assertTrue("Big Model Link Lost" in text, text)
        self.assertEqual(set(re.findall(r'[A-Za-z]+', text)) - LINK_LOST_WORDS, set())
        self.assertFalse(re.search(r'restart\b|retry', text, re.IGNORECASE), text)

  def test_the_soft_disable_escalates_in_its_last_half_second(self):
    callback = self.definition[ET.SOFT_DISABLE]
    self.assertIs(callback, big_model_link_lost_alert)
    full = int(SOFT_DISABLE_TIME / DT_CTRL)
    self.assertEqual(full, 300)
    for time_left, kind in ((full, SoftDisableAlert), (50, SoftDisableAlert), (49, ImmediateDisableAlert), (0, ImmediateDisableAlert)):
      with self.subTest(time_left=time_left):
        self.assertIs(type(callback_alert(callback, time_left)), kind)

  def test_the_permanent_alert_is_brief_and_silent(self):
    # it goes with the event, whatever was engaged; a paused MADS's end is announced by the NO_ENTRY alert (mads/state.py)
    permanent = self.definition[ET.PERMANENT]
    assert isinstance(permanent, Alert)
    self.assertEqual((permanent.alert_text_1, permanent.alert_text_2), ("Big Model Link Lost", "Small model restarting"))
    self.assertEqual(permanent.audible_alert, log.SelfdriveState.AudibleAlert.none)
    self.assertLessEqual(permanent.duration, int(0.2 / DT_CTRL))

  def test_raised_it_makes_its_alerts(self):
    events = EventsSP()
    events.add(EventNameSP.bigModelLinkLost)
    for et in (ET.SOFT_DISABLE, ET.NO_ENTRY, ET.PERMANENT):
      with self.subTest(event_type=et):
        self.assertTrue(events.contains(et))
    alerts = events.create_alerts([ET.PERMANENT, ET.NO_ENTRY, ET.SOFT_DISABLE], [None, None, None, True, 300, None])
    self.assertEqual(sorted(a.alert_type for a in alerts),
                     ['bigModelLinkLost/noEntry', 'bigModelLinkLost/permanent', 'bigModelLinkLost/softDisable'])


if __name__ == '__main__':
  unittest.main()
