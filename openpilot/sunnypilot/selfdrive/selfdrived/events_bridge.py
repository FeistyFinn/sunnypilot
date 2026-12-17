"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The events openpilot's own state machine sees: selfdrived's events, plus the few SP events that must disengage or
refuse openpilot itself.
"""
from openpilot.cereal import custom
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP

EventNameSP = custom.OnroadEventSP.EventName

# VTB DIVERGENCE: openpilot's StateMachine (selfdrived/state.py) reads only selfdrived.events, while MADS reads both
# lists. An SP event with SOFT_DISABLE alone would end MADS and leave openpilot engaged with no alert, so the SP events
# listed here count for openpilot's state machine and selfdriveState.engageable too
BRIDGED_SP = (EventNameSP.bigModelLinkLost,)


class OpenpilotStateEvents(Events):
  """What openpilot's state machine and selfdriveState.engageable read: contains() over selfdrived's events and the
  BRIDGED_SP events among its SP events. A view: it holds no events of its own, and only contains() is meaningful."""

  def __init__(self, events: Events, events_sp: EventsSP):
    super().__init__()
    self._main = events
    self._sp = events_sp

  def contains(self, event_type: str) -> bool:
    return self._main.contains(event_type) or any(self._sp.has(e) and event_type in EVENTS_SP[e] for e in BRIDGED_SP)
