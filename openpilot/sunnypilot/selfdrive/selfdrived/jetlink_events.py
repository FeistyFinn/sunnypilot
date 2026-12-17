"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/selfdrive/selfdrived/accelerator_events.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

jetlink's swap events (jetlink/openpilot/events.py, which says why each is there) raised as this fork's onroad events.
jetlink's big model joins a drive the small model already drives, swapping in only while nothing is in control, and can
hand back at any time; each hand-back restarts the small model from an empty history.

- After a swap-in, entry is refused for SWAP_IN_HOLD_S (bigModelLoading, openpilot's own no-entry: MADS turned on then
  waits in paused, mads/state.py), then bigModelReady chimes: engage now. A hand-back inside the hold cancels the chime.
- A hand-back while something is in control (openpilot, or MADS, paused included) soft-disables it, and any hand-back
  refuses entry for REFILL_HOLD_S while the small model refills (bigModelLinkLost; events_bridge carries it to
  openpilot's state machine, and it ends a paused MADS).
- jetlink's offer (ready while something is in control: re-engage to switch) is logged only.
Each swap, hand-back, link loss and offer is logged as a cloudlog event. With no usable jetlink there are none.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName

# after a swap-in: the big model builds its history and proves it keeps up (jetlink's own no-entry is 1 s,
# events.SWITCHING_S); as long as the settling after a native big model's load (selfdrived's warmup_sec)
SWAP_IN_HOLD_S = 5.
# after a hand-back: the small model restarts from an empty history (jetlink's events.HANDBACK_S)
REFILL_HOLD_S = 5.


class JetlinkEvents:
  # The link is optional: its owner exiting costs the big model, never engagement. manager starts jetlinkd again after it
  # dies (RestartingPythonProcess), after a backoff of up to 5 min when it keeps dying soon after starting. Until then,
  # without this, each death would be processNotRunning: a soft disable while engaged, and no entry
  OPTIONAL_PROCESSES = frozenset({jetlink_adapter.OWNER})

  def __init__(self):
    # jetlink's tracker, behind the hooks' net; None without a usable jetlink
    self.swap = jetlink_adapter.swap_events(DT_CTRL)
    # the big model drives, as jetlink counts it: from its no-entry's first tick to the hand-back
    self.running = False
    self._switched_at: float | None = None   # the last swap-in or hand-back, for the logs
    self._loading_until: float | None = None  # the swap-in hold's end, until the chime or a hand-back
    self._refill_until = 0.                   # the refill hold's end
    self._drop_perc = 0.                      # modelV2.frameDropPerc while the big model last drove
    self._offer = self._link_lost = False

  @property
  def settling(self) -> bool:
    """Within a second of the big model swapping in or handing back: forgive the frame the switch drops."""
    return self.swap is not None and self.swap.settling

  def update(self, sm: messaging.SubMaster, in_control: bool, events: Events, events_sp: EventsSP,
             now: float | None = None, state: str | None = None) -> None:
    """One selfdrived tick. `in_control`: openpilot or MADS is engaged, MADS even while its lateral is paused (the
    adapter's engaged() rule, which the swap waits on). `now`: time.monotonic(). `state`: the joining model's state, for
    tests; on the device jetlink reads it from modeld's runtime record."""
    if self.swap is None:
      return
    now = time.monotonic() if now is None else now
    model = sm['modelV2']
    model_ok = sm.alive['modelV2'] and sm.valid['modelV2']
    big = bool(model_ok and model.big)
    flags = self.swap.update(bool(sm.seen['modelV2'] and model_ok), big, in_control, state)
    since = None if self._switched_at is None else round(now - self._switched_at, 2)   # since the last switch, for the logs

    if flags.no_entry and not self.running:
      # jetlink's no-entry starts on the tick it swaps in
      cloudlog.event("jetlink_swap", in_control=in_control, small_s=since)
      self.running = True
      self._switched_at = now
      self._loading_until = now + SWAP_IN_HOLD_S
    elif self.running and (not big or flags.link_lost):
      cloudlog.event("jetlink_demote", in_control=in_control, big_s=since, in_hold=self._loading_until is not None,
                     model_alive=bool(sm.alive['modelV2']), model_valid=bool(sm.valid['modelV2']), drop_perc=self._drop_perc)
      self.running = False
      self._switched_at = now
      self._loading_until = None   # handed back inside the hold: no chime
      self._refill_until = now + REFILL_HOLD_S
    if self.running:
      self._drop_perc = float(model.frameDropPerc)

    if flags.link_lost and not self._link_lost:
      # on the hand-back's tick: `since` is how long the big model drove
      cloudlog.event("jetlink_linklost", error=True, big_s=since, drop_perc=self._drop_perc)
    if flags.offer and not self._offer:
      cloudlog.event("jetlink_offer")
    self._link_lost, self._offer = flags.link_lost, flags.offer

    if flags.link_lost or now < self._refill_until:
      events_sp.add(EventNameSP.bigModelLinkLost)
    elif self._loading_until is not None:
      if now < self._loading_until:
        events.add(EventName.bigModelLoading)
      else:
        self._loading_until = None
        events_sp.add(EventNameSP.bigModelReady)
