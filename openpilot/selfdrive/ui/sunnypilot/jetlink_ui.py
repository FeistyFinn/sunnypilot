"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/selfdrive/ui/sunnypilot/ui_state_zp.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

What the UI shows of jetlink, read off the UI thread. A daemon thread (JetlinkUiCache) reads the link twice a second
and publishes an immutable Snapshot; widgets and UIStateSP only ever read that from memory. No SubMaster: what the
link's icon needs of the drive (modelV2) comes from ui_state's own.

The thread asks jetlink only while the owner's choice runs a link: JetlinkLink is 1 (USB) or 2 (iOS device, which an
unset choice is) as stored, and jetlink_adapter.link_on() agrees (a comma 4). Otherwise it publishes the link-off
snapshot, and the UI never imports jetlink: with the link off (or on any device but a comma 4) it reads one param and
nothing else. The raw setting is what counts, not jetlink's own Status: that reports a stored 3 (the Wi-Fi link, which
this fork refuses) as enabled. While hardwared holds the iOS device link off the comma's Wi-Fi, or has not yet decided
(jetlink_adapter.held()), jetlink runs nothing: the snapshot says held, holds the port, and has no Status, so no icon.

chestnut_value() maps the snapshot onto upstream's chestnut icon (ChestnutState), so the comma 4's home footer and the
onroad model-source slot show the link with the icons they already have: pulsing while it prepares or joins, green
when ready or driving, dimmed green while it waits for the driver to disengage fully, orange when it cannot run.
"""
from __future__ import annotations

import threading
from typing import Any, NamedTuple

from openpilot.common.realtime import drop_realtime
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter

LINK_PARAM = jetlink_adapter.KEYS.link
# how often the thread reads the link (s): at most 2 Hz
REFRESH_S = 0.5

# JetlinkLink as stored: indices of jetlink_adapter.MODES
OFF, USB, IOS, WIFI = (jetlink_adapter.MODES.index(m) for m in ('off', 'usb', 'ios', 'wifi'))
RUN_MODES = (USB, IOS)

# ChestnutState's values (openpilot/selfdrive/ui/ui_state.py), which jetlink's Status.icon() names too
DISCONNECTED, UNCOMPILED, READY, LOADING, ACTIVE, FAILED = 'disconnected', 'uncompiled', 'ready', 'loading', 'active', 'failed'
CHESTNUT_VALUES = (DISCONNECTED, UNCOMPILED, READY, LOADING, ACTIVE, FAILED)
# jetlink's icon for an engine that is up and waits for the swap window: no ChestnutState of its own, so READY drawn at
# this opacity (the home footer and the onroad slot; zoompilot's dimmed green)
WAITING = 'waiting'
WAITING_OPACITY = 0.5


class Snapshot(NamedTuple):
  """The link as the UI shows it, taken at once. `status` is jetlink's Status (jetlink.openpilot.status), present only
  while the link runs; the other fields are read from it so a widget never touches jetlink."""
  link: int = OFF                    # JetlinkLink as stored (0-3); anything else reads OFF
  status: Any = None                 # jetlink's Status while the link runs, else None
  phase: str = 'off'                 # Status.phase (jetlink's PHASES), or 'off'
  transport: str = ''                # 'USB' or 'iOS device', from the setting: Status.transport names the peer's address
  present: bool = False              # a host is on the link
  model: str | None = None           # the big model it runs or will run
  reason: str | None = None          # why the link cannot run (jetlink_adapter.reason()), without an address
  running: str | None = None         # the joining model's state in a live modeld (jetlink's STATES)
  active: bool = False               # the big model drives modeld's frames now
  holds_port: bool = False           # the link holds the comma's USB port (its host enumerates nothing)
  held: str | None = None            # jetlink_adapter.held(): 'checking' or 'held' while hardwared keeps the iOS device link off
  dialed: bool = False               # a peer has dialed in (an iOS device on the cable): jetlink's transport names it

  @property
  def drives_icon(self) -> bool:
    """Is the chestnut icon the link's: it runs, and has something to show or a reason it cannot run?"""
    return self.status is not None and (bool(self.status.shown) or self.reason is not None)

  @property
  def unanswered(self) -> bool:
    """A host is on the iOS device link's port and no peer has dialed (AnswerTimer says for how long)."""
    return self.link == IOS and self.held is None and self.status is not None and self.present and not self.dialed


LINK_OFF = Snapshot()
TRANSPORTS = {USB: 'USB', IOS: 'iOS device'}


def read_link(params) -> int:
  """JetlinkLink as stored: 0-3; unset is the default, the iOS device link (as jetlink_adapter's _link_mode reads it);
  anything else (junk) OFF."""
  try:
    value = params.get(LINK_PARAM, return_default=True)
  except Exception:
    return OFF
  if value is None:
    return IOS
  return value if isinstance(value, int) and not isinstance(value, bool) and OFF <= value <= WIFI else OFF


def peer_dialed(status) -> bool:
  """Has a peer dialed in over the cable? jetlink's transport names it ('iOS over USB (<peer>)') only then; without
  one it is 'iOS over USB' or 'USB'. Read for its shape only: the address is never kept."""
  return '(' in str(getattr(status, 'transport', ''))


def model_text(status) -> str | None:
  """The big model: the one that drives (the pick once built, else the stand-in), else the pick still to build."""
  return getattr(status, 'active_model', None) or getattr(status, 'model', None)


def read_snapshot(params) -> Snapshot:
  """One read. jetlink is asked only for a stored 1 or 2 that link_on() agrees with."""
  link = read_link(params)
  if link not in RUN_MODES or not jetlink_adapter.link_on():
    return LINK_OFF if link == OFF else Snapshot(link=link)
  held = jetlink_adapter.held()
  if held is not None:
    # hardwared keeps jetlink off: nothing to ask it, nothing to draw, and the port is the link's all the same
    return Snapshot(link=link, transport=TRANSPORTS[link], holds_port=True, held=held)
  try:
    status = jetlink_adapter.status()
  except Exception:
    cloudlog.exception("jetlink_ui: status failed")
    status = None
  try:
    reason = jetlink_adapter.reason()
  except Exception:
    cloudlog.exception("jetlink_ui: reason failed")
    reason = None
  if status is None:
    return Snapshot(link=link, transport=TRANSPORTS[link], reason=jetlink_adapter.no_address(reason) if reason else None)
  holds_port = status.mode in jetlink_adapter.PORT_MODES and (bool(status.enabled) or status.reason is not None)
  return Snapshot(link=link, status=status, phase=str(status.phase), transport=TRANSPORTS[link], present=bool(status.present),
                  model=model_text(status), reason=jetlink_adapter.no_address(reason) if reason else None, running=status.running,
                  active=bool(status.active), holds_port=holds_port, dialed=peer_dialed(status))


def chestnut_value(snap: Snapshot, started: bool, model_seen: bool, running_big: bool, big_seen: bool = False) -> tuple[str, bool]:
  """(a ChestnutState value, waiting) for the link. `model_seen` is a modelV2 since this drive started, `running_big`
  a live one that says big, `big_seen` a big one this drive. Waiting (the engine is up, the swap window is not) is
  READY, which the home footer dims and the HUD draws dimmed. A reason is FAILED (orange: read the offroad alert), as
  is a host gone after the big model drove this drive. A state jetlink adds later reads DISCONNECTED (no icon)."""
  status = snap.status
  if status is None:
    return DISCONNECTED, False
  if snap.reason is not None:
    return FAILED, False
  name = status.icon(started, model_seen, running_big, status.running or 'none')
  if name == WAITING:
    return READY, True
  if started and big_seen and name == DISCONNECTED:
    return FAILED, False
  return (name if name in CHESTNUT_VALUES else DISCONNECTED), False


# a host configured on the port, and no peer has dialed for this long (s): the jetlink app is not open on it
NO_ANSWER_S = 12.0


class AnswerTimer:
  """How long a host has been on the port with no peer dialed in, on the caller's monotonic clock (the UI's frame
  time). Starts when the snapshot says unanswered, resets when the host goes or a peer dials."""

  def __init__(self):
    self._since: float | None = None

  def update(self, snap: Snapshot, now: float) -> bool:
    """True once the snapshot has been unanswered for more than NO_ANSWER_S."""
    if not snap.unanswered:
      self._since = None
      return False
    if self._since is None:
      self._since = now
    return now - self._since > NO_ANSWER_S


class JetlinkUiCache:
  """The snapshot, refreshed by a daemon thread at REFRESH_S. Nothing runs until start(); stop() joins the thread."""

  def __init__(self, params=None, read=read_snapshot):
    self._params = params
    self._read = read
    self._snapshot = LINK_OFF
    self._thread: threading.Thread | None = None
    self._stop = threading.Event()
    self._lock = threading.Lock()

  def get(self) -> Snapshot:
    return self._snapshot

  def poll(self) -> Snapshot:
    """One read, published. A fault keeps the last snapshot."""
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    try:
      self._snapshot = self._read(self._params)
    except Exception:
      cloudlog.exception("jetlink_ui: snapshot failed")
    return self._snapshot

  @property
  def running(self) -> bool:
    return self._thread is not None and self._thread.is_alive()

  def start(self) -> None:
    with self._lock:
      if self._thread is not None:
        return
      self._stop.clear()
      self._thread = threading.Thread(target=self._worker, name='jetlink_ui', daemon=True)
      self._thread.start()

  def stop(self, timeout: float = 1.0) -> None:
    with self._lock:
      thread, self._thread = self._thread, None
    self._stop.set()
    if thread is not None:
      thread.join(timeout=timeout)

  def _worker(self) -> None:
    drop_realtime()
    while not self._stop.is_set():
      self.poll()
      self._stop.wait(REFRESH_S)


_cache: JetlinkUiCache | None = None
_cache_lock = threading.Lock()


def cache() -> JetlinkUiCache:
  """This process's cache, made on first use (its Params binds OPENPILOT_PREFIX at its first read)."""
  global _cache
  with _cache_lock:
    if _cache is None:
      _cache = JetlinkUiCache()
    return _cache


def set_cache(new: JetlinkUiCache | None) -> JetlinkUiCache | None:
  """Tests and previews: swap the cache, returning the previous one to put back."""
  global _cache
  with _cache_lock:
    old, _cache = _cache, new
    return old
