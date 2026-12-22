"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/system/hardware/hardwared_ext.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

jetlink's part of hardwared's loop: one object, so hardwared.py carries a constructor line and an update line. Each
update (hardwared runs it twice a second) does three things:

- The offroad alert (Offroad_JetlinkUnavailable): why a link that was turned on cannot run, which is the adapter's
  reason(), or no alert.
- ADB off while the link holds the comma's USB port. Both need the port's USB gadget, and jetlink's owner waits for it
  while ADB's holds it. It is done here rather than in a settings panel, so a link set over ssh counts too, and a
  sunnylink restore that puts AdbEnabled (a BACKUP key) back is undone on the next update. By the owner's choice, so a
  held link keeps ADB off too.
- The effective link (JetlinkLinkEffective), on a comma 4 only: what jetlink runs. It is the owner's choice
  (JetlinkLink, which this never writes), except that the iOS device link is held off (0) while the comma's Wi-Fi is on
  that link's network: the link puts jetlink's cable address on the comma's USB port, so the two would clash. The
  rules are _update_effective's. After each manager start the key is unset (jetlink reads off) until this decides it,
  which it may do onroad too; every other write waits for an offroad that manager has acknowledged (hardwared offroad and manager's
  IsOffroad set). manager writes IsOffroad before its non-blocking process stops, so a hold or release can land while modeld and
  selfdrived are still exiting (about 1 s at most, the car in P). A hold is never written onroad: that would hand the big model back while driving.

With the link left off (JetlinkLink 0) an update reads the setting's file, mirrors it into the effective key and clears
the alert, and nothing imports jetlink. zoompilot's Jetson power-off wait (shutdown_ready) is deferred: it would wrap
hardwared's DoShutdown line.
"""
import ipaddress
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter

UNAVAILABLE_ALERT = 'Offroad_JetlinkUnavailable'

# JetlinkLink and JetlinkLinkEffective values (jetlink_adapter.MODES indices)
OFF = jetlink_adapter.MODES.index('off')
USB = jetlink_adapter.MODES.index('usb')
IOS = jetlink_adapter.MODES.index('ios')

WLAN = 'wlan0'
# the Wi-Fi's carrier: '1' while associated with an access point
WLAN_CARRIER = Path('/sys/class/net') / WLAN / 'carrier'
# how often, at most, the hold reads the Wi-Fi address (and the carrier) (s)
CLASH_CHECK_PERIOD = 1.0

# the hold's timers (s, on JetlinkHardware.now(), from what this hardwared has seen: never against the uptime)
UNSET_ADDRESS_WAIT = 5.0      # deciding, offroad: the Wi-Fi associated with no address yet waits for one this long
RELEASE_OTHER = 3.0           # held: an address on another network for this long releases
RELEASE_NONE = 10.0           # held: no address for this long releases,
DHCP_WAIT_CAP = 30.0          # unless the Wi-Fi is associated and awaiting an address, for at most this long
REHOLD_BACKOFF = 90.0         # once the link's network was seen this run, a release also waits this long since the last
REHOLD_BACKOFF_CAP = 600.0    # hold, doubling with each hold after the first, up to this
STATE_LOG_DELAY = 5.0         # jetlink_link_state, this long after each onroad start

# linux/sockios.h: an interface's IPv4 address
_SIOCGIFADDR = 0x8915


def wlan0_address(interface: str = WLAN) -> str | None:
  """The comma's Wi-Fi IPv4 address, or None: no such interface, no address on it, or not Linux. One ioctl on a
  socket, no subprocess."""
  if not sys.platform.startswith('linux'):
    return None
  import fcntl
  import socket
  import struct
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      ifreq = fcntl.ioctl(sock.fileno(), _SIOCGIFADDR, struct.pack('256s', interface.encode()[:15]))
  except OSError:
    return None
  # struct ifreq: the 16-byte name, then a sockaddr_in (family, port, address)
  return socket.inet_ntoa(ifreq[20:24])


def wlan0_associated(carrier: Path = WLAN_CARRIER) -> bool:
  """Is the comma's Wi-Fi associated (its carrier up)? False when the interface is down or absent, or not Linux."""
  try:
    return carrier.read_bytes().strip() == b'1'
  except OSError:
    return False


def wifi_on_ios_subnet(address: str | None) -> bool:
  """Is this Wi-Fi address on the iOS device link's network (jetlink_adapter.ios_subnet())? False with no address, an
  address that does not parse, or no jetlink (then there is no iOS device link to clash with)."""
  if not address:
    return False
  try:
    ip = ipaddress.ip_address(address)
  except ValueError:
    return False
  subnet = jetlink_adapter.ios_subnet()
  return subnet is not None and ip in subnet


def ios_link_clashes(wlan_addr: Callable[[], str | None] = wlan0_address) -> bool:
  """Would the iOS device link clash with the comma's Wi-Fi now? The one predicate for the panels; hardwared's hold
  reads the same (Wifi below), and holds an address it cannot tell from the link's network too."""
  return wifi_on_ios_subnet(wlan_addr())


@dataclass(frozen=True)
class Wifi:
  """One read of the comma's Wi-Fi, as the hold sees it."""
  network: str         # 'link_subnet' (the iOS device link's), 'other', or 'none' (no address)
  associated: bool     # the carrier up; with no address, the Wi-Fi awaits one (DHCP)
  # an address with no subnet to tell it by (jetlink usable, its cable address not found): held as the link's network
  unsure: bool = False

  @property
  def clash(self) -> bool:
    return self.network == 'link_subnet' or self.unsure

  @property
  def kind(self) -> str:
    """What the hold's timers run on: 'clash', 'other' or 'none'."""
    return 'clash' if self.clash else self.network


def read_wifi(wlan_addr: Callable[[], str | None], wlan_carrier: Callable[[], bool]) -> Wifi:
  """The Wi-Fi now: its address against the iOS device link's network, and the carrier only with no address."""
  address = wlan_addr()
  if not address:
    return Wifi('none', wlan_carrier())
  if jetlink_adapter.ios_subnet() is None:
    # fail closed while jetlink could run the link; with none usable there is no link to clash with
    return Wifi('other', True, unsure=type(jetlink_adapter.hooks()) is not jetlink_adapter._Off)
  return Wifi('link_subnet' if wifi_on_ios_subnet(address) else 'other', True)


class JetlinkHardware:
  def __init__(self, params: Params, now: Callable[[], float] = time.monotonic,
               wlan_addr: Callable[[], str | None] = wlan0_address, wlan_carrier: Callable[[], bool] = wlan0_associated) -> None:
    self.params = params
    self.now = now
    self.wlan_addr = wlan_addr
    self.wlan_carrier = wlan_carrier
    self._failing: set[str] = set()
    # the effective link's: hardwared's onroad state and the owner's choice at the last update
    self._started = False
    self._choice: str | None = None
    # the choice turned to the iOS device link from another while this runs: decided afresh at the next acknowledged
    # offroad update, as an unset key is, rather than waited out as a hold's release (an effective 0 the choice Off left)
    self._pending = False
    # the Wi-Fi as last read, when it was next due, since when it has been of its kind, and since when associated with
    # no address (None while not)
    self._wifi: Wifi | None = None
    self._next_read: float | None = None
    self._since = 0.0
    self._dhcp_since: float | None = None
    # the link's network seen this run; the holds written and the last one's time; a release armed onroad (its why)
    self._clash_seen = False
    self._holds = 0
    self._last_hold: float | None = None
    self._armed: str | None = None
    # this drive's: the onroad clash logged, and when jetlink_link_state is due
    self._clash_logged = False
    self._state_at: float | None = None

  def update(self, started: bool, set_offroad_alert_if_changed: Callable[..., None], set_offroad_alert: Callable[..., None]) -> None:
    """hardwared's loop. `started` is hardwared's onroad state as this loop decided it, before the deviceState that
    carries it to manager: so the effective link is decided on the loop where onroad starts, and a choice the owner
    changed offroad reaches it before manager acts on it. The alert goes through the deduplicating setter;
    `set_offroad_alert` (alertmanager's direct one, for the old revert's alert) is no longer used, and kept so
    hardwared's line stays as it is. A fault in one job is logged once and never reaches hardwared or the others."""
    self._run('alert', self._alert, set_offroad_alert_if_changed)
    self._run('adb', self._keep_adb_off)
    self._run('effective', self._update_effective, started)

  def _run(self, job: str, fn: Callable[..., None], *args) -> None:
    try:
      fn(*args)
    except Exception:
      if job not in self._failing:
        self._failing.add(job)
        cloudlog.exception(f"jetlink_hw: {job} failed")
    else:
      self._failing.discard(job)

  def _alert(self, set_offroad_alert_if_changed: Callable[..., None]) -> None:
    why = jetlink_adapter.reason()
    set_offroad_alert_if_changed(UNAVAILABLE_ALERT, why is not None, extra_text=why)

  def _keep_adb_off(self) -> None:
    if jetlink_adapter.link_holds_port() and self.params.get_bool("AdbEnabled"):
      self.params.put_bool("AdbEnabled", False, block=True)
      cloudlog.warning("jetlink: the link holds the USB port, ADB turned off")

  # -- the effective link ---------------------------------------------------------

  def _update_effective(self, started: bool) -> None:
    """The effective link from the owner's choice, on a comma 4 (elsewhere nothing is written):
    - unset (after a manager start): decided at once, onroad too, the only write ever made while not acknowledged
      offroad. Choice 0 or 1 is taken as it is, 3 (Wi-Fi, refused) as 0, and 2 as _decide_ios says;
    - choice 0 or 1 (3 as 0) mirrored on every acknowledged offroad update; a change onroad waits for one;
    - choice 2, the link running: held off (0) at an acknowledged offroad update on the link's network; onroad never,
      that clash logged once a drive;
    - choice 2, held: released (2) once off that network (_release_why), onroad armed only and written at the first
      acknowledged offroad update.
    """
    if not jetlink_adapter.supported_device():
      return
    now = self.now()
    if started and not self._started:
      self._state_at = now + STATE_LOG_DELAY
      self._clash_logged = False
    elif not started:
      self._state_at = None
    self._started = started

    choice = jetlink_adapter._link_mode()
    if choice == 'ios' and self._choice not in (None, 'ios'):
      self._pending = True
    self._choice = choice
    effective = jetlink_adapter._effective_mode()
    # acknowledged offroad: manager has seen hardwared's offroad and set IsOffroad, but its process stops are non-blocking, so modeld/selfdrived may
    # still be exiting for ~1 s (car in P)
    settled = not started and self.params.get_bool(jetlink_adapter.KEYS.offroad)

    if choice == 'ios':
      self._follow_ios(now, started, settled, effective)
    else:
      # nothing of the iOS device link's carries over: its Wi-Fi is read afresh, and its timers restart, once it is chosen
      self._pending = False
      self._armed = None
      self._wifi = self._dhcp_since = None
      target = choice if choice in ('off', 'usb') else 'off'
      if effective is None or (settled and effective != target):
        self._write(target)

    if self._state_at is not None and now >= self._state_at:
      self._state_at = None
      self._log_state(choice)

  def _follow_ios(self, now: float, started: bool, settled: bool, effective: str | None) -> None:
    wifi = self._observe(now)
    if wifi.clash:
      self._armed = None
    if effective is None:
      self._decide_ios(now, started, wifi)
    elif self._pending or effective not in ('off', 'ios'):
      if settled:
        self._decide_ios(now, started, wifi)
    elif effective == 'ios':
      if wifi.clash:
        if settled:
          self._hold(now, wifi)
        elif started and not self._clash_logged:
          self._clash_logged = True
          cloudlog.event('jetlink_link_clash_onroad')
    else:   # held
      if not wifi.clash and self._armed is None:
        self._armed = self._release_why(now, wifi)
      if self._armed is not None and settled:
        why, self._armed = self._armed, None
        self._write('ios')
        cloudlog.event('jetlink_link_released', why=why)

  def _decide_ios(self, now: float, started: bool, wifi: Wifi) -> None:
    """The iOS device link from the Wi-Fi now: held off on the link's network, else on. Offroad, a Wi-Fi associated
    with no address yet waits up to UNSET_ADDRESS_WAIT for one; onroad (where onroad starts) nothing waits."""
    if wifi.clash:
      self._hold(now, wifi)
    elif started or not self._awaiting_address(now, UNSET_ADDRESS_WAIT):
      self._pending = False
      self._write('ios')

  def _release_why(self, now: float, wifi: Wifi) -> str | None:
    """Why a hold may go now: 'wifi_other' (another network's address for RELEASE_OTHER), 'wifi_none' (no address for
    RELEASE_NONE, and not associated awaiting one, which waits up to DHCP_WAIT_CAP); None while it may not, as within
    the backoff since the last hold once the link's network was seen this run."""
    if wifi.kind == 'other' and now - self._since >= RELEASE_OTHER:
      why = 'wifi_other'
    elif wifi.kind == 'none' and now - self._since >= RELEASE_NONE and not self._awaiting_address(now, DHCP_WAIT_CAP):
      why = 'wifi_none'
    else:
      return None
    if self._clash_seen and self._last_hold is not None and now - self._last_hold < self.backoff():
      return None
    return why

  def _awaiting_address(self, now: float, limit: float) -> bool:
    """Has the Wi-Fi been associated with no address (awaiting one from DHCP) for less than `limit`?"""
    return self._dhcp_since is not None and now - self._dhcp_since < limit

  def backoff(self) -> float:
    """How long a release waits since the last hold, once the link's network was seen: REHOLD_BACKOFF, doubled with
    each hold after the first, at most REHOLD_BACKOFF_CAP."""
    return min(REHOLD_BACKOFF * 2 ** max(self._holds - 1, 0), REHOLD_BACKOFF_CAP)

  def _hold(self, now: float, wifi: Wifi) -> None:
    self._pending = False
    self._armed = None
    self._holds += 1
    self._last_hold = now
    self._write('off')
    cloudlog.event('jetlink_link_held', why='no_subnet' if wifi.unsure else 'wifi')

  def _observe(self, now: float) -> Wifi:
    """The Wi-Fi, read at most once a CLASH_CHECK_PERIOD, and the times the timers run from."""
    if self._wifi is None or self._next_read is None or now >= self._next_read:
      self._next_read = now + CLASH_CHECK_PERIOD
      wifi = read_wifi(self.wlan_addr, self.wlan_carrier)
      if self._wifi is None or wifi.kind != self._wifi.kind:
        self._since = now
      if wifi.kind != 'none' or not wifi.associated:
        self._dhcp_since = None
      elif self._dhcp_since is None:
        self._dhcp_since = now
      self._clash_seen = self._clash_seen or wifi.clash
      self._wifi = wifi
    return self._wifi

  def _write(self, mode: str) -> None:
    # the effective key alone: the owner's choice (KEYS.link) is never written here
    self.params.put(jetlink_adapter.KEYS.effective, jetlink_adapter.MODES.index(mode), block=True)

  def _log_state(self, choice: str) -> None:
    # the Wi-Fi as the hold last read it, which it does only for the iOS device link (so a link left off imports no
    # jetlink): None for any other choice
    wifi = self._wifi.network if choice == 'ios' and self._wifi is not None else None
    cloudlog.event('jetlink_link_state', choice=choice, effective=jetlink_adapter._effective_mode(), held=jetlink_adapter.held(),
                   wifi=wifi, uptime=round(time.monotonic(), 1))
