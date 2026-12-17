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
  sunnylink restore that puts AdbEnabled (a BACKUP key) back is undone on the next update.
- Offroad only: the iOS device link turned back to USB while the comma's Wi-Fi is on that link's network. The iOS
  device link puts jetlink's cable address on the comma's USB port, so with the Wi-Fi on the same network the two
  clash. Never onroad: a change of the link while driving hands the big model back.

With the link left off (JetlinkLink 0, the default) an update reads the setting's file and clears the alert, and nothing
imports jetlink. zoompilot's Jetson power-off wait (shutdown_ready) is deferred: it would wrap hardwared's DoShutdown line.
"""
import ipaddress
import sys
import time
from collections.abc import Callable

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter

UNAVAILABLE_ALERT = 'Offroad_JetlinkUnavailable'
REVERTED_ALERT = 'Offroad_JetlinkIosReverted'

# the JetlinkLink values the revert reads and writes (jetlink_adapter.MODES indices)
USB = jetlink_adapter.MODES.index('usb')
IOS = jetlink_adapter.MODES.index('ios')

WLAN = 'wlan0'
# how often, at most, the revert reads the setting and the Wi-Fi address (s)
CLASH_CHECK_PERIOD = 1.0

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
  """Would the iOS device link clash with the comma's Wi-Fi now? The one predicate for hardwared's revert and the
  comma 4's jetlink panel, which refuses the iOS device link while this says True."""
  return wifi_on_ios_subnet(wlan_addr())


class JetlinkHardware:
  def __init__(self, params: Params, now: Callable[[], float] = time.monotonic,
               wlan_addr: Callable[[], str | None] = wlan0_address) -> None:
    self.params = params
    self.now = now
    self.wlan_addr = wlan_addr
    self._next_clash_check: float | None = None
    self._failing: set[str] = set()

  def update(self, started: bool, set_offroad_alert_if_changed: Callable[..., None], set_offroad_alert: Callable[..., None]) -> None:
    """hardwared's loop. `started` is hardwared's onroad state as this loop decided it, so the revert never runs on the
    loop where onroad starts. The alert goes through the deduplicating setter, the revert's through the direct one (the
    panel clears that alert on an explicit choice, so a cached setter would drop a second revert in the same boot). A
    fault in one job is logged once and never reaches hardwared or the others."""
    self._run('alert', self._alert, set_offroad_alert_if_changed)
    self._run('adb', self._keep_adb_off)
    if not started:
      self._run('revert', self._revert_ios_on_clash, set_offroad_alert)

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

  def _revert_ios_on_clash(self, set_offroad_alert: Callable[..., None]) -> None:
    now = self.now()
    if self._next_clash_check is not None and now < self._next_clash_check:
      return
    self._next_clash_check = now + CLASH_CHECK_PERIOD
    if self.params.get(jetlink_adapter.KEYS.link) != IOS or not ios_link_clashes(self.wlan_addr):
      return
    self.params.put(jetlink_adapter.KEYS.link, USB, block=True)
    set_offroad_alert(REVERTED_ALERT, True)
    cloudlog.event("jetlink_ios_reverted", link_from=IOS, link_to=USB)
