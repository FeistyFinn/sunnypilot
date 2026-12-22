"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/jetlink_adapter/__init__.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

jetlink on this fork: the adapter jetlink runs over, and the hooks manager, modeld, hardwared, selfdrived and the UI
call.

jetlink (the jetlink_repo submodule, linked in as ./jetlink) runs openpilot's big driving model on a USB-attached host:
a supported iOS device or a Mac. Its stock adapter (jetlink.openpilot.stock) knows stock openpilot's paths; Adapter
below is that plus this fork's MADS. The hooks (jetlink.openpilot.hooks) never raise, and answer as if the link were off
when jetlink is not checked out, is too old, or speaks another API.

This fork runs jetlink on the comma 4 only, over the USB (1) or iOS device (2) link, and with stock modeld only (the
default driving model). The Wi-Fi link (3) is refused: link_on() says off, so every hook answers as the link off, and
reason() says why. So does it for any other device, whatever the setting, and there reason() says nothing: the iOS
device link is the default, which no other device can run. jetlink's hooks still answer status() and
shutdown_step() with link_on() saying off (hooks.BINDS_WITH_LINK_OFF). status() is gated here, so a refused link
never shows as on and holding the port. shutdown_step() stays jetlink's on purpose: it clears a power-off request this
process did not write, and follows one still waiting when the link was turned off. With no Jetson on the port it
answers as the link off does: False until a power-off is wanted, then True.

Two keys: the owner's choice (JetlinkLink, KEYS.link), which this module reads (link_on(), reason(), the ADB interlock)
and the boot hold in launch_chffrplus.sh too, and what jetlink runs (JetlinkLinkEffective, KEYS.effective), which
Adapter hands jetlink as its link setting, so jetlinkd, modeld's prepare() and jetlink's status follow it. hardwared
alone writes the second (system/hardware/jetlink_hw.py): the choice as it is, but the iOS device link held off while the
comma's Wi-Fi is on that link's network. It is unset after each manager start until hardwared decides it, which jetlink
reads as off. held() tells the panels.

manager imports this module to build the process list, and runs it as jetlinkd, the resident gadget owner, which stays
at about 10 MB for the whole drive. So the top level is the standard library only; everything else is imported where it
is used. tests/test_adapter.py holds the line.
"""
from __future__ import annotations

import functools
import os
import re
import threading
from collections import namedtuple
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
  from ipaddress import IPv4Network, IPv6Network

# the version of jetlink.openpilot's API this adapter is written to; any other
# is treated as jetlink being absent, with the reason as the offroad alert
API = 4

# the gadget owner, as manager names the process and selfdrived lists it
OWNER = 'jetlinkd'

# the Jetlink setting (JetlinkLink), stored as an index: jetlink.openpilot.MODES,
# written out so this module reads the setting without a jetlink checkout
MODES = ('off', 'usb', 'ios', 'wifi')
# the modes that hold the comma's USB port, as jetlink.openpilot.interface.PORT_MODES.
# They are also the only modes this fork runs: wifi (3) is refused
PORT_MODES = ('usb', 'ios')
# the owner's choice when none is stored: params_keys.h's default for JetlinkLink
DEFAULT_MODE = 'ios'

# the params this fork declares for jetlink, all in params_keys.h. link is the
# owner's choice and effective what jetlink runs (hardwared's, see the module
# docstring): jetlink gets effective as its link setting (Adapter.KEYS), the
# rest by jetlink's Stock.KEYS names, without a model-manager slot (the host's
# pick drives) and without charge_phone (JetlinkChargePhone is not declared,
# so an iOS device is never asked to charge from the comma)
_Keys = namedtuple('_Keys', 'link effective offroad progress spec fetch')
KEYS = _Keys(link='JetlinkLink', effective='JetlinkLinkEffective', offroad='IsOffroad', progress='JetlinkProgress',
             spec='JetlinkSpec', fetch='JetlinkFetch')

# jetlink's offroad alerts (alerts_offroad.json). hardwared raises the first;
# the second (the old revert's) is no longer raised, only still declared
OFFROAD_ALERTS = ('Offroad_JetlinkUnavailable', 'Offroad_JetlinkIosReverted')

# what sunnylink must never write: both settings are read live (a write
# mid-drive would hand the big model back, or bring the iOS link's network up
# on any Wi-Fi; the effective one is hardwared's alone), and the rest is
# jetlink's own bookkeeping
REMOTE_BLOCKED = frozenset({KEYS.link, KEYS.effective, KEYS.progress, KEYS.spec, KEYS.fetch, *OFFROAD_ALERTS})

# the one device this fork runs jetlink on, by its devicetree model: the comma 4
SUPPORTED_MODEL = 'comma mici'
DEVICETREE_MODEL = Path('/sys/firmware/devicetree/base/model')

# the prefix jetlink's root script gives the comma's end of the iOS device link
# (jetlink-root.sh COMMA_PREFIX, which tests/test_ios_subnet.py pins)
IOS_PREFIX = 24

# the reasons this fork gives for a link it will not run, told only to someone who turned it on. DEVICE_REFUSED is no
# longer reason()'s (no other device is told anything: the default link is one it cannot run), only a panel's to show
WIFI_REFUSED = "Wi-Fi link mode is disabled on this build"
DEVICE_REFUSED = "Jetlink is supported on the comma 4 only in this fork"
CUSTOM_MODEL = "a custom (tinygrad) driving model is selected: jetlink needs the default model"

_AGNOS = os.path.isfile('/AGNOS')


def _params_dir() -> Path:
  """The params store's directory, by params.cc and hw.h's rule: PARAMS_ROOT,
  else /data/params on a device and $HOME/.comma<OPENPILOT_PREFIX>/params
  elsewhere, then /<OPENPILOT_PREFIX, or d>. Stock.params_dir() without
  jetlink. Per call, so it follows a prefix as Params does; the environment
  only, so it never raises."""
  prefix = os.environ.get('OPENPILOT_PREFIX', '')
  root = os.environ.get('PARAMS_ROOT')
  if root is None:
    root = '/data/params' if _AGNOS else os.environ.get('HOME', '') + '/.comma' + prefix + '/params'
  return Path(root) / os.environ.get('OPENPILOT_PREFIX', 'd')


def _link_mode() -> str:
  """The owner's choice (JetlinkLink) as stored, one of MODES, read as a file
  by params.cc's format, so it works with no jetlink at all. Unset is the
  default, DEFAULT_MODE, as manager writes it at start: the one rule for an
  unset choice on this side. Unreadable or out of range is 'off'. Not what
  this fork runs: link_on() says that, and _effective_mode() what jetlink
  runs."""
  try:
    index = int((_params_dir() / KEYS.link).read_bytes())
  except FileNotFoundError:
    return DEFAULT_MODE
  except (OSError, ValueError):
    return 'off'
  return MODES[index] if 0 <= index < len(MODES) else 'off'


def _effective_mode() -> str | None:
  """What jetlink runs (JetlinkLinkEffective), one of MODES, read as a file as
  jetlink reads it; None while hardwared has not decided it since manager
  started (unset), which jetlink reads as 'off'. Unreadable or out of range is
  None too, so hardwared decides it again."""
  try:
    index = int((_params_dir() / KEYS.effective).read_bytes())
  except (OSError, ValueError):
    return None
  return MODES[index] if 0 <= index < len(MODES) else None


def _read_device_model() -> str:
  """The devicetree model ('comma mici' on a comma 4), '' where there is none
  (a PC). The standard library only: manager and the owner ask."""
  try:
    return DEVICETREE_MODEL.read_bytes().decode('utf-8', 'replace').strip('\x00').strip()
  except OSError:
    return ''


# device_model()'s answer, kept for the process: the hardware does not change
# under it. A test sets it, or clears it and patches _read_device_model
_device_model: str | None = None


def device_model() -> str:
  global _device_model
  if _device_model is None:
    _device_model = _read_device_model()
  return _device_model


def supported_device() -> bool:
  """Is this a comma 4, the one device this fork runs jetlink on?"""
  return device_model() == SUPPORTED_MODEL


def link_on() -> bool:
  """Does this fork run the link: the USB or iOS device setting, on a comma 4?
  The hooks ask it, so a jetlink this build cannot use tells only someone who
  turned the link on, and every hook answers as the link off otherwise; the
  Wi-Fi setting (3) included, which would dial an unauthenticated host on
  whatever Wi-Fi the comma is on."""
  return _link_mode() in PORT_MODES and supported_device()


def link_holds_port() -> bool:
  """Does the link hold the comma's USB port? Every mode this fork runs does,
  by the owner's choice: held by hardwared included."""
  return link_on()


def held() -> str | None:
  """The iOS device link waiting on hardwared, for the panels: 'checking'
  until hardwared has decided what jetlink runs since manager started, 'held'
  while it holds the link off; None otherwise, a link not on iOS included.
  The keys alone, so it reads the same through a hold's release timers."""
  if _link_mode() != 'ios' or not link_on():
    return None
  effective = _effective_mode()
  if effective is None:
    return 'checking'
  return 'held' if effective == 'off' else None


def chestnut_cable(connected: bool | None = None) -> bool:
  """A cable on the port, for modeld's and the UI's chestnut guess: `connected`,
  or the port read now. A Mac or an iOS device on the port is a cable too, so it
  counts only while the link holds no port (jetlink docs/porting.md), and a USB
  host (a PC, the UP in CI) never is."""
  from openpilot.common.hardware.usb import cable_connected, usb_host_connected
  if connected is None:
    connected = cable_connected()
  return connected and not link_holds_port() and not usb_host_connected()


def ios_subnet() -> IPv4Network | IPv6Network | None:
  """The network the iOS device link puts on the comma's USB port: jetlink's
  cable address with IOS_PREFIX. A comma whose Wi-Fi is on this network cannot
  run the iOS device link. Worked out from jetlink at the call, so it follows
  the pinned jetlink; None without one."""
  try:
    from jetlink.transport.tcp import CABLE_ADDRESS
  except Exception:
    return None
  import ipaddress
  try:
    return ipaddress.ip_network(f'{CABLE_ADDRESS}/{IOS_PREFIX}', strict=False)
  except ValueError:
    return None


# an IPv4 address and any port. No boundaries: a version string taken for an address loses a little text, an address
# missed would be shown
_IPV4 = re.compile(r'\d{1,3}(?:\.\d{1,3}){3}(?::\d{1,5})?')
_PARENS = re.compile(r'\s*\([^()]*\)')


def no_address(text: str) -> str:
  """`text` without an IPv4 address, for what the UI and sunnylink show of the link: the iOS device link names its peer
  by IP. A parenthesized one goes with its parentheses ('iOS over USB (<peer>)' reads 'iOS over USB'), any other
  becomes 'the host'."""
  text = _PARENS.sub(lambda m: '' if _IPV4.search(m.group()) else m.group(), text)
  return _IPV4.sub('the host', text)


def _custom_model_selected() -> bool:
  """Is a model other than the default selected? Then modeld_v2 (modeld_tinygrad)
  drives instead of stock modeld, the one modeld with jetlink's seam. The model
  manager's own decision (process_config's is_stock_model), off its cached
  runner type: one param read. False on any failure."""
  try:
    # the package, not `from openpilot.cereal import custom`: cereal binds custom inside a `with`, which jetlink's
    # check_imports.py (run on this file in CI) cannot see, as it reads a module's top-level names by AST
    from openpilot import cereal
    from openpilot.sunnypilot.models.helpers import get_active_model_runner
    return bool(get_active_model_runner() != cereal.custom.ModelManagerSP.Runner.stock)
  except Exception:
    return False


@functools.cache
def _adapter_class():
  from jetlink.openpilot.interface import Keys
  from jetlink.openpilot.stock import Stock

  class Adapter(Stock):
    """jetlink.openpilot.interface.Openpilot over this fork: stock openpilot
    but for what follows."""
    # jetlink's link setting is what it runs (hardwared's), never the owner's
    # choice: jetlinkd, manager's should_run, modeld's prepare() and the
    # status follow a hold. By field: jetlink's Keys has no `effective`
    KEYS = Keys(link=KEYS.effective, offroad=KEYS.offroad, progress=KEYS.progress, spec=KEYS.spec, fetch=KEYS.fetch)
    # MADS's state rides on carControlSP
    IN_CONTROL_SERVICES = ('carState', 'carControl', 'carControlSP')

    def chestnut_present(self) -> bool:
      # modeld's own test, the one it runs the big model on: a chestnut whose
      # firmware names itself. The owner's port walk is wider (CHESTNUT_IDS,
      # running or in its ROM), so it never holds a chestnut as a host
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      return chestnut_present()

    def small_reset(self, small):
      # stock modeld swaps each recurrent state with its next_ output every frame (openpilot
      # #39534), so the state the next frame reads is either buffer of the pair: zero both.
      # Stock's reset holds only the input_queues entries it saw before the first frame
      names = ('input_queues', 'state_pairs', 'packed_input', 'outputs')
      if not all(hasattr(small, name) for name in names):
        return super().small_reset(small)
      from jetlink.openpilot.warp import reset_queues
      queues = [q for name, next_name in small.state_pairs.items()
                for q in (small.input_queues[name], small.outputs[next_name])]
      return reset_queues(queues, (small.packed_input,), getattr(small, 'prev_desire', None))

    def engaged(self, sm) -> bool:
      # selfdrived's enabled or mads.enabled, as controlsd republishes them.
      # MADS counts with its lateral paused (a stop, a blinker, the brake): it
      # steers again on its own
      return bool(sm['carControl'].enabled or sm['carControlSP'].mads.enabled)

    def camera_clients(self):
      # jetlink's own VisionIPC clients for the cameras the model reads, (main, extra)
      # as modeld pairs them: with them it warps a frame as soon as the rows its crop
      # reads are in the buffer, before camerad publishes it (jetlink.openpilot.ahead).
      # JETLINK_AHEAD=0 in modeld's environment turns it off: jetlink never asks
      import time
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      available = VisionIpcClient.available_streams('camerad', False)
      if not available:
        return None
      kinds = [VisionStreamType.VISION_STREAM_WIDE_ROAD]
      if VisionStreamType.VISION_STREAM_NARROW_ROAD in available:
        kinds.insert(0, VisionStreamType.VISION_STREAM_NARROW_ROAD)
      clients = [VisionIpcClient('camerad', kind, True) for kind in kinds]
      end = time.monotonic() + 5.0
      for client in clients:
        while not client.connect(False):
          if time.monotonic() > end:
            return None
          time.sleep(0.05)
      return clients[0], clients[-1]

  return Adapter


def adapter():
  """The adapter, for jetlink's entry points that run as their own process:
  the provisioning run."""
  return _adapter_class()()


def owner_config():
  """What jetlinkd needs: data only, so the owner imports nothing heavy."""
  return _adapter_class().owner_config()


def main() -> None:
  """jetlinkd: hold the USB gadget until manager stops this process."""
  _adapter_class().main()


# -- the hooks ----------------------------------------------------------------

# this process's hooks, made on first use and kept, the link off included:
# Python does not cache a failed import. One per process, so that prepare()
# and attach() reach the same jetlink
_hooks = None
_making = threading.Lock()


def hooks():
  """jetlink.openpilot.hooks.Hooks over this adapter, or the link off."""
  global _hooks
  with _making:
    if _hooks is None:
      _hooks = _guard()
    return _hooks


def _guard():
  # inside a function, so a jetlink that fails to import lands here too
  try:
    import jetlink
    if getattr(jetlink, '__file__', None) is None:
      return _Off()   # an empty jetlink_repo, which Python takes for a namespace package
    from jetlink.openpilot.hooks import Hooks
  except ModuleNotFoundError as e:
    if e.name == 'jetlink':
      return _Off()   # no checkout: the link does not exist on this device
    if (e.name or '').startswith('jetlink.'):
      return _unusable("jetlink package too old for this build", e)
    return _unusable(f"jetlink failed to load: {e}", e)
  except Exception as e:
    return _unusable(f"jetlink failed to load: {type(e).__name__}: {e}", e)
  try:
    return Hooks(API, adapter, link_on=link_on, log=_cloudlog)
  except Exception as e:
    return _unusable(str(e), e)   # another API, which it names


def _cloudlog():
  from openpilot.common.swaglog import cloudlog
  return cloudlog


def _unusable(why: str, error: Exception) -> _Off:
  try:
    _cloudlog().error("jetlink: %s", why, exc_info=error)
  except Exception:
    pass
  return _Off(why)


class _Off:
  """Every hook with the link off; reason() says why, to someone who turned
  the link on. The fork's own: jetlink's Off cannot answer for a jetlink that
  is missing or too old to have it, and one answer for every case keeps them
  alike."""
  # by hook; a callable is handed the hook's arguments, positional or by
  # jetlink's own names (Hooks.attach's model, shutdown_step's should_shutdown),
  # as a hook line may pass them. A wanted power-off goes ahead: no jetlink must
  # keep a comma on to drain the car's battery
  ANSWERS = {'should_run': False, 'status': None, 'prepare': False, 'attach': lambda model, *_, **__: model,
             'handed_over': False, 'shutdown_step': lambda should_shutdown, reason='', **__: should_shutdown,
             'swap_events': None}

  def __init__(self, why: str = ''):
    self.why = why

  def reason(self) -> str | None:
    return self.why if self.why and link_on() else None

  def __getattr__(self, name: str):
    if name not in self.ANSWERS:
      raise AttributeError(name)
    answer = self.ANSWERS[name]
    return answer if callable(answer) else lambda *args, **kwargs: answer


def _hook(name: str):
  def call(*args, **kwargs):
    return getattr(hooks(), name)(*args, **kwargs)
  call.__name__ = call.__qualname__ = name
  return call


# the hooks by the names the hook lines call, each this process's hooks() at
# the call: jetlink.openpilot.hooks says what each does and answers
should_run, prepare, attach, handed_over, shutdown_step, swap_events = (
  _hook(name) for name in ('should_run', 'prepare', 'attach', 'handed_over', 'shutdown_step', 'swap_events'))


def status():
  """jetlink's snapshot for the UI and the panels, or None (the link off's
  answer) while link_on() says off. jetlink answers status() with the link off
  too, for a big-model library this fork does not list, and it knows nothing
  of this fork's refusals: the Wi-Fi setting, or another device's USB or iOS
  setting, would show as a link that is on and holds the port."""
  return hooks().status() if link_on() else None


def reason() -> str | None:
  """Why the link cannot run, told to someone who turned it on; None for a
  link left off, or one that can run, and on any device but a comma 4: the
  default (the iOS device link) is no one's choice there, so no comma 3X
  shows an alert for it. This fork's refusals first (the Wi-Fi setting, a
  model stock modeld does not run), which jetlink never hears of since
  link_on() keeps them off, then jetlink's own, of what it runs: None while
  hardwared holds the link off."""
  if not supported_device():
    return None
  mode = _link_mode()
  if mode == 'wifi':
    return WIFI_REFUSED
  if mode not in PORT_MODES:
    return None
  if _custom_model_selected():
    return CUSTOM_MODEL
  return hooks().reason()


HOOK_NAMES = (*_Off.ANSWERS, 'reason')
