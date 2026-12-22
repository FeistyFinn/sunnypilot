"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink's part of hardwared's loop (jetlink_hw.JetlinkHardware): the offroad alert, the ADB interlock, and the effective
link (JetlinkLinkEffective): the owner's choice as it is, but the iOS device link held off while the comma's Wi-Fi is on
that link's network, and released once off it. Through the real adapter (the keys as stored, the device check,
reason(), held()), with only jetlink's own hooks replaced: a fake whose reason() a test sets. The Wi-Fi address, its
carrier and the clock are injected, and hardwared's params record every key the update writes: JetlinkLink, the owner's
choice, must never be one of them, which every test checks as it ends. Needs the build (Params).
jetlink_adapter/tests/test_seam.py holds the hardwared lines that call this.
"""
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest import mock

from openpilot.common.basedir import BASEDIR
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.system.hardware import jetlink_hw
from openpilot.sunnypilot.system.hardware.jetlink_hw import IOS, OFF, REVERTED_ALERT, UNAVAILABLE_ALERT, USB, JetlinkHardware

MICI = jetlink_adapter.SUPPORTED_MODEL
OTHER_DEVICE = 'comma tici'
WIFI = jetlink_adapter.MODES.index('wifi')
KEYS = jetlink_adapter.KEYS
# RFC 5737 documentation space: never the iOS device link's network
OUTSIDE = '192.0.2.10'
ROOT = Path(BASEDIR)
ALERTS_JSON = ROOT / 'openpilot' / 'selfdrive' / 'selfdrived' / 'alerts_offroad.json'
# what the effective link logs, by event: its fields (tools/sunnypilot/vtb reads these)
EVENTS = {'jetlink_link_held': {'why'}, 'jetlink_link_released': {'why'}, 'jetlink_link_clash_onroad': set(),
          'jetlink_link_state': {'choice', 'effective', 'held', 'wifi', 'uptime'}}
TICK = 0.5   # hardwared's loop


def inside() -> str:
  """An address on the iOS device link's network, worked out from the pinned jetlink."""
  subnet = jetlink_adapter.ios_subnet()
  assert subnet is not None, "no jetlink: these tests need the jetlink_repo checkout"
  return str(subnet.network_address + 50)


def label(address: str | None) -> str | None:
  """An address as a subtest names it: never the link's network, which a failing run would print."""
  return 'on the link\'s network' if address and jetlink_hw.wifi_on_ios_subnet(address) else address


class FakeHooks:
  """jetlink's hooks as an update reaches them: reason() alone, answering what a test set (an exception is raised)."""

  def __init__(self):
    self.why: str | Exception | None = None
    self.calls = 0

  def reason(self):
    self.calls += 1
    if isinstance(self.why, Exception):
      raise self.why
    return self.why


class Recorder:
  """An offroad alert setter: (alert, show, extra_text) per call."""

  def __init__(self):
    self.calls: list[tuple[str, bool, str | None]] = []

  def __call__(self, alert: str, show: bool, extra_text: str | None = None) -> None:
    self.calls.append((alert, show, extra_text))


class Reader:
  """An injected reader (the Wi-Fi address, its carrier): `value`, counting the reads."""

  def __init__(self, value):
    self.value = value
    self.calls = 0

  def __call__(self):
    self.calls += 1
    return self.value


class RecordingParams(Params):
  """hardwared's Params, recording every key an update writes."""

  def __init__(self):
    super().__init__()
    self.written: list[str] = []

  def put(self, key, dat, block=False):
    self.written.append(key)
    super().put(key, dat, block)

  def put_bool(self, key, val, block=False):
    self.written.append(key)
    super().put_bool(key, val, block)


class JetlinkHwTestCase(OpenpilotTestCase):
  """Each test under a params prefix of its own, on a comma 4 unless it says otherwise, offroad as manager has
  acknowledged it (IsOffroad), with fake jetlink hooks and cloudlog; all put back afterwards, as the runner reuses its
  workers. The choice is the default (unset: the iOS device link) unless a test sets it."""

  def setUp(self):
    super().setUp()
    self.hooks = FakeHooks()
    for patch in (mock.patch.object(jetlink_adapter, '_hooks', self.hooks), mock.patch.object(jetlink_adapter, '_device_model', MICI)):
      patch.start()
      self.addCleanup(patch.stop)
    patch = mock.patch.object(jetlink_hw, 'cloudlog')
    self.cloudlog = patch.start()
    self.addCleanup(patch.stop)
    self.params = Params()
    self.params.put_bool(KEYS.offroad, True, block=True)
    self.now = 100.0
    self.wlan = Reader(None)
    self.carrier = Reader(False)
    self.alerts = Recorder()   # hardwared's set_offroad_alert_if_changed
    self.direct = Recorder()   # alertmanager's set_offroad_alert
    self.hw_params = RecordingParams()
    self.hw = JetlinkHardware(self.hw_params, now=lambda: self.now, wlan_addr=self.wlan, wlan_carrier=self.carrier)
    self.addCleanup(self.assert_choice_never_written)

  def assert_choice_never_written(self) -> None:
    self.assertNotIn(KEYS.link, self.hw_params.written, "hardwared wrote the owner's choice")
    self.assertEqual(set(self.hw_params.written) - {KEYS.effective, 'AdbEnabled'}, set())
    self.assertEqual(self.direct.calls, [], "the old revert's alert, or another, went through the direct setter")
    self.assertIsNone(self.params.get(REVERTED_ALERT))

  def set_link(self, mode: int) -> None:
    self.params.put(KEYS.link, mode, block=True)

  def set_effective(self, mode: int | None) -> None:
    if mode is None:
      self.params.remove(KEYS.effective)
    else:
      self.params.put(KEYS.effective, mode, block=True)

  def effective(self) -> int | None:
    return self.params.get(KEYS.effective)

  def acknowledge(self, offroad: bool) -> None:
    """manager's IsOffroad, as it writes it once it has seen hardwared's onroad state."""
    self.params.put_bool(KEYS.offroad, offroad, block=True)

  def update(self, started: bool = False) -> None:
    self.hw.update(started, self.alerts, self.direct)

  def tick(self, started: bool = False, dt: float = TICK) -> None:
    self.now += dt
    self.update(started)

  def run_until(self, until: float, started: bool = False) -> None:
    """hardwared's loop until self.now reaches `until`."""
    while self.now + TICK <= until + 1e-9:
      self.tick(started)

  def events(self) -> list[str]:
    return [c.args[0] for c in self.cloudlog.event.call_args_list]

  def logged(self, name: str) -> list[dict]:
    return [c.kwargs for c in self.cloudlog.event.call_args_list if c.args[0] == name]

  def hold_at_home(self) -> None:
    """The iOS device link running, then held at home offroad: one hold."""
    self.set_effective(IOS)
    self.wlan.value = inside()
    self.update()
    self.assertEqual(self.effective(), OFF)


class TestTheAlert(JetlinkHwTestCase):
  def test_a_link_left_off_raises_none_and_never_asks_jetlink(self):
    self.set_link(OFF)
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, False, None)])
    self.assertEqual(self.hooks.calls, 0)

  def test_an_unset_choice_is_the_ios_device_link(self):
    self.hooks.why = "no host on the link"
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, "no host on the link")])
    self.assertEqual(self.hooks.calls, 1)

  def test_a_link_left_off_imports_no_jetlink(self):
    # in a fresh interpreter under this test's params prefix, on a comma 4: hardwared runs an update twice a second
    probe = '\n'.join(['import sys', 'from openpilot.common.params import Params',
                       'from openpilot.sunnypilot import jetlink_adapter',
                       f'jetlink_adapter._device_model = {MICI!r}',
                       'from openpilot.sunnypilot.system.hardware.jetlink_hw import JetlinkHardware',
                       'calls = []', 'record = lambda *args, **kwargs: calls.append(args)',
                       'hw = JetlinkHardware(Params(), wlan_addr=lambda: calls.append("wlan"), wlan_carrier=lambda: calls.append("carrier"))',
                       'hw.update(False, record, record)', 'hw.update(True, record, record)',
                       'print(calls)', 'print(Params().get("JetlinkLinkEffective"))',
                       'print(sorted(m for m in sys.modules if m == "jetlink" or m.startswith("jetlink.")))'])
    self.set_link(OFF)
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
    run = subprocess.run([sys.executable, '-c', probe], capture_output=True, text=True, env=env, cwd=ROOT, timeout=120, check=False)
    self.assertEqual(run.returncode, 0, run.stderr[-2000:])
    self.assertEqual(run.stdout.strip().splitlines()[-3:], [repr([(UNAVAILABLE_ALERT, False)] * 2), str(OFF), '[]'])

  def test_the_wifi_link_is_refused_with_its_reason(self):
    self.set_link(WIFI)
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, jetlink_adapter.WIFI_REFUSED)])
    self.assertEqual(self.hooks.calls, 0)

  def test_another_device_raises_none_whatever_the_choice(self):
    # the default is the iOS device link: no comma 3X may show an alert for a link nobody chose
    with mock.patch.object(jetlink_adapter, '_device_model', OTHER_DEVICE):
      for mode in (None, OFF, USB, IOS, WIFI):
        with self.subTest(mode=mode):
          if mode is not None:
            self.set_link(mode)
          self.alerts.calls.clear()
          self.update()
          self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, False, None)])
    self.assertEqual(self.hooks.calls, 0)

  def test_jetlinks_reason_is_raised_then_cleared(self):
    self.set_link(IOS)
    self.hooks.why = "no host on the link"
    self.update()
    self.hooks.why = None
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, "no host on the link"), (UNAVAILABLE_ALERT, False, None)])
    self.assertEqual(self.hooks.calls, 2)

  def test_both_alerts_are_declared(self):
    # the old revert's alert is still declared, never raised (every test's cleanup checks that)
    alerts = json.loads(ALERTS_JSON.read_text())
    for alert in (UNAVAILABLE_ALERT, REVERTED_ALERT):
      with self.subTest(alert=alert):
        self.assertTrue(alert in jetlink_adapter.OFFROAD_ALERTS)
        self.assertTrue(alert in alerts)
        self.assertEqual(self.params.get_type(alert), ParamKeyType.JSON)
    self.assertTrue('%1' in alerts[UNAVAILABLE_ALERT]['text'], "the reason has nowhere to go")


class TestTheAdbInterlock(JetlinkHwTestCase):
  @parameterized.expand([
    (USB, MICI, False, False),
    (IOS, MICI, False, False),
    (USB, MICI, True, False),         # onroad too: the link holds the port for the whole drive
    (OFF, MICI, False, True),
    (WIFI, MICI, False, True),        # refused: no link, no port held
    (USB, OTHER_DEVICE, False, True),
    (IOS, OTHER_DEVICE, False, True),
  ], names=['mode', 'device', 'started', 'adb_after'])
  def test_adb_is_turned_off_only_while_the_link_holds_the_port(self, mode, device, started, adb_after):
    with mock.patch.object(jetlink_adapter, '_device_model', device):
      self.set_link(mode)
      self.params.put_bool("AdbEnabled", True, block=True)
      self.update(started)
      self.assertEqual(jetlink_adapter.link_holds_port(), not adb_after)
    self.assertEqual(self.params.get_bool("AdbEnabled"), adb_after)
    self.assertEqual(self.cloudlog.warning.call_count, 0 if adb_after else 1)

  def test_a_held_link_keeps_adb_off(self):
    # by the owner's choice: the hold gives the port back to nothing
    self.hold_at_home()
    self.params.put_bool("AdbEnabled", True, block=True)
    self.tick()
    self.assertEqual(jetlink_adapter.held(), 'held')
    self.assertFalse(self.params.get_bool("AdbEnabled"))

  def test_adb_put_back_by_a_restore_is_turned_off_again(self):
    self.set_link(USB)
    for _ in range(2):
      self.params.put_bool("AdbEnabled", True, block=True)   # a sunnylink restore: AdbEnabled is a BACKUP key
      self.update()
      self.assertFalse(self.params.get_bool("AdbEnabled"))
    self.assertEqual(self.cloudlog.warning.call_count, 2)

  def test_adb_already_off_is_not_written(self):
    self.set_link(USB)
    self.params.put_bool("AdbEnabled", False, block=True)
    self.update()
    self.assertFalse(self.params.get_bool("AdbEnabled"))
    self.cloudlog.warning.assert_not_called()


class TestDecidingAnUnsetKey(JetlinkHwTestCase):
  """After a manager start the effective key is unset (jetlink reads off) until hardwared decides it: at once, the only
  write made while manager has not acknowledged offroad."""

  def test_the_ios_device_link_is_decided_at_once(self):
    for address, carrier, want, held in ((inside(), True, OFF, ['wifi']), (OUTSIDE, True, IOS, []), (None, False, IOS, []),
                                         ('', False, IOS, [])):
      for acknowledged in (True, False):
        with self.subTest(address=label(address), acknowledged=acknowledged):
          self.cloudlog.reset_mock()
          self.set_effective(None)
          self.acknowledge(acknowledged)
          self.hw = JetlinkHardware(self.hw_params, now=lambda: self.now, wlan_addr=self.wlan, wlan_carrier=self.carrier)
          self.wlan.value, self.carrier.value = address, carrier
          self.update()
          self.assertEqual(self.effective(), want)
          self.assertEqual([e['why'] for e in self.logged('jetlink_link_held')], held)

  def test_other_choices_are_taken_as_they_are_the_wifi_link_as_off(self):
    for mode, want in ((OFF, OFF), (USB, USB), (WIFI, OFF)):
      for started in (False, True):
        with self.subTest(mode=mode, started=started):
          self.set_link(mode)
          self.set_effective(None)
          self.acknowledge(not started)
          self.update(started)
          self.assertEqual(self.effective(), want)
    self.assertEqual((self.wlan.calls, self.carrier.calls), (0, 0), "the Wi-Fi was read for a link not on iOS")

  def test_a_wifi_associated_with_no_address_waits_for_one_up_to_5_s(self):
    self.carrier.value = True
    self.update()
    self.run_until(104.5)
    self.assertIsNone(self.effective())
    self.assertEqual(jetlink_adapter.held(), 'checking')
    self.tick()   # 5 s
    self.assertEqual(self.effective(), IOS)
    self.assertIsNone(jetlink_adapter.held())

  def test_an_address_in_the_wait_decides(self):
    for address, want in ((inside(), OFF), (OUTSIDE, IOS)):
      with self.subTest(address=label(address)):
        self.set_effective(None)
        self.hw = JetlinkHardware(self.hw_params, now=lambda: self.now, wlan_addr=self.wlan, wlan_carrier=self.carrier)
        self.wlan.value, self.carrier.value = None, True
        self.update()
        self.tick(dt=jetlink_hw.CLASH_CHECK_PERIOD)
        self.tick(dt=jetlink_hw.CLASH_CHECK_PERIOD)
        self.assertIsNone(self.effective())
        self.wlan.value = address
        self.tick(dt=jetlink_hw.CLASH_CHECK_PERIOD)   # 3 s into the wait
        self.assertEqual(self.effective(), want)

  def test_where_onroad_starts_it_is_decided_at_once(self):
    # a drive that starts under 5 s into the wait, or on hardwared's first update (a manager restart mid-drive)
    for address, want in ((None, IOS), (inside(), OFF)):
      with self.subTest(address=label(address)):
        self.set_effective(None)
        self.hw = JetlinkHardware(self.hw_params, now=lambda: self.now, wlan_addr=self.wlan, wlan_carrier=self.carrier)
        self.wlan.value, self.carrier.value = None, True
        self.update()
        self.tick()
        self.assertIsNone(self.effective())
        self.wlan.value = address
        self.now += jetlink_hw.CLASH_CHECK_PERIOD
        self.update(started=True)
        self.assertEqual(self.effective(), want)
    self.set_effective(None)
    self.hw = JetlinkHardware(self.hw_params, now=lambda: self.now, wlan_addr=self.wlan, wlan_carrier=self.carrier)
    self.wlan.value = None
    self.acknowledge(False)
    self.update(started=True)
    self.assertEqual(self.effective(), IOS)


class TestHolding(JetlinkHwTestCase):
  def test_on_the_links_network_acknowledged_offroad_it_holds_at_once(self):
    self.hold_at_home()
    self.assertEqual(self.logged('jetlink_link_held'), [{'why': 'wifi'}])
    self.assertEqual(jetlink_adapter.held(), 'held')
    self.assertEqual(self.params.get(KEYS.link), None, "the choice is left as it was: unset, the iOS device link")
    # and stays held while there
    self.run_until(1000.0)
    self.assertEqual(self.effective(), OFF)
    self.assertEqual(self.events(), ['jetlink_link_held'])

  def test_onroad_it_never_holds_and_logs_the_clash_once_a_drive(self):
    self.wlan.value = inside()
    for drive in range(2):
      with self.subTest(drive=drive):
        self.set_effective(IOS)   # running, as a release leaves it
        self.acknowledge(False)
        self.update(started=True)
        self.run_until(self.now + 20.0, started=True)
        self.assertEqual(self.effective(), IOS)
        self.assertEqual(self.events().count('jetlink_link_clash_onroad'), drive + 1)
        # the first update after hardwared goes offroad, before manager has seen it, writes nothing either
        self.tick()
        self.assertEqual(self.effective(), IOS)
        self.acknowledge(True)
        self.tick()
        self.assertEqual(self.effective(), OFF)
        self.assertEqual(len(self.logged('jetlink_link_held')), drive + 1)

  def test_a_hold_waits_for_manager_to_acknowledge_offroad(self):
    self.set_effective(IOS)
    self.wlan.value = inside()
    self.acknowledge(False)
    for _ in range(6):
      self.tick()
      self.assertEqual(self.effective(), IOS)
    self.acknowledge(True)
    self.tick()
    self.assertEqual(self.effective(), OFF)

  def test_off_the_links_network_it_keeps_running(self):
    self.set_effective(IOS)
    for address, carrier in ((OUTSIDE, True), (None, False), (None, True), ('', False), ('not an address', True)):
      with self.subTest(address=label(address), carrier=carrier):
        self.wlan.value, self.carrier.value = address, carrier
        self.tick(dt=jetlink_hw.CLASH_CHECK_PERIOD)
        self.assertEqual(self.effective(), IOS)
    self.assertEqual(self.events(), [])


class TestReleasing(JetlinkHwTestCase):
  """A hold goes once off the link's network: another network's address for 3 s, or none for 10 s (but not while the
  Wi-Fi is associated and awaiting one, for up to 30 s); once that network was seen this run, also not before 90 s
  since the last hold, doubling with each hold after the first, up to 600 s. Held at hardwared's start (no network seen
  yet) the timers alone count."""

  def test_the_timers(self):
    # the tests below time against these names; the values themselves are pinned here
    self.assertEqual((jetlink_hw.CLASH_CHECK_PERIOD, jetlink_hw.UNSET_ADDRESS_WAIT, jetlink_hw.RELEASE_OTHER, jetlink_hw.RELEASE_NONE,
                      jetlink_hw.DHCP_WAIT_CAP, jetlink_hw.REHOLD_BACKOFF, jetlink_hw.REHOLD_BACKOFF_CAP, jetlink_hw.STATE_LOG_DELAY),
                     (1.0, 5.0, 3.0, 10.0, 30.0, 90.0, 600.0, 5.0))

  def held_from_the_start(self, address, carrier=False) -> float:
    """Held as hardwared starts (a hardwared restart), with this Wi-Fi: the time of that first read."""
    self.set_effective(OFF)
    self.wlan.value, self.carrier.value = address, carrier
    self.update()
    self.assertEqual(self.effective(), OFF)
    return self.now

  def released_at(self, within: float = 100.0, started: bool = False) -> float | None:
    """hardwared's loop until the hold is released, at most `within` seconds: when it was, or None."""
    limit = self.now + within
    while self.now < limit:
      self.tick(started)
      if self.effective() == IOS:
        return self.now
    return None

  def test_another_network_for_3_s(self):
    start = self.held_from_the_start(OUTSIDE)
    self.assertEqual(self.released_at(), start + jetlink_hw.RELEASE_OTHER)
    self.assertEqual(self.logged('jetlink_link_released'), [{'why': 'wifi_other'}])

  def test_no_address_for_10_s(self):
    start = self.held_from_the_start(None)
    self.assertEqual(self.released_at(), start + jetlink_hw.RELEASE_NONE)
    self.assertEqual(self.logged('jetlink_link_released'), [{'why': 'wifi_none'}])

  def test_associated_awaiting_an_address_waits_up_to_30_s(self):
    start = self.held_from_the_start(None, carrier=True)
    self.assertEqual(self.released_at(), start + jetlink_hw.DHCP_WAIT_CAP)
    self.assertEqual(self.logged('jetlink_link_released'), [{'why': 'wifi_none'}])

  def test_an_address_in_that_wait_counts_from_its_arrival(self):
    start = self.held_from_the_start(None, carrier=True)
    self.run_until(start + 11.5)
    self.wlan.value = OUTSIDE   # read on the next update, at start + 12
    self.assertEqual(self.released_at(), start + 12.0 + jetlink_hw.RELEASE_OTHER)

  def test_the_links_network_again_starts_over(self):
    start = self.held_from_the_start(OUTSIDE)
    self.run_until(start + 1.5)
    self.wlan.value = inside()   # read at start + 2
    self.run_until(start + 2.5)
    self.wlan.value = OUTSIDE    # read at start + 3, and timed from there
    self.assertEqual(self.released_at(), start + 3.0 + jetlink_hw.RELEASE_OTHER)

  def test_the_backoff_doubles_with_each_hold_up_to_600_s(self):
    self.set_effective(IOS)
    for hold, backoff in enumerate((90.0, 180.0, 360.0, 600.0, 600.0)):
      with self.subTest(hold=hold):
        self.wlan.value = inside()
        self.tick(dt=jetlink_hw.CLASH_CHECK_PERIOD)
        self.assertEqual(self.effective(), OFF)
        held_at = self.now
        self.assertEqual(self.hw.backoff(), backoff)
        self.wlan.value = None   # off: no Wi-Fi, which alone would release 10 s later
        self.assertEqual(self.released_at(backoff + 30.0), held_at + backoff)
    self.assertEqual(len(self.logged('jetlink_link_held')), 5)
    self.assertEqual([e['why'] for e in self.logged('jetlink_link_released')], ['wifi_none'] * 5)

  def test_onroad_it_is_armed_then_written_at_the_first_acknowledged_offroad_update(self):
    self.held_from_the_start(None)
    self.acknowledge(False)
    self.assertIsNone(self.released_at(60.0, started=True))
    self.assertEqual(self.effective(), OFF)
    self.tick()   # hardwared offroad, manager not yet
    self.assertEqual(self.effective(), OFF)
    self.acknowledge(True)
    self.tick()
    self.assertEqual(self.effective(), IOS)
    self.assertEqual(self.logged('jetlink_link_released'), [{'why': 'wifi_none'}])

  def test_an_armed_release_is_dropped_on_the_links_network(self):
    # arriving home with the release armed: it stays held
    start = self.held_from_the_start(None)
    self.acknowledge(False)
    self.run_until(start + 30.0, started=True)
    self.wlan.value = inside()
    self.run_until(start + 32.0, started=True)
    self.acknowledge(True)
    self.run_until(start + 40.0)
    self.assertEqual(self.effective(), OFF)
    self.assertEqual(self.logged('jetlink_link_released'), [])

  def test_without_a_subnet_it_fails_closed(self):
    # jetlink usable but its cable address not found: an address may be the link's network, so it holds and never
    # releases on one; no address still releases
    with mock.patch.dict(sys.modules, {'jetlink.transport.tcp': None}):
      self.assertIsNone(jetlink_adapter.ios_subnet())
      self.wlan.value = OUTSIDE
      self.update()
      self.assertEqual(self.effective(), OFF)
      self.assertEqual(self.logged('jetlink_link_held'), [{'why': 'no_subnet'}])
      self.run_until(self.now + 700.0)
      self.assertEqual(self.effective(), OFF)
      self.assertEqual(self.logged('jetlink_link_held'), [{'why': 'no_subnet'}])
      self.wlan.value = None
      self.assertIsNotNone(self.released_at())
    self.assertEqual(self.logged('jetlink_link_released'), [{'why': 'wifi_none'}])

  def test_without_a_usable_jetlink_there_is_no_link_to_clash_with(self):
    with mock.patch.dict(sys.modules, {'jetlink.transport.tcp': None}), mock.patch.object(jetlink_adapter, '_hooks', jetlink_adapter._Off()):
      self.wlan.value = OUTSIDE
      self.update()
    self.assertEqual(self.effective(), IOS)


class TestTheOtherChoices(JetlinkHwTestCase):
  def test_off_and_usb_are_mirrored_on_every_acknowledged_offroad_update(self):
    for mode, want in ((OFF, OFF), (USB, USB), (WIFI, OFF)):
      with self.subTest(mode=mode):
        self.set_link(mode)
        for stale in (IOS, OFF if want != OFF else USB):
          self.set_effective(stale)
          self.tick(dt=0.1)   # not once a period: the next update
          self.assertEqual(self.effective(), want)
    self.assertEqual((self.wlan.calls, self.carrier.calls), (0, 0))
    self.assertEqual(self.events(), [])

  def test_a_change_onroad_waits_for_an_acknowledged_offroad(self):
    self.set_effective(IOS)
    self.wlan.value = OUTSIDE
    self.acknowledge(False)
    self.update(started=True)
    self.set_link(OFF)   # over ssh: the panel is locked onroad
    self.run_until(self.now + 10.0, started=True)
    self.assertEqual(self.effective(), IOS)
    self.tick()
    self.assertEqual(self.effective(), IOS)
    self.acknowledge(True)
    self.tick()
    self.assertEqual(self.effective(), OFF)

  def test_a_change_to_the_ios_device_link_is_decided_at_once(self):
    # offroad, from USB or Off: no release timers, the Wi-Fi now decides
    for before in (USB, OFF):
      for address, want in ((OUTSIDE, IOS), (None, IOS), (inside(), OFF)):
        with self.subTest(before=before, address=label(address)):
          self.set_link(before)
          self.wlan.value = address
          self.tick()
          self.assertEqual(self.effective(), before)
          self.set_link(IOS)
          self.tick()
          self.assertEqual(self.effective(), want)

  def test_onroad_that_change_waits_too(self):
    self.set_link(OFF)
    self.update()
    self.acknowledge(False)
    self.update(started=True)
    self.set_link(IOS)
    self.wlan.value = OUTSIDE
    self.run_until(self.now + 10.0, started=True)
    self.assertEqual(self.effective(), OFF)
    self.assertEqual(jetlink_adapter.held(), 'held')
    self.acknowledge(True)
    self.tick()
    self.assertEqual(self.effective(), IOS)


class TestOtherDevices(JetlinkHwTestCase):
  def test_nothing_is_written_or_read(self):
    with mock.patch.object(jetlink_adapter, '_device_model', OTHER_DEVICE):
      for mode in (None, OFF, USB, IOS, WIFI):
        with self.subTest(mode=mode):
          if mode is not None:
            self.set_link(mode)
          self.wlan.value = inside()
          self.update()
          self.tick(started=True, dt=10.0)
          self.tick()
    self.assertIsNone(self.effective())
    self.assertEqual(self.hw_params.written, [])
    self.assertEqual((self.wlan.calls, self.carrier.calls), (0, 0))
    self.assertEqual(self.events(), [])


class TestTheLog(JetlinkHwTestCase):
  def test_the_events_and_their_fields(self):
    source = Path(jetlink_hw.__file__).read_text()
    self.assertEqual(set(re.findall(r"cloudlog\.event\('(\w+)'", source)), set(EVENTS))
    # one scenario that logs each: held at home, a drive that releases it (armed), back home onroad, held again
    self.hold_at_home()
    self.wlan.value = None
    self.acknowledge(False)
    self.update(started=True)
    self.run_until(self.now + 100.0, started=True)
    self.acknowledge(True)
    self.tick()
    self.assertEqual(self.effective(), IOS)
    self.acknowledge(False)
    self.update(started=True)
    self.wlan.value = inside()
    self.run_until(self.now + 10.0, started=True)
    self.acknowledge(True)
    self.tick()
    for call in self.cloudlog.event.call_args_list:
      self.assertEqual(set(call.kwargs), EVENTS[call.args[0]], call)
    self.assertEqual(set(self.events()), set(EVENTS))
    self.assertEqual(self.logged('jetlink_link_held'), [{'why': 'wifi'}] * 2)

  def test_the_state_about_5_s_after_each_onroad_start(self):
    self.set_effective(IOS)
    self.wlan.value = OUTSIDE
    self.update()
    self.acknowledge(False)
    for drive in range(2):
      with self.subTest(drive=drive):
        start = self.now
        self.update(started=True)
        self.run_until(start + jetlink_hw.STATE_LOG_DELAY - TICK, started=True)
        self.assertEqual(len(self.logged('jetlink_link_state')), drive)
        self.run_until(start + 30.0, started=True)
        (state,) = self.logged('jetlink_link_state')[drive:]
        self.assertIsInstance(state.pop('uptime'), float)
        self.assertEqual(state, {'choice': 'ios', 'effective': 'ios', 'held': None, 'wifi': 'other'})
        self.tick()   # offroad
    # a drive shorter than that logs none
    self.update(started=True)
    self.run_until(self.now + 3.0, started=True)
    self.tick()
    self.run_until(self.now + 10.0)
    self.assertEqual(len(self.logged('jetlink_link_state')), 2)

  def test_the_state_of_a_held_drive_and_of_another_choice(self):
    self.hold_at_home()
    self.acknowledge(False)
    self.update(started=True)
    self.run_until(self.now + 10.0, started=True)
    state = self.logged('jetlink_link_state')[-1]
    self.assertEqual({k: state[k] for k in ('choice', 'effective', 'held', 'wifi')},
                     {'choice': 'ios', 'effective': 'off', 'held': 'held', 'wifi': 'link_subnet'})
    self.tick()
    self.set_link(USB)
    self.acknowledge(True)
    self.tick()
    self.acknowledge(False)
    self.update(started=True)
    self.run_until(self.now + 10.0, started=True)
    state = self.logged('jetlink_link_state')[-1]
    self.assertEqual({k: state[k] for k in ('choice', 'effective', 'held', 'wifi')},
                     {'choice': 'usb', 'effective': 'usb', 'held': None, 'wifi': None})


class TestTheWifiReads(JetlinkHwTestCase):
  def test_at_most_once_a_period(self):
    self.set_effective(IOS)
    self.wlan.value = OUTSIDE
    for dt, reads in ((0.0, 1), (0.5, 1), (0.99, 1), (1.0, 2), (1.5, 2), (2.0, 3)):
      with self.subTest(dt=dt):
        self.now = 100.0 + dt
        self.update()
        self.assertEqual(self.wlan.calls, reads)
    # the carrier only with no address
    self.assertEqual(self.carrier.calls, 0)
    self.wlan.value = None
    self.now += jetlink_hw.CLASH_CHECK_PERIOD
    self.update()
    self.assertEqual(self.carrier.calls, 1)

  def test_onroad_too(self):
    self.set_effective(IOS)
    self.wlan.value = OUTSIDE
    self.acknowledge(False)
    for _ in range(4):
      self.update(started=True)
      self.now += jetlink_hw.CLASH_CHECK_PERIOD
    self.assertEqual(self.wlan.calls, 4)


class TestAFault(JetlinkHwTestCase):
  def test_it_never_reaches_hardwared_nor_the_other_jobs(self):
    self.set_link(IOS)
    self.set_effective(IOS)
    self.hooks.why = RuntimeError("jetlink broke")
    self.params.put_bool("AdbEnabled", True, block=True)
    self.wlan.value = inside()
    self.update()
    self.assertFalse(self.params.get_bool("AdbEnabled"))
    self.assertEqual(self.effective(), OFF)
    self.assertEqual(self.alerts.calls, [])
    # logged once, not twice a second
    self.update()
    self.update()
    self.assertEqual(self.cloudlog.exception.call_count, 1)
    self.assertEqual(self.hooks.calls, 3)
    # and logged again if it comes back after it cleared
    self.hooks.why = None
    self.update()
    self.hooks.why = RuntimeError("jetlink broke again")
    self.update()
    self.assertEqual(self.cloudlog.exception.call_count, 2)

  def test_the_effective_job_failing_leaves_the_others(self):
    self.set_link(USB)
    self.params.put_bool("AdbEnabled", True, block=True)
    with mock.patch.object(jetlink_adapter, '_effective_mode', side_effect=RuntimeError("broke")):
      self.update()
      self.update()
    self.assertFalse(self.params.get_bool("AdbEnabled"))
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, False, None)] * 2)
    self.assertEqual(self.cloudlog.exception.call_count, 1)


class TestTheWifiAddress(JetlinkHwTestCase):
  def test_the_predicate(self):
    self.assertTrue(jetlink_hw.wifi_on_ios_subnet(inside()))
    for address in (OUTSIDE, None, '', 'not an address'):
      with self.subTest(address=label(address)):
        self.assertFalse(jetlink_hw.wifi_on_ios_subnet(address))
    self.assertTrue(jetlink_hw.ios_link_clashes(lambda: inside()))
    self.assertFalse(jetlink_hw.ios_link_clashes(lambda: OUTSIDE))

  def test_the_reader(self):
    self.assertIsNone(jetlink_hw.wlan0_address('nosuchif0'))
    if sys.platform.startswith('linux'):
      self.assertEqual(jetlink_hw.wlan0_address('lo'), '127.0.0.1')
    else:
      self.assertIsNone(jetlink_hw.wlan0_address('lo'), "the ioctl is Linux's")

  def test_the_carrier_reader(self):
    with tempfile.TemporaryDirectory() as tmp:
      carrier = Path(tmp) / 'carrier'
      self.assertFalse(jetlink_hw.wlan0_associated(carrier))   # no interface
      for text, up in ((b'1\n', True), (b'0\n', False), (b'', False)):
        with self.subTest(text=text):
          carrier.write_bytes(text)
          self.assertIs(jetlink_hw.wlan0_associated(carrier), up)

  def test_the_default_readers_are_the_wifi_interfaces(self):
    hw = JetlinkHardware(self.params)
    self.assertIs(hw.wlan_addr, jetlink_hw.wlan0_address)
    self.assertIs(hw.wlan_carrier, jetlink_hw.wlan0_associated)
    self.assertEqual(jetlink_hw.WLAN, 'wlan0')
    self.assertEqual(jetlink_hw.WLAN_CARRIER, Path('/sys/class/net/wlan0/carrier'))
