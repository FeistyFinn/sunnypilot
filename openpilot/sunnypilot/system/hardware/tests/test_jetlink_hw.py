"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink's part of hardwared's loop (jetlink_hw.JetlinkHardware): the offroad alert, the ADB interlock, and the offroad
revert of the iOS device link while the comma's Wi-Fi is on that link's network. Through the real adapter (the setting
as stored, the device check, reason()), with only jetlink's own hooks replaced: a fake whose reason() a test sets. The
Wi-Fi address and the clock are injected. Needs the build (Params). jetlink_adapter/tests/test_seam.py holds the
hardwared lines that call this.
"""
import json
import os
import subprocess
import sys
from pathlib import Path
from unittest import mock

from openpilot.common.basedir import BASEDIR
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.system.hardware import jetlink_hw
from openpilot.sunnypilot.system.hardware.jetlink_hw import IOS, REVERTED_ALERT, UNAVAILABLE_ALERT, USB, JetlinkHardware

MICI = jetlink_adapter.SUPPORTED_MODEL
OTHER_DEVICE = 'comma tici'
OFF, WIFI = jetlink_adapter.MODES.index('off'), jetlink_adapter.MODES.index('wifi')
# RFC 5737 documentation space: never the iOS device link's network
OUTSIDE = '192.0.2.10'
ROOT = Path(BASEDIR)
ALERTS_JSON = ROOT / 'openpilot' / 'selfdrive' / 'selfdrived' / 'alerts_offroad.json'


def inside() -> str:
  """An address on the iOS device link's network, worked out from the pinned jetlink."""
  subnet = jetlink_adapter.ios_subnet()
  assert subnet is not None, "no jetlink: these tests need the jetlink_repo checkout"
  return str(subnet.network_address + 50)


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


class Wlan:
  """The Wi-Fi address reader: `address`, counting the reads."""

  def __init__(self, address: str | None):
    self.address = address
    self.calls = 0

  def __call__(self) -> str | None:
    self.calls += 1
    return self.address


class JetlinkHwTestCase(OpenpilotTestCase):
  """Each test under a params prefix of its own, on a comma 4 unless it says otherwise, with fake jetlink hooks and
  cloudlog; all put back afterwards, as the runner reuses its workers."""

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
    self.now = 100.0
    self.wlan = Wlan(None)
    self.alerts = Recorder()   # hardwared's set_offroad_alert_if_changed
    self.direct = Recorder()   # alertmanager's set_offroad_alert
    self.hw = JetlinkHardware(self.params, now=lambda: self.now, wlan_addr=self.wlan)

  def set_link(self, mode: int) -> None:
    self.params.put(jetlink_adapter.KEYS.link, mode, block=True)

  def link(self) -> int | None:
    return self.params.get(jetlink_adapter.KEYS.link)

  def update(self, started: bool = False) -> None:
    self.hw.update(started, self.alerts, self.direct)

  def events(self) -> list[str]:
    return [c.args[0] for c in self.cloudlog.event.call_args_list]


class TestTheAlert(JetlinkHwTestCase):
  def test_a_link_left_off_raises_none_and_never_asks_jetlink(self):
    for mode in (None, OFF):
      with self.subTest(mode=mode):
        if mode is not None:
          self.set_link(mode)
        self.alerts.calls.clear()
        self.update()
        self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, False, None)])
    self.assertEqual(self.hooks.calls, 0)

  def test_a_link_left_off_imports_no_jetlink(self):
    # in a fresh interpreter under this test's params prefix: hardwared runs an update twice a second on every device
    probe = '\n'.join(['import sys', 'from openpilot.common.params import Params',
                       'from openpilot.sunnypilot.system.hardware.jetlink_hw import JetlinkHardware',
                       'calls = []', 'record = lambda *args, **kwargs: calls.append(args)',
                       'JetlinkHardware(Params(), wlan_addr=lambda: calls.append("wlan")).update(False, record, record)',
                       'print(calls)', 'print(sorted(m for m in sys.modules if m == "jetlink" or m.startswith("jetlink.")))'])
    self.set_link(OFF)
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
    run = subprocess.run([sys.executable, '-c', probe], capture_output=True, text=True, env=env, cwd=ROOT, timeout=120, check=False)
    self.assertEqual(run.returncode, 0, run.stderr[-2000:])
    self.assertEqual(run.stdout.strip().splitlines()[-2:], [repr([(UNAVAILABLE_ALERT, False)]), '[]'])

  def test_the_wifi_link_is_refused_with_its_reason(self):
    self.set_link(WIFI)
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, jetlink_adapter.WIFI_REFUSED)])
    self.assertEqual(self.hooks.calls, 0)

  def test_another_device_is_refused_with_its_reason(self):
    with mock.patch.object(jetlink_adapter, '_device_model', OTHER_DEVICE):
      self.set_link(USB)
      self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, jetlink_adapter.DEVICE_REFUSED)])

  def test_jetlinks_reason_is_raised_then_cleared(self):
    self.set_link(IOS)
    self.hooks.why = "no host on the link"
    self.update()
    self.hooks.why = None
    self.update()
    self.assertEqual(self.alerts.calls, [(UNAVAILABLE_ALERT, True, "no host on the link"), (UNAVAILABLE_ALERT, False, None)])
    self.assertEqual(self.hooks.calls, 2)
    # through hardwared's deduplicating setter, never the direct one
    self.assertEqual(self.direct.calls, [])

  def test_both_alerts_are_declared(self):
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


class TestTheIosRevert(JetlinkHwTestCase):
  def test_on_the_links_network_offroad_it_goes_back_to_usb(self):
    self.set_link(IOS)
    self.wlan.address = inside()
    self.update()
    self.assertEqual(self.link(), USB)
    # through the direct setter, so a second revert in the same boot is shown again
    self.assertEqual(self.direct.calls, [(REVERTED_ALERT, True, None)])
    self.assertFalse(any(alert == REVERTED_ALERT for alert, _, _ in self.alerts.calls))
    self.assertEqual(self.events(), ['jetlink_ios_reverted'])

  def test_the_alert_it_raises_is_alertmanagers(self):
    self.set_link(IOS)
    self.wlan.address = inside()
    self.hw.update(False, self.alerts, set_offroad_alert)
    alert = self.params.get(REVERTED_ALERT)
    self.assertIsInstance(alert, dict)
    self.assertTrue("iOS device" in alert['text'], alert)

  def test_a_second_revert_in_the_same_boot_alerts_again(self):
    self.wlan.address = inside()
    for _ in range(2):
      self.set_link(IOS)     # chosen again over ssh, or the panel after it cleared the alert
      self.update()
      self.assertEqual(self.link(), USB)
      self.now += jetlink_hw.CLASH_CHECK_PERIOD
    self.assertEqual(self.direct.calls, [(REVERTED_ALERT, True, None)] * 2)
    self.assertEqual(self.events(), ['jetlink_ios_reverted'] * 2)

  def test_off_the_links_network_nothing_changes(self):
    for address in (OUTSIDE, None, '', 'not an address'):
      with self.subTest(address=address):
        self.set_link(IOS)
        self.wlan.address = address
        self.update()
        self.now += jetlink_hw.CLASH_CHECK_PERIOD
        self.assertEqual(self.link(), IOS)
    self.assertEqual(self.wlan.calls, 4)
    self.assertEqual((self.direct.calls, self.events()), ([], []))

  def test_never_onroad(self):
    self.set_link(IOS)
    self.wlan.address = inside()
    for _ in range(3):
      self.update(started=True)
      self.now += jetlink_hw.CLASH_CHECK_PERIOD
    self.assertEqual(self.link(), IOS)
    self.assertEqual(self.wlan.calls, 0, "the Wi-Fi address was read onroad")
    self.assertEqual((self.direct.calls, self.events()), ([], []))
    # and the first update offroad acts at once
    self.update(started=False)
    self.assertEqual(self.link(), USB)

  def test_other_modes_are_untouched(self):
    self.wlan.address = inside()
    for mode in (OFF, USB, WIFI):
      with self.subTest(mode=mode):
        self.set_link(mode)
        self.update()
        self.now += jetlink_hw.CLASH_CHECK_PERIOD
        self.assertEqual(self.link(), mode)
    self.assertEqual(self.wlan.calls, 0)
    self.assertEqual(self.direct.calls, [])

  def test_without_jetlink_nothing_changes(self):
    self.set_link(IOS)
    address = inside()
    self.wlan.address = address
    with mock.patch.dict(sys.modules, {'jetlink.transport.tcp': None}):
      self.assertIsNone(jetlink_adapter.ios_subnet())
      self.update()
    self.assertEqual(self.wlan.calls, 1)
    self.assertEqual(self.link(), IOS)
    self.assertEqual(self.direct.calls, [])

  def test_the_reads_are_at_most_once_a_period(self):
    self.set_link(IOS)
    self.wlan.address = OUTSIDE
    for dt, reads in ((0.0, 1), (0.5, 1), (0.99, 1), (1.0, 2), (1.5, 2), (2.0, 3)):
      with self.subTest(dt=dt):
        self.now = 100.0 + dt
        self.update()
        self.assertEqual(self.wlan.calls, reads)


class TestAFault(JetlinkHwTestCase):
  def test_it_never_reaches_hardwared_nor_the_other_jobs(self):
    self.set_link(IOS)
    self.hooks.why = RuntimeError("jetlink broke")
    self.params.put_bool("AdbEnabled", True, block=True)
    self.wlan.address = inside()
    self.update()
    self.assertFalse(self.params.get_bool("AdbEnabled"))
    self.assertEqual(self.link(), USB)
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


class TestTheWifiAddress(JetlinkHwTestCase):
  def test_the_predicate(self):
    self.assertTrue(jetlink_hw.wifi_on_ios_subnet(inside()))
    for address in (OUTSIDE, None, '', 'not an address'):
      with self.subTest(address=address):
        self.assertFalse(jetlink_hw.wifi_on_ios_subnet(address))
    self.assertTrue(jetlink_hw.ios_link_clashes(lambda: inside()))
    self.assertFalse(jetlink_hw.ios_link_clashes(lambda: OUTSIDE))

  def test_the_reader(self):
    self.assertIsNone(jetlink_hw.wlan0_address('nosuchif0'))
    if sys.platform.startswith('linux'):
      self.assertEqual(jetlink_hw.wlan0_address('lo'), '127.0.0.1')
    else:
      self.assertIsNone(jetlink_hw.wlan0_address('lo'), "the ioctl is Linux's")

  def test_the_default_reader_is_the_wifi_interfaces(self):
    hw = JetlinkHardware(self.params)
    self.assertIs(hw.wlan_addr, jetlink_hw.wlan0_address)
    self.assertEqual(jetlink_hw.WLAN, 'wlan0')
