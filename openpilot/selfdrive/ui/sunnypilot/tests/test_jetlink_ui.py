"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink_ui (the UI's jetlink snapshot, its thread and its chestnut icon mapping) and UIStateSP's use of it, GL-free.
The icon cases run jetlink's real Status (jetlink.openpilot.status), so a jetlink bump that changes what the icon
means fails here. The "never imports jetlink" check runs in a fresh interpreter: this worker may have imported it for
another suite. Every process global a test changes (the cache singleton, ui_state's fields, the adapter's device
model) is put back, and every thread started is joined.
"""
import ast
import ipaddress
import itertools
import json
import os
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest import mock

from jetlink.openpilot.status import Status
from jetlink.transport.tcp import CABLE_ADDRESS

from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
from openpilot.selfdrive.ui.sunnypilot.jetlink_ui import IOS, LINK_OFF, OFF, USB, WIFI, JetlinkUiCache, Snapshot
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state
from openpilot.sunnypilot import jetlink_adapter

ROOT = Path(__file__).resolve().parents[5]
MICI = jetlink_adapter.SUPPORTED_MODEL
# an address inside the iOS device link's network, as its peer would have: never shown
PEER = str(ipaddress.ip_network(f'{CABLE_ADDRESS}/{jetlink_adapter.IOS_PREFIX}', strict=False).network_address + 50)


def status(**kw) -> Status:
  """jetlink's real snapshot type: a USB link on, a host there, its picked model built, nothing in progress."""
  fields: dict[str, Any] = {'enabled': True, 'mode': 'usb', 'transport': 'USB', 'present': True, 'port': 'host', 'ready': True, 'reason': None,
            'progress': None, 'model': 'big model a', 'default_model': 'big model a'}
  fields.update(kw)
  return Status(**fields)


def snap(st: Status | None = None, link: int = USB, reason: str | None = None, **kw) -> Snapshot:
  st = status() if st is None else st
  return Snapshot(link=link, status=st, phase=st.phase, transport=jetlink_ui.TRANSPORTS.get(link, ''), present=st.present,
                  model=jetlink_ui.model_text(st), reason=reason, running=st.running, active=st.active,
                  holds_port=st.holds_port, **kw)


class _Restore(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.patch(jetlink_adapter, '_device_model', MICI)
    self.patch(jetlink_adapter, '_hooks', None)
    threads = threading.active_count()
    self.addCleanup(lambda: self.assertEqual(threading.active_count(), threads, threading.enumerate()))

  def patch(self, target, attr, value):
    patcher = mock.patch.object(target, attr, value)
    self.addCleanup(patcher.stop)
    return patcher.start()


class TestChestnutValue(OpenpilotTestCase):
  def test_the_values_are_chestnut_states(self):
    self.assertEqual(set(jetlink_ui.CHESTNUT_VALUES), {s.value for s in ChestnutState})

  # (Status fields, started, model_seen, running_big, big_seen) -> (ChestnutState value, waiting)
  @parameterized.expand([
    ("offroad_no_host", {'present': False}, False, False, False, False, ('disconnected', False)),
    ("offroad_downloading", {'progress': {'stage': 'download', 'frac': 0.3}}, False, False, False, False, ('loading', False)),
    ("offroad_provisioning_failed", {'progress': {'stage': 'failed', 'frac': 0.0}}, False, False, False, False, ('failed', False)),
    ("offroad_ready", {}, False, False, False, False, ('ready', False)),
    ("offroad_nothing_built", {'ready': False}, False, False, False, False, ('uncompiled', False)),
    ("onroad_big_driving", {'running': 'running', 'active': True}, True, True, True, True, ('active', False)),
    ("onroad_joining", {'running': 'joining'}, True, True, False, False, ('loading', False)),
    ("onroad_no_model_yet", {}, True, False, False, False, ('loading', False)),
    ("onroad_waiting_for_the_swap_window", {'running': 'ready'}, True, True, False, False, ('ready', True)),
    ("onroad_host_gone_after_the_big_model_drove", {'present': False}, True, True, False, True, ('failed', False)),
    ("onroad_no_host_this_drive", {'present': False}, True, True, False, False, ('disconnected', False)),
    ("onroad_handed_back_failed", {'running': 'none'}, True, True, False, True, ('failed', False)),
  ], names=['case', 'fields', 'started', 'model_seen', 'running_big', 'big_seen', 'expected'], ids=lambda case, *_: case)
  def test_icon_mapping(self, case, fields, started, model_seen, running_big, big_seen, expected):
    self.assertEqual(jetlink_ui.chestnut_value(snap(status(**fields)), started, model_seen, running_big, big_seen), expected)

  def test_a_reason_is_orange_whatever_jetlink_says(self):
    for started in (False, True):
      with self.subTest(started=started):
        self.assertEqual(jetlink_ui.chestnut_value(snap(reason=jetlink_adapter.CUSTOM_MODEL), started, True, True), ('failed', False))

  def test_no_status_is_no_icon(self):
    self.assertEqual(jetlink_ui.chestnut_value(Snapshot(link=USB), True, True, True), ('disconnected', False))

  def test_a_state_jetlink_adds_later_is_no_icon(self):
    with mock.patch.object(Status, 'icon', return_value='something new'):
      self.assertEqual(jetlink_ui.chestnut_value(snap(), True, True, False), ('disconnected', False))

  def test_drives_icon(self):
    shown_nothing = status(enabled=False, present=False)  # what jetlink says with a chestnut fitted
    self.assertFalse(shown_nothing.shown)
    for s, expected in ((LINK_OFF, False), (Snapshot(link=USB, reason="why"), False), (snap(), True),
                        (snap(shown_nothing), False), (snap(shown_nothing, reason="why"), True)):
      with self.subTest(s=s):
        self.assertIs(s.drives_icon, expected)


class TestReadSnapshot(_Restore):
  def setUp(self):
    super().setUp()
    self.params = Params()
    self.status = self.patch(jetlink_adapter, 'status', mock.MagicMock(return_value=status()))
    self.reason = self.patch(jetlink_adapter, 'reason', mock.MagicMock(return_value=None))

  def set_link(self, value):
    """The choice, with hardwared's effective link mirroring it (the iOS device link waits on that key)."""
    self.params.put(jetlink_ui.LINK_PARAM, value, block=True)
    self.params.put(jetlink_adapter.KEYS.effective, value, block=True)

  def test_the_link_off_is_the_constant_off_snapshot_and_asks_jetlink_nothing(self):
    self.set_link(OFF)  # stored: unset is the iOS device link, the default
    self.assertIs(jetlink_ui.read_snapshot(self.params), LINK_OFF)
    self.status.assert_not_called()
    self.reason.assert_not_called()

  def test_a_link_this_fork_does_not_run_asks_jetlink_nothing(self):
    # the Wi-Fi link (3) on a comma 4, and the USB or iOS device link on any other device
    for link, model in ((WIFI, MICI), (USB, 'comma tici'), (IOS, '')):
      with self.subTest(link=link, model=model), mock.patch.object(jetlink_adapter, '_device_model', model):
        self.set_link(link)
        self.assertEqual(jetlink_ui.read_snapshot(self.params), Snapshot(link=link))
    self.status.assert_not_called()
    self.reason.assert_not_called()

  def test_a_running_link_takes_jetlinks_snapshot(self):
    self.set_link(USB)
    self.status.return_value = status(running='joining')
    s = jetlink_ui.read_snapshot(self.params)
    self.assertIs(s.status, self.status.return_value)
    self.assertEqual((s.link, s.phase, s.transport, s.present, s.model, s.running, s.active, s.holds_port, s.held),
                     (USB, 'connecting', 'USB', True, 'big model a', 'joining', False, True, None))

  def test_never_an_address(self):
    # the iOS device link names its peer in Status.transport, and a reason may carry one too
    self.set_link(IOS)
    self.status.return_value = status(mode='ios', transport=f"iOS over USB ({PEER})", reason=f"no reply from {PEER}")
    self.reason.return_value = f"no reply from {PEER}"
    s = jetlink_ui.read_snapshot(self.params)
    self.assertEqual(s.transport, 'iOS device')
    shown = {k: v for k, v in s._asdict().items() if k != 'status'}
    self.assertNotIn(PEER, repr(shown))
    self.assertTrue('no reply from' in (s.reason or ''), s.reason)

  @parameterized.expand([('held', 0), ('checking', None)], names=['held', 'effective'], ids=lambda held, effective: held)
  def test_a_held_link_asks_jetlink_nothing_draws_no_icon_and_holds_the_port(self, held, effective):
    self.set_link(IOS)
    if effective is None:
      self.params.remove(jetlink_adapter.KEYS.effective)
    else:
      self.params.put(jetlink_adapter.KEYS.effective, effective, block=True)
    s = jetlink_ui.read_snapshot(self.params)
    self.assertEqual((s.link, s.held, s.status, s.holds_port, s.drives_icon, s.transport, s.reason),
                     (IOS, held, None, True, False, 'iOS device', None))
    self.status.assert_not_called()
    self.reason.assert_not_called()

  def test_the_effective_ios_link_is_not_held(self):
    self.set_link(IOS)
    s = jetlink_ui.read_snapshot(self.params)
    self.assertIsNone(s.held)
    self.assertIs(s.status, self.status.return_value)

  def test_an_unset_choice_is_the_ios_link(self):
    self.params.remove(jetlink_ui.LINK_PARAM)
    self.assertEqual(jetlink_ui.read_snapshot(self.params).link, IOS)

  def test_held_only_means_the_ios_link(self):
    self.set_link(USB)  # the effective key is unset, which only the iOS device link waits on
    self.assertIsNone(jetlink_ui.read_snapshot(self.params).held)

  def test_a_peer_dialed_is_read_from_jetlinks_transport(self):
    self.set_link(IOS)
    for transport, expected in (('USB', False), ('iOS over USB', False), (f'iOS over USB ({PEER})', True)):
      with self.subTest(transport=transport):
        self.status.return_value = status(mode='ios', transport=transport)
        s = jetlink_ui.read_snapshot(self.params)
        self.assertIs(s.dialed, expected)
        self.assertNotIn(PEER, repr({k: v for k, v in s._asdict().items() if k != 'status'}))


  def test_no_jetlink_carries_the_reason_and_drives_no_icon(self):
    self.set_link(USB)
    self.status.return_value = None
    self.reason.return_value = "jetlink package too old for this build"
    s = jetlink_ui.read_snapshot(self.params)
    self.assertEqual((s.status, s.reason, s.transport, s.holds_port), (None, "jetlink package too old for this build", 'USB', False))
    self.assertFalse(s.drives_icon)

  def test_a_failing_status_is_no_status(self):
    self.set_link(USB)
    self.status.side_effect = RuntimeError("boom")
    self.assertIsNone(jetlink_ui.read_snapshot(self.params).status)

  def test_holds_port(self):
    self.set_link(USB)
    for st, expected in ((status(), True), (status(mode='ios'), True),
                         (status(enabled=False), False),                              # a chestnut fitted: jetlink stands aside
                         (status(enabled=False, reason="jetlink status failed: x"), True)):  # a failed snapshot: still the link's port
      with self.subTest(st=st):
        self.status.return_value = st
        self.assertIs(jetlink_ui.read_snapshot(self.params).holds_port, expected)

  def test_read_link_takes_only_a_stored_mode(self):
    for value, expected in ((None, IOS), ('x', OFF), (True, OFF), (7, OFF), (-1, OFF), (0, OFF), (1, USB), (2, IOS), (3, WIFI)):
      with self.subTest(value=value):
        params = SimpleNamespace(get=lambda key, return_default=False, v=value: {jetlink_ui.LINK_PARAM: v}[key])  # per key
        self.assertEqual(jetlink_ui.read_link(params), expected)
    broken = SimpleNamespace(get=mock.MagicMock(side_effect=OSError))
    self.assertEqual(jetlink_ui.read_link(broken), OFF)


class TestAnswerTimer(OpenpilotTestCase):
  """Hint 2: a host on the iOS device link's port, no peer dialed, for more than NO_ANSWER_S on the caller's clock."""

  def waiting(self, **kw):
    return snap(status(mode='ios', transport='iOS over USB', **kw), link=IOS, dialed=False)

  def test_the_hint_comes_after_twelve_seconds_not_before(self):
    timer = jetlink_ui.AnswerTimer()
    s = self.waiting()
    self.assertTrue(s.unanswered)
    self.assertEqual(jetlink_ui.NO_ANSWER_S, 12.0)
    self.assertFalse(timer.update(s, 100.0))
    self.assertFalse(timer.update(s, 112.0))   # exactly 12 s: "more than"
    self.assertTrue(timer.update(s, 112.1))
    self.assertTrue(timer.update(s, 500.0))

  def test_it_resets_when_the_host_goes_or_a_peer_dials(self):
    for gone in (self.waiting(present=False), snap(status(mode='ios', transport=f'iOS over USB ({PEER})'), link=IOS, dialed=True)):
      with self.subTest(gone=gone.present, dialed=gone.dialed):
        timer = jetlink_ui.AnswerTimer()
        self.assertFalse(timer.update(self.waiting(), 0.0))
        self.assertTrue(timer.update(self.waiting(), 13.0))
        self.assertFalse(timer.update(gone, 14.0))
        self.assertFalse(timer.update(self.waiting(), 15.0))   # counts from the new host, not from the old one
        self.assertFalse(timer.update(self.waiting(), 26.9))
        self.assertTrue(timer.update(self.waiting(), 27.1))

  def test_only_a_running_ios_link_with_a_host_can_be_unanswered(self):
    held = Snapshot(link=IOS, holds_port=True, held='held')
    for s in (LINK_OFF, held, Snapshot(link=IOS), snap(link=USB, st=status(transport='USB')), self.waiting(present=False)):
      with self.subTest(s=s.link, held=s.held, present=s.present):
        self.assertFalse(s.unanswered)


class TestCache(_Restore):
  def test_no_thread_until_started_and_none_after_stop(self):
    before = threading.active_count()
    cache = JetlinkUiCache(params=Params())
    self.assertEqual(threading.active_count(), before)
    self.assertIs(cache.get(), LINK_OFF)
    cache.start()
    self.addCleanup(cache.stop)
    cache.start()  # idempotent
    self.assertEqual(threading.active_count(), before + 1)
    thread = cache._thread
    assert thread is not None
    self.assertTrue(thread.daemon)
    self.assertEqual(thread.name, 'jetlink_ui')
    cache.stop()
    self.assertFalse(cache.running)
    self.assertEqual(threading.active_count(), before)

  def test_the_thread_refreshes_at_refresh_s(self):
    reads: list[float] = []
    first = Snapshot(link=USB)

    def read(_params):
      reads.append(time.monotonic())
      return first

    cache = JetlinkUiCache(params=object(), read=read)
    with mock.patch.object(jetlink_ui, 'REFRESH_S', 0.02):
      cache.start()
      self.addCleanup(cache.stop)
      deadline = time.monotonic() + 5.0
      while len(reads) < 4 and time.monotonic() < deadline:
        time.sleep(0.01)
      cache.stop()
    self.assertGreaterEqual(len(reads), 4)
    self.assertIs(cache.get(), first)
    self.assertGreaterEqual(min(b - a for a, b in itertools.pairwise(reads)), 0.015)

  def test_refresh_s_is_at_most_2_hz(self):
    self.assertGreaterEqual(jetlink_ui.REFRESH_S, 0.5)

  def test_a_failing_read_keeps_the_last_snapshot(self):
    good = Snapshot(link=IOS)
    results = iter([good, RuntimeError("boom")])

    def read(_params):
      r = next(results)
      if isinstance(r, Exception):
        raise r
      return r

    cache = JetlinkUiCache(params=object(), read=read)
    self.assertIs(cache.poll(), good)
    self.assertIs(cache.poll(), good)

  def test_set_cache_swaps_and_returns_the_previous(self):
    mine = JetlinkUiCache(params=object())
    previous = jetlink_ui.set_cache(mine)
    self.addCleanup(jetlink_ui.set_cache, previous)
    self.assertIs(jetlink_ui.cache(), mine)
    self.assertIs(jetlink_ui.set_cache(previous), mine)
    jetlink_ui.set_cache(mine)


class TestTheLinkOffNeverImportsJetlink(OpenpilotTestCase):
  """With JetlinkLink 0 (stored: unset is the iOS device link, the default), or a link this fork refuses, the UI's
  thread and ui_state never import jetlink. A fresh interpreter: this worker may already hold jetlink from another
  suite."""

  SCRIPT = r'''
import json, sys, time
from openpilot.common.prefix import OpenpilotPrefix
with OpenpilotPrefix():
  from openpilot.common.params import Params
  from openpilot.sunnypilot import jetlink_adapter
  from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts import jetlink, settings, home
  from openpilot.selfdrive.ui.sunnypilot.mici.onroad import hud_renderer
  jetlink_adapter._device_model = sys.argv[2]
  params = Params()
  if sys.argv[1] != 'unset':
    params.put('JetlinkLink', int(sys.argv[1]), block=True)
  if len(sys.argv) > 3:
    params.put('JetlinkLinkEffective', int(sys.argv[3]), block=True)
  reads = []
  cache = jetlink_ui.JetlinkUiCache(params, read=lambda p: reads.append(1) or jetlink_ui.read_snapshot(p))
  jetlink_ui.REFRESH_S = 0.05
  cache.start()
  deadline = time.monotonic() + 10
  while len(reads) < 3 and time.monotonic() < deadline:
    time.sleep(0.02)
  cache.stop()
  print(json.dumps({'reads': len(reads), 'link': cache.get().link, 'status': cache.get().status is not None, 'held': cache.get().held,
                    'jetlink': sorted(m for m in sys.modules if m == 'jetlink' or m.startswith('jetlink.'))}))
'''

  @parameterized.expand([('0', MICI), ('3', MICI), ('1', 'comma tici'), ('2', '')],
                        names=['link', 'model'], ids=lambda link, model: f"link_{link}_{model or 'pc'}")
  def test_inert(self, link, model):
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
    env.pop('OPENPILOT_PREFIX', None)
    env['SCALE'] = '1'  # gui_app probes the monitor with a window without it
    out = subprocess.run([sys.executable, '-c', self.SCRIPT, link, model], capture_output=True, text=True, env=env, cwd=str(ROOT), timeout=120)
    self.assertEqual(out.returncode, 0, out.stderr)
    result = json.loads(out.stdout.strip().splitlines()[-1])
    self.assertGreaterEqual(result['reads'], 3)  # the thread really ran
    self.assertEqual(result['link'], int(link))
    self.assertFalse(result['status'])
    self.assertEqual(result['jetlink'], [])

  def run_script(self, *args):
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
    env.pop('OPENPILOT_PREFIX', None)
    env['SCALE'] = '1'
    out = subprocess.run([sys.executable, '-c', self.SCRIPT, *args], capture_output=True, text=True, env=env, cwd=str(ROOT), timeout=120)
    self.assertEqual(out.returncode, 0, out.stderr)
    return json.loads(out.stdout.strip().splitlines()[-1])

  def test_an_unset_choice_on_a_comma_4_is_the_ios_link_so_the_ui_asks_jetlink(self):
    # unset reads as the default, the iOS device link: until hardwared has decided what runs the snapshot is 'checking'
    # and jetlink is still not imported; once it says iOS, the thread asks jetlink
    undecided = self.run_script('unset', MICI)
    self.assertEqual((undecided['link'], undecided['held'], undecided['status'], undecided['jetlink']), (IOS, 'checking', False, []))
    running = self.run_script('unset', MICI, str(IOS))
    self.assertGreaterEqual(running['reads'], 3)
    self.assertEqual((running['link'], running['held']), (IOS, None))
    self.assertTrue('jetlink' in running['jetlink'], running['jetlink'])


class TestTheUiImportsNoSunnylink(unittest.TestCase):
  def test_the_jetlink_ui_files_import_nothing_of_sunnylink(self):
    # what the UI shows of the link (no_address() included) comes from the adapter, never sunnylinkd's card module
    ui = ROOT / 'openpilot' / 'selfdrive' / 'ui' / 'sunnypilot'
    for path in (ui / 'jetlink_ui.py', ui / 'mici' / 'layouts' / 'jetlink.py'):
      found = []
      for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.ImportFrom):
          found += [node.module or '', *(f"{node.module}.{alias.name}" for alias in node.names)]
        elif isinstance(node, ast.Import):
          found += [alias.name for alias in node.names]
      self.assertTrue('openpilot.sunnypilot.jetlink_adapter' in found or 'openpilot.sunnypilot' in found, path.name)
      self.assertEqual([name for name in found if 'sunnylink' in name], [], path.name)


class _FakeCache:
  def __init__(self, snapshot: Snapshot):
    self.snapshot = snapshot
    self.started = 0

  def start(self):
    self.started += 1

  def get(self):
    return self.snapshot


class _FakeSM:
  def __init__(self, big=False, alive=True, chestnut=False):
    self.alive = {'modelV2': alive}
    self.msgs = {'modelV2': SimpleNamespace(big=big), 'deviceState': SimpleNamespace(chestnutPresent=chestnut)}

  def __getitem__(self, key):
    return self.msgs[key]


class TestUIStateSP(_Restore):
  """UIStateSP._update_jetlink on the real ui_state singleton, whose fields are all put back afterwards: the runner
  reuses its workers."""

  def setUp(self):
    super().setUp()
    saved = dict(vars(ui_state))
    self.addCleanup(lambda: (vars(ui_state).clear(), vars(ui_state).update(saved)))
    self.model_seen = True
    self.patch(ui_state, 'received_since_started', lambda service: self.model_seen)
    ui_state.sm = _FakeSM()  # ty: ignore[invalid-assignment]
    ui_state.started, ui_state.started_time = False, 1.0
    ui_state.usb_unknown = True
    ui_state.chestnut_state = ChestnutState.DISCONNECTED
    ui_state.chestnut_present = True
    self.cache = _FakeCache(LINK_OFF)
    self.addCleanup(jetlink_ui.set_cache, jetlink_ui.set_cache(self.cache))  # ty: ignore[invalid-argument-type]

  def update(self, snapshot: Snapshot | None = None) -> None:
    if snapshot is not None:
      self.cache.snapshot = snapshot
    UIStateSP._update_jetlink(ui_state)

  def test_the_link_off_leaves_upstreams_icon_alone(self):
    ui_state.chestnut_state = ChestnutState.READY  # a real chestnut's
    self.update()
    self.assertEqual(self.cache.started, 1)
    self.assertIs(ui_state.jetlink, LINK_OFF)
    self.assertEqual((ui_state.chestnut_state, ui_state.chestnut_present, ui_state.usb_unknown, ui_state.jetlink_waiting),
                     (ChestnutState.READY, True, True, False))

  def test_the_link_drives_the_chestnut_icon(self):
    self.update(snap())
    self.assertEqual((ui_state.chestnut_state, ui_state.chestnut_present), (ChestnutState.READY, False))
    self.update(snap(status(progress={'stage': 'build', 'frac': 0.5})))
    self.assertEqual(ui_state.chestnut_state, ChestnutState.LOADING)

  def test_a_fitted_chestnut_keeps_its_icon(self):
    ui_state.sm = _FakeSM(chestnut=True)  # ty: ignore[invalid-assignment]
    ui_state.chestnut_state = ChestnutState.ACTIVE
    self.update(snap(status(present=False)))
    self.assertEqual((ui_state.chestnut_state, ui_state.chestnut_present), (ChestnutState.ACTIVE, True))

  def test_usb_unknown_cleared_while_the_link_holds_the_port(self):
    self.update(snap())
    self.assertFalse(ui_state.usb_unknown)
    ui_state.usb_unknown = True
    self.update(snap(status(enabled=False)))  # jetlink stands aside: the port is not the link's
    self.assertTrue(ui_state.usb_unknown)

  def test_usb_unknown_cleared_on_the_params_pass_too(self):
    # UIState.update_params decides usb_unknown, then runs UIStateSP.update_params: the link's host enumerates nothing
    ui_state.params = Params()  # this test's own prefix
    ui_state.is_offroad = lambda: True
    ui_state.CP = None
    for held, expected in ((True, False), (False, True)):
      with self.subTest(held=held):
        ui_state.jetlink = snap(status(enabled=held))
        ui_state.usb_unknown = True
        UIStateSP.update_params(ui_state)
        self.assertIs(ui_state.usb_unknown, expected)

  def test_waiting_is_ready_and_flagged(self):
    ui_state.started, ui_state.started_time = True, 2.0
    self.update(snap(status(running='ready')))
    self.assertEqual((ui_state.chestnut_state, ui_state.jetlink_waiting), (ChestnutState.READY, True))
    self.update(LINK_OFF)
    self.assertFalse(ui_state.jetlink_waiting)

  def test_a_lost_host_after_the_big_model_drove_is_orange_until_the_next_drive(self):
    ui_state.started, ui_state.started_time = True, 2.0
    ui_state.sm = _FakeSM(big=True)  # ty: ignore[invalid-assignment]
    self.update(snap(status(running='running', active=True)))
    self.assertEqual(ui_state.chestnut_state, ChestnutState.ACTIVE)
    ui_state.sm = _FakeSM(big=False)  # ty: ignore[invalid-assignment]
    self.update(snap(status(present=False)))
    self.assertEqual(ui_state.chestnut_state, ChestnutState.FAILED)
    ui_state.started_time = 3.0  # the next drive
    self.update()
    self.assertEqual(ui_state.chestnut_state, ChestnutState.DISCONNECTED)
