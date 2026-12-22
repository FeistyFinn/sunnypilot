"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The comma 4 (mici) jetlink UI, GL-free: the panel and its link picker, the settings button, the home footer's icons
and the onroad model-source slot. Textures, fonts and draw calls are mocked, so no window opens (raylib_nb's InitWindow
segfaults intermittently on macOS) and gui_app installs no signal handlers; the module cleanup puts SIGINT/SIGTERM back
all the same, should a later change open one (test_tesla_settings_fixture.py has why). Each test runs in its own
OPENPILOT_PREFIX, so the real Params the widgets write are isolated and read back.
"""
import ast
import inspect
import ipaddress
import re
import signal
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest import mock

from jetlink.openpilot.status import Status
from jetlink.transport.tcp import CABLE_ADDRESS

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
from openpilot.selfdrive.ui.sunnypilot.jetlink_ui import IOS, LINK_OFF, OFF, USB, WIFI, Snapshot
from openpilot.selfdrive.ui.sunnypilot.mici.layouts import jetlink
from openpilot.selfdrive.ui.sunnypilot.mici.layouts.jetlink import (LINK_LABELS, LINK_PARAM, IosLinkConfirmPage, JetlinkLayoutMici,
                                                                    jetlink_offered, read_link_choice)
from openpilot.selfdrive.ui.ui_state import ChestnutState, ui_state
from openpilot.sunnypilot import jetlink_adapter
from openpilot.system.ui.lib.application import MousePos, gui_app
from openpilot.system.ui.widgets.scroller import NavScroller

_SIGNALS = (signal.SIGINT, signal.SIGTERM)
MICI = jetlink_adapter.SUPPORTED_MODEL
IOS_NET = ipaddress.ip_network(f'{CABLE_ADDRESS}/{jetlink_adapter.IOS_PREFIX}', strict=False)
PEER = str(IOS_NET.network_address + 50)     # an address the iOS device link's peer would have: never shown
DOTTED_QUAD = re.compile(r'\b\d{1,3}(\.\d{1,3}){3}\b')
UI_DIR = Path(__file__).resolve().parents[3]


def _restore_signal_handlers(saved):
  for signum, handler in saved.items():
    signal.signal(signum, handler)


def setUpModule():
  unittest.addModuleCleanup(_restore_signal_handlers, {signum: signal.getsignal(signum) for signum in _SIGNALS})


def status(**kw) -> Status:
  fields: dict[str, Any] = {'enabled': True, 'mode': 'usb', 'transport': 'USB', 'present': True, 'port': 'host', 'ready': True, 'reason': None,
            'progress': None, 'model': 'big model a', 'default_model': 'big model a'}
  fields.update(kw)
  return Status(**fields)


class _FakeCache:
  def __init__(self, snapshot: Snapshot = LINK_OFF):
    self.snapshot = snapshot

  def start(self):
    pass

  def get(self):
    return self.snapshot


class JetlinkMiciTestCase(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.texture = mock.MagicMock(width=64, height=64)
    for target, attr, value in ((gui_app, "texture", self.texture), (gui_app, "font", mock.MagicMock()),
                                (ui_state, "started", False), (ui_state, "chestnut_present", False),
                                (jetlink_adapter, "_device_model", MICI), (jetlink_adapter, "_hooks", None)):
      self._patch(target, attr, value)
    self.push_widget = self._patch(gui_app, "push_widget", mock.MagicMock())
    self.cache = _FakeCache()
    self.now = 1000.0  # the panel's frame clock, which hint 2 counts on
    self.addCleanup(jetlink_ui.set_cache, jetlink_ui.set_cache(self.cache))  # ty: ignore[invalid-argument-type]
    self.params = Params()
    self.params.put(LINK_PARAM, OFF, block=True)  # stored: unset is the iOS device link, the default
    self.panel = JetlinkLayoutMici(self.params, clock=lambda: self.now)
    picker = self.panel.picker
    assert picker is not None  # a comma 4: the panel has its picker
    self.picker = picker

  def _patch(self, target, attr, value):
    patcher = mock.patch.object(target, attr, value)
    self.addCleanup(patcher.stop)
    return patcher.start()

  def tap(self, widget):
    widget._handle_mouse_release(MousePos(0, 0))

  def set_onroad(self, onroad: bool):
    ui_state.started = onroad

  def link(self):
    return self.params.get(LINK_PARAM, return_default=True)

  def pushed(self):
    self.push_widget.assert_called_once()
    return self.push_widget.call_args.args[0]


class TestPicker(JetlinkMiciTestCase):
  def test_labels_are_keyed_by_jetlinks_mode_index_and_wifi_is_never_offered(self):
    self.assertEqual(LINK_LABELS, {IOS: "iOS device", USB: "usb", OFF: "off"})
    self.assertEqual([jetlink_adapter.MODES[k] for k in LINK_LABELS], ['ios', 'usb', 'off'])
    self.assertEqual(list(self.picker.options), [IOS, USB, OFF])
    self.assertNotIn(WIFI, self.picker.options)
    self.assertFalse(any('wi' in label.lower() for label in LINK_LABELS.values()))

  def test_off_and_usb_write_their_ordinal(self):
    for link in (USB, OFF):
      with self.subTest(link=link):
        self.tap(self.picker.options[link])
        self.assertEqual(self.link(), link)
        self.assertEqual(self.picker.selected, link)
        self.assertEqual([k for k, opt in self.picker.options.items() if opt._checked], [link])
    self.push_widget.assert_not_called()

  def test_retapping_keeps_the_selection(self):
    self.tap(self.picker.options[USB])
    self.tap(self.picker.options[USB])  # BigToggle flips its own pill on every tap
    self.assertEqual(self.link(), USB)
    self.assertTrue(self.picker.options[USB]._checked)

  def test_a_stored_wifi_link_reads_as_off_and_cannot_be_written(self):
    self.params.put(LINK_PARAM, WIFI, block=True)
    self.assertEqual(read_link_choice(self.params), OFF)
    self.picker._select(WIFI)
    self.assertEqual(self.link(), WIFI)  # untouched: the picker writes only what it offers
    self.assertEqual(self.picker.selected, OFF)

  def test_show_event_picks_up_outside_writes(self):
    self.params.put(LINK_PARAM, USB, block=True)  # an ssh write
    self.picker.show_event()
    self.assertEqual(self.picker.selected, USB)
    self.assertEqual([k for k, opt in self.picker.options.items() if opt._checked], [USB])
    self.params.put(LINK_PARAM, IOS, block=True)
    self.panel.show_event()
    self.panel.sync_status()
    self.assertEqual(self.panel._link_btn.value, "iOS device")

  def checked(self) -> list[int]:
    return [k for k, opt in self.picker.options.items() if opt._checked]

  def test_a_change_underneath_the_open_panel_shows_once_the_cache_sees_it(self):
    self.params.put(LINK_PARAM, IOS, block=True)
    self.cache.snapshot = Snapshot(link=IOS)
    self.panel.show_event()
    self.panel.sync_status()
    self.assertEqual((self.picker.selected, self.panel._link_btn.value), (IOS, "iOS device"))
    self.params.put(LINK_PARAM, USB, block=True)  # an ssh write, with the panel open
    with mock.patch.object(jetlink, 'read_link_choice', wraps=jetlink.read_link_choice) as reads:
      for _ in range(3):  # frames before the cache's next read: no param read, nothing moves
        self.panel.sync_status()
      self.assertEqual((reads.call_count, self.picker.selected), (0, IOS))
      self.cache.snapshot = Snapshot(link=USB)
      for _ in range(3):  # the cache saw it: one read, then none per frame
        self.panel.sync_status()
      self.assertEqual(reads.call_count, 1)
      self.cache.snapshot = Snapshot(link=USB, phase='preparing')  # a new snapshot, the same setting: no read
      self.panel.sync_status()
      self.assertEqual(reads.call_count, 1)
    self.assertEqual((self.picker.selected, self.panel._link_btn.value, self.checked()), (USB, "usb", [USB]))

  def test_the_open_picker_follows_too(self):
    self.picker.follow(OFF)
    self.params.put(LINK_PARAM, USB, block=True)  # an ssh write while the picker itself is on screen
    self.cache.snapshot = Snapshot(link=USB)
    with mock.patch.object(NavScroller, '_update_state'):  # the scroller's own (scroll and zoom) state
      self.picker._update_state()
    self.assertEqual((self.picker.selected, self.checked()), (USB, [USB]))

  def test_a_tap_the_cache_has_not_seen_is_never_undone(self):
    self.cache.snapshot = Snapshot(link=OFF)
    self.panel.sync_status()
    self.tap(self.picker.options[USB])
    self.panel.sync_status()  # the cache still has the setting off
    self.assertEqual((self.link(), self.picker.selected, self.panel._link_btn.value), (USB, USB, "usb"))
    self.cache.snapshot = Snapshot(link=USB)
    self.panel.sync_status()
    self.assertEqual((self.picker.selected, self.checked()), (USB, [USB]))


class TestIosDeviceLink(JetlinkMiciTestCase):
  def setUp(self):
    super().setUp()
    self.tap(self.picker.options[USB])

  def tap_ios(self):
    self.tap(self.picker.options[IOS])
    return self.pushed()

  def test_ios_opens_the_confirm_page_and_writes_nothing(self):
    page = self.tap_ios()
    self.assertIsInstance(page, IosLinkConfirmPage)
    self.assertEqual(self.link(), USB)
    self.assertFalse(self.picker.options[IOS]._checked)
    self.assertTrue(self.picker.options[USB]._checked)

  def test_the_confirm_page_says_what_the_link_does(self):
    texts = " ".join(f"{getattr(w, 'text', '')} {getattr(w, 'value', '')}" for w in self.tap_ios()._scroller.items).lower()
    for words in ("on screen", "private network", "the link waits while parked and resumes once off it", "disengages"):
      self.assertTrue(words in texts, texts)
    self.assertFalse("back to usb" in texts, texts)

  def test_confirming_writes_ios(self):
    self.tap_ios().on_confirm()
    self.assertEqual(self.link(), IOS)
    self.assertEqual(self.picker.selected, IOS)

  def test_ios_is_accepted_whatever_the_wifi_is(self):
    # the old refusal on a clashing Wi-Fi is gone: hardwared holds the link off by itself, the choice stays the owner's
    for attr in ('_refuse_ios', '_clash'):
      self.assertFalse(hasattr(self.picker, attr), attr)
    self.assertTrue(isinstance(self.tap_ios(), IosLinkConfirmPage))
    self.push_widget.reset_mock()
    self.picker._select(IOS)
    self.assertEqual(self.link(), IOS)

  def test_car_started_while_the_confirm_page_is_open_writes_nothing(self):
    page = self.tap_ios()
    self.set_onroad(True)
    page.on_confirm()
    self.assertEqual(self.link(), USB)
    self.assertEqual(self.picker.selected, USB)

  def test_already_ios_needs_no_confirm(self):
    self.tap_ios().on_confirm()
    self.push_widget.reset_mock()
    self.tap(self.picker.options[IOS])
    self.push_widget.assert_not_called()
    self.assertEqual(self.link(), IOS)


class TestOffroadLock(JetlinkMiciTestCase):
  def test_options_and_link_button_lock_onroad(self):
    self.assertTrue(all(opt.enabled for opt in self.picker.options.values()))
    self.assertTrue(self.panel._link_btn.enabled)
    self.set_onroad(True)
    self.assertFalse(any(opt.enabled for opt in self.picker.options.values()))
    self.assertFalse(self.panel._link_btn.enabled)

  def test_a_tap_that_lands_onroad_is_refused(self):
    self.set_onroad(True)
    for link in (USB, IOS, OFF):
      with self.subTest(link=link):
        self.picker._on_tap(link)
        self.assertEqual(self.link(), OFF)
    self.push_widget.assert_not_called()


class TestPanel(JetlinkMiciTestCase):
  def show(self, snapshot: Snapshot) -> tuple[str, str, str, str]:
    self.cache.snapshot = snapshot
    self.panel.sync_status()
    return self.panel._status_card.text, self.panel._status_card.value, self.panel._note_card.value, self.panel._model_card.value

  def running(self, st: Status, link: int = USB, reason=None) -> Snapshot:
    self.params.put(LINK_PARAM, link, block=True)
    self.params.put(jetlink_adapter.KEYS.effective, link, block=True)  # hardwared lets the choice run
    with mock.patch.object(jetlink_adapter, 'status', return_value=st), mock.patch.object(jetlink_adapter, 'reason', return_value=reason):
      return jetlink_ui.read_snapshot(self.params)

  def test_cards(self):
    self.assertEqual(self.show(LINK_OFF), ("off", "the small model drives", "", ""))
    self.assertEqual(self.show(Snapshot(link=WIFI)), ("off", "the Wi-Fi link is not supported", "", ""))
    self.assertEqual(self.show(Snapshot(link=USB)), ("unavailable", "usb", jetlink.NOT_INSTALLED_TEXT, ""))
    self.assertEqual(self.show(Snapshot(link=USB, reason="jetlink package too old for this build"))[2], "jetlink package too old for this build")
    self.assertEqual(self.show(self.running(status())), ("ready", "usb, host connected", "", "big model a"))
    self.assertEqual(self.show(self.running(status(mode='ios', running='ready'), link=IOS)),
                     ("ready to switch", "iOS device, host connected", jetlink.READY_HINT_TEXT, "big model a"))
    held = self.show(Snapshot(link=IOS, holds_port=True, held='held'))
    self.assertEqual(held[:3], ("held", "iOS device, resumes\noff this Wi-Fi", jetlink.HELD_TEXT))
    self.assertEqual(held[3], "")
    self.assertEqual(self.show(Snapshot(link=IOS, holds_port=True, held='checking')), ("starting", "iOS device, checking\nthe Wi-Fi", "", ""))
    self.assertEqual(self.show(self.running(status(present=False, running='joining')))[:3], ("connecting", "usb, no host", ""))
    self.assertEqual(self.show(self.running(status(), reason=jetlink_adapter.CUSTOM_MODEL))[:3],
                     ("unavailable", "usb, host connected", jetlink_adapter.CUSTOM_MODEL))

  def unanswered_snapshot(self) -> Snapshot:
    return self.running(status(mode='ios', transport='iOS over USB', running='none'), link=IOS)

  def test_hint_two_after_twelve_seconds_without_a_peer(self):
    s = self.unanswered_snapshot()
    self.assertTrue(s.unanswered)
    self.assertEqual(self.show(s)[2], "")
    self.now += 12.0
    self.panel.sync_status()   # the same snapshot object: the timer alone moves the card
    self.assertEqual(self.panel._note_card.value, "")
    self.now += 0.5
    self.panel.sync_status()
    self.assertEqual(self.panel._note_card.value, jetlink.NO_ANSWER_TEXT)
    self.assertEqual(self.panel._note_card.value, "plugged in, no answer: open Jetlink on the host")
    # a peer dials: the hint goes at once, and the timer starts over
    dialed = self.running(status(mode='ios', transport=f'iOS over USB ({PEER})', running='none'), link=IOS)
    self.assertEqual(self.show(dialed)[2], "")
    self.now += 30.0
    self.assertEqual(self.show(self.unanswered_snapshot())[2], "")

  def test_hint_two_waits_for_the_host_and_not_the_panel(self):
    # no host for a long while, then one is configured: 12 s from then, not from earlier
    self.show(self.running(status(mode='ios', transport='iOS over USB', present=False), link=IOS))
    self.now += 60.0
    self.assertEqual(self.show(self.unanswered_snapshot())[2], "")
    self.now += 12.5
    self.panel.sync_status()
    self.assertEqual(self.panel._note_card.value, jetlink.NO_ANSWER_TEXT)

  def test_hint_two_never_beats_a_reason_or_a_hold(self):
    s = self.running(status(mode='ios', transport='iOS over USB', running='none'), link=IOS, reason=jetlink_adapter.CUSTOM_MODEL)
    self.show(s)
    self.now += 60.0
    self.panel.sync_status()
    self.assertEqual(self.panel._note_card.value, jetlink_adapter.CUSTOM_MODEL)

  def test_hint_one_is_the_waiting_state_next_to_its_text(self):
    s = self.running(status(mode='ios', running='ready', transport=f'iOS over USB ({PEER})'), link=IOS)
    self.assertEqual(self.show(s)[:3], ("ready to switch", "iOS device, host connected", "big model ready: MADS off/on to switch"))

  def test_the_note_card_comes_right_after_the_status(self):
    self.assertEqual(self.panel._scroller.items[:3], [self.panel._status_card, self.panel._note_card, self.panel._link_btn])
    self.assertFalse(self.panel._note_card.is_visible)
    self.show(Snapshot(link=USB))
    self.assertTrue(self.panel._note_card.is_visible)

  def test_fixed_texts_fit_their_cards(self):
    # a proxy for the font (about 23 characters a line at 36 px on a 476 px card; the previews are the real check): a
    # title of one line, two lines of text under a title, four without one. A longer text is cut off on the device
    for title in (*jetlink.PHASE_LABELS.values(), "held", "starting", "unavailable", "big model"):
      self.assertLessEqual(len(title), 19, title)
    for text in ("the small model drives", "the Wi-Fi link is not supported", "iOS device, host connected"):
      self.assertLessEqual(len(text), 46, text)
    # the held and checking cards break their own lines (a line is at most 23 characters)
    for text in ("iOS device, resumes\noff this Wi-Fi", "iOS device, checking\nthe Wi-Fi"):
      self.assertLessEqual(max(len(line) for line in text.split("\n")), 23, text)
      self.assertLessEqual(len(text.split("\n")), 2, text)
    for text in (jetlink.IOS_APP_TEXT, jetlink.IOS_NETWORK_TEXT, jetlink.IOS_WAIT_TEXT, jetlink.IOS_LOSS_TEXT, jetlink.DEVICE_ONLY_TEXT,
                 jetlink.HELD_TEXT, jetlink.READY_HINT_TEXT, jetlink.NO_ANSWER_TEXT, jetlink.NOT_INSTALLED_TEXT, jetlink_adapter.CUSTOM_MODEL):
      self.assertLessEqual(len(text), 92, text)  # four lines of about 23 (the previews are the real check)

  def test_every_phase_has_a_label(self):
    from jetlink.openpilot.status import PHASES
    self.assertEqual(set(jetlink.PHASE_LABELS), set(PHASES))

  def test_the_default_link_text_names_ios_first_and_off_for_adb(self):
    self.assertTrue("default" in jetlink.LINK_DESC and "pick off to use ADB" in jetlink.LINK_DESC, jetlink.LINK_DESC)

  def test_never_an_address(self):
    peer = PEER
    shown = self.show(self.running(status(mode='ios', transport=f"iOS over USB ({peer})"), link=IOS, reason=f"no reply from {peer}"))
    self.assertTrue(all(peer not in text for text in shown), shown)
    self.now += 60.0
    self.panel.sync_status()
    shown = (self.panel._status_card.text, self.panel._status_card.value, self.panel._note_card.value, self.panel._model_card.value)
    self.assertTrue(all(peer not in text for text in shown), shown)

  def test_cards_follow_the_snapshot_only_when_it_changes(self):
    s = self.running(status())
    self.show(s)
    self.panel._status_card.set_text("stale")
    self.panel.sync_status()  # same snapshot object: nothing rebuilt
    self.assertEqual(self.panel._status_card.text, "stale")
    self.panel.show_event()  # opening the panel always rebuilds
    self.panel.sync_status()
    self.assertEqual(self.panel._status_card.text, "ready")

  def test_no_picker_on_another_device(self):
    with mock.patch.object(jetlink_adapter, '_device_model', 'comma tici'):
      panel = JetlinkLayoutMici(self.params)
    self.assertIsNone(panel.picker)
    self.assertEqual(len(panel._scroller.items), 1)
    self.assertTrue("comma 4 only" in panel._status_card.value, panel._status_card.value)
    panel.show_event()
    panel.sync_status()

  def test_offered(self):
    for link, chestnut, expected in ((OFF, False, True), (OFF, True, False), (USB, True, True), (IOS, False, True), (WIFI, True, True)):
      with self.subTest(link=link, chestnut=chestnut):
        self.cache.snapshot = Snapshot(link=link)
        ui_state.chestnut_present = chestnut
        self.assertIs(jetlink_offered(), expected)

  def test_publish_safe_strings(self):
    # no address in anything this UI can show; the wording rule for hosts is pinned by review, not here
    for path in (UI_DIR / "sunnypilot" / "mici" / "layouts" / "jetlink.py", UI_DIR / "sunnypilot" / "jetlink_ui.py"):
      for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
          self.assertIsNone(DOTTED_QUAD.search(node.value), (path.name, node.value))


class TestUpstreamSeams(unittest.TestCase):
  """What this UI relies on in upstream files it does not edit: a sync that moves one of these merges cleanly and
  silently drops the link's icon, so it fails here instead."""

  def test_the_settings_button_sits_right_after_models_by_identity(self):
    src = (UI_DIR / "sunnypilot" / "mici" / "layouts" / "settings.py").read_text()
    self.assertTrue("items.insert(items.index(models_btn) + 1, self.jetlink_btn)" in src, src)
    self.assertTrue("self.jetlink_btn.set_visible(jetlink_offered)" in src, src)

  def test_ui_state_runs_the_sp_hooks_after_upstreams_decisions(self):
    from openpilot.selfdrive.ui.ui_state import UIState
    update = inspect.getsource(UIState.update)
    # UIStateSP.update maps the link onto chestnut_state: after upstream decided it, or upstream's answer wins
    self.assertLess(update.index("self._update_chestnut_state()"), update.index("UIStateSP.update(self)"))
    update_params = inspect.getsource(UIState.update_params)
    # UIStateSP.update_params clears usb_unknown: after upstream decided it
    self.assertLess(update_params.index("self.usb_unknown = not any("), update_params.index("UIStateSP.update_params(self)"))

  def test_the_home_footer_and_the_hud_slot_call_what_we_override(self):
    from openpilot.selfdrive.ui.mici.layouts.home import MiciHomeLayout
    from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
    home_render, hud_render = inspect.getsource(MiciHomeLayout._render), inspect.getsource(HudRenderer._render)
    self.assertTrue("self._set_chestnut_visibility()" in home_render, home_render)
    self.assertTrue("self._draw_model_source(rect)" in hud_render, hud_render)


class _Icon:
  def __init__(self):
    self.visible = None
    self.opacity = 1.0

  def set_visible(self, v):
    self.visible = v

  def set_opacity(self, o):
    self.opacity = o


class TestHomeFooter(JetlinkMiciTestCase):
  """MiciHomeLayoutSP._set_chestnut_visibility on stand-in icons: HBoxLayout never updates a hidden child, so this is
  where the footer's jetlink state is pushed."""

  def setUp(self):
    super().setUp()
    from openpilot.selfdrive.ui.sunnypilot.mici.layouts.home import MiciHomeLayoutSP
    self.home = SimpleNamespace(**{name: _Icon() for name in ('_usb_icon', '_chestnut_icon', '_chestnut_loading_icon', '_chestnut_failed_icon')})
    self.set_visibility = lambda: MiciHomeLayoutSP._set_chestnut_visibility(self.home)  # ty: ignore[invalid-argument-type]
    for attr in ('usb_connected', 'usb_unknown', 'chestnut_state', 'jetlink', 'jetlink_waiting'):
      self._patch(ui_state, attr, getattr(ui_state, attr))
    ui_state.usb_connected = True

  ICONS = {'usb': '_usb_icon', 'chestnut': '_chestnut_icon', 'loading': '_chestnut_loading_icon', 'failed': '_chestnut_failed_icon'}

  def footer(self, state, waiting=False, held=False, usb_unknown=False):
    ui_state.chestnut_state, ui_state.jetlink_waiting, ui_state.usb_unknown = state, waiting, usb_unknown
    ui_state.jetlink = Snapshot(link=USB, holds_port=held)
    self.set_visibility()
    shown = [name for name, attr in self.ICONS.items() if getattr(self.home, attr).visible]
    return shown, self.home._chestnut_icon.opacity

  def test_states(self):
    for state, waiting, expected in ((ChestnutState.DISCONNECTED, False, ([], 1.0)),
                                     (ChestnutState.LOADING, False, (['loading'], 1.0)),
                                     (ChestnutState.READY, False, (['chestnut'], 1.0)),
                                     (ChestnutState.READY, True, (['chestnut'], jetlink_ui.WAITING_OPACITY)),
                                     (ChestnutState.ACTIVE, False, (['chestnut'], 1.0)),
                                     (ChestnutState.FAILED, False, (['failed'], 1.0)),
                                     (ChestnutState.UNCOMPILED, False, (['failed'], 1.0))):
      with self.subTest(state=state, waiting=waiting):
        self.assertEqual(self.footer(state, waiting, held=True, usb_unknown=True), expected)

  def test_the_usb_icon_hides_while_the_link_holds_the_port(self):
    self.assertEqual(self.footer(ChestnutState.DISCONNECTED, usb_unknown=True, held=False)[0], ['usb'])
    self.assertEqual(self.footer(ChestnutState.DISCONNECTED, usb_unknown=True, held=True)[0], [])
    self.assertEqual(self.footer(ChestnutState.LOADING, usb_unknown=True, held=False)[0], ['usb'])  # upstream: unknown hides the chestnut
    self.assertEqual(self.footer(ChestnutState.LOADING, usb_unknown=True, held=True)[0], ['loading'])


class TestOnroadSlot(JetlinkMiciTestCase):
  """The model-source slot, bottom left: upstream draws the link's loading/active/failed as a chestnut's, and
  HudRendererSP draws its waiting, dimmed."""

  def setUp(self):
    super().setUp()
    textures = {}

    def texture(path, w=0, h=0, *a, **k):
      return textures.setdefault(path, mock.MagicMock(name=path, width=w or 64, height=h or 64))

    self.textures = textures
    with mock.patch.object(gui_app, 'texture', side_effect=texture), \
         mock.patch('openpilot.selfdrive.ui.mici.onroad.hud_renderer.glow_highlight_texture', return_value=self.texture):
      from openpilot.selfdrive.ui.sunnypilot.mici.onroad import hud_renderer
      self.hud = hud_renderer.HudRendererSP()
    self.now = 100.0
    for attr in ('chestnut_state', 'jetlink_waiting'):
      self._patch(ui_state, attr, getattr(ui_state, attr))
    self._patch(hud_renderer.rl, 'get_time', lambda: self.now)
    import openpilot.selfdrive.ui.mici.onroad.hud_renderer as upstream_hud
    self.draw = mock.MagicMock()
    self._patch(upstream_hud.rl, 'draw_texture_ex', self.draw)
    self.rect = hud_renderer.rl.Rectangle(0, 0, 500, 240)

  def frames(self, state, waiting=False, n=60, dt=0.02):
    ui_state.chestnut_state, ui_state.jetlink_waiting = state, waiting
    self.draw.reset_mock()
    for _ in range(n):
      self.hud._draw_model_source(self.rect)
      self.now += dt
    return self.draw.call_args_list

  def test_active_is_upstreams_green_at_its_slot(self):
    calls = self.frames(ChestnutState.ACTIVE)
    self.assertTrue(calls)
    texture, pos = calls[-1].args[0], calls[-1].args[1]
    self.assertEqual(texture._mock_name, 'icons_mici/chestnut_green.png')
    self.assertEqual((pos.x, pos.y), (self.rect.x + 14, self.rect.y + self.rect.height - 10 - texture.height))

  def test_waiting_is_the_green_icon_dimmed_then_fades(self):
    calls = self.frames(ChestnutState.READY, waiting=True, n=60)  # 1.2 s: inside the 2.5 s window
    names = {c.args[0]._mock_name for c in calls}
    self.assertEqual(names, {'icons_mici/chestnut_green.png'})
    self.assertLessEqual(max(c.args[4].a for c in calls), int(255 * jetlink_ui.WAITING_OPACITY))
    self.assertGreater(max(c.args[4].a for c in calls), int(255 * jetlink_ui.WAITING_OPACITY) - 10)
    self.frames(ChestnutState.READY, waiting=True, n=200)  # long past the window: faded out
    self.assertEqual(self.frames(ChestnutState.READY, waiting=True, n=1), [])

  def test_ready_without_waiting_is_not_drawn(self):
    self.assertEqual(self.frames(ChestnutState.READY, waiting=False), [])

  def test_a_change_from_waiting_to_active_fades_in_again(self):
    self.frames(ChestnutState.ACTIVE, n=200)  # upstream drew green, then faded it out
    self.frames(ChestnutState.READY, waiting=True, n=200)  # waiting: the same texture, also faded out by now
    calls = self.frames(ChestnutState.ACTIVE, n=30)  # driving again: a change, so it shows again
    self.assertTrue(calls)
    self.assertEqual(calls[-1].args[0]._mock_name, 'icons_mici/chestnut_green.png')
    self.assertGreater(calls[-1].args[4].a, int(255 * 0.9))
