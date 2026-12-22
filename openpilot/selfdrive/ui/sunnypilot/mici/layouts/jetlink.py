"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The comma 4 (mici) jetlink panel: what the link is doing, and the one place on the device to turn it on or off. jetlink
runs openpilot's big driving model on a USB-attached host: a Mac or other computer over USB (JetlinkLink 1), or a
supported iOS device over its own link on the same cable (2, the default). The Wi-Fi link (3) is refused by this
fork, so it is never offered and a stored 3 reads as off.

The picker is a radio list, offroad-locked, as the Tesla finger-minimum picker (tesla.py): a tap-to-cycle toggle would
pass through the iOS device link on the way from USB to off. The iOS device link sits behind a confirm page that says
what it does to the network, and is accepted on any Wi-Fi: the choice is the owner's, and while the comma's Wi-Fi uses
that link's network hardwared holds the link off by itself (the status card says held) and releases it once off that
Wi-Fi. On any device but a comma 4 the panel says so and has no picker. The status shown is jetlink_ui's snapshot, read
off the UI thread; nothing here reads params per frame. The picker and the link button re-read JetlinkLink when that
snapshot shows it changed (an ssh write).
"""
import time
from collections.abc import Callable

from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigToggle, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationCircleButton
from openpilot.selfdrive.ui.sunnypilot import jetlink_ui
from openpilot.selfdrive.ui.sunnypilot.jetlink_ui import IOS, OFF, USB, WIFI, Snapshot
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot import jetlink_adapter
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

LINK_PARAM = jetlink_adapter.KEYS.link

# JetlinkLink ordinal -> label: the picker writes these keys, never a list position. 3 (Wi-Fi) is never offered
LINK_LABELS = {
  IOS: "iOS device",
  USB: "usb",
  OFF: "off",
}

OFFROAD_NOTE = "Park and turn the car off to change it."
LINK_DESC = ("Runs openpilot's big driving model on a host plugged into this device's USB port: a Mac or other computer " +
             "(USB), or a supported iOS device running the jetlink app (iOS device, the default). The small model drives until " +
             "the big one is ready. The link holds the USB port, so ADB is turned off: pick off to use ADB. " + OFFROAD_NOTE)
# A card (GreyBigButton) holds one line of title and two of text, or four lines of text alone, at about 23 characters
# a line; longer text is cut off. The texts below are sized to that.
IOS_APP_TEXT = "Keep the jetlink app on screen and the iOS device unlocked while you drive."
IOS_NETWORK_TEXT = "The iOS device link puts a small private network on the USB cable."
IOS_WAIT_TEXT = "On a Wi-Fi using that network, the link waits while parked and resumes once off it."
IOS_LOSS_TEXT = "If the link drops while engaged, sunnypilot alerts and disengages."
DEVICE_ONLY_TEXT = "jetlink runs on the comma 4 only in this build"
HELD_TEXT = "This Wi-Fi uses the iOS link's addresses. It resumes by itself once off it."
READY_HINT_TEXT = "big model ready: MADS off/on to switch"
NO_ANSWER_TEXT = "plugged in, no answer: open Jetlink on the host"
NOT_INSTALLED_TEXT = "jetlink is not installed"

# jetlink's Status.phase (jetlink.openpilot.status PHASES) -> the status card's title, one line; a phase jetlink adds
# later shows as it is named
PHASE_LABELS = {
  'unavailable': "unavailable",
  'off': "off",
  'active': "big model on",
  'waiting': "ready to switch",
  'reconnecting': "reconnecting",
  'failed': "failed",
  'preparing': "preparing",
  'connecting': "connecting",
  'prepared': "ready",
}


def read_link_choice(params: Params) -> int:
  """The picker's selection: JetlinkLink as stored if it is one the picker offers, else off (a stored 3, which this
  fork never runs, reads as off)."""
  link = jetlink_ui.read_link(params)
  return link if link in LINK_LABELS else OFF


def jetlink_offered() -> bool:
  """Is the jetlink settings button shown? Always while a link is set (its off switch must stay reachable), else
  unless a chestnut is fitted: that runs the big model itself."""
  return jetlink_ui.cache().get().link != OFF or not ui_state.chestnut_present


def status_lines(snap: Snapshot) -> tuple[str, str]:
  """(title, text) for the status card. Never an address: the link is named from the setting, not jetlink's
  transport, which names the iOS device's address."""
  if snap.held == 'held':
    return tr("held"), tr("iOS device, resumes\noff this Wi-Fi")
  if snap.held == 'checking':
    return tr("starting"), tr("iOS device, checking\nthe Wi-Fi")
  if snap.link == OFF:
    return tr("off"), tr("the small model drives")
  if snap.link == WIFI:
    return tr("off"), tr("the Wi-Fi link is not supported")
  label = tr(LINK_LABELS[snap.link])
  if snap.status is None:
    return tr("unavailable"), label
  # a reason of this fork's (a custom driving model) is not jetlink's, whose phase would still read ready
  title = tr("unavailable") if snap.reason else tr(PHASE_LABELS.get(snap.phase, snap.phase))
  host = tr("host connected") if snap.present else tr("no host")
  return title, f"{label}, {host}"


def note_text(snap: Snapshot, unanswered: bool = False) -> str:
  """The card after the status: why the iOS device link is held, why the link cannot run (stripped of any address by
  jetlink_ui), that a host on the port has not been answered (`unanswered`: jetlink_ui.AnswerTimer says so), or what to
  do while the big model waits; '' for none."""
  if snap.link not in (USB, IOS):
    return ""
  if snap.held == 'held':
    return tr(HELD_TEXT)
  if snap.held == 'checking':
    return ""
  if snap.reason:
    return snap.reason
  if snap.status is None:
    return tr(NOT_INSTALLED_TEXT)
  if unanswered:
    return tr(NO_ANSWER_TEXT)
  if snap.phase == 'waiting':
    return tr(READY_HINT_TEXT)
  return ""


class IosLinkConfirmPage(NavScroller):
  """What the iOS device link does, before it is turned on (upstream's AlphaLongConfirmPage pattern)."""

  def __init__(self, on_confirm: Callable[[], None]):
    super().__init__()
    self.on_confirm = on_confirm
    accept = BigConfirmationCircleButton(tr("use iOS\ndevice link"), gui_app.texture("icons_mici/setup/driver_monitoring/dm_check.png", 64, 64),
                                         lambda: self.dismiss(self.on_confirm))
    self._scroller.add_widgets([
      GreyBigButton(tr("iOS device link"), tr("scroll to continue"), gui_app.texture("icons_mici/setup/warning.png", 64, 64)),
      GreyBigButton("", tr(IOS_APP_TEXT)),
      GreyBigButton("", tr(IOS_NETWORK_TEXT)),
      GreyBigButton("", tr(IOS_WAIT_TEXT)),
      GreyBigButton("", tr(IOS_LOSS_TEXT)),
      accept,
    ])


class JetlinkLinkPickerMici(NavScroller):
  """Radio list of links, offroad-locked. The iOS device link needs its confirm page."""

  def __init__(self, params: Params):
    super().__init__()
    self._params = params
    self.selected = read_link_choice(params)
    self._seen_link: int | None = None  # JetlinkLink as jetlink_ui's cache last had it, for follow()

    # GreyBigButton leaves line breaks to the caller: the first line must clear the icon (top right)
    header = GreyBigButton(tr("jetlink link"), tr("usb: a Mac or PC\niOS device: its app"),
                           gui_app.texture("icons_mici/setup/green_info.png", 64, 64))
    self.options: dict[int, BigToggle] = {}
    for link, label in LINK_LABELS.items():
      option = BigToggle(tr(label), "", toggle_callback=lambda _checked, o=link: self._on_tap(o))
      option.set_enabled(lambda: ui_state.is_offroad())
      self.options[link] = option
    self._scroller.add_widgets([header, *self.options.values()])
    self._sync()

  def show_event(self):
    super().show_event()
    self.refresh()

  def _update_state(self):
    super()._update_state()
    self.follow(jetlink_ui.cache().get().link)

  def refresh(self) -> None:
    self.selected = read_link_choice(self._params)
    self._sync()

  def follow(self, link: int) -> None:
    """Re-read the setting when jetlink_ui's cache sees JetlinkLink change while the panel is open (an ssh write): one
    param read per change, none per frame. The cache only says when:
    the selection is the param's, so a tap the cache has not caught up with yet is never undone."""
    if link != self._seen_link:
      self._seen_link = link
      self.refresh()

  def _sync(self) -> None:
    for link, option in self.options.items():
      option.set_checked(link == self.selected)

  def _on_tap(self, link: int) -> None:
    if link == IOS and self.selected != IOS and ui_state.is_offroad():
      gui_app.push_widget(IosLinkConfirmPage(lambda: self._select(IOS)))
      self._sync()  # BigToggle already flipped its own pill; nothing is selected until the confirm page says so
      return
    self._select(link)

  def _select(self, link: int) -> None:
    # Re-checked here, not only via set_enabled: the car can start while the confirm page is open
    if ui_state.is_offroad() and link in LINK_LABELS:
      self._params.put(LINK_PARAM, int(link), block=True)
      self.selected = link
    self._sync()


class JetlinkLayoutMici(NavScroller):
  def __init__(self, params: Params | None = None, clock: Callable[[], float] = time.monotonic):
    super().__init__()
    self._params = params if params is not None else Params()
    self._clock = clock  # the frame time hint 2's timer counts on
    self._answer = jetlink_ui.AnswerTimer()
    self._unanswered = False
    self._shown: Snapshot | None = None
    icon = gui_app.texture("icons_mici/chestnut.png", 68, 40)

    if not jetlink_adapter.supported_device():
      self.picker: JetlinkLinkPickerMici | None = None
      self._status_card = GreyBigButton("", tr(DEVICE_ONLY_TEXT), icon)
      self._scroller.add_widgets([self._status_card])
      return

    self._status_card = GreyBigButton(tr("off"), tr("the small model drives"), icon)
    self._note_card = GreyBigButton("", "")  # no title: four lines for a reason
    self._note_card.set_visible(lambda: bool(self._note_card.value))
    self._model_card = GreyBigButton(tr("big model"), "")
    self._model_card.set_visible(lambda: bool(self._model_card.value))

    picker = self.picker = JetlinkLinkPickerMici(self._params)
    self._link_btn = BigButton(tr("link"), tr(LINK_LABELS[picker.selected]), description=tr(LINK_DESC))
    self._link_btn.set_click_callback(lambda: gui_app.push_widget(picker))
    self._link_btn.set_enabled(lambda: ui_state.is_offroad())

    self._scroller.add_widgets([self._status_card, self._note_card, self._link_btn, self._model_card])
    self.sync_status()

  def show_event(self):
    super().show_event()
    # mirror outside changes (ssh) each time the panel opens
    if self.picker is not None:
      self.picker.refresh()
    self._shown = None

  def _update_state(self):
    super()._update_state()
    self.sync_status()

  def sync_status(self) -> None:
    """The cards from the snapshot, only when the snapshot changes; the link button from the picker's memory, which
    follows a JetlinkLink change the snapshot shows."""
    if self.picker is None:
      return
    snap = jetlink_ui.cache().get()
    self.picker.follow(snap.link)
    label = tr(LINK_LABELS[self.picker.selected])
    if label != self._link_btn.value:
      self._link_btn.set_value(label)
    unanswered = self._answer.update(snap, self._clock())
    if snap is self._shown and unanswered == self._unanswered:
      return
    self._shown = snap
    self._unanswered = unanswered
    title, text = status_lines(snap)
    self._status_card.set_text(title)
    self._status_card.set_value(text)
    self._note_card.set_value(note_text(snap, unanswered))
    self._model_card.set_value((snap.model or "") if snap.status is not None else "")
