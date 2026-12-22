"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink on the sunnylink settings page: the read-only JetlinkLink row (developer.yaml) and the live line sunnylinkd's
getParamsMetadata puts in its description (jetlink_card.py). The line is built from jetlink's real Status type, so a
jetlink bump that renames a field fails here, and it must never carry an address: the iOS device link names its peer
by IP, and the page's metadata goes to sunnylink's servers. Needs the build (Params).
"""
import base64
import copy
import gzip
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest import mock

from jetlink.comma import gadget
from jetlink.openpilot.status import Status

from openpilot.common.params import Params, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.sunnylink import jetlink_card
from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
from openpilot.sunnypilot.sunnylink.jetlink_card import CHECKING_LINE, HELD_LINE, OFF_LINE, OTHER_DEVICE_LINE, SEP, card_text, inject_jetlink_card
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _walk_all_items, generate_schema

MICI = jetlink_adapter.SUPPORTED_MODEL
OFF, USB, IOS, WIFI = range(4)
ROOT = Path(__file__).resolve().parents[4]
IPV4 = re.compile(r'\d{1,3}(?:\.\d{1,3}){3}')
# the word for one product of supported iOS devices this fork never names in public text, and a device name
# written without its space: neither literal appears here either
NEVER = (re.compile('i' + 'pad', re.IGNORECASE), re.compile(r'comma(?=\d)', re.IGNORECASE))


def inside() -> str:
  """An address on the iOS device link's network, as the link's peer would have."""
  subnet = jetlink_adapter.ios_subnet()
  assert subnet is not None
  return str(subnet.network_address + 50)


def status(**fields) -> Status:
  """jetlink's own snapshot type, a big model driving over the iOS device link unless `fields` say otherwise."""
  base = Status(enabled=True, mode='ios', transport=f"iOS over USB ({inside()})", present=True, port='host', ready=True, reason=None,
                progress=None, model='Big Model 2', default_model='Big Model 2', running='running', active=True)
  return base._replace(**fields)


def jetlink_row(schema: dict) -> list[dict]:
  rows: list[dict] = []
  _walk_all_items(schema, lambda item: rows.append(item) if item.get("key") == jetlink_adapter.KEYS.link else None)
  return rows


def decoded_metadata() -> dict:
  return json.loads(gzip.decompress(base64.b64decode(sunnylinkd.getParamsMetadata())))


class CardTestCase(OpenpilotTestCase):
  """A params prefix of its own, a comma 4, and no hooks made, all put back afterwards (workers are reused)."""

  def setUp(self):
    super().setUp()
    for patch in (mock.patch.object(jetlink_adapter, '_hooks', None), mock.patch.object(jetlink_adapter, '_device_model', MICI)):
      patch.start()
      self.addCleanup(patch.stop)
    # hardwared has decided the link runs, unless a test says otherwise
    self.real_held = jetlink_adapter.held
    patch = mock.patch.object(jetlink_adapter, 'held', return_value=None)
    patch.start()
    self.addCleanup(patch.stop)
    self.params = Params()

  def set_link(self, mode: int) -> None:
    self.params.put(jetlink_adapter.KEYS.link, mode, block=True)

  def live(self, snapshot: Status | None, reason: str | None = None, counts: dict | None = None) -> str:
    """card_text() with the link on, jetlink answering `snapshot` and `reason`, and `counts` in its modeld record."""
    with mock.patch.object(jetlink_adapter, 'link_on', return_value=True), \
         mock.patch.object(jetlink_adapter, 'status', return_value=snapshot), \
         mock.patch.object(jetlink_adapter, 'reason', return_value=reason), \
         mock.patch.object(jetlink_card, 'last_drive', return_value=counts):
      return card_text(self.params)

  def assert_shareable(self, text: str) -> None:
    self.assertIsNone(IPV4.search(text), text)
    for pattern in NEVER:
      self.assertIsNone(pattern.search(text), text)


class TestTheLine(CardTestCase):
  def test_a_link_left_off_is_the_fixed_line_and_never_asks_jetlink(self):
    self.set_link(OFF)   # stored: unset is the iOS device link, the default
    with mock.patch.object(jetlink_adapter, 'status') as st, mock.patch.object(jetlink_card, 'last_drive') as counts:
      self.assertEqual(card_text(self.params), OFF_LINE)
    st.assert_not_called()
    counts.assert_not_called()
    self.assert_shareable(OFF_LINE)

  def test_a_link_left_off_imports_no_jetlink(self):
    # in a fresh interpreter under this test's params prefix: the card is built on every page load
    self.set_link(OFF)
    probe = '\n'.join(['import sys', 'from openpilot.sunnypilot.sunnylink.jetlink_card import card_text', 'print(repr(card_text()))',
                       'print(sorted(m for m in sys.modules if m == "jetlink" or m.startswith("jetlink.")))'])
    env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
    run = subprocess.run([sys.executable, '-c', probe], capture_output=True, text=True, env=env, cwd=ROOT, timeout=120, check=False)
    self.assertEqual(run.returncode, 0, run.stderr[-2000:])
    self.assertEqual(run.stdout.strip().splitlines()[-2:], [repr(OFF_LINE), '[]'])

  def test_the_live_line(self):
    text = self.live(status(), counts={'drops': 1, 'lags': 2})
    self.assertEqual(text, SEP.join(["active", "iOS over USB", "Big Model 2", "last drive: hand-backs 3 (drops 1, lags 2)"]))
    self.assert_shareable(text)

  def test_the_reason_and_any_address_in_it(self):
    why = f"no answer from {inside()}:5599"
    text = self.live(status(reason=why, active=False, running=None), reason=why)
    self.assertEqual(text, SEP.join(["unavailable", "iOS over USB", "Big Model 2", "no answer from the host"]))
    self.assert_shareable(text)

  def test_the_stand_in_and_a_model_still_to_build(self):
    text = self.live(status(ready=False, standin='Big Model 1', active=False, running=None, transport='USB'))
    self.assertEqual(text, SEP.join(["prepared", "USB", "Big Model 1 (stand-in)"]))
    text = self.live(status(ready=False, standin=None, active=False, running=None, transport='USB'))
    self.assertEqual(text, SEP.join(["preparing", "USB", "Big Model 2 (not built yet)"]))

  def test_no_status(self):
    self.set_link(USB)
    self.assertEqual(self.live(None, reason="jetlink failed to load"), SEP.join(["USB: no status", "jetlink failed to load"]))

  def test_a_link_this_build_refuses_says_why_and_never_asks_jetlink(self):
    # off a comma 4 reason() says nothing: the iOS device link is the default there too, which no other device runs
    cases = [(WIFI, MICI, f"Wi-Fi: not running{SEP}{jetlink_adapter.WIFI_REFUSED}"),
             (USB, 'comma tici', "USB: not running")]
    for mode, device, expected in cases:
      with self.subTest(mode=mode, device=device):
        self.set_link(mode)
        with mock.patch.object(jetlink_adapter, '_device_model', device), mock.patch.object(jetlink_adapter, 'status') as st:
          text = card_text(self.params)
        st.assert_not_called()
        self.assertEqual(text, expected)
        self.assert_shareable(text)

  def test_the_default_on_another_device_reads_as_off_not_as_a_failing_link(self):
    for device in ('comma tici', ''):
      with self.subTest(device=device):
        self.set_link(IOS)
        with mock.patch.object(jetlink_adapter, '_device_model', device), mock.patch.object(jetlink_adapter, 'status') as st:
          text = card_text(self.params)
        st.assert_not_called()
        self.assertEqual(text, OTHER_DEVICE_LINE)
        self.assertTrue('comma 4 only' in text)
        self.assert_shareable(text)

  def test_held_and_checking_lines_never_ask_jetlink(self):
    for held, expected in (('held', HELD_LINE), ('checking', CHECKING_LINE)):
      with self.subTest(held=held), mock.patch.object(jetlink_adapter, 'held', return_value=held), \
           mock.patch.object(jetlink_adapter, 'status') as st:
        self.set_link(IOS)
        text = card_text(self.params)
      st.assert_not_called()
      self.assertEqual(text, expected)
      self.assert_shareable(text)
    self.assertEqual(HELD_LINE, "iOS device: held: the comma's Wi-Fi uses the link's network; it resumes by itself off it")

  def test_held_through_the_real_adapter_keys(self):
    # no mock of held(): the choice is iOS (unset), hardwared has not decided, then holds the link off, then lets it run
    with mock.patch.object(jetlink_adapter, 'held', self.real_held):
      self.assertEqual(card_text(self.params), CHECKING_LINE)
      self.params.put(jetlink_adapter.KEYS.effective, OFF, block=True)
      self.assertEqual(card_text(self.params), HELD_LINE)

  def test_a_broken_record_drops_the_counters_only(self):
    with mock.patch.object(jetlink_adapter, 'link_on', return_value=True), \
         mock.patch.object(jetlink_adapter, 'status', return_value=status()), \
         mock.patch.object(jetlink_adapter, 'reason', return_value=None), \
         mock.patch.object(jetlink_card, 'last_drive', side_effect=OSError("tmpfs gone")):
      self.assertEqual(card_text(self.params), SEP.join(["active", "iOS over USB", "Big Model 2"]))


class TestTheModeldRecord(CardTestCase):
  def setUp(self):
    super().setUp()
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.record = Path(tmp.name) / 'modeld.json'
    patch = mock.patch.object(gadget, 'MODELD', self.record)
    patch.start()
    self.addCleanup(patch.stop)

  def test_the_counters_are_jetlinks(self):
    self.record.write_text(json.dumps({'pid': 1, 'stopping': True, 'handovers': 3, 'drops': 1, 'lags': 0, 'name': 'Big Model 2'}))
    self.assertEqual(jetlink_card.last_drive(), {'drops': 1, 'lags': 0})

  def test_handovers_are_not_hand_backs(self):
    # jetlink's `handovers` moves on every swap-in too, and twice on a lag's hand-back: a drive where the big model came
    # up once and never handed back records 1, one lag's hand-back after that 3. Only drops + lags are hand-backs.
    for handovers, drops, lags, expected in ((1, 0, 0, "hand-backs 0 (drops 0, lags 0)"), (3, 0, 1, "hand-backs 1 (drops 0, lags 1)"),
                                             (2, 1, 0, "hand-backs 1 (drops 1, lags 0)")):
      with self.subTest(handovers=handovers, drops=drops, lags=lags):
        self.record.write_text(json.dumps({'pid': 1, 'stopping': True, 'handovers': handovers, 'drops': drops, 'lags': lags}))
        with mock.patch.object(jetlink_adapter, 'link_on', return_value=True), \
             mock.patch.object(jetlink_adapter, 'status', return_value=status()), \
             mock.patch.object(jetlink_adapter, 'reason', return_value=None):
          text = card_text(self.params)
        self.assertEqual(text, SEP.join(["active", "iOS over USB", "Big Model 2", f"last drive: {expected}"]))

  def test_no_record_or_one_without_counters(self):
    self.assertIsNone(jetlink_card.last_drive())
    for record in ({'handovers': 2, 'drops': 1}, {'drops': True, 'lags': 0}, {'drops': 1, 'lags': '0'}, ['not', 'a', 'record']):
      with self.subTest(record=record):
        self.record.write_text(json.dumps(record))
        self.assertIsNone(jetlink_card.last_drive())


class TestTheInjection(CardTestCase):
  def test_it_sets_the_jetlink_rows_description_and_nothing_else(self):
    schema = generate_schema()
    before = copy.deepcopy(schema)
    (static,) = [row['description'] for row in jetlink_row(schema)]
    with mock.patch.object(jetlink_card, 'card_text', return_value="LIVE"):
      inject_jetlink_card(schema)
    (row,) = jetlink_row(schema)
    self.assertEqual(row['description'], "LIVE")
    row['description'] = static
    self.assertEqual(schema, before)

  def test_a_fault_in_the_card_keeps_the_static_line(self):
    schema = generate_schema()
    before = copy.deepcopy(schema)
    with mock.patch.object(jetlink_card, 'card_text', side_effect=RuntimeError("jetlink broke")), \
         mock.patch.object(jetlink_card, 'cloudlog') as log:
      inject_jetlink_card(schema)
    self.assertEqual(schema, before)
    log.exception.assert_called_once()

  def test_the_page_gets_the_line(self):
    self.set_link(OFF)
    (row,) = jetlink_row(decoded_metadata())
    self.assertEqual(row['description'], OFF_LINE)

  def test_a_fault_in_the_injection_never_blanks_the_page(self):
    (static,) = [row['description'] for row in jetlink_row(generate_schema())]
    with mock.patch.object(sunnylinkd, 'inject_jetlink_card', side_effect=RuntimeError("jetlink broke")), \
         mock.patch.object(sunnylinkd, 'cloudlog') as log:
      schema = decoded_metadata()
    log.exception.assert_called_once()
    self.assertTrue(schema['panels'])
    self.assertTrue('capabilities' in schema)
    (row,) = jetlink_row(schema)
    self.assertEqual(row['description'], static)


class TestTheRow(CardTestCase):
  def row(self) -> dict:
    (row,) = jetlink_row(generate_schema())
    return row

  def test_it_is_a_read_only_picker_of_the_links_this_fork_runs(self):
    row = self.row()
    self.assertEqual(row['widget'], 'multiple_button')
    self.assertIs(row['blocked'], True)
    self.assertEqual(self.params.get_type(jetlink_adapter.KEYS.link), ParamKeyType.INT)
    self.assertEqual([(o['value'], o['label']) for o in row['options']], [(OFF, 'Off'), (USB, 'USB'), (IOS, 'iOS device')])
    # the labels are the card's, and the Wi-Fi link (3) is never offered
    self.assertEqual([o['label'] for o in row['options']], [jetlink_card.LABELS[m] for m in jetlink_adapter.MODES[:3]])
    self.assertFalse(any(o['value'] == jetlink_adapter.MODES.index('wifi') for o in row['options']))

  def test_it_is_on_the_developer_pages_connectivity_section(self):
    panel = next(p for p in generate_schema()['panels'] if p['id'] == 'developer')
    section = next(s for s in panel['sections'] if s['id'] == 'connectivity')
    self.assertTrue(jetlink_adapter.KEYS.link in [i['key'] for i in section['items']])

  def test_its_text_is_the_checklist_and_shareable(self):
    row = self.row()
    self.assertEqual(row['title'], "Jetlink (big model on a USB host)")
    details = row['details']
    for needle in ("USB", "iOS device", "on screen", "TestFlight", "default", "resumes by itself", "while parked",
                   "run wide", "take over at the alert"):
      with self.subTest(needle=needle):
        self.assertTrue(needle in details, needle)
    for text in (row['title'], row['description'], details, OFF_LINE, *jetlink_card.LABELS.values()):
      self.assert_shareable(text)
