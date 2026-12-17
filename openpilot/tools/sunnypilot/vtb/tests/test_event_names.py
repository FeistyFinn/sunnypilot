"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

event_names reads onroad events by their logged number: a number this tree's schema lacks (a drive logged by a newer
tree) must never raise, and the fork's own SP ordinal fills in only where the schema has nothing at that number.
"""
import unittest
from unittest import mock

from openpilot.cereal import log, messaging
from openpilot.tools.sunnypilot.vtb import event_names


def _sp_list(raws):
  m = messaging.new_message("onroadEventsSP")
  evs = m.onroadEventsSP.init("events", len(raws))
  for i, r in enumerate(raws):
    evs[i].name = r
  return m.as_reader().onroadEventsSP.events


class TestEventNames(unittest.TestCase):
  def test_known_numbers_read_by_this_trees_schema(self):
    self.assertEqual(event_names.sp_name(1), "lkasDisable")
    self.assertEqual(event_names.native_name(log.OnroadEvent.EventName.schema.enumerants["bigModelLoading"]), "bigModelLoading")

  def test_an_unnamed_number_is_kept_and_never_raises(self):
    evs = _sp_list([999])
    with self.assertRaises(RuntimeError):     # what a plain str(e.name) reader hits
      str(evs[0].name)
    self.assertEqual(event_names.sp_events(evs), [(999, "sp999")])
    self.assertEqual(event_names.native_name(65000), "ev65000")

  def test_the_fork_ordinal_reads_by_name_on_any_tree(self):
    raw = event_names.FORK_SP_ORDINALS[event_names.LINK_LOST]
    self.assertEqual(event_names.sp_events(_sp_list([raw])), [(raw, event_names.LINK_LOST)])
    self.assertEqual(event_names.sp_raw_of(event_names.LINK_LOST), raw)

  def test_a_tree_without_the_fork_event_falls_back_to_its_ordinal(self):
    raw = event_names.FORK_SP_ORDINALS[event_names.LINK_LOST]
    without = {r: n for r, n in event_names.SP_NAMES.items() if n != event_names.LINK_LOST}
    with mock.patch.object(event_names, "SP_NAMES", without):
      self.assertEqual(event_names.sp_name(raw), event_names.LINK_LOST)
      self.assertEqual(event_names.sp_raw_of(event_names.LINK_LOST), raw)

  def test_an_ordinal_upstream_took_is_never_relabeled_as_ours(self):
    raw = event_names.FORK_SP_ORDINALS[event_names.LINK_LOST]
    taken = {**{r: n for r, n in event_names.SP_NAMES.items() if n != event_names.LINK_LOST}, raw: "upstreamsEvent"}
    with mock.patch.object(event_names, "SP_NAMES", taken):
      self.assertEqual(event_names.sp_name(raw), "upstreamsEvent")
      self.assertIsNone(event_names.sp_raw_of(event_names.LINK_LOST))   # renumbered: FORK_SP_ORDINALS must move too

  def test_raw_of_takes_an_enum_or_an_int(self):
    self.assertEqual(event_names.raw_of(_sp_list([1])[0].name), 1)
    self.assertEqual(event_names.raw_of(7), 7)


if __name__ == "__main__":
  unittest.main()
