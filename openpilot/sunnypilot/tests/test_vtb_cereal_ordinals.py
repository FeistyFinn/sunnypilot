"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The cereal ordinals this fork owns. rlogs store numbers, not names: an ordinal that moves makes every drive logged
before it read back as something else. So each one is pinned here, and changes only when upstream takes it at a sync.

When upstream appends to OnroadEventSP.EventName, its entry and ours both land after the last shared line, and the
rebase stops on a text conflict. Keep upstream's ordinal, give ours the next one (still LAST), update VTB_ORDINALS
and record the old value in VTB_RETIRED with the last vtb-port commit that wrote it. Ours must stay last: placed
anywhere else, a sync can merge cleanly into a duplicate ordinal, and pycapnp then aborts every process at import.
"""
import unittest

from openpilot.cereal import custom

# the fork's enumerants and fields -> their ordinal today
VTB_ORDINALS = {
  'bigModelLinkLost': 26,           # OnroadEventSP.EventName
  'teslaCoopSteeringInertiaJ': 6,   # CarParamsSP
  'coopSteering': 1,                # CarStateSP
}
# name -> [(old ordinal, the last vtb-port commit that logged it)]: what reads drives logged before a renumber.
# A record, not a check; e.g. {'bigModelLinkLost': [(26, '<last vtb-port sha>')]}
VTB_RETIRED: dict[str, list[tuple[int, str]]] = {}


class TestVtbCerealOrdinals(unittest.TestCase):
  def test_the_event_ordinal_is_pinned_and_last(self):
    enumerants = custom.OnroadEventSP.EventName.schema.enumerants
    self.assertEqual(enumerants['bigModelLinkLost'], VTB_ORDINALS['bigModelLinkLost'])
    # ours stays last, so an upstream append is a text conflict at the sync and never a silent duplicate
    self.assertEqual(max(enumerants.values()), enumerants['bigModelLinkLost'])
    self.assertEqual(sorted(enumerants.values()), list(range(len(enumerants))), "the event ordinals have a hole")

  def test_the_field_ordinals_are_pinned(self):
    fields = {'teslaCoopSteeringInertiaJ': custom.CarParamsSP, 'coopSteering': custom.CarStateSP}
    for name, struct in fields.items():
      with self.subTest(field=name):
        self.assertEqual(struct.schema.fields[name].proto.ordinal.explicit, VTB_ORDINALS[name])


if __name__ == '__main__':
  unittest.main()
