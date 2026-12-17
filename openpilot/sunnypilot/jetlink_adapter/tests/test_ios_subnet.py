"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The iOS device link's network, as the adapter works it out (ios_subnet()), pinned to what jetlink's root script
really puts on the comma's USB port. hardwared and the jetlink panel refuse the iOS device link while the comma's Wi-Fi
is on this network, so a jetlink bump that moves the address or the prefix must fail here. No build: the standard
library, jetlink and the adapter module only. Also no_address(), which keeps that network's addresses (any IPv4 address)
out of what the UI and sunnylink show.
"""
import ipaddress
import re
import sys
import unittest
from pathlib import Path
from unittest import mock

import jetlink
from jetlink.transport.tcp import CABLE_ADDRESS

from openpilot.sunnypilot import jetlink_adapter

ROOT_SCRIPT = Path(jetlink.__file__).resolve().parent / 'comma' / 'jetlink-root.sh'
# RFC 5737 documentation space: never the link's network
OUTSIDE = ipaddress.ip_address('192.0.2.10')


def script_value(name: str) -> str:
  """A top-level NAME=value assignment of jetlink's root script."""
  found = re.findall(rf'^{name}=(\S+)$', ROOT_SCRIPT.read_text(), flags=re.MULTILINE)
  if len(found) != 1:
    raise AssertionError(f"{ROOT_SCRIPT.name} assigns {name} {len(found)} times")
  return found[0]


class TestTheIosSubnet(unittest.TestCase):
  def test_it_is_the_network_the_root_script_brings_up(self):
    # jetlink-root.sh net: ip addr replace "$COMMA_ADDR/$COMMA_PREFIX" on the gadget's NCM netdev
    self.assertEqual(script_value('COMMA_ADDR'), CABLE_ADDRESS)
    self.assertEqual(int(script_value('COMMA_PREFIX')), jetlink_adapter.IOS_PREFIX)
    self.assertEqual(jetlink_adapter.IOS_PREFIX, 24)
    subnet = jetlink_adapter.ios_subnet()
    self.assertEqual(subnet, ipaddress.ip_network(f'{CABLE_ADDRESS}/{jetlink_adapter.IOS_PREFIX}', strict=False))
    self.assertIsNotNone(subnet)
    assert subnet is not None
    self.assertEqual(subnet.prefixlen, 24)
    self.assertTrue(ipaddress.ip_address(CABLE_ADDRESS) in subnet)

  def test_every_address_its_dhcp_server_hands_out_is_inside(self):
    first, last, *_ = script_value('DHCP_RANGE').split(',')
    subnet = jetlink_adapter.ios_subnet()
    assert subnet is not None
    for address in (first, last):
      self.assertTrue(ipaddress.ip_address(address) in subnet, address)

  def test_inside_and_outside(self):
    subnet = jetlink_adapter.ios_subnet()
    assert subnet is not None
    self.assertTrue(subnet.network_address + 50 in subnet)
    self.assertFalse(OUTSIDE in subnet)

  def test_none_without_a_jetlink(self):
    with mock.patch.dict(sys.modules, {'jetlink.transport.tcp': None}):
      self.assertIsNone(jetlink_adapter.ios_subnet())
    self.assertIsNotNone(jetlink_adapter.ios_subnet())


class TestNoAddress(unittest.TestCase):
  """no_address(): what the UI and sunnylink show of the link, without the address the iOS device link names its peer
  by."""

  def test_an_address_goes(self):
    subnet = jetlink_adapter.ios_subnet()
    assert subnet is not None
    peer = str(subnet.network_address + 50)
    for text, expected in ((f"iOS over USB ({peer})", "iOS over USB"), (f"from {peer}:5599.", "from the host."),
                           (f"at {peer}, then", "at the host, then"), (f"{OUTSIDE} and {peer}", "the host and the host"),
                           ("Big Model (v2)", "Big Model (v2)"), ("no address here", "no address here"), ("", "")):
      with self.subTest(text=text):
        self.assertEqual(jetlink_adapter.no_address(text), expected)


if __name__ == '__main__':
  unittest.main()
