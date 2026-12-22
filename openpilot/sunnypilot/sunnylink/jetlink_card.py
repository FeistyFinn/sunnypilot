"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

jetlink's line on the sunnylink settings page. The JetlinkLink row (settings_ui_src/pages/developer.yaml) is read-only
there, and sunnylinkd refuses every jetlink key (jetlink_adapter.REMOTE_BLOCKED): the setting is read live, so a remote
write while driving would hand the big model back. sunnylinkd's getParamsMetadata calls inject_jetlink_card() on
every request, which replaces the row's static description with what the link is doing now:

  phase · transport · model · last drive: hand-backs (drops, lags) · reason

taken from jetlink's status snapshot (files and params only, no link IO) and its modeld record. A link left off, or on a device
that is not a comma 4 with the iOS device link set (the default, which is no one's choice there), gets a fixed line and never imports
jetlink. While hardwared holds the iOS device link off the comma's Wi-Fi, the line says held. No address is ever shown: the iOS device link names its peer by IP, and this
text goes to sunnylink's servers. A fault leaves the row's static description in place; it never reaches the page.
"""
from __future__ import annotations

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _walk_all_items

SEP = ' · '
MAX_LEN = 300

# JetlinkLink as stored (jetlink_adapter.MODES), as the row's options and the comma 4's panel name it
LABELS = {'off': 'Off', 'usb': 'USB', 'ios': 'iOS device', 'wifi': 'Wi-Fi'}

OFF_LINE = "Off. Turn it on in the comma 4's jetlink settings, while parked."
# the default choice (the iOS device link) is no one's on any other device: it reads as off there, not as a link that fails
OTHER_DEVICE_LINE = "Off. comma 4 only."
HELD_LINE = "iOS device: held: the comma's Wi-Fi uses the link's network; it resumes by itself off it"
CHECKING_LINE = "iOS device: starting: checking the comma's Wi-Fi"

# a drive's hand-backs to the small model, by jetlink's modeld record names: each one counts in exactly one of these, a
# lost link or a hand-back for lag (joining.py _demote). The record's `handovers` is not one: it also moves on every
# swap-in, and twice on a lag's hand-back, so modeld can forgive that frame's drops; this line never shows it.
COUNTERS = ('drops', 'lags')

def _label(mode: int | None) -> str:
  if mode is not None and 0 <= mode < len(jetlink_adapter.MODES):
    return LABELS[jetlink_adapter.MODES[mode]]
  return f"setting {mode}"


def last_drive() -> dict[str, int] | None:
  """The last drive's counters from jetlink's modeld record (on tmpfs, so since boot; while driving, this drive's),
  or None without a record."""
  from jetlink.comma import gadget
  record = gadget.read_record(gadget.MODELD)
  if record is None:
    return None
  counts: dict[str, int] = {}
  for key in COUNTERS:
    value = record.get(key)
    if not isinstance(value, int) or isinstance(value, bool):
      return None
    counts[key] = value
  return counts


def _model(status) -> str | None:
  """The big model: the pick once built, else the stand-in that drives meanwhile, else the pick still to build."""
  if status.ready:
    return status.model
  if status.standin:
    return f"{status.standin} (stand-in)"
  return f"{status.model} (not built yet)" if status.model else None


def card_text(params: Params | None = None) -> str:
  """The row's description: OFF_LINE for a link left off, else the live line."""
  mode = (params or Params()).get(jetlink_adapter.KEYS.link)
  on = jetlink_adapter.link_on()
  if not on and not mode:
    return OFF_LINE
  if not on and not jetlink_adapter.supported_device() and mode == jetlink_adapter.MODES.index('ios'):
    return OTHER_DEVICE_LINE
  held = jetlink_adapter.held()
  if held is not None:
    return HELD_LINE if held == 'held' else CHECKING_LINE
  if not on:
    # set, but this build will not run it (the Wi-Fi link, another device): jetlink is never asked
    return jetlink_adapter.no_address(SEP.join(filter(None, (f"{_label(mode)}: not running", jetlink_adapter.reason()))))[:MAX_LEN]

  status = jetlink_adapter.status()
  parts: list[str | None]
  if status is None:
    parts = [f"{_label(mode)}: no status"]
  else:
    parts = [status.phase, status.transport, _model(status)]
  try:
    counts = last_drive()
  except Exception:
    counts = None
  if counts is not None:
    parts.append(f"last drive: hand-backs {sum(counts.values())} (" + ", ".join(f"{key} {counts[key]}" for key in COUNTERS) + ")")
  parts.append(jetlink_adapter.reason())
  return jetlink_adapter.no_address(SEP.join(str(p) for p in parts if p))[:MAX_LEN]


def inject_jetlink_card(schema: dict) -> None:
  """Set the JetlinkLink row's description in `schema` (generate_schema()'s) to card_text(). On any fault the row
  keeps its static description and the fault is logged."""
  try:
    text = card_text()
  except Exception:
    cloudlog.exception("sunnylinkd.jetlink_card")
    return

  def visit(item: dict) -> None:
    if item.get("key") == jetlink_adapter.KEYS.link:
      item["description"] = text

  _walk_all_items(schema, visit)
