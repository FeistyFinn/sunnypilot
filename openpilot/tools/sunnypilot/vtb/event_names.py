"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Onroad event names, read from a drive's rlog without trusting that the reading tree's schema matches the one that
logged it. An rlog stores each event as its enum NUMBER; pycapnp answers `str(e.name)` with the name THIS tree's schema
gives that number, and raises (RuntimeError "Member was null") for a number this tree's schema does not have. So:

  - a drive logged by a newer tree (an event appended after this checkout) crashed every `str(e.name)` reader, and
  - a drive logged before an ordinal moved (the fork's OnroadEventSP entries are kept LAST, and a sync where upstream
    takes the same ordinal renumbers ours) would read back under the other event's name.

The readers here never raise: they take the raw number (`.raw`) and look it up. A number this tree does not name
reads as "sp<N>" / "ev<N>", except the fork's own SP ordinals (FORK_SP_ORDINALS), which fill in only where this tree's
schema has no entry at that number -- a checkout older than the fork event still reads it by name. Keep the raw
numbers next to the names in anything persisted, so a drive can be relabeled after a renumber.
"""
from __future__ import annotations

from openpilot.cereal import custom, log

# the fork's own OnroadEventSP ordinals (custom.capnp, kept last). A renumber at a sync changes the number here too
FORK_SP_ORDINALS = {"bigModelLinkLost": 26}
LINK_LOST = "bigModelLinkLost"

NATIVE_NAMES: dict[int, str] = {v: k for k, v in log.OnroadEvent.EventName.schema.enumerants.items()}
SP_NAMES: dict[int, str] = {v: k for k, v in custom.OnroadEventSP.EventName.schema.enumerants.items()}


def raw_of(enum_value) -> int:
  """The logged number of an enum field (a pycapnp _DynamicEnum, or already an int)."""
  return int(getattr(enum_value, "raw", enum_value))


def sp_name(raw: int) -> str:
  """The OnroadEventSP name for a logged number, never raising."""
  name = SP_NAMES.get(raw)
  if name is not None:
    return name
  for fork_name, fork_raw in FORK_SP_ORDINALS.items():
    if fork_raw == raw and fork_name not in SP_NAMES.values():
      return fork_name
  return f"sp{raw}"


def native_name(raw: int) -> str:
  """The OnroadEvent name for a logged number, never raising."""
  return NATIVE_NAMES.get(raw, f"ev{raw}")


def sp_events(events) -> list[tuple[int, str]]:
  """(raw, name) of each event in an onroadEventsSP.events list."""
  return [(r, sp_name(r)) for r in (raw_of(e.name) for e in events)]


def native_events(events) -> list[tuple[int, str]]:
  """(raw, name) of each event in an onroadEvents list."""
  return [(r, native_name(r)) for r in (raw_of(e.name) for e in events)]


def sp_raw_of(name: str) -> int | None:
  """The number this tree reads `name` from: its schema's, else the fork's own ordinal if no other event holds it."""
  for raw, n in SP_NAMES.items():
    if n == name:
      return raw
  raw = FORK_SP_ORDINALS.get(name)
  return raw if raw is not None and raw not in SP_NAMES else None
