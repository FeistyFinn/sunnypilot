#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Device profiles for the VTB tooling: which comma device a command targets, and where its pulled drives live.

The facts that identify a particular device (dongle id, hostnames, ssh alias, local log root) live in a
private JSON profile file that is not part of this tree. This module is the public, stdlib-only half: it
reads that file when present and otherwise falls back to the single historical log root, so the tools
behave exactly as before when no profile exists (CI, a fresh clone).

Profile file: $VTB_DEVICES_FILE, else the first <repo>/.<dir>/vtb-devices.json (the private tooling dot-directory,
which the public mirror strips). Shape (keys starting "_" are ignored):
  {"default": "<name>",
   "devices": {"<name>": {"label": str, "model": "comma mici", "device_type": "mici", "dongle_id": str,
                          "hostname": str, "ssh_alias": str, "hosts": {"wifi": str},
                          "log_root": str, "retired": bool, "disable_updates": bool, "ui": "mici" | "big",
                          "panda_hw": str, "panda_fw": str, "agnos_target": str,
                          "param_guards": [{"param": str, "warn": [str], "refuse": [str], "home_cidr": str, "why": str}]}}}
A "retired" device keeps its log_root (its historical routes stay readable) but nothing may target it.

The identity guard: PROBE_CMD is a read-only remote probe (devicetree model, DongleId, DisableUpdates,
IsOffroad, whether openpilot's manager runs, hostname, git origin, /VERSION, wlan0's IPv4 address). Its output is
checked against the profile before any pull, param write, deploy or flash, so a stale VTB_DEVICE or a reused hotspot
IP can never reach the wrong device. A hotspot IP is an address, not an identity.

IsOffroad is only as fresh as openpilot's manager: manager clears it at start and is its only writer, so while
openpilot is down, still building or wedged the file holds the LAST session's value (usually "1"). The probe
therefore also reports manager=1/0, and the check warns when IsOffroad=1 comes from a manager that is not running.

Param guards: a profile may name params whose value says the device is in a state to be careful with, as
"param_guards": [{"param": "<Name>", "warn": [values], "refuse": [values], "home_cidr": "<CIDR>", "why": "<text>"}].
Example: {"param": "JetlinkLink", "refuse": ["3"], ...} fails the check on the refused Wi-Fi link, and
{"param": "JetlinkLinkEffective", "warn": ["2"], "home_cidr": "<the home /24>", ...} says CLASH NOW only while the iOS link
is really up on that network.
Names must match [A-Za-z0-9_]+ (they go into the remote shell command); values compare as the param file's text with
surrounding whitespace stripped. probe_cmd(dev) appends one read-only "p.<Name>=<value>" line per guard to PROBE_CMD.
The check then treats a "refuse" value as a problem and a "warn" value as a warning, worded "CLASH NOW" when wlan0's
address is inside the guard's optional home_cidr (the value clashes with the network the device is on right now).
`check --guard-fix <Name>` downgrades that one param's refusal to a warning, so the step that fixes the value can still
pass the guard. A guarded param missing from the probe (a probe made for another profile) is a problem when the guard
refuses anything, and a warning otherwise.

CLI (runnable without PYTHONPATH):
  device_profile.py default                          # default profile name
  device_profile.py get <name> <dotted.field>        # one field; exit 1 if absent
  device_profile.py host <name> [hosts-key]          # ssh target (hosts.wifi by default); refuses retired devices
  device_profile.py root <name>                      # expanded local log root
  device_profile.py roots [--device NAME] [--json]   # "<name><TAB><root>" per line, default device first
  device_profile.py probe-cmd [<name>]               # the read-only identity probe to run over ssh, with <name>'s
                                                     #   param guards (default: $VTB_DEV, else the default profile)
  device_profile.py check <name> [--offroad] [--guard-fix <Param>]...
                                                     # stdin = probe output; exit 1 on any problem
"""
from __future__ import annotations

import glob
import ipaddress
import json
import os
import re
import sys

PROFILE_ENV = "VTB_DEVICES_FILE"
DEVICE_ENV = "VTB_DEV"                        # the profile name the shell helpers target (unset = the default profile)
PROFILE_NAME = "vtb-devices.json"
FALLBACK_NAME = "default"
FALLBACK_ROOT = "~/.comma/media/0/realdata"   # openpilot's Paths.log_root on a PC; the historical single root
PARAMS_DIR = "/data/params/d"                 # the device's params store
GUARD_PREFIX = "p."                           # probe key of a guarded param: p.<Name>=<value>
_GUARD_PARAM_RE = re.compile(r"[A-Za-z0-9_]+")  # fullmatch: `$` would also accept a trailing newline
_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))

# Read-only remote probe. Never touches the git index (no status/diff), never decodes capnp.
_PROBE_FIELDS = (
  ("model", "cat /sys/firmware/devicetree/base/model 2>/dev/null | tr -d '\\000'"),
  ("dongle", "cat /data/params/d/DongleId 2>/dev/null"),
  ("disable_updates", "cat /data/params/d/DisableUpdates 2>/dev/null"),
  # The raw bytes too: $(cat) strips a trailing newline, but Params.get_bool needs the file to be exactly "1" (0x31) --
  # an `echo 1 >` write reads "1" above and still lets the updater run.
  ("disable_updates_hex", "od -An -tx1 /data/params/d/DisableUpdates 2>/dev/null | tr -d ' \\n'"),
  # IsOffroad, NOT IsOnroad: upstream removed IsOnroad (#38205), so a probe of it reads empty forever and an onroad
  # guard built on it can never trip. manager writes IsOffroad and is its only writer; it is CLEAR_ON_MANAGER_START,
  # i.e. cleared when manager STARTS, not when openpilot stops. So between boot and manager start (the whole first-boot
  # build, or an AGNOS updater wedge) the file still holds the LAST session's value, usually "1". The guard treats
  # anything but "1" as NOT offroad, and the manager field below flags a "1" that no running manager stands behind.
  ("offroad", "cat /data/params/d/IsOffroad 2>/dev/null"),
  # Whether openpilot's manager runs (launch_chffrplus.sh starts it as ./manager.py). The bracket keeps pgrep -f from
  # matching this probe's own shell, whose command line carries the pattern text but not the string it matches.
  ("manager", "pgrep -f '/[m]anager[.]py( |$)' >/dev/null && echo 1 || echo 0"),
  ("hostname", "hostname"),
  ("origin", "git -C /data/openpilot remote get-url origin 2>/dev/null"),
  ("agnos", "cat /VERSION 2>/dev/null"),
  # wlan0's first IPv4 address with its prefix ("192.0.2.10/24"), empty without one. A param guard's home_cidr compares
  # against it. `ip` only reads the interface table.
  ("wlan0", "ip -4 -o addr show dev wlan0 2>/dev/null | awk '{print $4; exit}'"),
)


def _probe_field(key: str, cmd: str) -> str:
  return f"printf '{key}=%s\\n' \"$({cmd})\""


PROBE_CMD = "; ".join(_probe_field(k, cmd) for k, cmd in _PROBE_FIELDS)


class ProfileError(Exception):
  pass


def profile_path() -> str:
  """$VTB_DEVICES_FILE, else the first repo-root dot-directory holding a profile file, else a path that does not
  exist (-> the single-root fallback)."""
  env = os.environ.get(PROFILE_ENV)
  if env:
    return env
  found = sorted(glob.glob(os.path.join(_REPO, ".*", PROFILE_NAME)))
  return found[0] if found else os.path.join(_REPO, PROFILE_NAME)


def _fallback() -> dict:
  return {"default": FALLBACK_NAME, "devices": {FALLBACK_NAME: {"label": "local log root", "log_root": FALLBACK_ROOT}}}


def load(path: str | None = None) -> dict:
  """The profile config, or the single-root fallback when the file is absent. A present but malformed
  file raises ProfileError rather than silently falling back (that would hide the device split)."""
  path = path or profile_path()
  if not os.path.exists(path):
    return _fallback()
  try:
    with open(path) as f:
      raw = json.load(f)
  except (OSError, ValueError) as e:
    raise ProfileError(f"unreadable device profile {path}: {e}") from e
  devices = {k: v for k, v in (raw.get("devices") or {}).items() if not k.startswith("_")}
  if not devices:
    raise ProfileError(f"device profile {path} defines no devices")
  default = raw.get("default") or next(iter(devices))
  if default not in devices:
    raise ProfileError(f"device profile {path}: default {default!r} is not one of {sorted(devices)}")
  return {"default": default, "devices": devices}


def default_name(cfg: dict | None = None) -> str:
  return (cfg or load())["default"]


def names(cfg: dict | None = None) -> list[str]:
  """Profile names, default first, then the rest in file order."""
  cfg = cfg or load()
  return [cfg["default"]] + [n for n in cfg["devices"] if n != cfg["default"]]


def device(name: str | None = None, cfg: dict | None = None) -> dict:
  cfg = cfg or load()
  name = name or cfg["default"]
  if name not in cfg["devices"]:
    raise ProfileError(f"unknown device {name!r} (profiles: {', '.join(names(cfg))})")
  return cfg["devices"][name]


def get(name: str | None, dotted: str, cfg: dict | None = None):
  """A (possibly nested) profile field, or None when absent."""
  obj = device(name, cfg)
  for part in dotted.split("."):
    if not isinstance(obj, dict) or part not in obj:
      return None
    obj = obj[part]
  return obj


def host(name: str | None = None, key: str = "wifi", cfg: dict | None = None) -> str:
  """The ssh target for a device. Refuses a retired device so nothing silently retargets it."""
  dev = device(name, cfg)
  if dev.get("retired"):
    raise ProfileError(f"device {name or default_name(cfg)!r} is retired: its routes stay readable, but nothing targets it")
  h = (dev.get("hosts") or {}).get(key)
  if not h:
    raise ProfileError(f"device {name or default_name(cfg)!r} has no hosts.{key}")
  return h


def log_roots(device_name: str | None = None, cfg: dict | None = None, expand: bool = False) -> dict[str, str]:
  """{profile name: log root}, default device first. device_name None or "all" = every device with a root."""
  cfg = cfg or load()
  if device_name in (None, "all"):
    wanted = names(cfg)
  else:
    device(device_name, cfg)          # validates the name
    wanted = [device_name]
  out: dict[str, str] = {}
  for n in wanted:
    root = cfg["devices"][n].get("log_root")
    if root:
      out[n] = os.path.expanduser(root) if expand else root
  return out


def roots_tuple(device_name: str | None = None, cfg: dict | None = None) -> tuple[str, ...]:
  return tuple(log_roots(device_name, cfg).values())


def device_for_path(path: str, cfg: dict | None = None) -> str | None:
  """The profile whose log root contains `path` (longest root wins), else None."""
  p = os.path.realpath(os.path.expanduser(path))
  best, best_len = None, -1
  for n, root in log_roots(None, cfg, expand=True).items():
    r = os.path.realpath(root)
    if (p == r or p.startswith(r.rstrip(os.sep) + os.sep)) and len(r) > best_len:
      best, best_len = n, len(r)
  return best


def by_dongle(dongle: str, cfg: dict | None = None) -> str | None:
  cfg = cfg or load()
  for n in names(cfg):
    if dongle and cfg["devices"][n].get("dongle_id") == dongle:
      return n
  return None


# --------------------------------------------------------------------------- identity guard
def _guard_values(where: str, raw) -> tuple[str, ...]:
  if raw is None:
    return ()
  if not isinstance(raw, list) or any(isinstance(v, bool) or not isinstance(v, (str, int)) for v in raw):
    raise ProfileError(f"{where} must be a list of strings")
  return tuple(str(v).strip() for v in raw)


def param_guards(dev: dict) -> list[dict]:
  """The profile's param_guards, validated: [{"param", "warn", "refuse", "home_cidr" (a network or None), "why"}].
  A malformed entry raises ProfileError: a guard that silently stopped applying would hide the state it exists to flag,
  and the name goes into a remote shell command."""
  raw = dev.get("param_guards")
  if raw is None:
    return []
  if not isinstance(raw, list):
    raise ProfileError("param_guards must be a list")
  guards: list[dict] = []
  for i, entry in enumerate(raw):
    where = f"param_guards[{i}]"
    if not isinstance(entry, dict):
      raise ProfileError(f"{where} must be an object")
    param = entry.get("param")
    if not isinstance(param, str) or not _GUARD_PARAM_RE.fullmatch(param):
      raise ProfileError(f"{where}: param {param!r} must match {_GUARD_PARAM_RE.pattern}")
    if any(g["param"] == param for g in guards):
      raise ProfileError(f"{where}: {param} is guarded twice")
    warn, refuse = _guard_values(f"{where}.warn", entry.get("warn")), _guard_values(f"{where}.refuse", entry.get("refuse"))
    if not warn and not refuse:
      raise ProfileError(f"{where}: {param} has no warn or refuse values")
    if set(warn) & set(refuse):
      raise ProfileError(f"{where}: {param} lists {sorted(set(warn) & set(refuse))} as both warn and refuse")
    cidr = entry.get("home_cidr")
    home = None
    if cidr is not None:
      try:
        if not isinstance(cidr, str):          # ip_network(24) would quietly mean 0.0.0.24/32
          raise ValueError("not a string")
        home = ipaddress.ip_network(cidr, strict=False)
      except ValueError as e:
        raise ProfileError(f"{where}: home_cidr {cidr!r} is not a network: {e}") from e
    why = entry.get("why") or ""
    if not isinstance(why, str):
      raise ProfileError(f"{where}: why must be a string")
    guards.append({"param": param, "warn": warn, "refuse": refuse, "home_cidr": home, "why": why})
  return guards


def probe_cmd(dev: dict | None = None) -> str:
  """PROBE_CMD plus a read-only "p.<Name>=<value>" line for each param guard of `dev` (raises ProfileError on a
  malformed guard, so an unvalidated name never reaches the shell)."""
  extra = [_probe_field(GUARD_PREFIX + g["param"], f"cat {PARAMS_DIR}/{g['param']} 2>/dev/null") for g in param_guards(dev or {})]
  return "; ".join([PROBE_CMD, *extra])


def parse_probe(text: str) -> dict[str, str]:
  """PROBE_CMD output ("key=value" lines) -> dict. Unknown/blank lines are ignored."""
  out: dict[str, str] = {}
  for line in text.splitlines():
    if "=" in line:
      k, v = line.split("=", 1)
      out[k.strip()] = v.strip().strip("\x00")
  return out


def _wlan0(probe: dict[str, str]) -> tuple[ipaddress.IPv4Interface | ipaddress.IPv6Interface | None, str]:
  """(wlan0's address or None, how to name it in a message)."""
  if "wlan0" not in probe:
    return None, "not probed"
  if not probe["wlan0"]:
    return None, "without an IPv4 address"
  try:
    addr = ipaddress.ip_interface(probe["wlan0"])
  except ValueError:
    return None, f"unreadable ({probe['wlan0']!r})"
  return addr, str(addr)


def guard_check(dev: dict, probe: dict[str, str], guard_fix=()) -> tuple[list[str], list[str]]:
  """(problems, warnings) from the profile's param guards (see the module docstring)."""
  problems: list[str] = []
  warnings: list[str] = []
  try:
    guards = param_guards(dev)
  except ProfileError as e:
    return [f"{e} -- refusing until the profile is fixed"], warnings
  fixing = set(guard_fix)
  for name in sorted(fixing - {g["param"] for g in guards}):
    warnings.append(f"--guard-fix {name}: this profile guards no such param, so there is nothing to downgrade")
  wlan, wlan_text = _wlan0(probe)
  for g in guards:
    param, home = g["param"], g["home_cidr"]
    why = f" -- {g['why']}" if g["why"] else ""
    value = probe.get(GUARD_PREFIX + param)
    if value is None:
      msg = f"{param} is guarded but was not probed (a probe made for another profile? run `probe-cmd <name>` for this one){why}"
      (problems if g["refuse"] and param not in fixing else warnings).append(msg)
    elif value in g["refuse"]:
      msg = f"{param}={value!r} is a refused value{why}"
      if param in fixing:
        warnings.append(f"{msg} (allowed by --guard-fix {param}, so the step that fixes it can run)")
      else:
        problems.append(f"{msg}. Fix it first; pass --guard-fix {param} only to the step that fixes it")
    elif value in g["warn"]:
      if home is not None and wlan is not None and wlan.ip in home:
        warnings.append(f"CLASH NOW: {param}={value!r} while wlan0 ({wlan_text}) is inside home_cidr {home}{why}")
      elif home is not None:
        warnings.append(f"{param}={value!r}{why} (it clashes while wlan0 is inside home_cidr {home}; wlan0 is {wlan_text})")
      else:
        warnings.append(f"{param}={value!r}{why}")
  return problems, warnings


def identity_check(dev: dict, probe: dict[str, str], require_offroad: bool = False, guard_fix=()) -> tuple[list[str], list[str]]:
  """(problems, warnings) for a probe against one profile. Any problem means: do NOT act on this device.
  guard_fix: param names whose guard refusal is downgraded to a warning (the step that fixes the value)."""
  problems: list[str] = []
  warnings: list[str] = []
  if dev.get("retired"):
    problems.append("this profile is retired; nothing may target it")
  if not probe:
    problems.append("empty probe output (device unreachable, or not a comma device)")
    return problems, warnings
  if not dev.get("model") and not dev.get("dongle_id"):
    # Fail CLOSED: with no identity on file (profile file missing -> the log-root-only fallback, or a profile
    # without model/dongle) nothing below would compare, and ANY device answering the address would pass.
    problems.append("the profile has no identity on file (no model or dongle_id -- device profile file missing?): " +
                    "refusing to act on an unverified device")
  want_model, got_model = dev.get("model"), probe.get("model", "")
  if want_model and got_model != want_model:
    problems.append(f"devicetree model is {got_model!r}, the profile expects {want_model!r}: wrong device")
  want_dongle, got_dongle = dev.get("dongle_id"), probe.get("dongle", "")
  if want_dongle and got_dongle != want_dongle:
    problems.append(f"DongleId is {got_dongle or '<unset>'!r}, the profile expects {want_dongle!r}: wrong device")
  if dev.get("disable_updates"):
    if probe.get("disable_updates", "") != "1":
      problems.append(f"DisableUpdates is {probe.get('disable_updates') or '<unset>'!r}, expected '1' (a sunnylink restore " +
                      "may have cleared it; the stock updater would then swap a finalized tree in at the next boot). " +
                      "Re-set it offroad: printf 1 > /data/params/d/DisableUpdates")
    elif probe.get("disable_updates_hex", "") != "31":
      problems.append(f"DisableUpdates file is not exactly '1' (raw bytes {probe.get('disable_updates_hex') or '<unread>'!r}, " +
                      "expected '31'; e.g. `echo 1 >` adds a newline, which Params.get_bool reads as False). " +
                      "Re-write it offroad: printf 1 > /data/params/d/DisableUpdates")
  if require_offroad and probe.get("offroad", "") != "1":
    problems.append(f"device is not confirmed OFFROAD (IsOffroad={probe.get('offroad') or '<unset>'!r}, expected '1'): wait " +
                    "before any write, pull, panda query or reboot. Manager clears IsOffroad when it starts and writes it " +
                    "again right after, so it is unset only for that moment; while openpilot is down or still building " +
                    "it holds the LAST session's value. With gear-based ignition offroad = Park AND unbuckle the seatbelt " +
                    "or open a door -- Park alone while belted stays onroad" +
                    (". openpilot's manager is NOT running, so this value is stale and cannot change until openpilot " +
                     "runs again" if probe.get("manager") == "0" else ""))
  if probe.get("offroad", "") == "1" and probe.get("manager") == "0":
    warnings.append("IsOffroad=1 but openpilot's manager is not running, so that value is the LAST session's (stale): " +
                    "openpilot is down, still building, or wedged (e.g. an AGNOS updater prompt). It does not prove the " +
                    "car is parked -- confirm P with the seatbelt unbuckled or a door open before acting")
  want_host = dev.get("hostname")
  if want_host and probe.get("hostname") and probe["hostname"] != want_host:
    warnings.append(f"hostname is {probe['hostname']!r}, the profile records {want_host!r}")
  guard_problems, guard_warnings = guard_check(dev, probe, guard_fix)
  return problems + guard_problems, warnings + guard_warnings


def _print_roots(args: list[str]) -> int:
  dev = None
  if "--device" in args:
    i = args.index("--device")
    dev = args[i + 1] if i + 1 < len(args) else None
  roots = log_roots(dev, expand=False)
  if "--json" in args:
    print(json.dumps([{"device": n, "root": r} for n, r in roots.items()]))
  else:
    for n, r in roots.items():
      print(f"{n}\t{r}")
  return 0


def _probe_cmd_for(name: str | None) -> str:
  """The probe for `name` (default: $VTB_DEV, else the default profile). Never fails: callers run
  `ssh host "$(device_profile.py probe-cmd)"`, and an empty command there opens a remote login shell instead of probing.
  On a profile error it prints the probe without param guards; `check` then flags the guards it could not read."""
  try:
    return probe_cmd(device(name or os.environ.get(DEVICE_ENV) or None))
  except ProfileError as e:
    print(f"device_profile: {e} -- printing the probe without param guards", file=sys.stderr)
    return PROBE_CMD


def _check_args(args: list[str]) -> tuple[bool, list[str]] | None:
  """check's options after <name>: (--offroad given, --guard-fix params), or None on anything else. Strict on purpose:
  a mistyped --offroad that was ignored would let a guarded step run while the car is onroad."""
  offroad, fix = False, []
  i = 0
  while i < len(args):
    if args[i] == "--offroad":
      offroad = True
    elif args[i] == "--guard-fix" and i + 1 < len(args) and _GUARD_PARAM_RE.fullmatch(args[i + 1]):
      fix.append(args[i + 1])
      i += 1
    else:
      return None
    i += 1
  return offroad, fix


def _main(argv: list[str]) -> int:
  cmd = argv[1] if len(argv) > 1 else ""
  args = argv[2:]
  try:
    if cmd == "default":
      print(default_name())
    elif cmd == "get" and len(args) == 2:
      v = get(args[0], args[1])
      if v is None:
        print(f"device_profile: {args[0]} has no field {args[1]!r}", file=sys.stderr)
        return 1
      print(json.dumps(v) if isinstance(v, (dict, list, bool)) else v)
    elif cmd == "host" and args:
      print(host(args[0], args[1] if len(args) > 1 else "wifi"))
    elif cmd == "root" and args:
      r = log_roots(args[0], expand=True).get(args[0])
      if not r:
        print(f"device_profile: {args[0]} has no log_root", file=sys.stderr)
        return 1
      print(r)
    elif cmd == "roots":
      return _print_roots(args)
    elif cmd == "probe-cmd" and len(args) <= 1:
      print(_probe_cmd_for(args[0] if args else None))
    elif cmd == "check" and args and (opts := _check_args(args[1:])) is not None:
      name = args[0]
      dev = device(name)
      probe = parse_probe(sys.stdin.read())
      problems, warnings = identity_check(dev, probe, require_offroad=opts[0], guard_fix=opts[1])
      for w in warnings:
        print(f"  warn: {w}", file=sys.stderr)
      if problems:
        print(f"✗ {name}: identity check FAILED -- refusing to act", file=sys.stderr)
        for p in problems:
          print(f"  - {p}", file=sys.stderr)
        return 1
      dongle = "dongle ok" if dev.get("dongle_id") else "dongle not on file"
      guarded = "".join(f" {g['param']}={probe.get(GUARD_PREFIX + g['param'], '?') or '-'}" for g in param_guards(dev))
      print(f"✓ {name} ({dev.get('label', name)}): model={probe.get('model')!r} {dongle} " +
            f"DisableUpdates={probe.get('disable_updates') or '-'} offroad={probe.get('offroad') or '-'} " +
            f"manager={probe.get('manager') or '?'} " +
            f"AGNOS={probe.get('agnos') or '?'} origin={probe.get('origin') or '?'}" + guarded)
    else:
      print("usage: device_profile.py {default | get <name> <field> | host <name> [key] | root <name> | " +
            "roots [--device NAME] [--json] | probe-cmd [<name>] | check <name> [--offroad] [--guard-fix <Param>]...}",
            file=sys.stderr)
      return 2
  except ProfileError as e:
    print(f"device_profile: {e}", file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  raise SystemExit(_main(sys.argv))
