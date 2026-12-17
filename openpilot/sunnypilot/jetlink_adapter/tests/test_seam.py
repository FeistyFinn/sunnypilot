"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Where jetlink's hook lines meet this fork's processes, read off their source: importing a modeld costs tinygrad and a
vision stream, reading it costs nothing. No build: the standard library and jetlink's check kit only (plain TestCase,
no Params, no OpenpilotTestCase), so it runs on every push before any scons. TestThisSuite holds that line.

Stock modeld: jetlink's own check (check_seam: prepare() before modeld goes realtime, attach() once the small model is
built, its result run and its frame_drop_ratio written, handed_over() asked), then what check_seam does not look at:
the arguments the hooks get, and the dropped-frame warmup restarted after a hand-back. The CHESTNUT line stays
upstream's, which is safe only while chestnut_compiled() says False; the canaries below fail the sync that changes
either, so the decision is made again. modeld_v2 has no hook: a tinygrad bundle never joins.

selfdrived: jetlink's swap events raised once a tick, before the init gate, with MADS counted as in control; their
settling held as a native big model's load is; and openpilot's state machine and engageable reading the events bridge,
which carries the big model's link loss to them.

One class per file with hook lines (or none); the other processes' hook lines get classes of their own beside these,
built on the same helpers.
"""
import ast
import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

from jetlink.openpilot.testing import check_seam

ROOT = Path(__file__).resolve().parents[4]
OPENPILOT = ROOT / 'openpilot'
MODELD = OPENPILOT / 'selfdrive' / 'modeld' / 'modeld.py'
MODELD_HELPERS = OPENPILOT / 'selfdrive' / 'modeld' / 'helpers.py'
MODELD_V2 = OPENPILOT / 'sunnypilot' / 'modeld_v2' / 'modeld.py'
SELFDRIVED = OPENPILOT / 'selfdrive' / 'selfdrived' / 'selfdrived.py'
# the name the hook lines call the adapter module by: from openpilot.sunnypilot import jetlink_adapter
FACADE = 'jetlink_adapter'


# -- helpers, for every class here ------------------------------------------------

def parse(path: Path) -> ast.Module:
  return ast.parse(path.read_text(), filename=str(path))


def function(tree: ast.Module, name: str) -> ast.FunctionDef:
  """The module-level function `name`, which must be there exactly once."""
  found = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name]
  if len(found) != 1:
    raise AssertionError(f"{len(found)} module-level {name}() found, expected 1")
  return found[0]


def at(node: ast.stmt | ast.expr) -> tuple[int, int]:
  return node.lineno, node.col_offset


def calls(node: ast.AST, name: str, receiver: str | None = None) -> list[ast.Call]:
  """The calls of `name` under `node`, in source order: `receiver.name(...)`, or, with no receiver, `x.name(...)`
  for any x and a bare `name(...)`."""
  found = []
  for n in ast.walk(node):
    if not isinstance(n, ast.Call):
      continue
    func = n.func
    if isinstance(func, ast.Attribute) and func.attr == name and (receiver is None or ast.unparse(func.value) == receiver):
      found.append(n)
    elif receiver is None and isinstance(func, ast.Name) and func.id == name:
      found.append(n)
  return sorted(found, key=at)


def assignments(node: ast.AST, target: str) -> list[ast.Assign]:
  """The plain assignments under `node` with `target` (a name, `x.attr` or `a, b`) as a whole target, in source order."""
  return sorted((n for n in ast.walk(node) if isinstance(n, ast.Assign) and any(ast.unparse(t) == target for t in n.targets)), key=at)


def stores(node: ast.AST, target: str) -> list[ast.expr]:
  """Every store to `target` (a name or `x.attr`) under `node`, in source order, inside tuple targets too."""
  return sorted((n for n in ast.walk(node) if isinstance(n, ast.expr) and isinstance(getattr(n, 'ctx', None), ast.Store)
                 and ast.unparse(n) == target), key=at)


def inside(outer: ast.AST, node: ast.AST) -> bool:
  return any(n is node for n in ast.walk(outer))


def constants_assigned(body: list[ast.stmt]) -> dict[str, object]:
  """name -> constant for each `name = <constant>` or `a, b = <constant>, <constant>` among the statements of `body`."""
  found: dict[str, object] = {}
  for stmt in body:
    if not (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1):
      continue
    target, value = stmt.targets[0], stmt.value
    if isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple) and len(target.elts) == len(value.elts):
      pairs = list(zip(target.elts, value.elts, strict=True))
    else:
      pairs = [(target, value)]
    found |= {t.id: v.value for t, v in pairs if isinstance(t, ast.Name) and isinstance(v, ast.Constant)}
  return found


def constants_assigned_attrs(body: list[ast.stmt]) -> dict[str, object]:
  """`x.attr` -> constant for each `x.attr = <constant>` among the statements of `body`."""
  return {ast.unparse(s.targets[0]): s.value.value for s in body if isinstance(s, ast.Assign) and len(s.targets) == 1
          and isinstance(s.targets[0], ast.Attribute) and isinstance(s.value, ast.Constant)}


def jetlink_names(tree: ast.AST) -> list[str]:
  """Every name, attribute and import under `tree` that mentions jetlink: a hook line, whatever it calls."""
  found: set[str] = set()
  for n in ast.walk(tree):
    if isinstance(n, ast.Name):
      found.add(n.id)
    elif isinstance(n, ast.Attribute):
      found.add(n.attr)
    elif isinstance(n, ast.alias):
      found |= {n.name, n.asname or ''}
    elif isinstance(n, ast.ImportFrom):
      found.add(n.module or '')
  return sorted(f for f in found if 'jetlink' in f.lower())


# -- stock modeld -------------------------------------------------------------------

class TestStockModeld(unittest.TestCase):
  """openpilot/selfdrive/modeld/modeld.py, the one modeld with jetlink's seam."""

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.tree = parse(MODELD)
    cls.main = function(cls.tree, 'main')

  def test_the_hooks_are_where_jetlink_needs_them(self):
    self.assertEqual(check_seam(MODELD), [])

  def test_each_hook_is_the_adapters_and_called_once(self):
    imports = [n for n in ast.walk(self.tree) if isinstance(n, ast.ImportFrom) and n.module == 'openpilot.sunnypilot'
               and any(a.name == FACADE and a.asname is None for a in n.names)]
    self.assertEqual(len(imports), 1, f"modeld.py imports {FACADE} from openpilot.sunnypilot once")
    for hook in ('prepare', 'attach', 'handed_over'):
      with self.subTest(hook=hook):
        self.assertEqual(len(calls(self.main, hook, FACADE)), 1)
    # and nothing else of the adapter's: a hook line added here is added to this test too
    used = {n.attr for n in ast.walk(self.tree) if isinstance(n, ast.Attribute) and ast.unparse(n.value) == FACADE}
    self.assertEqual(used, {'prepare', 'attach', 'handed_over'})

  def test_prepare_is_told_modelds_chestnut_decision(self):
    # a fitted chestnut runs the big model itself, and jetlink's prepare() never joins for one
    (prepare,) = calls(self.main, 'prepare', FACADE)
    self.assertEqual([ast.unparse(a) for a in prepare.args], ['CHESTNUT'])
    self.assertEqual(prepare.keywords, [])
    (chestnut,) = assignments(self.main, 'CHESTNUT')
    self.assertLess(at(chestnut), at(prepare))

  def test_attach_gets_the_small_model_and_the_main_cameras_size(self):
    # the size picks the warp jetlink loads (driving_warp_<w>x<h>), the one this camera's frames need
    (attach,) = calls(self.main, 'attach', FACADE)
    self.assertEqual([ast.unparse(a) for a in attach.args], ['model', 'small_model', 'cam_w', 'cam_h'])
    self.assertEqual(attach.keywords, [])
    (size,) = assignments(self.main, '(cam_w, cam_h)')
    self.assertEqual(ast.unparse(size.value), '(vipc_client_main.width, vipc_client_main.height)')
    self.assertLess(at(size), at(attach))

  def test_the_model_hears_the_frame_drop_ratio_before_every_run(self):
    # jetlink hands a big model back when modeld falls behind it (joining.DROP_LIMIT), on this frame's ratio
    (run,) = calls(self.main, 'run', 'model')
    (written,) = assignments(self.main, 'model.frame_drop_ratio')
    self.assertEqual(ast.unparse(written.value), 'frame_drop_ratio')
    computed = [s for s in stores(self.main, 'frame_drop_ratio') if at(s) < at(run)]
    self.assertTrue(computed, "frame_drop_ratio is no longer worked out before the run")
    self.assertLess(at(computed[-1]), at(written))
    self.assertLess(at(written), at(run))

  def test_a_hand_back_restarts_the_dropped_frame_warmup(self):
    # a swap or a hand-back stalls the frame loop for a frame or two. Restarting run_count re-arms modeld's warmup,
    # which holds the dropped-frame filter at 0 (the next test), so that stall is not counted as lag, nor published:
    # this frame's frameDropPerc is 0
    (handed_over,) = calls(self.main, 'handed_over', FACADE)
    branches = [n for n in ast.walk(self.main) if isinstance(n, ast.If) and n.test is handed_over]
    self.assertEqual(len(branches), 1, f"{FACADE}.handed_over(model) is no longer the test of an if")
    branch = branches[0]
    self.assertEqual([ast.unparse(a) for a in handed_over.args], ['model'])
    self.assertEqual(constants_assigned(branch.body), {'run_count': 0, 'frame_drop_ratio': 0})
    # after the frame's run(), where a hand-back happens, and before the frame's frame_drop_ratio is published
    (run,) = calls(self.main, 'run', 'model')
    (fill,) = calls(self.main, 'fill_model_msg')
    self.assertTrue('frame_drop_ratio' in [ast.unparse(a) for a in fill.args], "fill_model_msg() no longer publishes frame_drop_ratio")
    self.assertLess(at(run), at(branch))
    self.assertLess(at(branch), at(fill))
    # and in the frame loop, every frame
    loops = [n for n in ast.walk(self.main) if isinstance(n, ast.While) and inside(n, run)]
    self.assertTrue(loops)
    self.assertTrue(all(inside(loop, branch) for loop in loops))

  def test_run_count_is_what_holds_the_dropped_frame_filter(self):
    # the reset above works only through this warmup: while run_count is low, the filter is held at 0
    warmups = [n for n in ast.walk(self.main) if isinstance(n, ast.If) and isinstance(n.test, ast.Compare)
               and ast.unparse(n.test.left) == 'run_count' and isinstance(n.test.ops[0], ast.Lt)]
    self.assertEqual(len(warmups), 1, "modeld's dropped-frame warmup on run_count changed: is the hand-back reset still right?")
    self.assertEqual(constants_assigned_attrs(warmups[0].body).get('frame_dropped_filter.x'), 0)


# -- the CHESTNUT line ----------------------------------------------------------------

class TestTheChestnutLine(unittest.TestCase):
  """modeld's CHESTNUT line stays upstream's, with no jetlink in it. That holds only while it is gated on
  chestnut_compiled() and that says False (the comma 4 runs no chestnut build): then a host on the cable can never be
  taken for a chestnut, and jetlink's prepare() hears False. If upstream turns chestnut builds back on, these fail on
  purpose, at the sync that does it: decide again whether the line needs the adapter's link_holds_port() (a host the
  link holds is a cable, not a chestnut), and whether the MADS pause for a big model's load should cover a chestnut's."""

  def test_chestnut_compiled_still_says_false(self):
    fn = function(parse(MODELD_HELPERS), 'chestnut_compiled')
    body = [s for s in fn.body if not (isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant) and isinstance(s.value.value, str))]
    self.assertEqual([ast.unparse(s) for s in body], ['return False'],
                     "upstream changed chestnut_compiled(): revisit modeld's CHESTNUT line and the MADS load pause")

  def test_the_chestnut_line_is_upstreams_and_gated_on_chestnut_compiled(self):
    (chestnut,) = assignments(function(parse(MODELD), 'main'), 'CHESTNUT')
    value = chestnut.value
    if not isinstance(value, ast.BoolOp):
      self.fail(f"CHESTNUT = {ast.unparse(value)}: no longer chestnut_compiled() and ...")
    self.assertIsInstance(value.op, ast.And)
    self.assertEqual(ast.unparse(value.values[0]), 'chestnut_compiled()')
    self.assertEqual(jetlink_names(value), [])


# -- modeld_v2 --------------------------------------------------------------------

class TestModeldV2(unittest.TestCase):
  """sunnypilot's modeld_v2 (modeld_tinygrad, which a tinygrad bundle runs instead of stock modeld) has no seam: this
  fork joins stock modeld only, and the adapter's reason() tells someone who turned the link on with such a bundle."""

  def test_it_has_no_jetlink_hook(self):
    self.assertEqual(jetlink_names(parse(MODELD_V2)), [])


# -- selfdrived --------------------------------------------------------------------

def method(tree: ast.Module, cls: str, name: str) -> ast.FunctionDef:
  """`cls.name`, which must be there exactly once."""
  (klass,) = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls]
  found = [n for n in klass.body if isinstance(n, ast.FunctionDef) and n.name == name]
  if len(found) != 1:
    raise AssertionError(f"{len(found)} {cls}.{name}() found, expected 1")
  return found[0]


class TestSelfdrived(unittest.TestCase):
  """openpilot/selfdrive/selfdrived/selfdrived.py: jetlink_events' and events_bridge's hook lines."""

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.tree = parse(SELFDRIVED)
    cls.init = method(cls.tree, 'SelfdriveD', '__init__')
    cls.update_events = method(cls.tree, 'SelfdriveD', 'update_events')

  def test_the_imports(self):
    imports = {(n.module, a.name) for n in ast.walk(self.tree) if isinstance(n, ast.ImportFrom) for a in n.names if a.asname is None}
    self.assertTrue(('openpilot.sunnypilot.selfdrive.selfdrived.jetlink_events', 'JetlinkEvents') in imports, imports)
    self.assertTrue(('openpilot.sunnypilot.selfdrive.selfdrived.events_bridge', 'OpenpilotStateEvents') in imports, imports)

  def test_the_owner_is_an_optional_process(self):
    # a dead owner costs the big model, never engagement (processNotRunning)
    (ignored,) = assignments(self.init, 'self.ignored_processes')
    unions = [n for n in ast.walk(self.init) if isinstance(n, ast.AugAssign) and ast.unparse(n.target) == 'self.ignored_processes']
    self.assertEqual([ast.unparse(n.value) for n in unions], ['JetlinkEvents.OPTIONAL_PROCESSES'])
    self.assertIsInstance(unions[0].op, ast.BitOr)
    self.assertLess(at(ignored), at(unions[0]))
    self.assertEqual(len(stores(self.tree, 'self.ignored_processes')), 2, "ignored_processes is assigned again somewhere")

  def test_the_tracker_and_the_bridge_are_built_once_over_the_lists_selfdrived_keeps(self):
    (tracker,) = assignments(self.tree, 'self.jetlink_events')
    self.assertEqual(ast.unparse(tracker.value), 'JetlinkEvents()')
    (view,) = assignments(self.tree, 'self.events_state')
    self.assertEqual(ast.unparse(view.value), 'OpenpilotStateEvents(self.events, self.events_sp)')
    self.assertTrue(inside(self.init, tracker) and inside(self.init, view))
    # the view holds the two lists: neither may be replaced after it is built
    for lst in ('self.events', 'self.events_sp'):
      with self.subTest(lst=lst):
        (built,) = stores(self.tree, lst)
        self.assertLess(at(built), at(view))

  def test_the_swap_events_are_raised_every_tick_before_the_init_gate(self):
    (update,) = calls(self.tree, 'update', 'self.jetlink_events')
    self.assertTrue(inside(self.update_events, update))
    # in control: openpilot, or MADS (paused included), the adapter's engaged() rule
    self.assertEqual([ast.unparse(a) for a in update.args], ['self.sm', 'self.enabled or self.mads.enabled', 'self.events', 'self.events_sp'])
    self.assertEqual(update.keywords, [])
    # a statement of update_events' own body, so no branch skips it
    (stmt,) = [s for s in self.update_events.body if inside(s, update)]
    assert isinstance(stmt, ast.Expr), ast.unparse(stmt)
    self.assertIs(stmt.value, update)
    # after the lists are cleared and the startup event added, before the init gate's early return
    (gate,) = [s for s in self.update_events.body if isinstance(s, ast.If) and ast.unparse(s.test) == 'not self.initialized']
    self.assertTrue(any(isinstance(n, ast.Return) for n in ast.walk(gate)))
    (startup,) = [s for s in self.update_events.body if isinstance(s, ast.If) and ast.unparse(s.test) == 'self.startup_event is not None']
    (clear_sp,) = calls(self.update_events, 'clear', 'self.events_sp')
    self.assertLess(at(clear_sp), at(stmt))
    self.assertLess(at(startup), at(stmt))
    self.assertLess(at(stmt), at(gate))
    returns = [n for n in ast.walk(self.update_events) if isinstance(n, ast.Return)]
    self.assertTrue(all(at(stmt) < at(r) for r in returns))

  def test_a_switch_settles_as_a_native_load_does(self):
    (settling,) = assignments(self.update_events, 'big_model_settling')
    value = settling.value
    assert isinstance(value, ast.BoolOp), ast.unparse(value)
    self.assertIsInstance(value.op, ast.Or)
    self.assertTrue('self.jetlink_events.settling' in [ast.unparse(v) for v in value.values], ast.unparse(value))

  def test_openpilots_state_machine_and_engageable_read_the_bridge(self):
    (update,) = calls(self.tree, 'update', 'self.state_machine')
    self.assertEqual([ast.unparse(a) for a in update.args], ['self.events_state'])
    (engageable,) = assignments(self.tree, 'ss.engageable')
    self.assertEqual(ast.unparse(engageable.value), 'not self.events_state.contains(ET.NO_ENTRY)')


# -- this suite -------------------------------------------------------------------

_PROBE = '''
import importlib, json, sys
before = set(sys.modules)
importlib.import_module(sys.argv[1])
print(json.dumps(sorted(set(sys.modules) - before)))
'''


class TestThisSuite(unittest.TestCase):
  def test_it_runs_without_a_build(self):
    # the standard library, jetlink, and the package __init__s on the way to this module: no Params, cereal or numpy,
    # which need the build (or a full environment). In a fresh interpreter, on this one's path
    name = '.'.join(Path(__file__).resolve().relative_to(ROOT).with_suffix('').parts)
    run = subprocess.run([sys.executable, '-c', _PROBE, name], capture_output=True, text=True, timeout=120, cwd=ROOT, check=False,
                         env={**os.environ, 'PYTHONPATH': os.pathsep.join(p for p in sys.path if p)})
    self.assertEqual(run.returncode, 0, run.stderr[-2000:])
    loaded = json.loads(run.stdout.strip().splitlines()[-1])
    parts = name.split('.')
    own = {'.'.join(parts[:i]) for i in range(1, len(parts) + 1)}
    self.assertTrue(name in loaded, "the probe did not import this module")
    self.assertEqual(sorted(m for m in loaded if m not in own and m.split('.')[0] not in (*sys.stdlib_module_names, 'jetlink')), [])


if __name__ == '__main__':
  unittest.main()
