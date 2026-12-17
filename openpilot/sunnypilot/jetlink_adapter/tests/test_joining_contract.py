"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/jetlink_adapter/tests/test_seam.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

jetlink's joining model held to whatever stock modeld's frame loop reads and writes on the model it runs. With the link
on, attach() hands modeld a JoiningModelState in place of its ModelState: a read it cannot answer is an AttributeError
on the frame thread, which modeld re-raises (no driving model for the drive, and only with the link on), and a write
with no setter lands on the joining model as a plain attribute it never reads. The reads and writes are found in
modeld's main() rather than kept by hand, so a sync that adds one is caught here. A read the joining model does not
define is passed on to whichever model drives: the small one here, where no link ever comes, and jetlink's
JetlinkModelState once the big model drives. That one is built only over a link, so what it answers is read off its
source. modeld is read, never imported: no build, the standard library, numpy and jetlink only (plain TestCase).
"""
import ast
import contextlib
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from jetlink.comma import gadget
from jetlink.openpilot import model_state
from jetlink.openpilot.joining import SMALL_READS, JoiningModelState
from jetlink.openpilot.model_state import JetlinkModelState

ROOT = Path(__file__).resolve().parents[4]
MODELD = ROOT / 'openpilot' / 'selfdrive' / 'modeld' / 'modeld.py'


def init_assigned(path: Path, cls: str) -> set[str]:
  """Every self.<attr> the __init__ of a class of `path` assigns: what one answers from the moment it is built."""
  node = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef) and n.name == cls)
  init = next(n for n in node.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
  return {n.attr for n in ast.walk(init) if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
          and isinstance(n.value, ast.Name) and n.value.id == 'self'}


def model_attributes(path: Path) -> tuple[set[str], set[str]]:
  """What main() reads and writes on `model`, the model the frame loop runs: every `model.<attr>` load and store,
  getattr(model, '<attr>', ...) and setattr(model, '<attr>', ...)."""
  main = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
  loads, stores = set(), set()
  for n in ast.walk(main):
    if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'model':
      (stores if isinstance(n.ctx, ast.Store) else loads).add(n.attr)
    elif (isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in ('getattr', 'setattr') and len(n.args) >= 2
          and isinstance(n.args[0], ast.Name) and n.args[0].id == 'model' and isinstance(n.args[1], ast.Constant)):
      (loads if n.func.id == 'getattr' else stores).add(n.args[1].value)
  return loads, stores


class TestStockModeldsJoiningModel(unittest.TestCase):
  @contextlib.contextmanager
  def joining(self, small):
    """A JoiningModelState over `small` whose link never comes, as attach() makes one, closed and every thread it
    started joined on the way out. Its runtime record goes to a directory of the test's own, not to jetlink's record in
    /dev/shm, which a modeld on the same machine owns, and the gadget reads no host."""
    before = set(threading.enumerate())
    stop = threading.Event()

    def connect(should_stop=None):
      stop.wait(5)
      raise ConnectionError("no link in this test")

    with tempfile.TemporaryDirectory() as tmp, mock.patch.object(gadget, 'MODELD', Path(tmp) / 'modeld.json'), \
         mock.patch.object(gadget, 'host_attached', return_value=False):
      joining = JoiningModelState(small, connect, build=None, progress=mock.MagicMock(), log=mock.MagicMock())
      try:
        yield joining
      finally:
        stop.set()
        joining.close()
        started = set(threading.enumerate()) - before
        for thread in started:
          thread.join(10)
        self.assertEqual(sorted(t.name for t in started if t.is_alive()), [])

  def test_the_loop_is_still_found(self):
    # so the checks below are not empty: this still finds what the loop does with the model, the hook line's write too
    loads, stores = model_attributes(MODELD)
    self.assertTrue('run' in loads, "main() no longer runs `model`")
    self.assertTrue('frame_drop_ratio' in stores, "main() no longer writes model.frame_drop_ratio")
    self.assertEqual(sorted(n for n in loads | stores if n.startswith('_')), [])

  def test_every_write_has_a_setter(self):
    _, stores = model_attributes(MODELD)
    for name in sorted(stores):
      with self.subTest(name=name):
        prop = getattr(JoiningModelState, name, None)
        self.assertTrue(isinstance(prop, property) and prop.fset is not None,
                        f"modeld.py writes model.{name}, which JoiningModelState keeps to itself")

  def test_every_read_is_answered(self):
    loads, _ = model_attributes(MODELD)
    small = SimpleNamespace(**dict.fromkeys(loads, 0.0))
    missing = []
    with self.joining(small) as joining:
      for name in sorted(loads):
        try:
          getattr(joining, name)
        except AttributeError:
          missing.append(name)
    self.assertEqual(missing, [], f"JoiningModelState cannot answer {missing}, which modeld.py reads")

  def test_a_read_it_cannot_answer_is_found(self):
    # the check above on a small model without one of the reads: what a read JoiningModelState passes on to the small
    # model, and the small model lacks, looks like
    loads, _ = model_attributes(MODELD)
    passed_on = sorted(n for n in loads if not hasattr(JoiningModelState, n))
    self.assertTrue(passed_on, "every read is JoiningModelState's own: nothing to check this with")
    small = SimpleNamespace(**dict.fromkeys(set(loads) - {passed_on[0]}, 0.0))
    with self.joining(small) as joining, self.assertRaises(AttributeError):
      getattr(joining, passed_on[0])

  def test_the_big_model_answers_every_read_passed_on(self):
    # The joining models above never get a link, so a read passed on goes to the small model, which answers them all.
    # Once the big model drives it goes to JetlinkModelState (joining.py: `self._active = big`), and one that model
    # lacks is the AttributeError on the frame thread. SMALL_READS stay with the small model whichever drives
    loads, _ = model_attributes(MODELD)
    passed_on = sorted(n for n in loads if not hasattr(JoiningModelState, n) and n not in SMALL_READS)
    self.assertTrue(passed_on, "JoiningModelState answers every read itself: nothing is passed on to check")
    answered = init_assigned(Path(model_state.__file__), 'JetlinkModelState')
    # the walk still finds the __init__: the joining model copies the small model's lat_delay onto the big one
    self.assertTrue('lat_delay' in answered, "JetlinkModelState's __init__ is no longer found")
    for name in passed_on:
      with self.subTest(name=name):
        self.assertTrue(name in answered or hasattr(JetlinkModelState, name),
                        f"modeld.py reads model.{name}, which JoiningModelState passes on and JetlinkModelState lacks")


if __name__ == '__main__':
  unittest.main()
