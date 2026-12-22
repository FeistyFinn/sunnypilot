"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/jetlink_adapter/tests/test_adapter.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

The adapter's fallback, with no build: every hook answers as the link off when jetlink is missing, an empty checkout,
too old, or of another API, held to jetlink's own Off by jetlink's check_fallback. The standard library, jetlink and
the adapter module only (plain TestCase, no Params, no OpenpilotTestCase), so it runs on every push without scons, and
in a bare environment with numpy alone. The params store is a temporary directory of this test's own.
"""
import importlib.machinery
import importlib.util
import inspect
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import jetlink
from jetlink.openpilot import hooks as jl_hooks
from jetlink.openpilot.testing import HOOK_CALLS, RecordingLog, check_fallback

from openpilot.sunnypilot import jetlink_adapter

ROOT = Path(__file__).resolve().parents[4]
MICI = jetlink_adapter.SUPPORTED_MODEL
OTHER_DEVICE = 'comma tici'


class FallbackTestCase(unittest.TestCase):
  """A params store of the test's own, read as files, this process's hooks made afresh, and the device a comma 4
  unless a test says otherwise; all of it put back afterwards, as the runner reuses its workers."""

  def setUp(self):
    super().setUp()
    store = tempfile.TemporaryDirectory()
    self.addCleanup(store.cleanup)
    self.params_dir = Path(store.name) / 'd'
    self.params_dir.mkdir()
    for patch in (mock.patch.dict(os.environ, {'PARAMS_ROOT': store.name, 'OPENPILOT_PREFIX': 'd'}),
                  mock.patch.object(jetlink_adapter, '_hooks', None),
                  mock.patch.object(jetlink_adapter, '_device_model', MICI),
                  # this suite never builds a model manager: a model other than the default is test_adapter's
                  mock.patch.object(jetlink_adapter, '_custom_model_selected', return_value=False),
                  mock.patch.object(jetlink_adapter, '_cloudlog', return_value=RecordingLog())):
      patch.start()
      self.addCleanup(patch.stop)
    self.assertEqual(jetlink_adapter._params_dir(), self.params_dir)

  def set_link(self, value) -> None:
    # the owner's choice, as params.cc stores an INT: its decimal text
    (self.params_dir / jetlink_adapter.KEYS.link).write_bytes(str(value).encode())

  def set_effective(self, value) -> None:
    # what jetlink runs, as hardwared writes it; None is unset (undecided)
    path = self.params_dir / jetlink_adapter.KEYS.effective
    if value is None:
      path.unlink(missing_ok=True)
    else:
      path.write_bytes(str(value).encode())

  def fresh_hooks(self):
    jetlink_adapter._hooks = None   # setUp's patch puts the worker's own back
    return jetlink_adapter.hooks()


class TestTheJetlinkUnderTest(FallbackTestCase):
  def test_it_is_the_pinned_submodule(self):
    # check_fallback holds the fork's hooks to this jetlink's Off: a jetlink from anywhere else tests nothing of ours
    self.assertTrue(Path(jetlink.__file__).resolve().is_relative_to(ROOT / 'jetlink_repo'), jetlink.__file__)
    self.assertIsInstance(self.fresh_hooks(), jl_hooks.Hooks)

  def test_every_hook_the_lines_call_is_one_jetlink_checks(self):
    self.assertLessEqual(set(jetlink_adapter.HOOK_NAMES), set(HOOK_CALLS))
    self.assertEqual(len(jetlink_adapter.HOOK_NAMES), 8)
    for name in jetlink_adapter.HOOK_NAMES:
      self.assertEqual(getattr(jetlink_adapter, name).__name__, name)


class TestTheFallback(FallbackTestCase):
  def test_every_hook_answers_as_the_link_off(self):
    for device in (MICI, OTHER_DEVICE):
      for value in (0, 1, 2, 3, 9):
        with self.subTest(device=device, link=value), mock.patch.object(jetlink_adapter, '_device_model', device):
          self.set_link(value)
          self.assertEqual(check_fallback(jetlink_adapter._Off('why'), jetlink_adapter.HOOK_NAMES, link_on=jetlink_adapter.link_on), [])
          self.assertEqual(check_fallback(jetlink_adapter._Off(), jetlink_adapter.HOOK_NAMES, link_on=jetlink_adapter.link_on), [])

  def test_the_check_catches_a_hook_that_does_not(self):
    # so the check above is not empty: a fallback that would start jetlinkd, or join modeld, is named
    class Wrong(jetlink_adapter._Off):
      ANSWERS = {**jetlink_adapter._Off.ANSWERS, 'should_run': True, 'prepare': True}
    problems = check_fallback(Wrong(), jetlink_adapter.HOOK_NAMES, link_on=jetlink_adapter.link_on)
    self.assertEqual(len(problems), 3, problems)   # should_run once, prepare for each of its two argument lists
    self.assertTrue(all(p.startswith(('should_run()', 'prepare()')) for p in problems), problems)

  def test_the_reason_is_told_only_to_someone_who_turned_the_link_on(self):
    off = jetlink_adapter._Off('why')
    for value, told in ((0, None), (1, 'why'), (2, 'why'), (3, None), (9, None)):
      with self.subTest(link=value):
        self.set_link(value)
        self.assertEqual(off.reason(), told)
    for value in (1, 2):
      self.set_link(value)
      with mock.patch.object(jetlink_adapter, '_device_model', OTHER_DEVICE):
        self.assertIsNone(off.reason())
        self.assertIsNone(jetlink_adapter.reason())

  def test_the_module_hooks_call_this_processes_hooks(self):
    jetlink_adapter._hooks = jetlink_adapter._Off('why')
    # the iOS device link (the default) chosen and released by hardwared: the hooks alone answer
    self.set_link(2)
    self.set_effective(2)
    self.assertIs(jetlink_adapter.link_on(), True)
    model = object()
    self.assertIs(jetlink_adapter.should_run(True, None, None), False)
    self.assertIs(jetlink_adapter.should_run(False, None, None), False)
    self.assertIsNone(jetlink_adapter.status())
    self.assertIs(jetlink_adapter.prepare(False), False)
    self.assertIs(jetlink_adapter.attach(model, object(), 1, 1), model)
    self.assertIs(jetlink_adapter.handed_over(model), False)
    self.assertIs(jetlink_adapter.shutdown_step(True, 'test'), True)
    self.assertIs(jetlink_adapter.shutdown_step(False, 'test'), False)
    self.assertIsNone(jetlink_adapter.swap_events(0.01))

  def test_the_module_hooks_take_jetlinks_keywords(self):
    # a hook line may name its arguments, by jetlink's own names: its seam check accepts attach(model, small=...,
    # cam_w=..., cam_h=...). Each of check_fallback's calls again with every argument by name, through the module
    jetlink_adapter._hooks = jetlink_adapter._Off('why')
    model = object()
    self.assertIs(jetlink_adapter.attach(model, small=object(), cam_w=1928, cam_h=1208), model)
    self.assertIs(jetlink_adapter.shutdown_step(True, reason='x'), True)
    self.assertIs(jetlink_adapter.shutdown_step(False, reason='x'), False)
    calls = 0
    for name in jetlink_adapter.HOOK_NAMES:
      signature = inspect.signature(getattr(jl_hooks.Hooks, name))
      for args in HOOK_CALLS[name]:
        with self.subTest(hook=name, args=args):
          by_name = dict(signature.bind(None, *args).arguments)
          by_name.pop('self')
          self.assertEqual(len(by_name), len(args))
          positional, keyword = getattr(jetlink_adapter, name)(*args), getattr(jetlink_adapter, name)(**by_name)
          if any(positional is a for a in args):
            self.assertIs(keyword, positional)
          else:
            self.assertEqual(keyword, positional)
          calls += 1
    self.assertEqual(calls, sum(len(HOOK_CALLS[name]) for name in jetlink_adapter.HOOK_NAMES))
    self.assertGreaterEqual(calls, 10)


class TestWithoutAUsableJetlink(FallbackTestCase):
  """The fork's guard: no checkout, an empty one, a jetlink too old to have the hooks, or one of another API. A
  jetlink that binds and then fails is jetlink's to answer for (its tests/openpilot/test_hooks.py)."""

  def made_under(self, context):
    """This process's hooks, made under `context` (which breaks jetlink) and kept after it: the guard runs once."""
    with context:
      made = self.fresh_hooks()
    self.assertIs(jetlink_adapter.hooks(), made, 'made once per process')
    return made

  def assert_off(self, made, why: str) -> None:
    self.assertIs(type(made), jetlink_adapter._Off)
    self.assertEqual(made.why, why)
    for value in (1, 2):
      # whatever hardwared decided: undecided, held, or the link: manager never starts jetlinkd for it
      for effective in (None, 0, value):
        with self.subTest(link=value, effective=effective):
          self.set_link(value)
          self.set_effective(effective)
          self.assertEqual(jetlink_adapter.reason(), why or None)
          self.assertEqual(check_fallback(made, jetlink_adapter.HOOK_NAMES, link_on=jetlink_adapter.link_on), [])
          self.assertIs(jetlink_adapter.should_run(False, None, None), False)
          self.assertIs(jetlink_adapter.should_run(True, None, None), False)
    # nobody who left the link off is told
    self.set_link(0)
    self.assertIsNone(jetlink_adapter.reason())

  def test_no_checkout(self):
    self.assert_off(self.made_under(mock.patch.dict(sys.modules, {'jetlink': None})), '')
    self.assertEqual(jetlink_adapter._cloudlog().records, [], 'a missing jetlink is not an error')

  def test_an_empty_checkout(self):
    # an empty jetlink_repo, which Python takes for a namespace package: no __file__
    with tempfile.TemporaryDirectory() as empty:
      spec = importlib.machinery.ModuleSpec('jetlink', None, is_package=True)
      spec.submodule_search_locations = [empty]
      namespace = importlib.util.module_from_spec(spec)
      self.assertIsNone(getattr(namespace, '__file__', None))
      self.assert_off(self.made_under(mock.patch.dict(sys.modules, {'jetlink': namespace})), '')

  def test_too_old_to_have_the_hooks(self):
    self.assert_off(self.made_under(mock.patch.dict(sys.modules, {'jetlink.openpilot.hooks': None})),
                    "jetlink package too old for this build")
    self.assertTrue(jetlink_adapter._cloudlog().has("jetlink package too old for this build", 'error'))

  def test_another_api(self):
    with mock.patch.object(jl_hooks, 'API', 2):
      made = self.made_under(mock.patch.object(jl_hooks, 'COMPATIBLE', frozenset({2})))
    self.assert_off(made, f"jetlink package API 2, this build expects {jetlink_adapter.API}")

  def test_one_that_fails_to_load(self):
    made = self.made_under(mock.patch.dict(sys.modules, {'jetlink.openpilot.hooks': types.ModuleType('jetlink.openpilot.hooks')}))
    self.assertTrue(made.why.startswith("jetlink failed to load: "), made.why)
    self.assert_off(made, made.why)


if __name__ == '__main__':
  unittest.main()
