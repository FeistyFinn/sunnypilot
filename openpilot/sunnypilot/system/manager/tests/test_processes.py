"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/system/manager/tests/test_processes.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

RestartingPythonProcess: manager starts it again after it dies, backing off one that dies young. PythonProcess's own
start and stop are faked, so no process is forked; the clock is the test's.
"""
from types import SimpleNamespace
from typing import Any, cast

from openpilot.common.test import OpenpilotTestCase
from openpilot.system.manager.process import PythonProcess
from openpilot.system.manager.process_config import always_run, managed_processes
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.system.manager.processes import RestartingPythonProcess


class FakeRestarting(RestartingPythonProcess):
  t = 0.0
  starts = 0

  def now(self) -> float:
    return self.t

  def die(self):
    cast(Any, self.proc).exitcode = 1


def fake_start(self):
  # PythonProcess.start without the fork: a stop manager asked for is reaped first, and a proc that is there stays
  if self.shutting_down:
    self.stop()
  if self.proc is not None:
    return
  self.starts += 1
  self.proc = SimpleNamespace(exitcode=None, pid=1, is_alive=lambda: True)
  self.shutting_down = False


def fake_stop(self, *args, **kwargs):
  # ManagerProcess.stop of a proc that has exited: reaped
  self.proc = None
  self.shutting_down = False


class TestRestartingProcess(OpenpilotTestCase):
  def setup_method(self):
    monkeypatch = self._fixture("monkeypatch")
    monkeypatch.setattr(PythonProcess, "start", fake_start)
    monkeypatch.setattr(PythonProcess, "stop", fake_stop)

  def test_backoff_doubles_then_resets_after_a_long_run(self):
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    self.assertEqual(p.starts, 1)
    for expected in (p.BACKOFF, 2 * p.BACKOFF):
      p.t += 1.
      p.die()
      p.start()
      self.assertEqual(p.backoff, expected)
      self.assertIsNone(p.proc)
      p.t = p.next_start - 0.1
      p.start()
      self.assertIsNone(p.proc, 'started again inside its backoff')
      p.t = p.next_start
      p.start()
      self.assertIsNotNone(p.proc)
    self.assertEqual(p.starts, 3)
    # one that ran longer than QUICK_DEATH is started again at once, and its backoff forgotten
    p.t += p.QUICK_DEATH + 1.
    p.die()
    p.start()
    self.assertEqual(p.backoff, 0.)
    self.assertIsNotNone(p.proc)
    self.assertEqual(p.starts, 4)

  def test_a_stop_manager_asked_for_is_not_a_crash(self):
    # onroad, offroad, onroad within one manager loop: the non-blocking stop is reaped by start()
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    p.t += 1.
    p.shutting_down = True
    p.die()
    p.start()
    self.assertEqual(p.backoff, 0.)
    self.assertIsNotNone(p.proc)
    self.assertEqual(p.starts, 2)

  def test_backoff_is_capped(self):
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    p.start()
    backoffs = []
    for _ in range(8):
      p.die()
      p.start()
      backoffs.append(p.backoff)
      p.t = p.next_start
      p.start()
    self.assertEqual(backoffs, [10., 20., 40., 80., 160., 300., 300., 300.])
    self.assertEqual(p.backoff, p.BACKOFF_MAX)
    self.assertEqual(p.starts, 9)

  def test_a_live_process_is_never_started_twice(self):
    p = FakeRestarting("fake", "openpilot.fake", always_run)
    for _ in range(3):
      p.start()
      p.t += 100.
    self.assertEqual(p.starts, 1)

  def test_jetlinkd_is_one(self):
    owner = managed_processes[jetlink_adapter.OWNER]
    assert isinstance(owner, RestartingPythonProcess)
    self.assertIs(type(owner), RestartingPythonProcess)
    self.assertEqual((owner.name, owner.module), ('jetlinkd', 'openpilot.sunnypilot.jetlink_adapter'))
    self.assertIs(owner.should_run, jetlink_adapter.should_run)
