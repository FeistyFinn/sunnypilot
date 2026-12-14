"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

test_tesla_settings opens a real raylib window in setUpModule. gui_app.init_window installs SIGINT/SIGTERM handlers
(openpilot/system/ui/lib/application.py) that gui_app.close() does not remove, so unless the module fixture puts the
old handlers back, the test-runner worker keeps them for every later test it runs. A child that worker forks then
survives a single SIGTERM: test_messaging's terminate()d recv_one_retry process (and logreader's Pool.terminate())
never exits, and the worker hangs at pool shutdown -- the vtb-ci "unit tests hung" failures of 2026-12-03/-13.
"""
import signal
import sys
import unittest
from unittest import mock

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tests import test_tesla_settings as fixture_module

SIGNALS = (signal.SIGINT, signal.SIGTERM)


def _window_close_handler(signum, frame):
  """Stands in for GuiApplication.init_window's _close (the real window cannot open reliably on macOS)."""


def _fake_init_window(title, fps=60):
  for signum in SIGNALS:
    signal.signal(signum, _window_close_handler)


def _failing_init_window(title, fps=60):
  # init_window installs the handlers first and only then opens the window and loads fonts, so a later failure
  # (e.g. a missing font atlas) leaves the handlers behind
  _fake_init_window(title, fps)
  raise RuntimeError("window setup failed after the handlers were installed")


class TestTeslaSettingsModuleFixture(unittest.TestCase):
  def setUp(self):
    self.before = {signum: signal.getsignal(signum) for signum in SIGNALS}

  def tearDown(self):
    for signum, handler in self.before.items():
      signal.signal(signum, handler)

  def _handlers(self):
    return {signum: signal.getsignal(signum) for signum in SIGNALS}

  def test_module_fixture_restores_signal_handlers(self):
    with mock.patch.object(sys, "platform", "linux"), \
         mock.patch.object(fixture_module.gui_app, "init_window", side_effect=_fake_init_window), \
         mock.patch.object(fixture_module.gui_app, "close"):
      fixture_module.setUpModule()
      # the window really took the handlers -- otherwise the restore check below proves nothing
      self.assertIs(signal.getsignal(signal.SIGTERM), _window_close_handler)
      fixture_module.tearDownModule()
      unittest.case.doModuleCleanups()  # what unittest's suite runs right after tearDownModule
    self.assertEqual(self._handlers(), self.before)

  def test_handlers_restored_when_window_setup_fails(self):
    # unittest skips tearDownModule when setUpModule raises, but still runs the module cleanups
    with mock.patch.object(sys, "platform", "linux"), \
         mock.patch.object(fixture_module.gui_app, "init_window", side_effect=_failing_init_window), \
         mock.patch.object(fixture_module.gui_app, "close"):
      with self.assertRaises(RuntimeError):
        fixture_module.setUpModule()
      unittest.case.doModuleCleanups()  # what unittest's suite runs when setUpModule raises
    self.assertEqual(self._handlers(), self.before)


if __name__ == "__main__":
  unittest.main()
