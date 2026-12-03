"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Regression tests for the VTB half of DeveloperUiRenderer's per-frame logic (_update_state / _render),
run against a stub ui_state with the draw calls mocked out, so no window or GL context is needed.

Both post-sync breaks of 2026-12 lived here and merged without a conflict: upstream made the
started frame counter private (#39385), and dropped the `sm` local from _render that the VTB
readouts used. Each raised on every onroad frame, and nothing exercised this code.
"""
import unittest
from types import SimpleNamespace
from unittest import mock

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.onroad import developer_ui
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import DeveloperUiRenderer, DeveloperUiState


def _sm(coop_active: bool):
  coop = SimpleNamespace(coopActive=coop_active, inertiaCompActive=False, shadowActive=coop_active,
                         alphaFilt=8.0, tauInertia=0.6, inertiaJUsed=0.08)
  return {
    'carStateSP': SimpleNamespace(coopSteering=coop),
    'carState': SimpleNamespace(steeringPressed=False, steeringTorque=0.1),
  }


class TestDeveloperUiRendererVtb(unittest.TestCase):
  def setUp(self):
    # The constructor fetches fonts, which needs a window; the VTB logic under test never draws.
    with mock.patch.object(developer_ui.gui_app, 'font', return_value=mock.MagicMock()):
      self.renderer = DeveloperUiRenderer()
    self.state = SimpleNamespace(started_time=1.0, developer_ui=DeveloperUiState.BOTH, is_metric=True, sm=_sm(False))
    patches = []
    for attr in ('started_time', 'developer_ui', 'is_metric', 'sm'):
      p = mock.patch.object(ui_state, attr, getattr(self.state, attr), create=True)
      p.start()
      patches.append(p)
    p = mock.patch.object(ui_state, 'received_since_started', lambda service: True)
    p.start()
    patches.append(p)
    p = mock.patch.object(developer_ui.rl, 'get_frame_time', lambda: 0.01)
    p.start()
    patches.append(p)
    for p in patches:
      self.addCleanup(p.stop)
    self.draw_bottom = self._start(mock.patch.object(self.renderer, '_draw_bottom_dev_ui'))
    self.draw_right = self._start(mock.patch.object(self.renderer, '_draw_right_dev_ui'))

  def _start(self, patcher):
    self.addCleanup(patcher.stop)
    return patcher.start()

  def _frame(self):
    self.renderer._update_state()
    self.renderer._render(mock.MagicMock())

  def test_readouts_hidden_until_coop_seen(self):
    self._frame()
    self.assertFalse(self.renderer._coop_seen)
    self.assertEqual(self.renderer._vtb_bottom, [])
    self.assertEqual(self.renderer._vtb_right, [])
    self.draw_bottom.assert_called_once()
    self.draw_right.assert_called_once()

  def test_readouts_built_once_coop_seen(self):
    ui_state.sm = _sm(True)
    self._frame()
    self.assertTrue(self.renderer._coop_seen)
    labels = [e.label for e in self.renderer._vtb_bottom]
    self.assertEqual(labels, ["VTB", "J", "FIT"])
    # The right panel shares the very same FIT element object (it accumulates time, so it must run once).
    self.assertIs(self.renderer._vtb_right[0], self.renderer._vtb_bottom[2])

  def test_coop_gate_is_sticky_within_a_session(self):
    ui_state.sm = _sm(True)
    self._frame()
    ui_state.sm = _sm(False)
    self._frame()
    self.assertTrue(self.renderer._coop_seen)
    self.assertEqual(len(self.renderer._vtb_bottom), 3)

  def test_new_session_resets_gate_and_fit(self):
    ui_state.sm = _sm(True)
    for _ in range(5):
      self._frame()
    self.assertGreater(self.renderer.vtb_fit_elem._seconds, 0.0)

    # A new offroad->onroad transition re-stamps started_time.
    ui_state.started_time = 2.0
    ui_state.sm = _sm(False)
    self.renderer._update_state()
    self.assertFalse(self.renderer._coop_seen)
    self.assertEqual(self.renderer.vtb_fit_elem._seconds, 0.0)

  def test_off_mode_draws_nothing(self):
    ui_state.developer_ui = DeveloperUiState.OFF
    ui_state.sm = _sm(True)
    self._frame()
    self.draw_bottom.assert_not_called()
    self.draw_right.assert_not_called()


if __name__ == "__main__":
  unittest.main()
