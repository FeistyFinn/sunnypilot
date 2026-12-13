"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Logic tests for the comma 4 onroad VTB/MADS strip (mici/onroad/vtb_strip.py) and its HUD hook, GL-free: fonts,
textures and draw calls are mocked and ui_state is stubbed, so no window opens.
"""
import unittest
from types import SimpleNamespace
from unittest import mock

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.mici.onroad import vtb_strip
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.vtb_strip import PARAM_REFRESH_S, VtbHudStrip, mads_finger_floor
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.elements import VTB_FIT_COLORS, VtbFitCoverageElement
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.vtb_fit import VTB_ALPHA_FLOOR, VTB_FIT_SAMPLES
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

DT = 0.01  # one 100 Hz sample per frame, so seconds * 100 == frames


def _coop(active=True, shadow=True, live=False, alpha=VTB_ALPHA_FLOOR + 3.0, tau=0.6, j=0.08):
  return SimpleNamespace(coopActive=active, shadowActive=shadow, inertiaCompActive=live, alphaFilt=alpha, tauInertia=tau, inertiaJUsed=j)


def _sm(coop, pressed=False, torque=0.1):
  return {'carStateSP': SimpleNamespace(coopSteering=coop), 'carState': SimpleNamespace(steeringPressed=pressed, steeringTorque=torque)}


class _Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


class StripTestCase(unittest.TestCase):
  def setUp(self):
    self.hud_param = True
    self.params = mock.MagicMock()
    self.params.get_bool = mock.MagicMock(side_effect=lambda key: {"TeslaVtbHud": self.hud_param}[key])  # per key
    self.clock = _Clock()
    self.received = True
    self.state = SimpleNamespace(started=True, started_time=1.0, CP=SimpleNamespace(brand="tesla"),
                                 CP_SP=SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER,
                                                       teslaCoopSteeringInertiaJ=0.0),
                                 sm=_sm(_coop(active=False)))
    for attr in ('started', 'started_time', 'CP', 'CP_SP', 'sm'):
      self._start(mock.patch.object(ui_state, attr, getattr(self.state, attr), create=True))
    self._start(mock.patch.object(ui_state, 'received_since_started', lambda service: self.received))
    self._start(mock.patch.object(vtb_strip.rl, 'get_frame_time', lambda: DT))
    with mock.patch.object(gui_app, 'font', return_value=mock.MagicMock()):
      self.strip = VtbHudStrip(params=self.params, clock=self.clock)

  def _start(self, patcher):
    self.addCleanup(patcher.stop)
    return patcher.start()

  def frame(self, sm=None, n=1):
    for _ in range(n):
      if sm is not None:
        ui_state.sm = sm
      self.strip.update()
      self.clock.t += DT


class TestVisibilityGate(StripTestCase):
  def test_hidden_until_coop_has_been_active(self):
    self.frame()
    self.assertFalse(self.strip.visible)
    self.frame(_sm(_coop(active=True)))
    self.assertTrue(self.strip.visible)

  def test_sticky_within_a_session(self):
    self.frame(_sm(_coop(active=True)))
    self.frame(_sm(_coop(active=False, shadow=False)), n=50)
    self.assertTrue(self.strip.visible)
    self.assertEqual(self.strip.mode, "-")

  def test_new_session_resets_gate_and_fit(self):
    self.frame(_sm(_coop(active=True)), n=20)
    self.assertGreater(self.strip.fit.seconds, 0.0)
    ui_state.started_time = 2.0  # re-stamped at every offroad->onroad transition
    self.frame(_sm(_coop(active=False)))
    self.assertFalse(self.strip.visible)
    self.assertEqual(self.strip.fit.seconds, 0.0)

  def test_previous_drives_message_is_ignored_until_this_session_receives(self):
    # sm still holds the last drive's carStateSP (coop active) when the new session starts
    self.received = False
    self.frame(_sm(_coop(active=True)), n=10)
    self.assertFalse(self.strip.visible)
    self.assertEqual(self.strip.fit.seconds, 0.0)

  def test_requires_hud_param_tesla_and_onroad(self):
    for attr, value in (("hud", False), ("CP", SimpleNamespace(brand="toyota")), ("CP", None), ("started", False)):
      with self.subTest(attr=attr, value=value):
        self.setUp()
        if attr == "hud":
          self.hud_param = False
        else:
          setattr(ui_state, attr, value)
        self.frame(_sm(_coop(active=True)))
        self.assertFalse(self.strip.visible)


class TestFitAccumulation(StripTestCase):
  def test_one_sample_per_frame(self):
    self.frame(_sm(_coop(active=True)), n=37)
    self.assertAlmostEqual(self.strip.fit.seconds, 37 * DT)
    self.assertEqual(self.strip.fit.n, 37)

  def test_render_does_not_accumulate(self):
    self.frame(_sm(_coop(active=True)), n=5)
    with mock.patch.object(vtb_strip, 'measure_text_cached', return_value=SimpleNamespace(x=10.0, y=20.0)), \
         mock.patch.object(vtb_strip.rl, 'draw_rectangle_rounded'), mock.patch.object(vtb_strip.rl, 'draw_text_ex'):
      for _ in range(10):
        self.strip.render(vtb_strip.rl.Rectangle(72.0, 0.0, 464.0, 240.0))
    self.assertAlmostEqual(self.strip.fit.seconds, 5 * DT)

  def test_hands_on_frames_do_not_count(self):
    self.frame(_sm(_coop(active=True), pressed=True), n=20)
    self.assertEqual(self.strip.fit.n, 0)

  def test_caps_at_the_fit_gate(self):
    self.frame(_sm(_coop(active=True)), n=VTB_FIT_SAMPLES + 50)
    self.assertEqual(self.strip.fit.n, VTB_FIT_SAMPLES)


class TestParamThrottle(StripTestCase):
  def test_hud_param_read_at_most_once_per_second(self):
    self.frame(n=250)  # 2.5 s of frames at 100 fps
    self.assertEqual(self.params.get_bool.call_count, 3)  # t = 0, 1, 2 s

  def test_param_change_applies_at_next_refresh(self):
    self.frame(_sm(_coop(active=True)))
    self.assertTrue(self.strip.visible)
    self.hud_param = False
    self.frame()
    self.assertTrue(self.strip.visible)  # not re-read yet
    self.clock.t += PARAM_REFRESH_S
    self.frame()
    self.assertFalse(self.strip.visible)


class TestReadout(StripTestCase):
  def _fit_pair(self):
    return self.strip.rows()[1][0]

  def test_fit_value_and_color_match_the_3x_devui(self):
    """Both devices must show the same count and the same verdict color for the same data."""
    cases = {
      "gathering": _coop(active=True, tau=0.6, alpha=8.0),
      "sign_error": _coop(active=True, live=True, tau=-0.6, alpha=8.0),
      "saturated": _coop(active=True, live=True, tau=2.45, alpha=40.0),
    }
    for verdict, coop in cases.items():
      with self.subTest(verdict=verdict):
        self.setUp()
        self.frame(_sm(coop), n=30)
        element = VtbFitCoverageElement()
        element._seconds = self.strip.fit.seconds
        with mock.patch('openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui.elements.rl.get_frame_time', lambda: 0.0):
          devui = element.update(_sm(coop), True)
        label, value, color = self._fit_pair()
        self.assertEqual((label, value), ("FIT", devui.value))
        self.assertEqual(self.strip.fit_status, verdict)
        self.assertEqual((color.r, color.g, color.b, color.a), (devui.color.r, devui.color.g, devui.color.b, devui.color.a))
        self.assertIs(color, VTB_FIT_COLORS[verdict])

  def test_ready_turns_green_at_the_gate(self):
    self.frame(_sm(_coop(active=True)), n=VTB_FIT_SAMPLES)
    self.assertEqual(self.strip.fit_status, "ready")
    self.assertIs(self._fit_pair()[2], VTB_FIT_COLORS["ready"])

  def test_mode_and_j(self):
    for coop, mode in ((_coop(live=True, shadow=False), "LIVE"), (_coop(shadow=True), "SHADOW"), (_coop(active=False, shadow=False), "-")):
      with self.subTest(mode=mode):
        self.frame(_sm(_coop(active=True)))
        self.frame(_sm(coop))
        self.assertEqual(self.strip.mode, mode)
    self.frame(_sm(_coop(j=0.1234)))
    self.assertEqual(self.strip.rows()[0], [("VTB", "SHADOW", mock.ANY), ("J", "0.123", mock.ANY)])

  def test_j_falls_back_to_the_configured_value_while_not_steering(self):
    # The FF zeroes inertiaJUsed whenever lateral is inactive; showing 0.000 then would read as "J is zero".
    self.frame(_sm(_coop(j=0.0)))
    self.assertEqual(self.strip.rows()[0][1][:2], ("J", "0.080"))       # configured 0 -> the module default
    ui_state.CP_SP = SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS, teslaCoopSteeringInertiaJ=0.1)
    self.clock.t += PARAM_REFRESH_S
    self.frame(_sm(_coop(j=0.0)))
    self.assertEqual(self.strip.rows()[0][1][:2], ("J", "0.100"))
    self.frame(_sm(_coop(j=0.125)))
    self.assertEqual(self.strip.rows()[0][1][:2], ("J", "0.125"))       # the FF's own value wins while steering

  def test_mads_floor_shown_only_when_set(self):
    self.frame(_sm(_coop(active=True)))
    self.assertEqual(self.strip.rows()[1][1][:2], ("MADS", "5+"))
    ui_state.CP_SP = SimpleNamespace(flags=TeslaFlagsSP.HAS_VEHICLE_BUS, teslaCoopSteeringInertiaJ=0.0)  # gesture Off
    self.clock.t += PARAM_REFRESH_S
    self.frame()
    self.assertEqual([pair[0] for pair in self.strip.rows()[1]], ["FIT"])

  def test_finger_floor_from_flags(self):
    self.assertEqual(mads_finger_floor(TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER), 3)
    self.assertEqual(mads_finger_floor(TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER | TeslaFlagsSP.HAS_VEHICLE_BUS), 4)
    self.assertEqual(mads_finger_floor(TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER | TeslaFlagsSP.COOP_STEERING), 5)
    self.assertIsNone(mads_finger_floor(TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.COOP_STEERING))
    # same first-match order as opendbc carstate_ext if more than one bit were ever set
    self.assertEqual(mads_finger_floor(TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER | TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER), 3)


class TestRender(StripTestCase):
  RECT = vtb_strip.rl.Rectangle(72.0, 0.0, 464.0, 240.0)

  def _render(self, frames=1):
    with mock.patch.object(vtb_strip, 'measure_text_cached', return_value=SimpleNamespace(x=10.0, y=20.0)), \
         mock.patch.object(vtb_strip.rl, 'draw_rectangle_rounded') as bg, mock.patch.object(vtb_strip.rl, 'draw_text_ex') as text:
      for _ in range(frames):
        self.strip.render(self.RECT)
    return bg, text

  def test_hidden_strip_draws_nothing(self):
    self.frame()
    bg, text = self._render(5)
    bg.assert_not_called()
    text.assert_not_called()

  def test_visible_strip_draws_right_aligned_clear_of_the_confidence_ball(self):
    self.frame(_sm(_coop(active=True)))
    bg, text = self._render()
    box = bg.call_args.args[0]
    self.assertAlmostEqual(box.x + box.width, self.RECT.x + self.RECT.width - vtb_strip.RIGHT_INSET)
    self.assertEqual(text.call_count, 2 * 4)  # label + value for VTB, J, FIT, MADS

  def test_skipped_when_the_view_is_too_narrow(self):
    # Navigation narrows the camera view to ~275 px at x=0; the strip would clip and sit under the DMoji.
    self.frame(_sm(_coop(active=True)))
    with mock.patch.object(vtb_strip, 'measure_text_cached', return_value=SimpleNamespace(x=60.0, y=20.0)), \
         mock.patch.object(vtb_strip.rl, 'draw_rectangle_rounded') as bg, mock.patch.object(vtb_strip.rl, 'draw_text_ex') as text:
      self.strip.render(vtb_strip.rl.Rectangle(0.0, 0.0, 275.0, 240.0))
    bg.assert_not_called()
    text.assert_not_called()
    self.assertEqual(self.strip._alpha_filter.x, 0.0)  # no hidden fade-in that would pop in when the view widens

  def test_yields_while_top_of_screen_is_taken(self):
    self.frame(_sm(_coop(active=True)))
    self.strip.set_can_draw(False)
    bg, _text = self._render(5)
    bg.assert_not_called()


class TestHudHook(unittest.TestCase):
  """HudRendererSP must update the strip once per frame and hide it while alerts or the set-speed box are up."""
  def setUp(self):
    texture = mock.MagicMock(width=64, height=64)
    with mock.patch.object(gui_app, 'texture', return_value=texture), mock.patch.object(gui_app, 'font', return_value=mock.MagicMock()), \
         mock.patch('openpilot.selfdrive.ui.mici.onroad.hud_renderer.glow_highlight_texture', return_value=texture):
      from openpilot.selfdrive.ui.sunnypilot.mici.onroad import hud_renderer
      self.hud_module = hud_renderer
      self.hud = hud_renderer.HudRendererSP()
    self.strip = mock.MagicMock()
    self.hud.vtb_strip = self.strip
    self.hud.blind_spot_indicators = mock.MagicMock()

  def test_update_state_ticks_the_strip_once(self):
    with mock.patch.object(self.hud_module.HudRenderer, '_update_state'):
      self.hud._update_state()
    self.strip.update.assert_called_once_with()

  def test_render_passes_the_top_of_screen_state(self):
    for can_draw_top, set_speed_shown, expected in ((True, False, True), (False, False, False), (True, True, False)):
      with self.subTest(can_draw_top=can_draw_top, set_speed_shown=set_speed_shown), \
           mock.patch.object(self.hud_module.HudRenderer, '_render'), \
           mock.patch.object(self.hud, 'drawing_top_icons', return_value=set_speed_shown):
        self.strip.reset_mock()
        self.hud.set_can_draw_top_icons(can_draw_top)
        self.hud._render(mock.MagicMock())
        self.strip.set_can_draw.assert_called_once_with(expected)
        self.strip.render.assert_called_once()


if __name__ == "__main__":
  unittest.main()
