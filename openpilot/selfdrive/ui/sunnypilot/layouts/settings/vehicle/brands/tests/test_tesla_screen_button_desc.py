"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The comma 3X (tici) Tesla panel's MADS screen-button description carries a load-bearing warning: unless a right
scroll-wheel tilt is a MADS button, Off forces Steering Mode on Brake to Disengage and Unified Engagement Mode on, and
picking a finger count again does not restore them. GL-free (no window opens, unlike test_tesla_settings.py, which
skips on macOS), so it runs everywhere; the comma 4 panel's and sunnylink's copies are pinned in test_tesla_mici.py and
test_tesla_vtb_settings.py.
"""
import unittest

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import SCREEN_BUTTON_DESC


class TestTeslaScreenButtonDescription(unittest.TestCase):
  def test_off_warning_names_the_tilt_exception(self):
    desc = SCREEN_BUTTON_DESC
    assert "Off disables only the gesture" in desc
    assert "tilt is set to MADS (in sunnylink)" in desc and "MADS stays toggleable" in desc
    assert "tilting right is MADS by default" in desc   # params_keys.h: a fresh install's Off forces nothing
    assert "does not restore" in desc


if __name__ == "__main__":
  unittest.main()
