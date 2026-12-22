"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/jetlink_adapter/tests/test_adapter.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

The adapter against the real openpilot: jetlink tests its side against a fake and installs no openpilot, so whatever
jetlink relies on of this fork is pinned here, where a sync that moves it fails. Needs the build (Params, cereal).
test_fallback.py holds the fallback with no build.
"""
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path
from unittest import mock

import jetlink
import jetlink.openpilot as jl
from jetlink.comma import gadget
from jetlink.comma import root as jl_root
from jetlink.openpilot import ahead
from jetlink.openpilot import hooks as jl_hooks
from jetlink.openpilot import status as jl_status
from jetlink.openpilot.interface import PORT_MODES, OwnerConfig, load_adapter
from jetlink.openpilot.settings import FileParams, Settings
from jetlink.openpilot.stock import Stock
from jetlink.openpilot.testing import RecordingLog, check_adapter

from openpilot.cereal import custom, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params, ParamKeyFlag, ParamKeyType
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS

Adapter = jetlink_adapter._adapter_class()
ROOT = Path(__file__).resolve().parents[4]
# the jetlink this fork pins (jetlink_repo's gitlink): bump it with the submodule
PINNED_VERSION = '0.11.2'
MICI = jetlink_adapter.SUPPORTED_MODEL
OTHER_DEVICE = 'comma tici'
# what the resident owner must never import: swaglog pulls numpy, capnp and zmq in to publish a log line, and params
# imports swaglog. Measured on a comma by zoompilot: the owner is 10 MB, a daemon that imported the world 47.5 MB
HEAVY = ('numpy', 'capnp', 'zmq', 'cereal', 'msgq', 'tinygrad', 'openpilot.cereal', 'openpilot.common.params',
         'openpilot.common.swaglog')


def run_fresh(argv: list[str]) -> subprocess.CompletedProcess:
  # this runner's own path, so jetlink is found wherever it is checked out
  env = {**os.environ, 'PYTHONPATH': os.pathsep.join([str(ROOT), *sys.path])}
  return subprocess.run(argv, capture_output=True, text=True, env=env, cwd=str(ROOT), timeout=120)


class AdapterTestCase(OpenpilotTestCase):
  """Each test under a params prefix of its own (OpenpilotTestCase), this process's hooks made afresh, and the device a
  comma 4 unless a test says otherwise; all put back afterwards, as the runner reuses its workers."""

  def setUp(self):
    super().setUp()
    # a hook that binds points jetlink.comma's log at cloudlog (parts.for_this_process): put the worker's own back
    for patch in (mock.patch.object(jetlink_adapter, '_hooks', None), mock.patch.object(jetlink_adapter, '_device_model', MICI),
                  mock.patch.object(gadget, 'log', gadget.log), mock.patch.object(jl_root, 'log', jl_root.log)):
      patch.start()
      self.addCleanup(patch.stop)
    threads = threading.active_count()
    self.addCleanup(lambda: self.assertEqual(threading.active_count(), threads, threading.enumerate()))

  def set_link(self, value: int | None) -> None:
    """The owner's choice (JetlinkLink); None removes it (unset: the default)."""
    if value is None:
      Params().remove(KEYS.link)
    else:
      Params().put(KEYS.link, value, block=True)

  def set_effective(self, value: int | None) -> None:
    """What jetlink runs (JetlinkLinkEffective), as hardwared alone writes it; None removes it (undecided)."""
    if value is None:
      Params().remove(KEYS.effective)
    else:
      Params().put(KEYS.effective, value, block=True)

  def no_jetson(self) -> None:
    """For a test whose hooks bind: jetlink's records and the port's sysfs files moved to files of this test's own,
    none of them there, no chestnut and no Jetson on the port. A bound shutdown_step() removes a power-off request it
    did not write, which on a comma would be a real owner's."""
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    moved = [name for name, value in list(vars(gadget).items())
             if isinstance(value, Path) and str(value).startswith(('/dev/', '/sys/'))]
    self.assertTrue('SHUTDOWN_REQUEST' in moved, moved)
    for patch in (*(mock.patch.object(gadget, name, Path(tmp.name) / name) for name in moved),
                  mock.patch.object(jl_status.Presence, 'present', return_value=False),
                  mock.patch('openpilot.selfdrive.modeld.helpers.chestnut_present', return_value=False)):
      patch.start()
      self.addCleanup(patch.stop)
    self.shutdown_request = gadget.SHUTDOWN_REQUEST

  def assert_refused(self) -> None:
    """Every hook answers as the link off, through this process's real Hooks: status() included, which jetlink itself
    answers with the link off; and shutdown_step(), which stays jetlink's, as the link off with no Jetson there."""
    self.assertIs(jetlink_adapter.link_on(), False)
    self.assertIs(jetlink_adapter.should_run(True, Params(), None), False)
    self.assertIsNone(jetlink_adapter.status())
    self.assertIs(jetlink_adapter.prepare(False), False)
    model = object()
    self.assertIs(jetlink_adapter.attach(model, object(), 1344, 760), model)
    self.assertIs(jetlink_adapter.handed_over(model), False)
    self.assertIs(jetlink_adapter.shutdown_step(False, 'test'), False)
    self.assertIs(jetlink_adapter.shutdown_step(True, 'test'), True)
    self.assertFalse(self.shutdown_request.exists(), 'a refused link asked for the Jetson to power off')
    self.assertIsInstance(jetlink_adapter.hooks(), jl_hooks.Hooks, 'refused by link_on(), not by a broken jetlink')


class TestTheInterface(AdapterTestCase):
  def test_it_is_jetlinks_adapter_module(self):
    # every side of the interface, a top level of the standard library, and an owner_config() that imports nothing
    # heavy: everything the owner imports runs for the whole drive
    self.assertEqual(check_adapter(jetlink_adapter, heavy=HEAVY), [])

  def test_the_api_and_the_setting_are_jetlinks(self):
    self.assertEqual(jetlink_adapter.API, jl.API)
    self.assertEqual(jetlink_adapter.MODES, jl.MODES)
    self.assertEqual(jetlink_adapter.PORT_MODES, PORT_MODES)

  def test_the_jetlink_under_test_is_the_pinned_submodule(self):
    # import provenance: these tests hold the adapter to the jetlink it ships with, never to _Off or another copy
    self.assertTrue(Path(jetlink.__file__).resolve().is_relative_to(ROOT / 'jetlink_repo'), jetlink.__file__)
    self.assertEqual(jetlink.__version__, PINNED_VERSION)
    self.assertIsInstance(jetlink_adapter.hooks(), jl_hooks.Hooks)

  def test_it_is_an_adapter_module(self):
    self.assertIsInstance(load_adapter(jetlink_adapter.__name__), Adapter)
    config = jetlink_adapter.owner_config()
    self.assertIsInstance(config, OwnerConfig)
    self.assertEqual(config.adapter, jetlink_adapter.__name__)
    self.assertEqual((config.cwd, dict(config.env)), (Path(BASEDIR), {'PYTHONPATH': BASEDIR}))
    self.assertEqual(config.keys, Adapter().keys)
    self.assertEqual(config.log_file, Path('/data/log/jetlink-owner.log'))

  def test_the_keys_are_stocks_without_a_model_manager_or_phone_charging(self):
    keys = Adapter().keys
    stock = Stock.KEYS
    for field in ('offroad', 'progress', 'spec', 'fetch'):
      self.assertEqual(getattr(keys, field), getattr(stock, field), field)
    # the host's pick drives; JetlinkChargePhone is not declared
    self.assertEqual((keys.big_model, keys.catalog, keys.select, keys.charge_phone), (None, None, None, None))

  def test_jetlinks_link_setting_is_the_effective_key_and_the_choice_is_this_modules(self):
    # jetlink (the owner, should_run, prepare, status) runs what hardwared decided; this module reads the owner's choice,
    # stock's name for the setting
    self.assertEqual(Adapter.KEYS.link, 'JetlinkLinkEffective')
    self.assertEqual(Adapter().keys.link, KEYS.effective)
    self.assertEqual(KEYS.link, 'JetlinkLink')
    self.assertEqual(KEYS.link, Stock.KEYS.link)
    self.assertEqual(jetlink_adapter.owner_config().keys.link, KEYS.effective)


class TestParams(AdapterTestCase):
  def test_the_directory_is_params(self):
    # OpenpilotTestCase runs each test under a prefix of its own
    self.assertEqual(jetlink_adapter._params_dir(), Path(Params().get_param_path()))
    self.assertEqual(Adapter().params_dir(), jetlink_adapter._params_dir())

  def test_the_directory_follows_params_root_and_the_prefix(self):
    with tempfile.TemporaryDirectory() as root:
      for prefix in ('d', 'bench'):
        with mock.patch.dict(os.environ, {'PARAMS_ROOT': root, 'OPENPILOT_PREFIX': prefix}):
          self.assertEqual(jetlink_adapter._params_dir(), Path(Params().get_param_path()))
          self.assertEqual(jetlink_adapter._params_dir(), Path(root) / prefix)
          self.assertEqual(Adapter().params_dir(), Path(root) / prefix)

  def test_the_owner_reads_what_params_wrote(self):
    # jetlink reads its setting raw, as a file by params.cc's format: the effective key, never the owner's choice (set to
    # another mode each time, so a read of the wrong key fails). The Wi-Fi refusal is this module's, not jetlink's
    params = Params()
    settings = Settings(FileParams(jetlink_adapter.owner_config().params_dir), Adapter().keys)
    self.assertIsNone(params.get(KEYS.effective))
    self.assertEqual((settings.mode(), jetlink_adapter._effective_mode()), ('off', None))
    for i, mode in enumerate(jetlink_adapter.MODES):
      params.put(KEYS.effective, i, block=True)
      params.put(KEYS.link, (i + 1) % len(jetlink_adapter.MODES), block=True)
      self.assertEqual(settings.mode(), mode)
      self.assertEqual(jetlink_adapter._effective_mode(), mode)
    for i, mode in enumerate(jetlink_adapter.MODES):
      params.put(KEYS.link, i, block=True)
      self.assertEqual(jetlink_adapter._link_mode(), mode)
    for parked in (True, False):
      params.put_bool(KEYS.offroad, parked, block=True)
      self.assertEqual(settings.offroad(), parked)

  def test_unset_the_choice_is_the_default_and_the_effective_key_undecided(self):
    params = Params()
    params.remove(KEYS.link)
    params.remove(KEYS.effective)
    self.assertEqual(jetlink_adapter._link_mode(), 'ios')
    self.assertEqual(jetlink_adapter.MODES.index(jetlink_adapter.DEFAULT_MODE), params.get_default_value(KEYS.link))
    self.assertIs(jetlink_adapter.link_on(), True)
    self.assertIsNone(jetlink_adapter._effective_mode())
    # junk reads as off for the choice, undecided for the effective key (hardwared decides it again)
    for junk in (b'', b'x', b'9', b'-1'):
      with self.subTest(junk=junk):
        for key in (KEYS.link, KEYS.effective):
          (jetlink_adapter._params_dir() / key).write_bytes(junk)
        self.assertEqual(jetlink_adapter._link_mode(), 'off')
        self.assertIsNone(jetlink_adapter._effective_mode())

  def test_every_key_is_declared_with_its_type(self):
    types = {'link': ParamKeyType.INT, 'effective': ParamKeyType.INT, 'offroad': ParamKeyType.BOOL}
    params = Params()
    for field, key in KEYS._asdict().items():
      self.assertEqual(params.get_type(key), types.get(field, ParamKeyType.JSON), key)
    for key in jetlink_adapter.OFFROAD_ALERTS:
      self.assertEqual(params.get_type(key), ParamKeyType.JSON, key)
    # the iOS device link is the default; the effective key has none, so it is unset until hardwared decides it
    self.assertEqual(params.get_default_value(KEYS.link), 2)
    self.assertEqual(jetlink_adapter.MODES[params.get_default_value(KEYS.link)], 'ios')
    self.assertIsNone(params.get_default_value(KEYS.effective))

  def test_the_choice_persists_and_the_effective_key_is_cleared_at_every_manager_start(self):
    flagged = {flag: {k.decode() for k in Params().all_keys(flag)}
               for flag in (ParamKeyFlag.PERSISTENT, ParamKeyFlag.CLEAR_ON_MANAGER_START, ParamKeyFlag.BACKUP)}
    self.assertTrue(KEYS.link in flagged[ParamKeyFlag.PERSISTENT])
    self.assertNotIn(KEYS.link, flagged[ParamKeyFlag.CLEAR_ON_MANAGER_START])
    self.assertTrue(KEYS.effective in flagged[ParamKeyFlag.CLEAR_ON_MANAGER_START])
    self.assertNotIn(KEYS.effective, flagged[ParamKeyFlag.PERSISTENT])
    for key in (KEYS.link, KEYS.effective):
      self.assertNotIn(key, flagged[ParamKeyFlag.BACKUP])

  def test_every_jetlink_key_is_blocked_remotely_and_none_is_backed_up(self):
    declared = {k.decode() for k in Params().all_keys()}
    jetlinks = {k for k in declared if k.startswith(('Jetlink', 'Offroad_Jetlink'))}
    # the choice, the effective key, progress, fetch, spec and both alerts (the old revert's is still declared)
    self.assertEqual(len(jetlinks), 7, jetlinks)
    self.assertTrue(KEYS.effective in jetlinks)
    self.assertEqual(jetlink_adapter.REMOTE_BLOCKED, jetlinks)
    self.assertNotIn(KEYS.offroad, jetlink_adapter.REMOTE_BLOCKED)
    backed_up = {k.decode() for k in Params().all_keys(ParamKeyFlag.BACKUP)}
    self.assertEqual(jetlink_adapter.REMOTE_BLOCKED & backed_up, set(), 'a sunnylink restore must never re-arm the link')

  def test_values_round_trip_through_params(self):
    op = Adapter()
    op.put(KEYS.progress, {'stage': 'build', 'frac': 0.5, 'msg': ''}, block=True)
    self.assertEqual(Params().get(KEYS.progress), {'stage': 'build', 'frac': 0.5, 'msg': ''})
    self.assertEqual(op.get(KEYS.progress), {'stage': 'build', 'frac': 0.5, 'msg': ''})
    op.remove(KEYS.progress)
    self.assertIsNone(op.get(KEYS.progress))
    # a key this build does not declare reads as unset, as jetlink's readers expect
    self.assertIsNone(op.get('NotAParamAnyBuildHas'))
    self.assertIsNone(op.get('JetlinkChargePhone'))

  def test_downloads_sit_under_the_model_managers_root(self):
    from openpilot.common.hardware.hw import Paths
    self.assertEqual(Adapter().model_root(), Path(Paths.model_root()))


class TestTheLinkModes(AdapterTestCase):
  """What this fork runs: USB (1) and the iOS device (2), on a comma 4; the Wi-Fi link (3) never."""

  def test_only_usb_and_ios_run_on_a_comma_4(self):
    for value, on, why in ((0, False, None), (1, True, None), (2, True, None), (3, False, jetlink_adapter.WIFI_REFUSED),
                           (4, False, None), (-1, False, None), (None, True, None)):
      with self.subTest(link=value):
        self.set_link(value)
        self.assertIs(jetlink_adapter.link_on(), on)
        self.assertIs(jetlink_adapter.link_holds_port(), on)
        self.assertEqual(jetlink_adapter.reason(), why)

  def test_the_wifi_link_is_refused_at_every_hook(self):
    self.no_jetson()
    self.set_link(3)
    # hardwared writes 0 for it; were the effective key ever 3, jetlink would run the Wi-Fi link
    self.set_effective(3)
    self.assertEqual(jetlink_adapter.reason(), "Wi-Fi link mode is disabled on this build")
    self.assert_refused()
    # what the status() gate hides: jetlink, which runs the Wi-Fi link, would show it as on
    self.assertTrue(jetlink_adapter.hooks().status().enabled)

  def test_any_other_device_is_refused_and_told_nothing(self):
    # the iOS device link is the default, which no other device can run: no comma 3X shows an alert for it
    self.no_jetson()
    for model in (OTHER_DEVICE, ''):
      for value in (None, 1, 2):
        with self.subTest(model=model, link=value), mock.patch.object(jetlink_adapter, '_device_model', model), \
             mock.patch.object(jetlink_adapter, '_hooks', None):
          self.assertFalse(jetlink_adapter.supported_device())
          self.set_link(value)
          # hardwared writes no effective key off a comma 4: were one there, jetlink would run it
          self.set_effective(value if value is not None else 2)
          self.assertIs(jetlink_adapter.link_holds_port(), False)
          self.assertIsNone(jetlink_adapter.reason())
          self.assertIsNone(jetlink_adapter.held())
          self.assert_refused()
          # jetlink knows nothing of the device: it would show a link that is on and holds the port
          self.assertTrue(jetlink_adapter.hooks().status().holds_port)
      with mock.patch.object(jetlink_adapter, '_device_model', model):
        for value in (3, 0):
          self.set_link(value)
          self.assertIsNone(jetlink_adapter.reason())

  def test_the_status_is_jetlinks_only_for_a_link_this_fork_runs(self):
    self.no_jetson()
    for device in (MICI, OTHER_DEVICE):
      for value, mode in enumerate(jetlink_adapter.MODES):
        with self.subTest(device=device, mode=mode), mock.patch.object(jetlink_adapter, '_device_model', device), \
             mock.patch.object(jetlink_adapter, '_hooks', None):
          self.set_link(value)
          self.set_effective(value)   # as hardwared mirrors it, or releases the iOS device link
          status = jetlink_adapter.status()
          if device == MICI and mode in PORT_MODES:
            self.assertIsInstance(status, jl_status.Status)
            self.assertEqual((status.enabled, status.mode, status.holds_port), (True, mode, True))
          else:
            self.assertIsNone(status)

  def test_the_hooks_take_jetlinks_keywords(self):
    # a hook line may name its arguments: jetlink's seam check accepts attach(model, small=..., cam_w=..., cam_h=...)
    self.no_jetson()
    small, model = object(), object()
    for value, effective in ((0, 0), (1, 1), (3, 0)):
      with self.subTest(link=value), mock.patch.object(jetlink_adapter, '_hooks', None):
        self.set_link(value)
        self.set_effective(effective)   # hardwared's mirror
        self.assertIsInstance(jetlink_adapter.hooks(), jl_hooks.Hooks)
        self.assertIs(jetlink_adapter.attach(model, small=small, cam_w=1344, cam_h=760), model)
        self.assertIs(jetlink_adapter.attach(model=model, small=small, cam_w=1344, cam_h=760), model)
        self.assertIs(jetlink_adapter.should_run(started=True, params=Params(), CP=None), value == 1)
        self.assertIs(jetlink_adapter.handed_over(model=model), False)
        self.assertIs(jetlink_adapter.shutdown_step(False, reason='x'), False)
        self.assertIs(jetlink_adapter.shutdown_step(should_shutdown=True, reason='x'), True)
        self.assertIsInstance(jetlink_adapter.swap_events(tick_s=0.01), jl_hooks.SwapTracker)

  def test_prepare_says_no_with_the_link_off_unset_or_held(self):
    # modeld's prepare() through the real Hooks, with all else ready (a gadget, a built warp, the GPU's init stubbed):
    # only the settings stand between it and a yes: the owner's choice on, and the effective key a mode that holds the
    # port (unset until hardwared decides, 0 while it holds the iOS device link)
    self.no_jetson()
    init_device = mock.Mock()
    for patch in (mock.patch.object(gadget, 'link_configured', return_value=True),
                  mock.patch('jetlink.openpilot.warp.Warps.built', return_value=True),
                  mock.patch('jetlink.openpilot.warp.init_device', init_device)):
      patch.start()
      self.addCleanup(patch.stop)
    yes = 0
    for choice, effective, joins in ((0, None, False), (0, 0, False), (0, 1, False), (1, None, False), (1, 0, False), (1, 1, True),
                                     (2, None, False), (2, 0, False), (2, 2, True), (None, None, False), (None, 2, True)):
      with self.subTest(choice=choice, effective=effective), mock.patch.object(jetlink_adapter, '_hooks', None):
        self.set_link(choice)
        self.set_effective(effective)
        self.assertIsInstance(jetlink_adapter.hooks(), jl_hooks.Hooks)
        self.assertIs(jetlink_adapter.prepare(False), joins)
        yes += joins
        self.assertEqual(init_device.call_count, yes)

  def test_jetlink_runs_what_hardwared_decided(self):
    # end to end, as the owner, manager and modeld meet it: real Params, read through jetlink's own Settings over this
    # adapter's keys, and jetlink's enabled() behind should_run. The iOS device link chosen, on a comma 4, no chestnut
    self.no_jetson()
    settings = Settings(FileParams(jetlink_adapter.owner_config().params_dir), Adapter().keys)
    for choice in (2, None):
      for effective, mode in ((None, 'off'), (0, 'off'), (2, 'ios')):
        with self.subTest(choice=choice, effective=effective), mock.patch.object(jetlink_adapter, '_hooks', None):
          self.set_link(choice)
          self.set_effective(effective)
          self.assertEqual(settings.mode(), mode)
          self.assertIs(jetlink_adapter.link_on(), True)
          self.assertIs(jetlink_adapter.hooks()._jetlink().enabled(), mode == 'ios')
          self.assertIs(jetlink_adapter.should_run(False, Params(), None), mode == 'ios')
          self.assertIs(jetlink_adapter.should_run(True, Params(), None), mode == 'ios')
          # held or not, the link keeps the port (ADB off) and no alert: jetlink's reason is of what it runs
          self.assertIs(jetlink_adapter.link_holds_port(), True)
          self.assertIsNone(jetlink_adapter.reason())

  def test_held_tells_the_panels_from_the_keys(self):
    for choice, effective, held in ((2, None, 'checking'), (None, None, 'checking'), (2, 0, 'held'), (2, 2, None), (2, 1, None),
                                    (1, None, None), (1, 0, None), (0, None, None), (0, 0, None), (3, 0, None)):
      with self.subTest(choice=choice, effective=effective):
        self.set_link(choice)
        self.set_effective(effective)
        self.assertEqual(jetlink_adapter.held(), held)
        with mock.patch.object(jetlink_adapter, '_device_model', OTHER_DEVICE):
          self.assertIsNone(jetlink_adapter.held())

  def test_the_device_is_read_off_the_devicetree_once(self):
    with tempfile.TemporaryDirectory() as tmp:
      model = Path(tmp) / 'model'
      with mock.patch.object(jetlink_adapter, 'DEVICETREE_MODEL', model):
        self.assertEqual(jetlink_adapter._read_device_model(), '')   # none, as on a PC
        model.write_bytes(MICI.encode() + b'\x00')
        self.assertEqual(jetlink_adapter._read_device_model(), MICI)
    reader = mock.Mock(return_value=MICI)
    with mock.patch.object(jetlink_adapter, '_device_model', None), mock.patch.object(jetlink_adapter, '_read_device_model', reader):
      self.assertTrue(jetlink_adapter.supported_device())
      self.assertTrue(jetlink_adapter.supported_device())
    reader.assert_called_once_with()

  def test_a_custom_model_is_told_why(self):
    # stock modeld carries jetlink's seam; a tinygrad bundle runs modeld_v2, which never joins
    params = Params()
    self.set_link(1)
    for runner, why in ((custom.ModelManagerSP.Runner.tinygrad, jetlink_adapter.CUSTOM_MODEL),
                        (custom.ModelManagerSP.Runner.stock, None)):
      with self.subTest(runner=runner):
        params.put('ModelRunnerTypeCache', int(runner), block=True)
        self.assertEqual(jetlink_adapter.reason(), why)
    params.put('ModelRunnerTypeCache', int(custom.ModelManagerSP.Runner.tinygrad), block=True)
    self.set_link(0)
    self.assertIsNone(jetlink_adapter.reason())
    self.assertEqual(jetlink_adapter.CUSTOM_MODEL, "a custom (tinygrad) driving model is selected: jetlink needs the default model")


class TestTheDevice(AdapterTestCase):
  def test_the_chestnut_ids_are_the_hardware_modules(self):
    from openpilot.common.hardware.usb import CHESTNUT_ROM_USB_IDS, CHESTNUT_USB_IDS
    self.assertEqual(Adapter.CHESTNUT_IDS, frozenset(CHESTNUT_USB_IDS + CHESTNUT_ROM_USB_IDS))

  def test_a_chestnut_is_modelds_answer(self):
    for fitted in (True, False):
      with mock.patch('openpilot.selfdrive.modeld.helpers.chestnut_present', return_value=fitted):
        self.assertEqual(Adapter().chestnut_present(), fitted)

  def test_the_camera_is_this_devices_road_camera(self):
    from openpilot.common.hardware import HARDWARE
    from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
    from openpilot.common.transformations.model import MEDMODEL_INPUT_SIZE
    for device, camera in (('tici', _ar_ox_fisheye), ('mici', _os_fisheye)):
      with mock.patch.object(HARDWARE, 'get_device_type', return_value=device):
        self.assertEqual(Adapter().camera(), (camera.width, camera.height, *MEDMODEL_INPUT_SIZE))

  def test_the_warp_is_stock_modelds(self):
    # jetlink's stock default: a plain TinyJit pickle scons builds for every camera
    from openpilot.common.transformations.camera import _ar_ox_fisheye, _os_fisheye
    from openpilot.common.transformations.model import MEDMODEL_INPUT_SIZE
    for camera in (_ar_ox_fisheye, _os_fisheye):
      path = Adapter().warp_path(camera.width, camera.height, *MEDMODEL_INPUT_SIZE)
      self.assertEqual(path, Path(BASEDIR) / 'openpilot/selfdrive/modeld/models' /
                       f'driving_warp_{camera.width}x{camera.height}_tinygrad.pkl')
    sconscript = (Path(BASEDIR) / 'openpilot/selfdrive/modeld/SConscript').read_text()
    self.assertTrue('File(f"models/driving_warp_{cam_w}x{cam_h}_tinygrad.pkl")' in sconscript)


class TestModeld(AdapterTestCase):
  def test_the_cable_counts_only_with_the_link_off(self):
    # jetlink docs/porting.md: a host on the port reads as a chestnut to cable_connected()
    from openpilot.common.hardware import usb
    for cable, link, host, counted in ((False, False, False, False), (True, False, False, True), (True, True, False, False),
                                       (True, False, True, False)):
      with mock.patch.object(usb, 'cable_connected', return_value=cable), mock.patch.object(usb, 'usb_host_connected', return_value=host), \
           mock.patch.object(jetlink_adapter, 'link_holds_port', return_value=link):
        self.assertEqual(jetlink_adapter.chestnut_cable(), counted)

  def test_the_model_face_is_stock_modelds(self):
    from openpilot.selfdrive.modeld import modeld
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.selfdrive.modeld.parse_model_outputs import Parser
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
    face = Adapter().model_face()
    self.assertIsInstance(face.parser(), Parser)
    self.assertEqual(face.frame_size(1928, 1208), get_nv12_info(1928, 1208)[3])
    self.assertEqual(face.desire_len, ModelConstants.DESIRE_LEN)
    self.assertIs(face.constants, ModelConstants)
    self.assertEqual((face.lat_smooth_seconds, face.long_smooth_seconds), (modeld.LAT_SMOOTH_SECONDS, modeld.LONG_SMOOTH_SECONDS))
    self.assertIs(face.get_action_from_model, modeld.get_action_from_model)

  def test_in_control_shuts_the_swap_window_on_anything_in_control_or_unknown(self):
    op = Adapter()
    self.assertIsNone(op._sm, 'a SubMaster only in the modeld that asks')
    self.assertIs(op.in_control(), True, 'nothing heard yet')
    sm = op._sm
    self.assertEqual(sm.services, list(Adapter.IN_CONTROL_SERVICES))
    self.assertEqual(Adapter.IN_CONTROL_SERVICES, ('carState', 'carControl', 'carControlSP'))
    sm.update = lambda timeout=0: None   # the messages are set by hand below

    def healthy():
      for service in sm.services:
        sm.data[service] = getattr(messaging.new_message(service), service)
        sm.alive[service] = sm.valid[service] = True

    for failed in sm.services:
      for check in (sm.alive, sm.valid):
        healthy()
        self.assertIs(op.in_control(), False)
        check[failed] = False
        self.assertIs(op.in_control(), True, failed)
    healthy()
    sm['carControl'].enabled = True
    self.assertIs(op.in_control(), True)
    sm['carControl'].enabled = False
    self.assertIs(op.in_control(), False)
    # MADS engaged with its lateral paused (a stop, a blinker, the brake): nothing steers, but MADS does again on its
    # own, so no swap. carControlSP.mads.enabled is True in MADS's paused state too
    sm['carControlSP'].mads.enabled = True
    sm['carControlSP'].mads.active = False
    self.assertIs(op.in_control(), True)
    sm['carControlSP'].mads.enabled = False
    self.assertIs(op.in_control(), False)
    # a rule that fails on the frame thread holds the swap off, never modeld
    with mock.patch.object(messaging, 'SubMaster', side_effect=RuntimeError('no msgq')):
      self.assertIs(Adapter().in_control(), True)

  def test_engaged_is_selfdriveds_enabled_or_madss(self):
    # the rule selfdrived's in_control argument must equal: carControl.enabled or carControlSP.mads.enabled, MADS paused
    # included; latActive alone (no rule of this fork's) does not count
    op = Adapter()
    for enabled, mads, engaged in ((False, False, False), (True, False, True), (False, True, True), (True, True, True)):
      cc = messaging.new_message('carControl').carControl
      cc_sp = messaging.new_message('carControlSP').carControlSP
      cc.enabled, cc.latActive = enabled, True
      cc_sp.mads.enabled = mads
      self.assertIs(op.engaged({'carControl': cc, 'carControlSP': cc_sp}), engaged)

  def test_telemetry_is_a_cloudlog_event(self):
    op = Adapter()
    with mock.patch.object(op.log, 'event') as event:
      op.event('jetlinkTelemetry', dead=False, rtt_ms=3.0)
    event.assert_called_once_with('jetlinkTelemetry', dead=False, rtt_ms=3.0)


class TestTheEarlyWarp(AdapterTestCase):
  """camera_clients(): jetlink's early warp. JETLINK_AHEAD=0 in modeld's environment turns it off, and then jetlink
  never asks for the cameras."""

  def test_jetlink_ahead_0_never_asks_for_the_cameras(self):
    op = Adapter()
    for env, asked in (({'JETLINK_AHEAD': '0'}, 0), ({'JETLINK_AHEAD': '1'}, 1), ({}, 1)):
      with self.subTest(env=env), mock.patch.dict(os.environ, env), mock.patch.object(op, 'camera_clients', return_value=None) as clients:
        if not env:
          os.environ.pop('JETLINK_AHEAD', None)
        self.assertIsNone(ahead.prepare(op, None, RecordingLog()))
        self.assertEqual(clients.call_count, asked)

  def test_no_cameras_without_camerad(self):
    self.assertIsNone(Adapter().camera_clients())


class TestTheOwner(AdapterTestCase):
  def test_manager_runs_the_owner_with_this_forks_config(self):
    with mock.patch('jetlink.openpilot.owner.main') as run_owner:
      jetlink_adapter.main()
    run_owner.assert_called_once_with(jetlink_adapter.owner_config())

  def test_manager_runs_it_on_a_comma_4_while_usb_or_ios_is_on_and_no_chestnut_is_fitted(self):
    from openpilot.sunnypilot.system.manager.processes import RestartingPythonProcess
    from openpilot.system.manager.process_config import managed_processes
    owner = managed_processes[jetlink_adapter.OWNER]
    assert isinstance(owner, RestartingPythonProcess)
    self.assertEqual(owner.module, jetlink_adapter.__name__)
    params = Params()
    with mock.patch('openpilot.selfdrive.modeld.helpers.chestnut_present', return_value=False):
      for device in (MICI, OTHER_DEVICE):
        for i, mode in enumerate(jetlink_adapter.MODES):
          params.put(KEYS.link, i, block=True)
          # the effective key as hardwared leaves it: undecided, held or mirrored off, or a link
          for effective in (None, 0, 1, 2):
            self.set_effective(effective)
            for started in (False, True):
              with self.subTest(device=device, mode=mode, effective=effective, started=started), \
                   mock.patch.object(jetlink_adapter, '_hooks', None), mock.patch.object(jetlink_adapter, '_device_model', device):
                self.assertIs(owner.should_run(started, params, None), device == MICI and mode in PORT_MODES and effective in (1, 2))
    # fresh hooks: jetlink holds a chestnut's answer for a while
    params.put(KEYS.link, 1, block=True)
    self.set_effective(1)
    with mock.patch.object(jetlink_adapter, '_hooks', None), \
         mock.patch('openpilot.selfdrive.modeld.helpers.chestnut_present', return_value=True):
      self.assertIs(owner.should_run(False, params, None), False)

  def test_the_owners_provisioning_run_starts_on_this_adapter(self):
    # the argv jetlinkd starts, run for real: with the link off it reads the setting through this adapter and is done
    from jetlink.openpilot.owner import worker
    self.set_link(0)
    out = run_fresh(worker(jetlink_adapter.owner_config()))
    self.assertEqual(out.returncode, 0, out.stderr)


class FakeProc:
  """multiprocessing.Process as manager uses it, with no process behind it."""

  def __init__(self, name=None, target=None, args=()):
    self.name, self.args = name, args
    self.exitcode = None
    self.pid = 4242
    self.started = 0

  def start(self):
    self.started += 1

  def is_alive(self):
    return self.exitcode is None

  def join(self, timeout=None):
    pass


class TestManagerStartsADeadOwnerAgain(AdapterTestCase):
  """jetlinkd holds the gadget for as long as the link is on, so manager starts it again when it dies, where a plain
  PythonProcess leaves one that exited alone for good. jetlink's owner adopts what the dead one left and backs off a
  crash loop itself, so manager only has to start it, once per loop; the backoff for one that dies young is
  RestartingPythonProcess's, tested in sunnypilot/system/manager/tests/test_processes.py."""

  def loops(self, proc, *, should_run=True):
    """manager's loop over this one process, with the Processes it makes, on a clock of its own (self.clock, seconds)."""
    from openpilot.system.manager import process
    made = []
    self.clock = 1000.0

    def make(**kwargs):
      made.append(FakeProc(**kwargs))
      return made[-1]
    patches = [mock.patch.object(process, 'Process', side_effect=make), mock.patch.object(proc, 'proc', None),
               mock.patch.object(proc, 'shutting_down', False),
               mock.patch.object(proc, 'should_run', lambda started, params, CP: should_run),
               mock.patch.object(proc, 'now', lambda: self.clock), mock.patch.object(proc, 'started_at', 0.0),
               mock.patch.object(proc, 'backoff', 0.0), mock.patch.object(proc, 'next_start', 0.0)]
    for patch in patches:
      patch.start()
      self.addCleanup(patch.stop)

    def loop(seconds: float = 0.5):
      process.ensure_running({proc.name: proc}.values(), False, params=Params(), CP=None)
      self.clock += seconds
    return made, loop

  def owner(self):
    from openpilot.system.manager.process_config import managed_processes
    return managed_processes[jetlink_adapter.OWNER]

  def test_the_owner_is_started_again_once_a_loop_and_never_twice(self):
    owner = self.owner()
    made, loop = self.loops(owner)
    loop()
    self.assertEqual([p.started for p in made], [1])
    self.assertEqual(made[0].args, (jetlink_adapter.__name__, jetlink_adapter.OWNER))
    for _ in range(3):
      loop(60.0)   # alive: never a second one beside it
    self.assertEqual([p.started for p in made], [1])
    made[0].exitcode = 1   # it died, having run a while
    loop()
    self.assertEqual([p.started for p in made], [1, 1], 'the dead owner was not started again, or twice')
    self.assertIs(owner.proc, made[1])
    loop(60.0)
    self.assertEqual(len(made), 2)
    made[1].exitcode = -9   # killed, this time
    loop()
    loop()
    self.assertEqual([p.started for p in made], [1, 1, 1])

  def test_a_dead_owner_the_link_no_longer_wants_is_only_reaped(self):
    owner = self.owner()
    made, loop = self.loops(owner)
    loop()
    made[0].exitcode = 1
    owner.should_run = lambda started, params, CP: False
    loop()
    self.assertIsNone(owner.proc)
    self.assertEqual(len(made), 1)


class TestWithoutAUsableJetlink(AdapterTestCase):
  """With no jetlink checkout, in a fresh interpreter as manager, the UI, hardwared and modeld meet it: every hook is
  the link off, even with the link turned on, on a comma 4. The in-process cases are test_fallback.py's."""

  def test_without_a_checkout_every_hook_is_the_link_off(self):
    # the USB link and the iOS device link (the default), whatever hardwared decided
    code = f'''
import sys
sys.modules['jetlink'] = None
from openpilot.common.params import Params
from openpilot.sunnypilot import jetlink_adapter as a
a._device_model = {MICI!r}
params = Params()
for choice in (1, 2):
  for effective in (None, 0, choice):
    params.put("JetlinkLink", choice, block=True)
    params.remove("JetlinkLinkEffective") if effective is None else params.put("JetlinkLinkEffective", effective, block=True)
    assert a.link_on() and type(a.hooks()) is a._Off, a.hooks()
    assert not a.should_run(False, None, None) and not a.should_run(True, None, None), (choice, effective)
    assert a.status() is None and a.reason() is None
assert not a.prepare(False) and a.attach('model', object(), 1, 1) == 'model' and not a.handed_over('model')
assert not a.shutdown_step(False, 'test') and a.shutdown_step(True, 'test')
assert a.swap_events(0.01) is None and a.ios_subnet() is None
assert sys.modules['jetlink'] is None
print('ok')
'''
    # under this test's prefix, which the child inherits
    out = run_fresh([sys.executable, '-c', code])
    self.assertEqual((out.returncode, out.stdout.strip()), (0, 'ok'), out.stderr)
