# Notices

This repository is a fork of [sunnypilot](https://github.com/sunnypilot/sunnypilot), which is a fork of
[openpilot](https://github.com/commaai/openpilot) by comma.ai. Most of its code was written by those projects and
their contributors, and is used under their licenses. This file lists the licenses in the tree, and the files this
fork adapted from [zoompilot](https://github.com/zoompilot/zoompilot), whose headers point here for their license.

As `LICENSE.md` asks of any project that uses sunnypilot: this project uses software from Haibin Wen and SUNNYPILOT
LLC and is licensed under a custom license requiring permission for use.

## Licenses in this repository

| File | Copyright | Covers |
| --- | --- | --- |
| `LICENSE` | 2018, Comma.ai, Inc. | openpilot. MIT. |
| `LICENSE.md` | 2024, Haibin Wen, SUNNYPILOT LLC | sunnypilot. A custom license: it permits viewing and modifying the software, and requires explicit written permission for commercial, for-profit, or closed source use. |
| `opendbc_repo/LICENSE` | 2020, Comma.ai, Inc. | The opendbc submodule: car interfaces, DBC files and the panda safety models. MIT. |
| `panda/LICENSE` | 2016, Comma.ai, Inc. | The panda submodule: the CAN interface's firmware. MIT. |
| `msgq_repo/LICENSE`, `rednose_repo/LICENSE`, `teleoprtc_repo/LICENSE` | comma.ai | The msgq, rednose and teleoprtc submodules. MIT. |
| `tinygrad_repo/LICENSE` | 2024, the tiny corp | The tinygrad submodule. MIT. |
| `openpilot/sunnypilot/neural_network_data/LICENSE` | 2025, sunnypilot | The neural network data submodule. MIT. |
| `jetlink_repo/LICENSE` | 2026, Zeph Leggett | The jetlink submodule: openpilot's big driving model on a USB-attached host. MIT. |

Each submodule carries its own license file, and its files' headers point to it.

## Files adapted from zoompilot

Copyright (c) 2026-, Zeph Leggett.

The files below were adapted by this fork from zoompilot (github.com/zoompilot/zoompilot) at commit `48fb2d7`. Each
carries a `Copyright (c) 2026-, Zeph Leggett.` header that names its zoompilot source and points to this file. Their
author offers them under the MIT License:

> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
> documentation files (the "Software"), to deal in the Software without restriction, including without limitation the
> rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
> permit persons to whom the Software is furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of the
> Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE
> WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
> COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
> OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

That grant covers these files taken on their own. It does not relicense the rest of this repository.

| File in this repository | Adapted from, in zoompilot |
| --- | --- |
| `openpilot/sunnypilot/jetlink_adapter/__init__.py` | `openpilot/sunnypilot/jetlink_adapter/__init__.py` |
| `openpilot/sunnypilot/jetlink_adapter/tests/test_adapter.py` | `openpilot/sunnypilot/jetlink_adapter/tests/test_adapter.py` |
| `openpilot/sunnypilot/jetlink_adapter/tests/test_fallback.py` | `openpilot/sunnypilot/jetlink_adapter/tests/test_adapter.py` |
| `openpilot/sunnypilot/jetlink_adapter/tests/test_joining_contract.py` | `openpilot/sunnypilot/jetlink_adapter/tests/test_seam.py` |
| `openpilot/sunnypilot/jetlink_adapter/tests/test_small_reset.py` | `openpilot/sunnypilot/jetlink_adapter/tests/test_tinygrad.py` |
| `openpilot/sunnypilot/selfdrive/car/tests/test_card_smoke.py` | `openpilot/selfdrive/car/tests/test_card_smoke.py` |
| `openpilot/sunnypilot/system/manager/processes.py` | `openpilot/sunnypilot/system/manager/processes.py` |
| `openpilot/sunnypilot/system/manager/tests/test_processes.py` | `openpilot/sunnypilot/system/manager/tests/test_processes.py` |
| `openpilot/sunnypilot/system/hardware/jetlink_hw.py` | `openpilot/sunnypilot/system/hardware/hardwared_ext.py` |
| `openpilot/sunnypilot/selfdrive/selfdrived/jetlink_events.py` | `openpilot/sunnypilot/selfdrive/selfdrived/accelerator_events.py` |
| `openpilot/selfdrive/ui/sunnypilot/jetlink_ui.py` | `openpilot/selfdrive/ui/sunnypilot/ui_state_zp.py` |

### Portions adapted from zoompilot

These files keep their own headers and licenses. A few of their lines follow zoompilot's jetlink port, under the same
MIT grant, and the commits that added them say so:

- `openpilot/selfdrive/modeld/modeld.py`: the jetlink hook lines, placed as jetlink's `docs/porting.md` and zoompilot
  place them.
- `openpilot/selfdrive/selfdrived/selfdrived.py`: the lines that raise jetlink's swap events.
- `openpilot/system/hardware/hardwared.py`: the two jetlink hardware lines.
- `openpilot/system/manager/process_config.py`: the `jetlinkd` process entry.
- `launch_chffrplus.sh`: the jetlink symlink and boot-hold lines, as jetlink's `docs/porting.md` and zoompilot place
  them.
- `openpilot/selfdrive/ui/sunnypilot/ui_state.py`, `openpilot/selfdrive/ui/sunnypilot/mici/layouts/home.py` and
  `openpilot/selfdrive/ui/sunnypilot/mici/onroad/hud_renderer.py`: the link status shown with the existing big-model
  icon, the unknown-USB-device warning cleared while the link holds the port, and the dimmed icon while a swap waits.
