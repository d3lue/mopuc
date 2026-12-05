# MoPuc

Wireless IMU motion-capture pucs: firmware, the monitor/recorder that runs on the computer, and the 3D-printed case.

| Folder | Contents |
|---|---|
| `fw/` | Puc and receiver firmware: patches on top of the SlimeVR nRF firmware, a build script and built images |
| `recorder/` | Python monitor (live web page with a record button) and command-line take recorder |
| `puc_case/` | Case STLs and the Blender script that generates them |
| `skeleton/` | Body model: a 15-segment skeleton fitted to a performer from a camera take |
| `pcb_design/` | Parts list for the custom puc board (the board design is still in progress) |

No performer data is in this repo. Recorded takes and fitted skeletons belong to each performer, who decides what
happens to them.

## Firmware (`fw/`)

The pucs run [SlimeVR-Tracker-nRF](https://github.com/SlimeVR/SlimeVR-Tracker-nRF) and the receiver runs
[SlimeVR-Tracker-nRF-Receiver](https://github.com/SlimeVR/SlimeVR-Tracker-nRF-Receiver), both on SlimeVR's fork of
the nRF Connect SDK (`sdk-nrf` revision `v3.1-slimevr`, Zephyr). The upstream sources are not copied here; this
repo holds the changes as patches.

| File | Applies to | Upstream commit |
|---|---|---|
| `patches/tracker-mopuc.patch` | SlimeVR-Tracker-nRF | `3a89f42e3b46978be7bbb2e2a885de5162b27617` |
| `patches/receiver-hid-stall-and-batching.patch` | SlimeVR-Tracker-nRF-Receiver | `82bc048e95bb78db08a5e62e9016edbc0408f81f` |

The tracker patch adds an on-board flash log of each take (`src/system/flashlog.c`), a watchdog with sensor
recovery (`src/system/watchdog.c`), and changes to the six-side calibration, the ESB connection, the console and
the ICM-45686 driver. The receiver patch changes `src/hid.c`.

Built images:

- `out/tracker.uf2` — puc, board `promicro_uf2/nrf52840/stackedspi` (ProMicro nRF52840 + stacked ICM-45686 over SPI)
- `out/receiver.hex` — receiver, board `holyiot_21017/nrf52840` (Holyiot 21017 dongle)

To build from source, clone both upstream repos into `fw/` at the commits above, apply the patches with
`git apply`, set up the west workspace from `SlimeVR-Tracker-nRF/west.yml` with a Python environment in `fw/.venv`,
and install Zephyr SDK 0.17.0. Then:

    ./build.sh tracker     # -> out/tracker.uf2
    ./build.sh receiver    # -> out/receiver.hex

`build.sh` builds the puc firmware with the magnetometer off (`CONFIG_SENSOR_USE_MAG=n`) and a 30-minute sleep timeout
(`CONFIG_ACTIVE_TIMEOUT_DELAY=1800000`). Extra arguments are passed to CMake.

## Monitor and recorder (`recorder/`)

Needs Python 3 with `hidapi` (`pip install hidapi`) in `recorder/.venv`. Only one program can hold the receiver:
close SlimeVR Server first.

    ./monitor.sh            # live page at http://127.0.0.1:8765, with a record button
    ./record.sh [name]      # record a take from the command line into takes/

| File | Purpose |
|---|---|
| `monitor.py`, `monitor.html` | Live page showing every puc, recording, skeleton view |
| `record.py` | Take recorder; writes `motion.csv`, `status.csv`, `take.json` per take |
| `puclog.py`, `logradio.py` | Start, stop and download the pucs' on-board logs over the radio |
| `spintest.py` | Heading error of each puc after fast turns, from a recorded take |
| `pucs.json` | Puc address -> name |
| `receivers.json` | Receiver serial numbers |
| `placement.json` | Puc name -> body part |
| `poses.json` | Calibration poses |

## Case (`puc_case/`)

`puc_case.py` is a parametric Blender script (4.x / 5.x) that generates every part:

    blender -b -P puc_case.py                 # -> stl/
    blender -b -P puc_case.py -- --rotated    # rotated layout -> stl/rotated/

| STL | Part |
|---|---|
| `shell.stl` | One-piece shell holding the board and the battery |
| `plate.stl` | Base plate, no number |
| `plate_pucNN.stl` | Base plate labelled with the puc number |
| `dock.stl` | Charging dock |

Units are millimetres. Print notes are in the header of the script.

## Skeleton (`skeleton/`)

`skeleton.py` fits a 15-segment humanoid (one segment per puc) to one performer from a camera take of 26 body
points. Needs Python 3 with `numpy`.

    python skeleton.py fit <camera take folder> [-o performer.json]

The model, the segment frames and the take format are described in the header of the script. The fitted skeletons
are written to `skeleton/dancers/`, which is not part of the repo.

## Puc board (`pcb_design/`)

`parts_list.md` is the parts list for a custom puc board: nRF52840 module, ICM-45688-P IMU, QMC6309 magnetometer,
LiPo charger and dock pads. The board design is still being worked on and is not in the repo yet. The pucs built so
far use a ProMicro nRF52840 with a stacked sensor board.

## Credits and licences

The firmware in `fw/` is derived from [SlimeVR-Tracker-nRF](https://github.com/SlimeVR/SlimeVR-Tracker-nRF) and
[SlimeVR-Tracker-nRF-Receiver](https://github.com/SlimeVR/SlimeVR-Tracker-nRF-Receiver), copyright (c) 2024 sctanf
and SlimeVR Contributors, dual-licensed under the MIT License or the Apache License 2.0. The patches in
`fw/patches/` are the changes made to those sources at the commits listed above, and the images in `fw/out/` are
built from the patched sources.

The built images also contain code from these projects. The licence texts are in `fw/licenses/`:

| Component | Licence | File |
|---|---|---|
| SlimeVR-Tracker-nRF, SlimeVR-Tracker-nRF-Receiver | MIT or Apache-2.0 | `SlimeVR-LICENSE-MIT`, `SlimeVR-LICENSE-APACHE` |
| VQF-C (sensor fusion), copyright (c) 2024 Hugo Chiang | MIT | `VQF-C-LICENSE` |
| Zephyr | Apache-2.0 | `Zephyr-LICENSE` |
| nRF Connect SDK, copyright (c) 2018 Nordic Semiconductor ASA | Nordic 5-Clause | `Nordic-5-Clause-LICENSE` |

Under the Nordic 5-Clause licence the images may only be used with a Nordic Semiconductor integrated circuit.

MoPuc is not affiliated with or endorsed by SlimeVR.

Copyright 2026 Daniel Fallshaw.

MoPuc's own work (the recorder, the skeleton, the case, the parts list and the firmware changes) is licensed under
the Apache License 2.0; see [LICENSE](LICENSE). The components listed above keep their own licences.
