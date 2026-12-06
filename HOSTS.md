# Hosting the BluePilot lateral

A host is an opendbc fork with this library at `<pkg>/bluepilot_lateral/` and the hook patch applied, plus the openpilot on top of it that fills the library's inputs each frame. `<pkg>` is the fork's opendbc package: `opendbc` on sunnypilot/opendbc (ford-op/opendbc, under bp-sunnypilot), `iqdbc` on IQ.Pilot, `opendbc` on StarPilot. This page is what a host provides and what it gets back.

## Mounting the library

A host mounts this repo at `<pkg>/bluepilot_lateral/`, directly inside its opendbc package, as a git submodule (ford-op/opendbc) or, in a host that takes no submodules (IQPilot, at `artifacts/package_sources/iqdbc/iqdbc/bluepilot_lateral/`), as a stamped copy of a release. Updating is a bump of the submodule's commit, or vendoring the new release (below). The hook patch below carries every file ford-op/opendbc adds or changes outside the library, so since it mounts the library it also carries the mount's `.gitmodules` entry.

The library never names its host's package. Python imports are relative: the library's own modules by `.`/`..`, the host's opendbc by one more level (`from ...car.ford.values import CarControllerParams` in `core/`), and `tests/test_core_imports.py` fails on any absolute `opendbc`/`iqdbc`/`openpilot` import. Safety headers include each other as `../safety/<file>.h` and the host's declarations as `../../safety/declarations.h`, relative to the including file. The host includes the library's safety as `"<pkg>/bluepilot_lateral/safety/ford.h"`.

### Without submodules: a stamped copy

From a clone of this repo, `tools/vendor.sh <release tag> <host>/<pkg>/bluepilot_lateral` makes the folder exactly the library at that tag (files it no longer has are removed), without `.github/` (`.gitattributes`), plus a `VERSION` file: the tag and the commit. Nothing inside the folder is ever edited: a change goes into this repo, gets released, and the host vendors the new tag. `tools/check_vendored.sh <folder>` lists anything in the folder that differs from the release in its `VERSION` and fails if there is something; a host can run it in its CI, and this repo's IQPilot checks run it on IQPilot's copy.

### Host bindings

The safety headers are written against upstream opendbc's names. A host whose names differ defines these before it includes `safety/ford.h` (`safety/lateral_declarations.h` has the defaults):

| macro | default (upstream, sunnypilot) | IQ.Pilot |
|---|---|---|
| `BP_HOST_CURVATURE_LIMITS` | `CurvatureSteeringLimits` | `NativeCurvatureSteeringLimits` |
| `BP_HOST_CURVATURE_STATE` | `safety.curvature_state` | `native_curvature_state` |
| `BP_HOST_RT_CURVATURE_RATE_CHECK` | `rt_curvature_rate_limit_check` | `rt_native_curvature_rate_limit_check` |
| `BP_HOST_STATE` | `safety.bp` | none: old layout, stays on v0.2.4 |
| `BP_HOST_LAT_ALLOWED()` | `(safety.controls_allowed \|\| safety.controls_allowed_lateral)` | `is_lat_active()` |
| `BP_HOST_SPEED_MISMATCH_CHECK()` | `speed_mismatch_check(safety.vehicle_speed_2 ...)`; sunnypilot's Ford mode defines `ford_speed_mismatch_check()`, which also ends its lateral-only engagement (MADS) on a mismatch | `((void)0)`: IQ's `ford_rx_hook` runs it |
| `BP_HOST_CURVATURE_BAND_LIMITS` | undefined: no band on any row | undefined. sunnypilot's Ford mode defines it as `FORD_STEERING_LIMITS`: it measures the curvature on 0x077, so the rows without path angle get comma's band |

The limits struct needs only `max_curvature`, `curvature_to_can` and `frequency`.

`BP_HOST_STATE` is the library's own safety state, a `FordBpSafetyState` (`safety/ford_state.h`). Upstream runs every safety hook on two copies of its state and compares them, so the host keeps one `FordBpSafetyState` in its per-copy state struct (upstream's `SafetyState`), and the library reads and writes it only through this macro.

### Upstream's safety layout: v0.3.0 and later

v0.3.0 and every later release need upstream opendbc's reworked safety code: the safety state in one `safety` struct (commaai/opendbc#3922) and the MISRA series that removed `SAFETY_MAX` / `SAFETY_MIN` / `SAFETY_CLAMP` for typed helpers. The library reads the new names directly; it does not compile against the old layout.

- A host on the old layout stays on v0.2.4 or earlier.
- To move past v0.2.4, a host takes upstream's safety rework first, then bumps the library and reapplies the hook patch for that release.
- There are no backports and no v0.2 maintenance branch: v0.2.4 is the last v0.2 release, and a host that wants a later fix upgrades.

## The hook patch

`tools/make_hook_patch.sh` prints it: every file outside the library that ford-op/opendbc changes from `master`, minus its own `.github/` (its CI). It fails unless the edited files are exactly the non-`.github` entries of `.github/bluepilot-hooks.txt`.

| file | what the hook does |
|---|---|
| `opendbc/car/ford/carcontroller.py` | Builds one `BluePilotLateral(CP, CP_SP, packer, CAN)`, the sunnypilot adapter (`hosts/sunnypilot/lateral.py`, below). Each frame `bp.update(CC_SP)` says whether BluePilot lateral is active (firmware control or its own lateral); if it is, `bp.step_lateral(CC, CS, apply_curvature_last)` builds the steering message at `STEER_STEP` and returns the curvature asked of the module. While BluePilot's own lateral steers, `bp.lka_bits()` gives the angle-mode bits the host adds to its own Lane_Assist_Data1 (`can/fordcan_ext.with_angle_mode_bits`); None otherwise. Otherwise the stock path runs. Before the lane-keeping and cluster messages it asks `bp.lane_message.replaces(address)`. |
| `opendbc/car/ford/carstate.py` | Reads Lane_Assist_Data3_FD1 into `pscm_status` (`host_types.PscmStatus.from_can`) on cars that carry it, and the module's limit status from 0x417 into `pscm_limit` where the module sends it there (`core/strategy.py` `limit_status_on_0x417`). |
| `opendbc/car/ford/interface.py` | Counts the steering frames (0x3D3, 0x3D6) the panda refused into `CarState.steering_tx_blocked`: pandad returns each refused frame on its bus + 0xC0. |
| `opendbc/car/structs.py` | Imports `LateralInputs` from `host_types.py` and adds `CarControlSP.lateralInputs` and `CarParamsSP.lateralInputsRequired`. |
| `opendbc/sunnypilot/car/interfaces.py` | Calls `init_ford_lateral_sp(CP, CP_SP, params_dict)` (`hosts/sunnypilot/safety_param.py`) at car init, after the firmware query, the startup safety bit, `lateralInputsRequired` for every Ford, and dashcam only for a module the table marks not supported. |
| `opendbc/safety/declarations.h` | Includes `safety/ford_state.h` and adds one member, `FordBpSafetyState bp`, to `SafetyState`: the library's state, in both of the safety's redundant copies. |
| `opendbc/safety/tests/libsafety/libsafety_py.py` | Adds `safety/ford_state.h` to the headers the test bindings parse, so `SafetyState`'s `bp` member has a type. |
| `opendbc/safety/modes/ford.h` | Includes `safety/ford.h`, calls `ford_bp_lmc_tx` in place of the stock steering check on each of the two steering messages when `BP_HOST_STATE.firmware` is set (the stock check runs unchanged when it isn't), and calls `ford_bp_init` from `ford_init`. |
| `opendbc/safety/tests/test_bluepilot_lateral.py` | New: hands the library's `safety/tests/` to upstream's test discovery, so upstream's `test.sh` and `mutation.py` run the BluePilot safety tests. |

## At car start

- **The steering module's part numbers** come from Ford's firmware query (`opendbc/car/ford/values.py` `FW_QUERY_CONFIG`: F188 matched, F10A and F124 logged, all from 0x730 on bus 0), which a Ford never takes from openpilot's cache (`opendbc/car/car_helpers.py`): its steering software changes over the air. `strategy.PscmIdentity.from_car_fw` reads them from `CP.carFw`; a replayed route keeps the drive's.
- **The settings.** `params/manifest.py` holds every setting; `python -m <pkg>.bluepilot_lateral.params.manifest` prints their `params_keys.h` lines. `disable_BP_lat_UI`, `FordPrefFirmwareLateral` and `FordPrefSteerAngleCurvature` are read from the car-init params dict; the rest, BluePilot's own lateral's tuning, every frame from the host's published settings (`CarControlSP.params`; `values_ext.BP_LATERAL_PARAMS` in `classic/values.py`). `TUNING_KEYS` are the ones a host grays out while firmware control steers.
- **The safety bits.** `values_ext.ford_safety_param(CP, params_dict)`, called after the firmware query, returns 0 with "Disable BP Lateral Control" on. With "Database Tuning" on and a row for the module: bit 6, `BP_FIRMWARE`, and the number of the matched row's bound in bits 7-11, `BP_BOUND` (`StrategyRow.panda_bound`; 0: none). Otherwise bit 5, `BP_LATERAL` (BluePilot's own lateral), with its pinion source in bits 0-4 (bp-dev's layout). The panda's own table of bounds (`safety/ford_bounds.h`, generated with `core/module_tables.py` `PANDA_BOUNDS`) gives that number's gain curve (`safety/ford_gain_curves.h`; none: the panda refuses any path angle) and its CAN FD lateral acceleration table (`safety/ford_limit_tables.h`; none: 2.4). Each number names one (curve, table) pair that was extracted, executed and reviewed, rows whose modules share both share the number, and a number is never reused or renumbered; so the host names a bound but never sends one, and the curves and tables are not limited by the bits (31 numbers). The host sends the bits to the panda in its second safety param (sunnypilot: the adapter ORs them into `CP_SP.safetyParam`; IQ.Pilot: `CP_IQ.iqSafetyFlags`, whose other bits IQ.Pilot sets only for other brands). StarPilot has no second param: its adapter shifts the bits into bits 9-15 of its Ford `safetyParam` (`hosts/starpilot/safety_param.py`), and its `ford_init` hands `(param >> 9) & 0x7F` to `ford_bp_init`. Firmware control's bits don't fit there, and StarPilot doesn't read the module: its adapter asks for BluePilot's own lateral on every Ford. The controller reads the same bits, so both layers run the same check for the whole drive.
- **The switch, for comma's car controller.** `values_ext.ford_lateral_flags(CP, params_dict)` returns `FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF` when "Disable BP Lateral Control" is on; the sunnypilot adapter ORs it into `CP_SP.flags` (never sent to the panda), and the Ford car controller then runs comma's stock path exactly, its `anti_overshoot` included. Clear (the fallback: a module without a row, the switch off), the smoothing is left out. Other hosts do not set it.

## Every frame: inputs

A host fills `CarControlSP.lateralInputs` (`host_types.LateralInputs`) for a car whose `lateralInputsRequired` is set: every Ford, BluePilot lateral on or off.

| fields | from | read |
|---|---|---|
| `pandaLateralAllowed` | `pandaStates`: every panda in a car's safety mode allows lateral control (`controlsAllowed`, or the host's lateral-only engagement); a second panda the car isn't on (no output) doesn't count. True until a panda state was seen | yes: the controller sends the inactive frame while it is false |
| `safetyTxBlocked` | `pandaStates.safetyTxBlocked`, summed over the pandas: every refused message, a button press too | on a host whose car state has no `steering_tx_blocked`, any rise restarts and counts; on one that counts them it is not used (it names no message: a refused button press is not a refused steering frame) |
| `pandaCarSafety` | `pandaStates` is current (alive) and a panda runs a car's safety mode (not silent, no output, ELM327 or all output). True until a panda state was seen | yes: after it was false the controller waits out the panda's hold after its safety mode is set (`limits.INIT_HOLD`) before it asks to steer |
| `lateralDelay` | `lateralDelay.lateralDelay`, openpilot's delay learner | no (kept in the contract) |
| the model path, lane lines, lane change state, vehicle parameters, `valid` | `modelV2`, `vehicleParameters` | no. They stay in the contract for a lane offset on the plan side |

The command is built from `CarControl.actuators.curvature` and the car state alone. The car state carries `pscm_status` on cars whose module reports it (CAN FD); `None` elsewhere. It may carry `pscm_limit`, the module's limit status from another frame (the 2020-24 Explorer's 0x417), which then wins over `pscm_status.limit`; `None` or absent elsewhere. It may carry `pscm_lc_state`, the module's lane-centering status as the car state reads it (0x417 there, 0x3CC on CAN FD), which the status's `pscmState` takes over `pscm_status.state`; the request rule reads `pscm_status` alone. It also carries `steering_tx_blocked`, the steering frames the panda refused so far: only a rise in it restarts the steering (one inactive frame). A refused button press (a cancel the panda refuses once cruise is off) is not a refused steering frame.

## Reading status

`BluePilotLateral.status()` returns `host_types.LateralStatus`, the last steering frame's values, plain values a host can copy into its own message type field by field (BluePilot: `ControllerStateBP.lateral`). From construction, before the first steering frame, it already carries `active`, the support level, its reason, the part numbers and the lane message, so a host can record how the car is steered at car start.

| fields | |
|---|---|
| `active` | BluePilot's controller ran (false: the stock command did) |
| `supportLevel`, `supportReason`, `strategy`, `dataFile`, `calibration`, `laneMessage` | how this car is steered and why (`core/strategy.py`), and the part numbers read this start |
| `requestState`, `pscmState`, `pscmLimit`, `pscmCapability` | what the controller is doing about lane centering, and what the module says |
| `pscmLimitAlert` | the module has reported its torque limit reached (limit status 2) on every steering frame for `PSCM_LIMIT_DWELL` (0.3 s) while the controller asks it to steer: a host raises its steering-limit alert from it (BluePilot: selfdrived's "Turn Exceeds Steering Limit"). Always false where the module reports no limit status |
| `requestedCurvature`, `commandedCurvature`, `curvature`, `pathAngle`, `measuredCurvature`, `limited` | the planner's request, what the module is asked to steer for, the two signals sent, the measurement, and whether the panda's window held the command back |
| `pathAngleEnabled` | path angle is switched on for this module's table row and the panda was told so at car init |
| `lateralAccelLimit`, `lag` | for a planner: the most lateral acceleration asked of the module at this speed, and a lag entry kept for the layout, 0 (no row carries one) |
| `degraded`, `degradedReason` | the health check: the module answers Denied, or reports its lane-centering inputs Faulty |

On the stock path it carries the support level, its reason and the part numbers, with `active` false.

## What the library uses from the host's opendbc

Every host is an opendbc fork, so the library uses these directly:

- `<pkg>.car`: `structs`, `DT_CTRL`, `ACCELERATION_DUE_TO_GRAVITY`, `uds`, `carlog`, `fw_query_definitions`, `isotp_parallel_query`, `lateral.ISO_LATERAL_ACCEL`, `ford.fordcan.CanBus`, `ford.values` (`CarControllerParams`, `FordFlags`).
- `can/fordcan_ext.py` sets LateralMotionControl2's checksum itself: upstream's packer fills Ford checksums (and overwrites it with the same value), IQ.Pilot's doesn't. It clamps every path signal to its DBC range, in the wire's sign.
- The safety headers use `modes/ford.h`'s Ford constants and upstream's safety helpers, through the bindings above. `safety/lateral.h` and `can/fordcan_ext.py` copy upstream functions, pinned per host package by `tests/test_bluepilot_upstream_copies.py`, so a host where one changed fails that test (a host with no pins skips it).
- The safety tests use the host's test harness: `<pkg>.safety.tests.test_ford`, `common` and `libsafety.libsafety_py`. `tests/host.py` names the host's own structs, adapter and libsafety setters for the tests that touch them. `tests/sim.py` drives sunnypilot's real Ford car interface against the compiled safety and skips on other hosts.

## The core's API, and the host adapters

The core takes only the library's types:

- `layer.lateral.BluePilotLateral(CP, safety_param, packer, CAN)` (over the core, `core.carcontroller_ext.PathController`): `safety_param` is the startup bits (`ford_safety_param`). It matches the car's module against the table from `CP.carFw`.
- `update(inputs, params)`: `inputs` is a `host_types.LateralInputs`, `params` the settings published this frame ((key, value) pairs or a `params/param_store.ParamStore`). Returns whether BluePilot lateral is active. Then `step_lateral(CC, CS)` and `status()` as above, and `lane_message.replaces(address)`.

Nothing under `core/`, `can/`, `params/` or `safety/` imports a host (`tests/test_core_imports.py`).

- `hosts/sunnypilot/`: `lateral.py`, a `BluePilotLateral(CP, CP_SP, packer, CAN)` with `update(CC_SP)`; `safety_param.py`, `init_ford_lateral_sp` (above).
- `hosts/iqpilot/`: `lateral.py`, `BluePilotLateral(CP, CP_IQ, packer, CAN)` with `update(CC_IQ)`; `safety_param.py`, `init_ford_safety_param_iq(CP, CP_IQ, params_dict)`, which ORs the bit into `CP_IQ.iqSafetyFlags` and sets `lateralInputsRequired`. `hooks.patch` there still calls hooks this version no longer has; it needs redoing on an IQPilot tree before that host runs.
- `hosts/starpilot/`: `lateral.py`, `BluePilotLateral(CP, packer, CAN)` with `update(frame_inputs)`, where `FrameInputs` carries `lateralInputs` in place of a CarControl extension; `safety_param.py`, `init_ford_safety_param_starpilot`, `bp_safety_param` and `lateral_inputs_required`. StarPilot's Transit (`FordFlags.LKA_STEERING`) gets neither. Not run on a StarPilot tree at this version.

Another host writes its own adapter against the same API.

## Running the tests

- Python tests: `python -m unittest discover -s <pkg>/bluepilot_lateral/tests -t .`, from the directory that holds `<pkg>`.
- Safety tests: the host's `<pkg>/safety/tests/test.sh` runs them, through a loader (ford-op/opendbc's `test_bluepilot_lateral.py`) or by naming `../../bluepilot_lateral/safety/tests` (IQ.Pilot: its cross-mode TX sweep reads `TX_MSGS` off every `Test*` class in its directory, so a loader there breaks it). Coverage of the BluePilot headers and `modes/ford.h`: `safety/tests/bluepilot_coverage.sh`, which runs the library's tests itself where the host has no loader; mutation: `safety/tests/bluepilot_mutation.py` (needs the host's `mutation.py`, which IQ.Pilot doesn't have).
- What BluePilot's Ford car code (ford-op/opendbc `bp-full`) adds to its host: the band around the curvature measured on 0x077, the speed mismatch exit from lateral-only engagement, the module's limit status on 0x417, the steering module's firmware query, its platforms and test_ford's tests of them. The tests that need it skip on a host without it, such as `bp-opendbc`, this repo's CI host. `tests/host.py` `FORD_CAR_CODE` probes each part, and `tests/test_host_features.py` fails a host that has only some of them.
- On a clean sunnypilot/opendbc checkout: `tools/test_on_host.sh <checkout>`, from a ford-op/opendbc checkout. It copies the library as committed and applies the hook patch to a temporary clone, then runs both.
- On IQPilot: `hosts/iqpilot/host.sh tree <dir>` builds iqdbc from IQ.Lvbs's repo at the pinned commit with `hosts/iqpilot/hooks.patch` (IQPilot's hooks, kept here until IQPilot carries them) and the library, vendored; `host.sh test <dir>` runs the library tests, IQPilot's safety suite with the BluePilot ones (minus `known_failures.txt`, IQPilot's own) and coverage; `host.sh make <dir>` writes the hook patch back after editing the hooks in `<dir>/host`. CI's `iqpilot` job runs tree and test. Every night `iqpilot pin check` tries IQ.Lvbs's latest `beta`: green moves the pin in a PR it merges itself (dropping `hooks.patch` once IQPilot carries the hooks), red keeps one issue open saying which step failed.
