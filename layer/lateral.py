"""
BluePilot's layer over the two controllers: what BluePilot adds for its users and hosts, and the choice of who steers.

Who steers is chosen once, at car init, from the startup bits the panda was given (core/values_ext.ford_safety_param):
  - firmware control (bit 6): the core controller (core/carcontroller_ext.PathController), on the steering module's own
    numbers from its table row;
  - BluePilot's own lateral (bit 5 alone): classic/ (bp-dev's), with its tuning, for every car firmware control doesn't
    steer ("Database Tuning" off, or no row for the module). It takes the steering frame over; the core is
    kept for the module's part numbers and level, which are read and shown either way;
  - neither: comma's stock path on the host ("Disable BP Lateral Control"), and this reports the match.

Over both:

  - the host's per-frame inputs (host_types.LateralInputs, HOSTS.md): whether the panda allows lateral control and
    the steering frames it refused;
  - the restart after a refused frame: it acts on the core's inputs only, asking for one inactive frame;
  - the health check (layer/health.py) and the status a UI and the log read (host_types.LateralStatus).

The core imports nothing of this module (tests/test_core_imports.py).
"""
from ..classic.controller import ClassicLateral
from ..core.carcontroller_ext import PathController
from ..core.limits import CURVATURE_TO_CAN, DT_CTRL, INIT_HOLD, PATH_ANGLE_TO_CAN, STEER_DT
from ..core.request import REQUEST_STATES
from ..core.values_ext import classic_control
from ..host_types import ClassicStatus, LateralController, LateralInputs, LateralStatus, PscmState, RequestState
from ..params.param_store import ParamStore
from .health import HealthMonitor

# The status's laneMessage: Ford's path message, the one form the frames take (kept for the status's layout)
LANE_MESSAGE = "path"

# The panda's hold after its safety mode is set, in car controller frames: it runs from the first inactive frame after
# the set, which the controller sends within a steering period while it waits; and one frame more (the controller
# sees the car's mode in a panda state sent after the mode was set, so its wait ends after the panda's)
INIT_HOLD_FRAMES = int(round((INIT_HOLD + STEER_DT) / DT_CTRL)) + 1

# The steering-limit alert: the module's limit status (LatCtlLim_D_Stat: 0 not reached, 1 close, 2 reached, 3 reached
# with the driver steering) at 2 on every steering frame for PSCM_LIMIT_DWELL while we ask it to steer. At its limit
# the status flickers between 1 and 2 every few tens of ms. The dwell is a choice, from the two 2026-11-27 drives on
# main (2021 Explorer, L1MC-AL), read on the steering frames as here at all five phases they can have: 0.3 s is the
# shortest dwell that gives the same alerts at every phase (12: the curves the module could not hold), where 0.2 and
# 0.25 s add a lone flicker at some phases, and 0.1 s at every phase.
PSCM_LIMIT_REACHED = 2
PSCM_LIMIT_DWELL = 0.3  # s
PSCM_LIMIT_DWELL_FRAMES = int(round(PSCM_LIMIT_DWELL / STEER_DT)) + 1  # the first frame that sees it, and 0.3 s on

class BluePilotLateral(PathController):
  def __init__(self, CP, safety_param: int, packer, CAN):
    """safety_param: the startup safety bits the panda was given (values_ext.ford_safety_param)."""
    super().__init__(CP, safety_param, packer, CAN)
    # BluePilot's own lateral steers this car (the startup bits say so), or None
    self.classic = ClassicLateral(CP, safety_param, packer, CAN) if classic_control(safety_param) else None
    self.controller = LateralController.firmware if self.active else \
                      LateralController.classic if self.classic is not None else LateralController.stock
    self._frames = 0  # car controller frames since start: classic/ counts its CAN FD message counter from them
    self._classic_curvature_last = 0.  # classic/'s last curvature, which it rate-limits from
    self.health = HealthMonitor()
    self._tx_blocked_last: int | None = None
    # the steering frames the panda refused, as the host's car state counts them (CarState.steering_tx_blocked);
    # None: the host doesn't count them, and every refused message counts (LateralInputs.safetyTxBlocked)
    self._steering_tx_blocked: int | None = None
    self._init_hold = 0  # frames to wait before asking to steer: the panda's hold after its safety mode is set
    self._limit_frames = 0  # steering frames in a row with the module at its torque limit while we asked
    # what is known at car start: who steers, at which level and why. A host records it before the
    # first steering frame, and on the stock path it is all there is to say.
    identity = self.match.identity
    self._status = LateralStatus(active=self.steers, controller=int(self.controller),
                                 supportLevel=int(self.match.level), supportReason=self.match.reason,
                                 strategy=identity.strategy, dataFile=identity.data_file, calibration=identity.calibration,
                                 laneMessage=LANE_MESSAGE, pathAngleEnabled=self.path_angle)

  @property
  def steers(self) -> bool:
    """BluePilot steers this car: firmware control or its own lateral (False: the host's stock path)."""
    return self.active or self.classic is not None

  def update(self, inputs: LateralInputs, params=()) -> bool:
    """Every frame: this frame's inputs from the host (HOSTS.md), and the settings it published ((key, value) pairs,
    read by classic/ only). Returns whether BluePilot lateral is active."""
    if self.classic is not None:
      self.classic.update(inputs, params if isinstance(params, ParamStore) else ParamStore(params), self._frames)
    self._frames += 1
    # the panda takes no steering frame for INIT_HOLD after its safety mode is set, which follows a panda state in
    # another mode or none at all: wait that out from the first state in the car's mode (it comes after the set)
    if not inputs.pandaCarSafety:
      self._init_hold = INIT_HOLD_FRAMES
    elif self._init_hold > 0:
      self._init_hold -= 1
    self.panda_lateral_allowed = bool(inputs.pandaLateralAllowed) and self._init_hold == 0
    # only a refused steering frame restarts and counts: a refused button press leaves the panda's last command as it is
    # (the panda's own count names no message, so it is not used where the car state counts the returned steering
    # frames: a refused frame whose return is lost leaves the panda's last command at zero, and the next frame is
    # refused and returned unless it is within a step of zero)
    tx_blocked = int(inputs.safetyTxBlocked) if self._steering_tx_blocked is None else self._steering_tx_blocked
    self._restart_on_rise(tx_blocked)
    return self.steers

  def _restart_on_rise(self, tx_blocked: int) -> None:
    """A rise of the refused-frame count while the panda allowed steering and we asked: its last command is zero now,
    so the next steering frame is the inactive one."""
    rose = self._tx_blocked_last is not None and tx_blocked > self._tx_blocked_last
    self._tx_blocked_last = tx_blocked
    if rose and self.panda_lateral_allowed and self._requesting:
      self._restart = True

  def step_lateral(self, CC, CS, apply_curvature_last: float | None = None):
    """At STEER_STEP: the steering frame (the core's, or classic/'s), then the health check and the status on it.
    Returns (can_sends, the curvature asked of the module). apply_curvature_last: the host's last return, which
    classic/ rate-limits from (bp-dev's car controller kept it); None: the last this returned."""
    if self.classic is not None:
      last = self._classic_curvature_last if apply_curvature_last is None else apply_curvature_last
      msgs, self._classic_curvature_last = self._step_classic(self.classic, CC, CS, last)
      return msgs, self._classic_curvature_last
    blocked = getattr(CS, "steering_tx_blocked", None)
    if blocked is not None:
      self._steering_tx_blocked = int(blocked)
      if not self.path_angle:
        # on a row without path angle the count is read here, before the core steers, so a frame refused at the last
        # steering frame is answered by the inactive frame in this one (update() runs before this and still holds the
        # count of the frame before: acting there costs one more refused frame). A path-angle row restarts from the
        # core's ledger of returned frames at the same frame
        self._restart_on_rise(self._steering_tx_blocked)
    msgs, commanded = super().step_lateral(CC, CS)
    measured = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
    self.health.update(self.state, self.pscm_status)
    at_limit = self.state in REQUEST_STATES and self.pscm_limit == PSCM_LIMIT_REACHED
    self._limit_frames = self._limit_frames + 1 if at_limit else 0
    self._status = self._make_status(self.state, self.pscm_status, self.request, commanded, measured, self.limited,
                                     self.lat_accel_limit)
    return msgs, commanded

  def _step_classic(self, classic: ClassicLateral, CC, CS, apply_curvature_last: float):
    """classic/'s steering frame, with firmware control's health check and steering-limit alert on the module's own
    status (they read what the module says, not its firmware)."""
    msgs, commanded = classic.step_lateral(CC, CS, CC.actuators, apply_curvature_last)
    status = getattr(CS, "pscm_status", None)
    limit = getattr(CS, "pscm_limit", None)
    if limit is None and status is not None:
      limit = status.limit
    lc_state = getattr(CS, "pscm_lc_state", None)
    if lc_state is None and status is not None:
      lc_state = status.state
    if not CC.latActive:
      state = RequestState.off
    elif classic.human_turn_paused:
      state = RequestState.driver_turn
    elif not classic.panda_lateral_allowed:
      state = RequestState.waiting_panda
    elif not classic.lat_active:
      state = RequestState.off  # the stall blip's inactive pulse (angle mode)
    elif status is not None and status.state == PscmState.denied:
      state = RequestState.denied
    elif status is not None and status.state == PscmState.active:
      state = RequestState.active
    else:
      state = RequestState.requesting
    self.state, self.pscm_status = state, status
    self.pscm_limit = None if limit is None else int(limit)
    self.pscm_state = None if lc_state is None else int(lc_state)
    self.health.update(state, status)
    at_limit = state in REQUEST_STATES and self.pscm_limit == PSCM_LIMIT_REACHED
    self._limit_frames = self._limit_frames + 1 if at_limit else 0
    measured = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
    self.last_curvature = round(commanded * CURVATURE_TO_CAN)
    self.last_path_angle = round(-classic.path_angle * PATH_ANGLE_TO_CAN)
    # no lateral acceleration limit for the planner: classic/ keeps openpilot's own (0, as on the stock path)
    self._status = self._make_status(state, status, float(CC.actuators.curvature), commanded, measured, False, 0.)
    return msgs, commanded

  def classic_status(self) -> ClassicStatus | None:
    """classic/'s own values for a BluePilot UI (controllerStateBP's first six fields), or None when it doesn't steer."""
    return self.classic.status() if self.classic is not None else None

  def lka_bits(self) -> tuple[bool, float] | None:
    """The angle-mode bits classic/'s panda check reads from the host's own Lane_Assist_Data1 (can/fordcan_ext
    with_angle_mode_bits), or None when classic/ doesn't steer (nothing to add)."""
    return self.classic.lka_bits() if self.classic is not None else None

  def _make_status(self, state: RequestState, status, request: float, commanded: float, measured: float, limited: bool,
                   lat_accel_limit: float) -> LateralStatus:
    identity = self.match.identity
    reason = self.health.degraded_reason
    return LateralStatus(
      active=True,
      controller=int(self.controller),
      supportLevel=int(self.match.level),
      supportReason=self.match.reason,
      strategy=identity.strategy,
      dataFile=identity.data_file,
      calibration=identity.calibration,
      laneMessage=LANE_MESSAGE,
      requestState=int(state),
      pscmState=self.pscm_state if self.pscm_state is not None else -1,
      pscmLimit=self.pscm_limit if self.pscm_limit is not None else -1,
      pscmCapability=status.capability if status is not None else -1,
      pscmLimitAlert=self._limit_frames >= PSCM_LIMIT_DWELL_FRAMES,
      requestedCurvature=request,
      commandedCurvature=commanded,
      curvature=self.last_curvature / CURVATURE_TO_CAN,
      pathAngle=self.last_path_angle / PATH_ANGLE_TO_CAN,
      pathAngleEnabled=self.path_angle,
      measuredCurvature=measured,
      limited=limited,
      lateralAccelLimit=lat_accel_limit,
      degraded=bool(reason),
      degradedReason=reason,
    )

  def status(self) -> LateralStatus:
    """The last steering frame's values for a BluePilot UI and the log (HOSTS.md). Before the first
    steering frame, and on the stock path (active False) for the whole drive: the support level, its
    reason and the part numbers, as matched at car start."""
    return self._status
