"""
BluePilot Ford lateral: the one object the Ford CarController calls.

One controller, on curvature. Each steering frame:
  1. decide whether to ask the steering module at all (core/request.py);
  2. take the planner's curvature, inside the lateral acceleration the module will give;
  3. on a row whose path angle switch is off, send it as curvature: comma's stock command without its
     clip to the measured curvature;
  4. on a row with path angle on, move curvature at the module's own rate, so the module's copy of
     the signal equals ours, and put what that leaves of the request on path angle, in the module's
     own gain. In a steady curve all of it is on curvature and the path angle is back at zero. What
     the path angle adds is held to what its rate takes back in PATH_ANGLE_UNWIND_TIME (3 s), and to
     nothing while the driver steers (_path);
  5. fit the command into the panda's window (core/limits.py), which starts from zero after any
     inactive frame, as the panda does;
  6. when the host reports that the panda refused a frame while it allowed steering (a lost or
     refused frame: the panda then restarts from zero), send an inactive frame, so the controller
     restarts from zero too. With path angle, the panda keeps the range each of the module's copies can
     be in, zero inside, so one inactive frame is enough and the next frame may be active;
  7. while the driver holds the wheel through a turn of their own (core/human_turn.py), send the inactive
     frame, which resets the module's curvature filter; on release the command ramps in from zero.
Path offset and curvature rate are always inactive.

Whether this controller steers is decided once, at car init, from the settings and the module's row
(values_ext.ford_safety_param), because the panda is told then which check to run: it steers with "Firmware Lateral
Control" on and a row for the module. A module without a row of its own (no answer, software not in the table, a row
kept on the fallback or not supported), or any module with that setting off, is steered by BluePilot's own lateral
(classic/, layer/lateral.py) with its own check: nothing of this controller's is proven on software nobody ran.
"Disable BP Lateral Control" gives comma's stock code; the host's CarController runs its stock path whenever
update() returns False.

This is the core: it takes the car's control and state and puts out the steering frame and what the module is
asked to steer for. What BluePilot adds for its users (the health check, the status for the UI and the log, the
host's per-frame inputs and the restart they trigger) is layer/lateral.py, which extends this class; the core
imports nothing of it (tests/test_core_imports.py).
"""
from ...car.ford.values import FordFlags
from ..can import fordcan_ext
from ..host_types import RequestState
from .human_turn import HumanTurnDetector
from .limits import (CURVATURE_TO_CAN, GAIN_CURVES, PANDA_BOUNDS, PATH_ANGLE_TO_CAN, STEER_DT, Copies, Ledger, curvature_band,
                     fit_path, max_lateral_accel, window)
from .request import REQUEST_STATES, request_state
from .strategy import FALLBACK_PRECISION, FALLBACK_RAMP_TYPE, match_car
from .values_ext import bound_of, firmware_control


# The path angle is held to what its rate takes back in this time, s. The module moves its copy of the
# path angle no faster than the row's rate, so a path angle built to the signal's range during a tight
# turn keeps the car turning for seconds after the plan has straightened. At 1 s the hold stopped tight
# slow turns short (a 25 m turn at 15 km/h got 0.868 of the request); at 3 s they get all of it, and the
# recorded turns show the same wind-up as at 1 s: nothing is built while the driver steers. Hands off, an abrupt exit at 15 km/h on 20 m keeps
# turning 2.8 s against
# 2.0 s to under 10 % of the turn, and at 20 km/h on 30 m 2.25 s against 2.15 s (a model of the truck with a
# servo fitted to drives).
# One value for every row: per-row values widened slow tight turns
PATH_ANGLE_UNWIND_TIME = 3.0


def _clip(value: float, low: float, high: float) -> float:
  return low if value < low else high if value > high else value


class PathController:
  def __init__(self, CP, safety_param: int, packer, CAN):
    """safety_param: the startup safety bits the panda was given (values_ext.ford_safety_param)."""
    self.CP = CP
    self.canfd = bool(CP.flags & FordFlags.CANFD)
    # the panda runs firmware control's check only when its bit was set at init (values_ext.firmware_control)
    self.active = firmware_control(safety_param)
    self.match = match_car(CP)
    self.row = self.match.plan  # the module's row, or the fallback's
    # the bound car init sent the panda, and what the panda holds for it (limits.PANDA_BOUNDS, as safety/ford.h
    # ford_bp_init reads it): its gain curve (0: path angle refused) and its CAN FD table (0: comma's cap)
    self.bound = bound_of(safety_param) if self.active else 0
    panda_curve, panda_limit = PANDA_BOUNDS.get(self.bound, (0, 0))
    # path angle: the row's switch, and the bound gives the panda a curve for it
    self.path_angle = self.row.uses_path_angle and panda_curve != 0
    # the gain curve and rates the panda bounds path angle with (0: none, no path angle)
    self.gain_curve = panda_curve if self.path_angle else 0
    # the panda's lateral acceleration table on CAN FD, as the bound gives it (0: comma's cap)
    self.limit_table = panda_limit
    self.path_angle = self.path_angle and self.gain_curve in GAIN_CURVES
    # the panda's ranges of the module's copies (limits.Copies), as the last frame left them
    self.copies = Copies()
    # the panda's own state, rebuilt from the frames it returned (limits.Ledger), frames not back taken as sent
    self.ledger = Ledger()
    self._sent = (0, 0)  # the last frame the module was sent, as the ledger knows it: the copies move toward it
    self._was_inactive = True  # the last frame sent was an inactive one (or none was sent yet)
    self.packer, self.CAN = packer, CAN
    self._counter = 0  # LatCtlPath_No_Cnt (CAN FD): steps on every frame, the inactive one too

    # what the panda holds as the last command: wire steps, controller's sign
    self.last_curvature = 0
    self.last_path_angle = 0
    # where the module's copy of the curvature signal is, in wire steps, not rounded (_path)
    self._curvature = 0.
    # our copy of the module's preview time (strategy.Preview): where the module's start-up leaves it, from when the
    # build starts, which is at or after the module starts (_preview)
    preview = self.row.preview
    self.preview_time = preview.t_start if self.path_angle and preview is not None else 0.
    # the core's two inputs besides the car's control and state, set before each frame (layer/lateral.py):
    self.panda_lateral_allowed = True  # every panda allows lateral control
    # send one inactive frame: the panda refused a steering frame, so it restarts from zero and the controller doesn't
    # know where the panda's last command is; the inactive frame restarts both from zero
    self._restart = False
    self._requesting = False
    # the driver's own turn: while it lasts, the inactive frame, which resets the module's curvature filter (human_turn.py)
    self.human_turn = HumanTurnDetector()
    self._v_ego = 0.
    # this frame's outcome, for the layer: the request state, the module's status, the request, the cap asked for
    # at most, and whether the panda's window held the command back
    self.state = RequestState.off
    self.pscm_status = None
    self.pscm_limit = None  # the module's limit status (PscmStatus.limit's values), None where it reports none
    self.pscm_state = None  # the module's lane-centering status (PscmState's values), None where it reports none
    self.request = 0.
    self.lat_accel_limit = 0.
    self.limited = False

  def _lat_accel_limit(self, v_ego: float) -> float:
    """The lateral acceleration to ask for at most, m/s^2: the panda's cap, or the module's own limit where lower."""
    limit = max_lateral_accel(self.canfd, self.limit_table, v_ego)
    row_limit = self.row.lat_accel(v_ego)
    return limit if row_limit is None else min(limit, row_limit)

  def _preview(self, curvature: float, precision: int) -> None:
    """Our copy of the module's preview time after one steering frame of this curvature (wire steps) and
    precision bit: it falls at once with curvature and recovers at the module's rate, steering or not, as the
    module's does from when it starts."""
    preview = self.row.preview
    if preview is None:  # a row without one has no path angle (StrategyRow.uses_path_angle), so it never gets here
      return
    target = preview.preview_time(curvature / CURVATURE_TO_CAN, precision)
    self.preview_time = min(target, self.preview_time + preview.t_rise * STEER_DT)

  def _path(self, want: float, v_ego: float, driver_steering: bool, engaging: bool = False) -> tuple[float, float, float]:
    """The path to ask for, before the panda's window: (curvature steps, path angle steps, the
    module's path angle gain in curvature steps per path angle step; 0 without path angle). engaging: the frame
    before this one was inactive, and the row's module takes the first frame after one whole (quick engage)."""
    row = self.row
    preview = row.preview
    if not self.path_angle or preview is None:  # path angle is only on a row with a preview (StrategyRow.uses_path_angle)
      return want, 0., 0.
    if engaging:
      # Quick engage: the module takes this frame whole once it no longer reports Active (executed per row,
      # StrategyRow.takes_frame_at_once), so it carries the whole request, as far as the panda's window lets it (a jerk
      # step from zero)
      curvature = want
    else:
      # At the module's own rate, from where its copy is. The position is kept unrounded: rounding
      # each frame's step would move the signal up to half a wire step a frame faster than the module does.
      curvature_step = row.curvature_rate * STEER_DT * CURVATURE_TO_CAN
      curvature = _clip(want, self._curvature - curvature_step, self._curvature + curvature_step)

    self._preview(curvature, row.precision)
    gain = preview.path_angle_gain(v_ego, self.preview_time) * CURVATURE_TO_CAN / PATH_ANGLE_TO_CAN

    # Two parts. Taking from the curvature signal what its slow rate still holds beyond the request
    # (down to no command at all) undoes itself as the curvature signal arrives. Anything past that
    # adds to what the module steers for and has to be taken back at the path angle's own rate: it is
    # held to PATH_ANGLE_UNWIND_TIME of that rate, and to nothing while the driver steers, because the
    # module yields to the driver's torque and what is built up then is still there when they let go.
    cancels = -curvature / gain
    # a hold of the turn while the driver steers was tried and left out
    added = 0. if driver_steering else row.path_angle_rate * PATH_ANGLE_UNWIND_TIME * PATH_ANGLE_TO_CAN
    path_angle = _clip((want - curvature) / gain, min(cancels, 0.) - added, max(cancels, 0.) + added)
    path_angle_step = row.path_angle_rate * STEER_DT * PATH_ANGLE_TO_CAN
    path_angle = _clip(path_angle, self.last_path_angle - path_angle_step, self.last_path_angle + path_angle_step)
    return curvature, path_angle, gain

  def step_lateral(self, CC, CS):
    """At STEER_STEP: the steering message. Returns (can_sends, the curvature asked of the module)."""
    status = getattr(CS, "pscm_status", None)
    # the module's limit status: from the frame it is sent in, 0x417 on the modules that send it there (the car state's
    # pscm_limit), else the status frame's (CAN FD, 0x3CC); None where the module reports none
    limit = getattr(CS, "pscm_limit", None)
    if limit is None and status is not None:
      limit = status.limit
    # its lane-centering status, for the log: the car state's pscm_lc_state where it is read (0x417 on those modules,
    # 0x3CC on CAN FD), else the status frame's. The request rule below reads the status frame alone, as before
    lc_state = getattr(CS, "pscm_lc_state", None)
    if lc_state is None and status is not None:
      lc_state = status.state
    curve = GAIN_CURVES.get(self.gain_curve)
    returns = getattr(CS, "steering_returns", None)
    # curve: always one with path angle on (the init keeps path angle to a gain curve the library has)
    if self.path_angle and curve is not None and returns is not None:
      # the frames the panda returned since the last frame: where its ranges and last command really are
      items = list(returns)
      del returns[:len(items)]
      refused = self.ledger.refused
      self.ledger.returned(items, curve)
      self.copies, self._sent, (self.last_curvature, self.last_path_angle) = self.ledger.now(curve)
      # a refused frame, known at the next frame (not one later, as from the count): restart now
      if self.ledger.refused > refused and self._requesting:
        self._restart = True
    state = request_state(CC.latActive, status, self.panda_lateral_allowed)
    if self.human_turn.update(bool(CC.latActive), bool(CS.out.steeringPressed), float(CS.out.steeringAngleDeg)) \
       and state in REQUEST_STATES:
      state = RequestState.driver_turn
    requesting = state in REQUEST_STATES
    restarting = requesting and self._restart
    if restarting:
      # an inactive frame, so the panda and the controller both restart from zero
      requesting = False
    self._restart = False
    self._requesting = requesting
    # quick engage on every engage, a restart's included: the first frame after an inactive one, on a row whose module
    # takes it whole
    engaging = requesting and self._was_inactive and self.row.takes_frame_at_once
    self._was_inactive = not requesting
    request = float(CC.actuators.curvature)
    want_request = request
    v_ego = max(CS.out.vEgoRaw, 1.0)
    self._v_ego = float(CS.out.vEgoRaw)
    lat_accel_limit = self._lat_accel_limit(v_ego)

    limited = False
    gain = 0.
    if requesting:
      max_curvature = lat_accel_limit / (v_ego * v_ego)
      want = _clip(want_request, -max_curvature, max_curvature) * CURVATURE_TO_CAN
      curvature, path_angle, gain = self._path(want, v_ego, bool(CS.out.steeringPressed), engaging)
      # without path angle, comma's band around the measured curvature, where the host's car state carries the sample its
      # panda measures on (the sunnypilot host: CarState.yaw_rate_meas, 0x077, and the speeds it can have used)
      band = None if self.path_angle else curvature_band(getattr(CS, "yaw_rate_meas", None),
                                                         getattr(CS, "yaw_rate_meas_speeds", None), float(CS.out.vEgoRaw))
      w = window(self.last_curvature, self.last_path_angle, CS.out.vEgoRaw, self.canfd, self.gain_curve,
                 self.copies if self.path_angle else None, self.limit_table, self._sent if self.path_angle else None, band)
      command = fit_path(curvature, path_angle, w, self.path_angle)
      self.last_curvature, self.last_path_angle, limited = command.curvature, command.path_angle, command.limited
      # the module's copy is where we asked, unless the window sent another whole step than the one asked for
      self._curvature = curvature if abs(command.curvature - curvature) <= 0.5 else float(command.curvature)
      ramp_type, precision = self.row.ramp_type, self.row.precision
    else:
      # The inactive frame: everything zero, as the panda requires. Its last command is zero from
      # here, so the next ramp starts from zero on both sides. It carries the row's ramp type: the frame with request
      # 0 sets how fast the module ramps its torque out after a disengage (executed). The
      # restart frame after a refused frame carries 0, the type a module notices least for one frame (BA executed).
      self.last_curvature = self.last_path_angle = 0
      self._curvature = 0.
      ramp_type, precision = (FALLBACK_RAMP_TYPE if restarting else self.row.ramp_type), FALLBACK_PRECISION
      if self.path_angle:
        # the module's preview time recovers while it isn't steering too
        self._preview(0., precision)

    msgs = self._frame(requesting, ramp_type, precision, self.last_curvature, self.last_path_angle)
    if self.path_angle and curve is not None:
      self.ledger.frame(msgs[0][1], self.last_curvature, self.last_path_angle, curve)
      self.copies, self._sent, _ = self.ledger.now(curve)

    # what the module is asked to steer for: curvature plus path angle in its own gain
    commanded = (self.last_curvature + gain * self.last_path_angle) / CURVATURE_TO_CAN
    self.state, self.pscm_status, self.request, self.lat_accel_limit, self.limited = state, status, request, lat_accel_limit, limited
    self.pscm_limit = None if limit is None else int(limit)
    self.pscm_state = None if lc_state is None else int(lc_state)
    return msgs, commanded

  def _frame(self, request: bool, ramp_type: int, precision: int, curvature: int, path_angle: int) -> list:
    """Ford's path message for one steering frame: LateralMotionControl on CAN, LateralMotionControl2 on CAN FD.
    curvature and path_angle are wire steps in the controller's sign, both zero when request is False."""
    # the wire's sign is the opposite of the controller's
    wire_curvature = -curvature / CURVATURE_TO_CAN
    wire_path_angle = -path_angle / PATH_ANGLE_TO_CAN
    if not self.canfd:
      return [fordcan_ext.create_lat_ctl_msg(self.packer, self.CAN, request, ramp_type, precision, 0., wire_path_angle,
                                             wire_curvature, 0.)]
    counter, self._counter = self._counter, (self._counter + 1) % 0x10
    return [fordcan_ext.create_lat_ctl2_msg(self.packer, self.CAN, 1 if request else 0, ramp_type, precision,
                                            0., wire_path_angle, wire_curvature, 0., counter)]
