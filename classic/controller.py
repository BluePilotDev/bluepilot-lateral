"""
BluePilot's own Ford lateral (bp-dev's, BluePilotDev/bluepilot-lateral fc63ddac0): the controller layer/lateral.py
runs for a Ford that firmware control doesn't steer ("Database Tuning" off, or no row for its steering module).

Changes from bp-dev, each for an enhancement of firmware control that isn't about reading firmware:
  - the driver's own turn sends the inactive frame in curvature mode too, as angle mode and firmware control do: it
    resets the module's curvature filter (core/human_turn.py), where bp-dev's zeroed active frame did not;
  - lateral follows the panda: while the panda doesn't allow lateral control (a speed mismatch under MADS), the
    inactive frame, which it always takes, instead of frames it refuses;
  - the angle-mode bits ride on the host's own Lane_Assist_Data1 (lka_bits), which also gives Ford's own lane keeping
    back while openpilot isn't steering;
  - "Disable BP Lateral Control" is read at car init only (the host then runs comma's stock path for the drive).

Holds the two strategies, LateralCurvExt and LateralAngleExt, with the inputs and state they
share, and does the strategy dispatch and message assembly. Lives above both strategy modules
(rather than inside either) so it can call into both without the circular import that would
result from one depending on the other.

The CarController owns apply_curvature_last, which the stock and BluePilot paths share: it is
passed into step_lateral and the result returned, so switching BluePilot lateral off mid-drive
continues from the last command, as before.
"""

import math
from types import SimpleNamespace

from ...car import scale_rot_inertia_per_mass, scale_tire_stiffness_per_mass
from ...car.ford.values import CarControllerParams, FordFlags
from ...car.vehicle_model import VehicleModel
from ..can import fordcan_ext
from .lateral_angle_ext import LateralAngleExt
from .lateral_curv_ext import LateralCurvExt, PrimaryLateralControl
from ..params.param_store import ParamStore
from ..core.values_ext import FordSafetyFlagsSP
from .values import FORD_PINION_WHEELBASE
from .human_turn import HumanTurnDetector
from ..host_types import ClassicStatus, LateralInputs
from .lateral_inputs import ModelView, VehicleParamsView, lateral_inputs_complete


def pinion_vehicle_model(CP):
  """Vehicle model for the pinion-angle curvature measurement: CarSpecs, except where BluePilot's
  pinion geometry uses another wheelbase (FORD_PINION_WHEELBASE, the same value as the C table),
  keeping the platform's weight split and tire model."""
  wheelbase = FORD_PINION_WHEELBASE.get(CP.carFingerprint)
  if wheelbase is None:
    return VehicleModel(CP)
  center_to_front = wheelbase * CP.centerToFront / CP.wheelbase
  front, rear = scale_tire_stiffness_per_mass(wheelbase, center_to_front, CP.tireStiffnessFactor)
  inertia = scale_rot_inertia_per_mass(wheelbase)
  # Both VehicleModel signatures: upstream's per-mass fields, and the mass-scaled ones an older host's
  # model reads, at unit mass (mass cancels out of the model, so the two are the same model).
  return VehicleModel(SimpleNamespace(
    rotationalInertiaPerMass=inertia, wheelbase=wheelbase,
    centerToFront=center_to_front, steerRatio=CP.steerRatio,
    tireStiffnessFrontPerMass=front, tireStiffnessRearPerMass=rear,
    mass=1.0, rotationalInertia=inertia, tireStiffnessFront=front, tireStiffnessRear=rear, steerRatioRear=0.))


class InputTracker:
  """The model / vehicle-parameter inputs both strategies read, and the car's measured curvature.
  Owned by BluePilotLateral and updated once per frame from the host's LateralInputs, before either
  strategy runs."""

  def __init__(self, CP, safety_param: int):
    # Model / vehicle-parameter inputs arrive per frame from the host (see update)
    self.VM = pinion_vehicle_model(CP)  # used only for the pinion-angle curvature measurement
    self.model = None
    self.lp = None
    self.lateral_delay = 0.0

    # BluePilot: steering-angle curvature measurement (bad-yaw-sensor workaround).
    # Mirrors the STEER_ANGLE_CURVATURE flag the safety firmware reads from
    # current_safety_param_sp -- both layers must always agree, so this is init-time
    # state from the startup safety bits (core/values_ext.ford_safety_param), never a live settings read:
    # a live flip against stale firmware would fight the panda.
    self.bp_pinion_curvature_enabled = bool(safety_param & FordSafetyFlagsSP.STEER_ANGLE_CURVATURE)

  def get_current_curvature(self, CS):
    """Measured curvature of the car right now (OP sign convention).

    The single measurement source for every BluePilot lateral consumer: the deviation
    clip, the stall detector, and the shadow curvature published to ford.h's angle-mode
    deviation check. The default source is the RCM yaw rate -- the same family stock
    ford.h derives its angle_meas from. The shadow value judged against that check must
    always come from the same measurement as the check's own reference, so route all
    reads through here.

    With the steering-angle curvature measurement enabled (FordPrefSteerAngleCurvature
    toggle -> FordSafetyFlagsSP.STEER_ANGLE_CURVATURE), the pinion angle via the vehicle
    model is used instead: some vehicles (e.g. a 2021 Explorer with a faulty RCM)
    broadcast implausible VehYaw_W_Actl (sign-inverted vs IMU and steering geometry)
    while its CAN quality flag still reads OK. The pinion angle (SteeringPinion_Data,
    PSCM) is an equivalent measurement, independently validated against the comma IMU
    (corr +0.99), and the panda safety angle_meas switches to the same source (see
    bluepilot_lateral/safety/ford.h) -- the layers always agree. angleOffsetDeg/roll come from
    liveParameters (paramsd, IMU-derived, not the car yaw sensor).
    """
    if self.bp_pinion_curvature_enabled:
      angle_offset_deg = self.lp.angleOffsetDeg if self.lp is not None else 0.0
      roll = self.lp.roll if self.lp is not None else 0.0
      return -self.VM.calc_curvature(math.radians(CS.out.steeringAngleDeg - angle_offset_deg),
                                     CS.out.vEgoRaw, roll)
    return -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)

  def update(self, li: LateralInputs):
    """Take this frame's model / vehicle-parameter inputs from the host and update the vehicle model.

    A frame is used only if it has the full modelV2 shape this code indexes into (33 path points,
    both inner lane lines, 3+ probs/stds); anything else is ignored and the previous inputs are
    kept, exactly as a stale SubMaster message was. That also makes fuzzed or partial inputs
    safe: the producer's valid flag is necessary but not trusted on its own."""
    if li.valid and lateral_inputs_complete(li):
      self.model = ModelView(li)
      self.lp = VehicleParamsView(li)
      self.lateral_delay = li.lateralDelay

    if self.lp is not None:
      x = max(self.lp.stiffnessFactor, 0.1)
      sr = max(self.lp.steerRatio, 0.1)
      self.VM.update_params(x, sr)


class _LateralOff:
  """CarControl as the strategies see it while the panda doesn't allow lateral control: latActive False, the rest as
  it is."""
  latActive = False

  def __init__(self, CC):
    self._CC = CC

  def __getattr__(self, name):
    return getattr(self._CC, name)


class SharedLateralState:
  """The values both strategies read and write, so either mode sees what the other left, as when
  the strategies were mixins on one object. bp_curvature_deviation_limited is the BluePilot UI's
  deviation flag, from whichever mode ran."""

  def __init__(self):
    self.path_angle_last = 0.0
    self.precision_type = 1  # 1=Precise, 0=Comfortable
    self.bp_curvature_deviation_limited = False
    self.human_turn_detector = HumanTurnDetector()


class ClassicLateral:
  def __init__(self, CP, safety_param: int, packer, CAN):
    """safety_param: the startup safety bits the panda was given (core/values_ext.ford_safety_param); layer/lateral.py
    builds this only when they run BluePilot's own check (core/values_ext.classic_control)."""
    self.CP = CP
    self.frame = 0
    self.inputs = InputTracker(CP, safety_param)
    self.shared = SharedLateralState()
    self.curv = LateralCurvExt(self.inputs, self.shared)
    self.angle = LateralAngleExt(CP, self.inputs, self.shared)
    self.packer = packer
    self.CAN = CAN

    self.lateral_uncertainty = 0.0  # from whichever strategy ran last, for status()
    self.human_turn_paused = False  # the inactive frame for the driver's own turn went out this frame, either mode
    self.lat_active = False  # the last steering frame asked to steer
    self.path_angle = 0.0  # the last steering frame's path angle, rad, the controller's sign
    self.panda_lateral_allowed = True  # every panda allows lateral control (LateralInputs.pandaLateralAllowed)

  def update(self, inputs: LateralInputs, params: ParamStore, frame):
    """Every frame: take this frame's model / vehicle-parameter inputs and settings, both from the host
    (HOSTS.md)."""
    self.frame = frame
    self.inputs.update(inputs)
    self.panda_lateral_allowed = bool(inputs.pandaLateralAllowed)
    self.curv.update_lateral_params(params)
    self.angle.update_angle_params(params)

  @property
  def angle_mode(self) -> bool:
    return self.curv.primary_lateral_control == PrimaryLateralControl.angle

  def step_lateral(self, CC, CS, actuators, apply_curvature_last):
    """At STEER_STEP: the steer message(s). Returns (can_sends, apply_curvature): the CarController
    keeps it and passes it back next time as apply_curvature_last."""
    # BluePilot: select the BP lateral strategy by primary control variable.
    #   angle     -> LateralAngleExt: kappa -> path_angle (c1), apply_curvature held at 0.
    #   curvature -> LateralCurvExt: full 4-signal curvature-primary (default).
    # Both return a LateralResult packed identically below.
    # Do not run the stock curvature limits here or overwrite apply_curvature_last before the
    # strategy runs. Panda rate-checks desired_curvature vs the last TX on the bus; that must match
    # the prior frame's lat.apply_curvature only (not an intermediate stock-limited value).
    # BluePilot: while the panda doesn't allow lateral control (a speed mismatch under MADS, or before its own state has
    # caught up with an engagement), the strategies run as if lateral were off: they send the inactive frame, which the
    # panda always takes (and the module keeps hearing from us), instead of frames it would refuse, and they ramp back
    # in from zero, as the panda's own last command is. Firmware control's request rule (core/request.py) and the stock
    # path under MADS do the same
    if CC.latActive and not self.panda_lateral_allowed:
      CC = _LateralOff(CC)
    angle_mode = self.angle_mode
    if angle_mode:
      lat = self.angle.update_angle_strategy(CC, CS, actuators)
    else:
      lat = self.curv.update(CC, CS, actuators, apply_curvature_last, self.CP)
    apply_curvature = float(lat.apply_curvature)
    self.lateral_uncertainty = float(lat.lateralUncertainty)

    # BluePilot: the driver's own turn sends lateral inactive (mode 0) while it lasts, in both modes, so the PSCM
    # resets its curvature filter and releases cleanly instead of turning on after the driver straightens (and
    # stalling 2-3 s on re-engage, observed on Mach-E). Panda-clean: every classic check has a legitimate
    # !steer_control_enabled branch for the zeroed frames. On release, angle mode's path_angle ramps back from 0
    # through its soft ROC and curvature mode's command through its post-reset ramp (lateral_curv_ext.py).
    # bp-dev's curvature mode sent zeroed signals with the mode still active instead (core/human_turn.py).
    # The stall blip (lateral_angle_ext.py) rides the same mode-0 path: a short pulse that
    # resets the PSCM's post-override attenuation when the deviation clip deadlocks hands-free.
    human_turn = self.angle.angle_human_turn_active if angle_mode else self.curv.human_turn
    self.human_turn_paused = bool(CC.latActive and human_turn)
    lat_active = CC.latActive and not human_turn and not (angle_mode and self.angle.angle_stall_blip_active)
    if not lat_active:
      # the inactive frame carries nothing: the panda requires every signal at zero (ramp and precision are free)
      lat = lat._replace(apply_curvature=0.0, path_offset=0.0, path_angle=0.0, curvature_rate=0.0)
      apply_curvature = 0.0
    self.lat_active = bool(lat_active)
    self.path_angle = float(lat.path_angle)

    can_sends = []
    if self.CP.flags & FordFlags.CANFD:
      mode = 1 if lat_active else 0
      counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
      can_sends.append(fordcan_ext.create_lat_ctl2_msg(
        self.packer, self.CAN, mode, lat.ramp_type, lat.precision_type,
        -lat.path_offset, -lat.path_angle, -lat.apply_curvature, -lat.curvature_rate, counter
      ))
    else:
      can_sends.append(fordcan_ext.create_lat_ctl_msg(
        self.packer, self.CAN, lat_active, lat.ramp_type, lat.precision_type,
        -lat.path_offset, -lat.path_angle, -lat.apply_curvature, -lat.curvature_rate
      ))
    return can_sends, apply_curvature

  def status(self) -> ClassicStatus:
    """This frame's values for a BluePilot UI (HOSTS.md), as BP7 sets them on its car controller."""
    angle_mode = self.angle_mode
    return ClassicStatus(
      lateralUncertainty=self.lateral_uncertainty,
      angleRateLimited=bool(angle_mode and self.angle.bp_angle_rate_limited),
      curvatureRateLimited=bool(angle_mode and self.angle.bp_curvature_rate_limited),
      curvatureDeviationLimited=bool(self.shared.bp_curvature_deviation_limited),
      humanTurnLateralPaused=self.human_turn_paused,
      stallBlipActive=bool(angle_mode and self.angle.angle_stall_blip_active),
      primary_lateral_control=int(self.curv.primary_lateral_control),
    )

  def lka_bits(self) -> tuple[bool, float]:
    """The angle-mode bits for the host's own Lane_Assist_Data1 (can/fordcan_ext.with_angle_mode_bits): whether
    angle mode is engaged, and its shadow curvature in the wire's sign (Ford's: negated, matching the
    path_angle/apply_curvature wire convention the panda's angle_meas is calibrated against). The panda latches both
    from every frame it sends (safety/classic/ford.h ford_bpc_lka_tx)."""
    angle_mode_engaged = self.angle_mode
    shadow_curvature = -self.angle.bp_kappa_cmd if angle_mode_engaged else 0.0
    return angle_mode_engaged, shadow_curvature
