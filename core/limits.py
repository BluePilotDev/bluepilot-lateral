"""
BluePilot: the steering limits, defined once for the controller. The panda applies the same numbers
(safety/lateral.h ford_bp_path_cmd_checks, safety/ford.h FORD_BP_LIMITS), and
safety/tests/test_ford_bluepilot_window.py runs this module's output through the compiled check.

The numbers are comma's (opendbc/safety/lateral.h, opendbc/car/lateral.py), except the lateral
acceleration cap on CAN FD, which is each row's own module's executed table where its bound names one.

A Ford steering module follows the path it is sent at its preview distance, so the curvature it steers
for is curvature + K2 * path angle. It accepts a path angle at all only for a
module whose table row has path angle on: car init sends the number of the row's bound (values_ext BP_BOUND), and the
panda's bound gives that module's gain curve and rates (PANDA_BOUNDS, GAIN_CURVES below). The module steers by its own copies of
the two signals, which it moves toward each frame at its rates or drops to zero, so the panda keeps the range each
copy can be in (Copies: both ends moved toward the last frame sent at the module's rate, that frame and zero always
inside). It bounds what the frame steers for at the largest K2 the module can have at this speed
(path_angle_gain_max), and the most the copies' ranges can steer for once the module has the frame, by lateral
acceleration, and the wire by lateral jerk. window() is those bounds as the controller sees them, and fit_path()
puts a path command inside them, so the panda accepts every frame by construction:
  - the window starts from the last command the panda saw, which is zero after any inactive frame (an inactive frame
    changes nothing in the ranges: zero is inside them already);
  - it is one lateral-jerk step wide either way, at the car's speed. The panda reads its limits at a
    speed 1 m/s off in the permissive direction, which is the margin for a speed sample that arrives
    between two frames;
  - the gain is the other way round. It falls with speed, and a gain assumed too low lets through
    more than a module with a higher one should get, so the panda reads it at the lowest of its
    recent speed samples and the window reads it PANDA_SPEED_MARGIN lower still: at or above the
    panda's, so every frame inside the window is inside the panda's bound;
  - the controller moves its copies one steering frame at a time; the panda moves its own by its clock, so the
    window keeps FRAME_TIMING of a frame inside the panda's limits on them;
  - where the copies can steer past a cap that fell, the panda takes a frame only if it raises nothing; the window
    then puts the curvature BACK_LEAD_FRAMES nearer zero than its copy can be, so the module comes back at its own
    pace, a frame lost on the way included;
  - on a row without path angle, on a host whose panda measures the curvature on 0x077 (the brake module's
    compensated yaw rate, the one the module steers on), comma's band around the measured curvature: the window keeps
    the command within CURVATURE_ERROR of the curvature at every speed the panda can have divided the newest sample by
    (curvature_band), and where the band lies outside the jerk step, the step's end nearest it, which the panda
    requires (it winds a command outside the band toward it by its smaller relaxed step). Where the band lies past the
    row's own cap the cap holds, and the panda can refuse that frame (an accepted risk, the build's docs).

Everything is in the controller's sign (left positive) and in wire steps; the wire's sign is the
opposite and is applied where the frame is packed.
"""
import math
from dataclasses import dataclass

from ...car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from ...car.ford.values import CarControllerParams
from ...car.lateral import ISO_LATERAL_ACCEL
from . import module_tables
from .module_tables import ModulePreview

CURVATURE_TO_CAN = 50000        # wire steps per 1/m (LatCtlCurv_No_Actl, 2e-5 1/m per step)
CURVATURE_MAX_CAN = 1000        # 0.02 1/m, the largest curvature the signal carries either way
PATH_ANGLE_TO_CAN = 2000        # wire steps per rad (LatCtlPath_An_Actl, 0.0005 rad per step)
PATH_ANGLE_MAX_CAN = 1000       # 0.5 rad, the largest path angle the signal carries either way

AVERAGE_ROAD_ROLL = 0.06        # ~3.4 degrees, 6% superelevation
# comma's lateral jerk limit: lower than the 5.0 m/s^3 of ISO 11270
MAX_LATERAL_JERK = 3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL)                       # ~3.6 m/s^3
# After the safety mode is set the panda accepts no steering frame until an inactive frame has gone out and this long
# after it, s (safety/lateral.h BP_INIT_HOLD_US). Two things must be over by then, each counted from that inactive frame:
#   - the module has dropped its copies to zero (the panda's ranges start at zero whatever it was sent before), measured
#     from the neutral frame reaching the steering law: within 24 ms for 0.5 rad on BD, BA, the Lightning, the Ranger,
#     the Mustang 2024, the Maverick, LX6C and the Explorer, 28 ms on the 2021-22 Mach-E;
#     the 2024-26 F-150's 0.5 rad case is estimated, not run (12 ms for its own case, and its
#     copy falls at the inactive state's 30 rad/s, 17 ms for 0.5 rad, by arithmetic);
#   - the six speed samples the cap is read at are in (they are zero until then): 120 ms at 0x415's 20 ms (comma's
#     six-sample rule, compiled; the 20 ms period logged on every Ford).
# 28 + 120 ms, rounded up to 150 ms (the 2 ms a choice). Not executed: the receive chains of P1MC,
# M1MC / L1MC, NZ6C and LX6C, a chain that held a frame longer than modeled would steer
# for its last frame longer. Before, the hold was 2 s, a choice.
# The gate is time since the first admitted inactive frame: neither the received speed samples nor the module's
# readiness is an input to it
INIT_HOLD = 0.15
# comma's lateral acceleration cap: highway curves are rolled in the direction of the turn
MAX_LATERAL_ACCEL = ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL)        # ~3.6 m/s^2

STEER_DT = DT_CTRL * CarControllerParams.STEER_STEP  # s between two steering frames
CURVATURE_ERROR = CarControllerParams.CURVATURE_ERROR  # 1/m: comma's band around the measured curvature (the panda's 100 steps)
CURVATURE_ERROR_MIN_SPEED = 9.0  # m/s: comma's car controller keeps its band from here, under the panda's 10 m/s
PANDA_SPEED_MARGIN = 1.0        # m/s: how far the panda's lowest recent speed sample may be under the car state's


@dataclass(frozen=True)
class LimitTable:
  """One steering module's own lateral acceleration limit by speed in the mode BluePilot requests, executed, or comma's
  cap for a module without one: the panda's cap on CAN FD for a row that names it (safety/ford_limit_tables.h holds the
  same numbers, pinned by tests/test_limits.py). Every table falls or stays flat with speed (the generator checks), so
  the panda reads it at its lowest recent speed sample less 1 m/s and the controller at the car's speed, under it."""
  speeds_kph: tuple[float, ...]
  lat_accel: tuple[float, ...]

  def at(self, speed: float) -> float:
    """m/s^2 at this speed (m/s), never above comma's cap."""
    return min(MAX_LATERAL_ACCEL, _interp(speed * 3.6, self.speeds_kph, self.lat_accel))


# The panda's tables, by the index a bound gives (module_tables.ModuleRow.panda_limit, 1-based; PANDA_BOUNDS below):
# generated (core/module_tables.py PANDA_LIMITS). None there is a module without a limit of its own:
# comma's cap, on the first table's axis as the header has it
_AXIS = next(t.speeds_kph for t in module_tables.PANDA_LIMITS if t is not None)
LIMIT_TABLES: dict[int, LimitTable] = {
  index: LimitTable(t.speeds_kph, t.lat_accel) if t is not None else LimitTable(_AXIS, (MAX_LATERAL_ACCEL,) * len(_AXIS))
  for index, t in enumerate(module_tables.PANDA_LIMITS, start=1)}


# The panda's bounds, by the number car init sends it (values_ext bound_of; module_tables.ModuleRow.panda_bound,
# 1-based): (gain curve, limit table), each 1-based, 0 for none. Generated (core/module_tables.py PANDA_BOUNDS, the same as
# safety/ford_bounds.h). A number it doesn't have: no bound (no path angle, comma's cap)
PANDA_BOUNDS: dict[int, tuple[int, int]] = dict(enumerate(module_tables.PANDA_BOUNDS, start=1))


def bound_with(curve: int | None = None, limit: int | None = None) -> int:
  """The first bound number with this gain curve and / or limit table (tests and tools); 0: none."""
  for number, (c, lim) in PANDA_BOUNDS.items():
    if (curve is None or c == curve) and (limit is None or lim == limit):
      return number
  return 0


def max_lateral_accel(canfd: bool, limit_table: int = 0, speed: float = 0.) -> float:
  """The panda's lateral acceleration cap, m/s^2: comma's on CAN; on CAN FD the row's own table at this speed (m/s)
  where car init named one the panda has (safety/ford.h ford_bp_lmc_tx), else comma's."""
  table = LIMIT_TABLES.get(limit_table) if canfd else None
  return MAX_LATERAL_ACCEL if table is None else table.at(speed)


def _interp(x: float, xs: tuple[float, ...], ys: tuple[float, ...]) -> float:
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])
  return ys[-1]


@dataclass(frozen=True)
class GainCurve:
  """One steering module's path angle gain by speed, from its own firmware. The module previews
  d = 0.28 * v_kph * T ahead, with T never under preview_time_min once it is running and at
  preview_time_at_start when it starts (module_tables.ModuleRow.t_start), takes the upper distance where d is past
  it and else at least the lower one (the modules' own order, executed on BD and RB3C), and steers for
  K2(d) per radian, linear between
  the points of its table. Each distance point is the least of itself and every later one, so the gain
  never rises with speed: the panda reads it at its lowest recent speed sample. Made from the generated
  core/module_tables.py; safety/ford_gain_curves.h holds the same numbers (pinned by tests/test_limits.py)."""
  curvature_rate: float             # 1/m per s: how fast the module moves its copy of the curvature signal
  path_angle_rate: float            # rad/s: the same for the path angle signal
  preview_time_min: float           # s
  speeds_kph: tuple[float, ...]     # the speed points of the two distance tables
  d_low: tuple[float, ...]          # m
  d_high: tuple[float, ...]         # m
  k2: tuple[float, ...]             # 1/m per rad at GAIN_D_AXIS
  preview_time_at_start: float = math.inf  # s: T when the module starts, where it is under preview_time_min
  margin: float = 1.0               # the panda's bound over this gain (path_angle_gain_max): generated per curve

  @classmethod
  def from_module(cls, m: ModulePreview, preview_time_at_start: float = math.inf, margin: float = 1.0) -> "GainCurve":
    least = lambda v: tuple(min(v[i:]) for i in range(len(v)))  # noqa: E731
    return cls(m.curvature_rate, m.path_angle_rate, m.t_min, m.speeds_kph, least(m.d_low), least(m.d_high), m.k2, preview_time_at_start,
               margin)

  def gain(self, speed: float) -> float:
    v_kph = speed * 3.6
    d = 0.28 * v_kph * min(self.preview_time_min, self.preview_time_at_start)
    d_high = _interp(v_kph, self.speeds_kph, self.d_high)
    d = d_high if d > d_high else max(d, _interp(v_kph, self.speeds_kph, self.d_low))
    return _interp(d, GAIN_D_AXIS, self.k2)


# The modules whose rows have path angle on, by the index car init sends the panda (module_tables.ModuleRow.panda_curve),
# each from its own measurements, with its preview time when it starts from its executed start-up (the lowest of its rows'):
# all generated (core/module_tables.py PANDA_CURVES, PANDA_CURVES_T_START; safety/ford_gain_curves.h the same).
_PANDA_MODULES = module_tables.PANDA_CURVES
# The distance axis of their K2 tables, m: the same on every one (tests/test_limits.py)
GAIN_D_AXIS = _PANDA_MODULES[0].k2_distances
GAIN_CURVES: dict[int, GainCurve] = {index: GainCurve.from_module(m, t, margin) for index, (m, t, margin)
                                     in enumerate(zip(_PANDA_MODULES, module_tables.PANDA_CURVES_T_START, module_tables.PANDA_CURVES_MARGIN,
                                                      strict=True), start=1)}


# The panda's bound is the module's own gain with a margin, because the module reads its K2 table in its own
# way and at its own speed, and the bound must not fall under what it reads:
#   - in fixed point (speed in 1/64 km/h, table fractions in 1/256, truncated): at most 0.45 % above the float
#     lookup of the same tables (MODULE_K2_FIXED_POINT). Executed: the 2021-23 F-150's own lookups, on a model of
#     its module, at 21,076 speeds and preview times. The older library's lookups, run on the Explorer, the
#     Maverick and LX6C, are in float and equal the table;
#   - at its own speed reading. Executed on the 2021-23 F-150 (BD): the module's speed is the larger of the faster
#     wheel of one axle and the brake module's speed, which is the one the panda reads, slewed at 50 km/h/s and
#     truncated to 1/64 km/h. So it is under the panda's only by that truncation and by the age of the sample it
#     holds: the panda's over the module's is at most (v + a * age) / (v - 1/64 km/h) (module_speed_allowance):
#     1.068 at 5 km/h, 1.017 at 20, 1.003 at 120. Not executed: the age, 30 ms, at 3 m/s^2 (the operating system's
#     timing was not run); that the cell the module keeps the brake module's speed in is that signal (modeled); below about 5 km/h; a truck
#     configured without the brake module's speed (no stability
#     control); every program but BD. Where it is not executed the allowance stays this project's choice, 6 %.
# Each curve has its own margin (module_tables.PANDA_CURVES_MARGIN, generated with what it rests on per row,
# PANDA_CURVES_MARGIN_BASIS): the least that covers every row on the curve, rounded up to the hundredth. With BD's executed
# inputs BD alone needs 1.027 (at about 22 km/h; the sample's age is the choice above: 1.048 at 6 m/s^2, 1.073 at 9.8), but its
# curve also serves the Lightning, whose speed chain was not run, so the curve takes 1.0949 -> 1.10; the Explorer's curve is
# flat at its start (T 0), so no speed error moves it: float32 rounding alone, 1.01. tests/test_limits.py derives every one.
MODULE_K2_FIXED_POINT = 1.0045
MODULE_SPEED_TRUNCATION = 1 / 64 / 3.6  # m/s: the module's speed in 1/64 km/h, truncated (executed on BD)
MODULE_SPEED_SAMPLE_LEAD = 3.0 * 0.030  # m/s: how far the panda's sample may be ahead, 3 m/s^2 over 30 ms (not executed)
MODULE_SPEED_ALLOWANCE = 0.06           # where the module's speed chain was not run: this project's choice


def module_speed_allowance(speed: float) -> float:
  """How far under the panda's speed sample the 2021-23 F-150's module may read its speed, as a share, at this
  speed (m/s), from its executed speed chain: 1 - (v - 1/64 km/h) / (v + a * age)."""
  return 1. - (speed - MODULE_SPEED_TRUNCATION) / (speed + MODULE_SPEED_SAMPLE_LEAD)


# each curve's largest K2 lookup ratio over its rows (module_tables.PANDA_CURVES_MARGIN_BASIS): BD's fixed point or the
# older library's float
GAIN_CURVE_LOOKUP: dict[int, float] = {index: max(lookup for _, lookup, _ in basis)
                                       for index, basis in enumerate(module_tables.PANDA_CURVES_MARGIN_BASIS, start=1)}


def path_angle_gain_max(speed: float, curve: int = 0) -> float:
  """The most curvature the steering module adds per radian of path angle at this speed, 1/m per rad: its own
  firmware's curve (GAIN_CURVES) with its margin; 0 for curve 0 or one the panda doesn't have, where it
  accepts no path angle (safety/lateral.h ford_bp_path_angle_gain_max)."""
  return GAIN_CURVES[curve].margin * GAIN_CURVES[curve].gain(speed) if curve in GAIN_CURVES else 0.


def _clip(value: float, low: float, high: float) -> float:
  return low if value < low else high if value > high else value


# How far the panda's clock may count from the controller's frame between two frames, in frames: the window takes the
# panda's ranges of the module's copies moved for this much less (at least as wide as the panda's) to judge a frame,
# and for this much more (at most as wide) for what the copies could already steer for. A frame further off may be
# refused; the controller then restarts, as after any refused frame.
FRAME_TIMING = 0.25
# Where the copies can steer past a cap that fell, how far nearer zero than the curvature copy the controller puts the
# frame, in frames of the module's rate: the copy then comes back as fast as the module moves it, a frame lost on the
# way included.
BACK_LEAD_FRAMES = 1.75


@dataclass(frozen=True)
class Copies:
  """Where the panda holds the steering module's own copies of the curvature and path angle signals, wire steps
  (safety/lateral.h FordBpLateralState): a range per copy, both ends moved toward the last frame the module was sent at
  its rates, that frame and zero always inside."""
  curvature_low: float = 0.
  curvature_high: float = 0.
  path_angle_low: float = 0.
  path_angle_high: float = 0.

  def moved(self, curvature: int, path_angle: int, curve: GainCurve, frames: float = 1.) -> "Copies":
    """This many steering frames later, toward the last frame sent (an inactive one has both zero)."""
    c = curve.curvature_rate * STEER_DT * CURVATURE_TO_CAN * frames
    p = curve.path_angle_rate * STEER_DT * PATH_ANGLE_TO_CAN * frames
    return Copies(min(self.curvature_low + c, min(curvature, 0)), max(self.curvature_high - c, max(curvature, 0)),
                  min(self.path_angle_low + p, min(path_angle, 0)), max(self.path_angle_high - p, max(path_angle, 0)))

  def took(self, curvature: int, path_angle: int) -> "Copies":
    """Once this frame is sent: anywhere they were, or at the frame itself."""
    return Copies(min(self.curvature_low, curvature), max(self.curvature_high, curvature),
                  min(self.path_angle_low, path_angle), max(self.path_angle_high, path_angle))


# Frames kept while not back from the panda; past it the oldest is taken as sent. A healthy host returns each frame
# within pandad's 10 ms cycle, so at most one is not back at a steering frame; this bounds the list on a host whose
# pandad returns none, or whose returns stopped (a memory bound, not a rule of the panda's)
# Kept when the late-return enumeration was removed
LEDGER_UNRETURNED = 8


class Ledger:
  """The panda's own state for the path check (safety/lateral.h: the ranges of the module's copies, the last frame the
  module was sent, the last command), rebuilt from what the panda returned rather than from what the controller sent.
  The panda handles each frame in order and returns each one, with its bytes, into one queue: refused at once (bus +
  0xC0), or on the bus once sent (bus + 0x80), in the order it put them there (board/drivers/can_common.h can_send,
  fdcan.h). So each frame's fate is known exactly: taken, refused, or never reached it (a later frame came back from the
  bus and this one did not). A frame whose return has not come yet is taken as sent, as the controller assumed before
  it knew; once it comes the state is rebuilt from the last frame whose fate was known. A late or lost return costs at
  most one refused frame and one restart frame; on a host whose pandad returns none
  every frame is taken as sent, which is the controller's own count of what it sent."""

  TAKEN, REFUSED, LOST = 1, 2, 3

  def __init__(self):
    self.copies = Copies()     # as the panda holds them after the last frame whose fate, and every earlier one's, is known
    self.sent = (0, 0)         # the last frame the module was sent (curvature, path angle), wire steps
    self.last = (0, 0)         # the panda's last command: zero after a refusal
    self.pending: list[list] = []  # [bytes, curvature, path angle, fate or None], in the order sent
    self.refused = 0           # frames found refused, for the restart

  def frame(self, dat: bytes, curvature: int, path_angle: int, curve: GainCurve) -> None:
    self.pending.append([bytes(dat), curvature, path_angle, None])
    while len(self.pending) > LEDGER_UNRETURNED:
      # returns that never came (a host that returns none, or returns that stopped): the oldest taken as sent
      self.copies, self.sent, self.last = self._apply((self.copies, self.sent, self.last), self.pending.pop(0), curve)

  def returned(self, returns, curve: GainCurve) -> None:
    """The steering frames the panda returned since the last call, in order: (bytes, True on the bus / False refused)."""
    for dat, on_bus in returns:
      i = next((k for k, f in enumerate(self.pending) if f[3] is None and f[0] == bytes(dat)), None)
      if i is None:
        continue
      self.pending[i][3] = self.TAKEN if on_bus else self.REFUSED
      self.refused += not on_bus
      if on_bus:
        # the panda puts its frames on the bus in the order it took them: one sent before, never back, never reached it
        for f in self.pending[:i]:
          if f[3] is None:
            f[3] = self.LOST
    while self.pending and self.pending[0][3] is not None:
      self.copies, self.sent, self.last = self._apply((self.copies, self.sent, self.last), self.pending.pop(0), curve)

  @classmethod
  def _apply(cls, state, f, curve: GainCurve):
    copies, sent, last = state
    copies = copies.moved(*sent, curve)  # the panda moves its ranges on its own clock, whatever the frame's fate
    fate = cls.TAKEN if f[3] is None else f[3]
    if fate == cls.TAKEN:
      return copies.took(f[1], f[2]), (f[1], f[2]), (f[1], f[2])
    return copies, sent, ((0, 0) if fate == cls.REFUSED else last)

  def now(self, curve: GainCurve):
    """(copies, last frame the module was sent, last command) after every frame sent, the frames not yet back taken as
    sent."""
    state = (self.copies, self.sent, self.last)
    for f in self.pending:
      state = self._apply(state, f, curve)
    return state


@dataclass(frozen=True)
class Window:
  """What the panda accepts this frame, in curvature wire steps: a range for the curvature signal and a range for
  the implied curvature, curvature + gain * path angle (each the jerk step either way, inside the cap); and, with
  path angle, the panda's ranges of the module's copies at this frame (wide: at least as wide as the panda's;
  narrow: at most as wide) and the cap on what they steer for."""
  curvature_low: float
  curvature_high: float
  implied_low: float
  implied_high: float
  gain: float  # implied curvature steps per path angle step, at the largest gain the module can have; 0 without path angle
  wide: Copies | None = None
  narrow: Copies | None = None
  cap: float = 0.
  curvature_frame: float = 0.  # the module's curvature rate, wire steps a frame


def curvature_band(yaw_rate: float | None, speeds: tuple[float, ...] | None, v_ego: float) -> tuple[float, float] | None:
  """comma's band around the measured curvature, in wire steps in the controller's sign: within CURVATURE_ERROR of the
  newest 0x077 sample (yaw_rate, rad/s, the car's sign) divided by every speed the panda can have used for it (speeds).
  None below CURVATURE_ERROR_MIN_SPEED, or on a host whose car state carries no such sample (its panda has no band)."""
  if yaw_rate is None or not speeds or v_ego <= CURVATURE_ERROR_MIN_SPEED:
    return None
  currents = [-yaw_rate / max(v, 0.1) for v in speeds]
  return (max(currents) - CURVATURE_ERROR) * CURVATURE_TO_CAN, (min(currents) + CURVATURE_ERROR) * CURVATURE_TO_CAN


def _range(last: float, step: float, cap: float) -> tuple[float, float]:
  low, high = max(last - step, -cap), min(last + step, cap)
  if low > high:
    # the cap fell below the last command by more than a step (the car sped up): one full step toward it
    low = high = last - step if last > 0 else last + step
  return low, high


def window(last_curvature: int, last_path_angle: int, v_ego: float, canfd: bool, gain_curve: int = 0,
           copies: Copies | None = None, limit_table: int = 0, sent: tuple[int, int] | None = None,
           band: tuple[float, float] | None = None) -> Window:
  """The panda's bounds on this frame, given the last command it saw (wire steps; both zero after an
  inactive frame), the car's speed as the panda reads it (carState.vEgoRaw), the gain curve car init
  gave it (0: none, no path angle), with path angle its ranges of the module's copies as the last frame left them,
  the lateral acceleration table car init gave it (0: none), and the last frame the module was sent, which the copies
  move toward (the last command unless the panda refused a frame since: Ledger), and without path angle comma's band
  around the measured curvature (curvature_band; None: none)."""
  v = max(v_ego, 1.0)
  cap = max_lateral_accel(canfd, limit_table, v) / (v * v) * CURVATURE_TO_CAN
  step = MAX_LATERAL_JERK / (v * v) * STEER_DT * CURVATURE_TO_CAN
  curve = GAIN_CURVES.get(gain_curve)
  if copies is None or curve is None:
    low, high = _range(last_curvature, step, cap)
    if band is not None:
      band_low, band_high = band
      if band_low > high:
        low = high  # the step's end nearest the band: the panda winds the command toward it
      elif band_high < low:
        high = low
      else:
        low, high = max(low, band_low), min(high, band_high)
    return Window(low, high, low, high, 0.)
  gain = path_angle_gain_max(v - PANDA_SPEED_MARGIN, gain_curve) * CURVATURE_TO_CAN / PATH_ANGLE_TO_CAN
  toward = (last_curvature, last_path_angle) if sent is None else sent
  return Window(*_range(last_curvature, step, cap), *_range(last_curvature + gain * last_path_angle, step, cap), gain,
                copies.moved(*toward, curve, 1. - FRAME_TIMING),
                copies.moved(*toward, curve, 1. + FRAME_TIMING), cap,
                curve.curvature_rate * STEER_DT * CURVATURE_TO_CAN)


@dataclass(frozen=True)
class PathCommand:
  curvature: int   # wire steps, controller's sign
  path_angle: int  # wire steps, controller's sign
  limited: bool    # the panda's window held the command back


def fit_path(curvature: float, path_angle: float, w: Window, path_angle_on: bool = True) -> PathCommand:
  """The path command nearest the one asked for (both in wire steps, not yet whole) that the panda
  accepts: the curvature into its own range first, then the path angle into what the implied
  curvature's range leaves. The curvature is never moved to make room for the path angle.
  Without path angle (path_angle_on False, or a window without copies) none is sent; the panda then
  checks the curvature signal alone."""
  # whole steps, rounded into each range: the panda allows one step more than each limit
  low = max(math.ceil(w.curvature_low), -CURVATURE_MAX_CAN)
  high = min(math.floor(w.curvature_high), CURVATURE_MAX_CAN)
  if w.wide is None or w.narrow is None or not path_angle_on:
    curvature_can = int(_clip(round(curvature), low, max(low, high)))
    return PathCommand(curvature_can, 0, abs(curvature_can - curvature) > 0.5 or abs(path_angle) > 0.5)

  # The panda's rule on the module's copies: the most they can steer for once the frame is sent, each range at its worse
  # end, no higher than the cap or than what they could already steer for. So each signal either raises nothing (inside
  # the narrow range, whatever the panda counted) or, with the other signal's wide end, stays inside the cap.
  wide, narrow, g = w.wide, w.narrow, w.gain
  jerk_low, jerk_high = low, high
  high = min(high, math.floor(max(narrow.curvature_high, w.cap - g * wide.path_angle_high)))
  low = max(low, math.ceil(min(narrow.curvature_low, -w.cap - g * wide.path_angle_low)))
  # where the copies can steer past the cap (it fell as the car sped up), bring the curvature copy back ahead of the
  # module's own pace: BACK_LEAD_FRAMES of its rate nearer zero than where the copy can be (or the jerk step)
  lead = BACK_LEAD_FRAMES * w.curvature_frame
  if wide.curvature_high + g * wide.path_angle_high > w.cap:
    high = min(high, max(math.floor(wide.curvature_high - lead), jerk_low))
  if wide.curvature_low + g * wide.path_angle_low < -w.cap:
    low = max(low, min(math.ceil(wide.curvature_low + lead), jerk_high))
  curvature_can = int(_clip(round(curvature), low, max(low, high)))

  low = math.ceil((w.implied_low - curvature_can) / g)
  high = math.floor((w.implied_high - curvature_can) / g)
  if low > high:
    # no whole path angle step puts the implied curvature in its range: the nearest one
    low = high = round(((w.implied_low + w.implied_high) / 2 - curvature_can) / g)
  high = min(high, PATH_ANGLE_MAX_CAN, math.floor(max(narrow.path_angle_high, (w.cap - max(wide.curvature_high, curvature_can)) / g)))
  low = max(low, -PATH_ANGLE_MAX_CAN, math.ceil(min(narrow.path_angle_low, (-w.cap - min(wide.curvature_low, curvature_can)) / g)))
  path_angle_can = int(_clip(round(path_angle), low, max(low, high)))

  limited = abs(curvature_can - curvature) > 0.5 or abs(path_angle_can - path_angle) > 0.5
  return PathCommand(curvature_can, path_angle_can, limited)
