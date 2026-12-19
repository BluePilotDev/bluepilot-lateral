"""BluePilot's own lateral (classic/, bp-dev's) on sunnypilot's car interface behind the compiled panda (sim.py): who
steers with "Database Tuning" off and on, both modes through the panda's own check, and the angle-mode bits on
the host's own Lane_Assist_Data1."""
import unittest

from numpy import interp

from ...car import DT_CTRL
from ...car.ford.values import CAR, CarControllerParams
from ..can import fordcan_ext
from ..classic.human_turn import HUMAN_TURN_ANGLE_DEG, HUMAN_TURN_HOLD_S
from ..classic.lateral_curv_ext import MAX_LATERAL_ACCEL
from ..classic.values import BP_ANGLE_LIMITS, CURVATURE_MAX
from ..core.limits import CURVATURE_TO_CAN, STEER_DT
from ..core.values_ext import FordSafetyFlagsSP
from ..host_types import LateralController
from . import host
from .harness import EXPLORER, F150_2021, FIRMWARE, FIRMWARE_OFF, UNKNOWN

LKA_ADDR = 0x3CA
ANGLE = {"FordPrefLateralControl": 1}
GRID_SPEEDS = range(10, 34)  # m/s: from where the panda's band check starts to highway speed
GRID_LAT_ACCELS = (0.8, 1.5, 2.5)  # m/s^2: a gentle, a firm and a hard curve
# curvature mode's predicted-curvature share, published; the simulation has no model, so the request is (1 - BLEND) x the
# road's curvature, and at the higher curvatures the window around the measured curvature binds
BLEND = 0.4
PROFILE = {"custom_profile_curv": 1, "pc_blend_ratio_low_C_UI_curv": BLEND, "pc_blend_ratio_high_C_UI_curv": BLEND}
SETTLE_FRAMES = int(round(2. / STEER_DT))  # steering frames the ramp up from zero may take to reach its target: 2 s


def _target(sim, v: float, curvature: float) -> float:
  """Where curvature mode's command settles in a steady curve: the request, clamped to the window of CURVATURE_ERROR
  around the measured curvature, on CAN FD to the lateral acceleration cap, and to the signal's end of range."""
  error = CarControllerParams.CURVATURE_ERROR
  target = min(max((1 - BLEND) * curvature, curvature - error), curvature + error, CURVATURE_MAX)
  return min(target, MAX_LATERAL_ACCEL / v ** 2) if sim.canfd else target


def _sim(*args, **kwargs):
  from .sim import Sim
  return Sim(*args, **kwargs)


@unittest.skipUnless(host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface")
class TestWhoSteers(unittest.TestCase):
  def test_firmware_control_off_is_bluepilots_own_lateral_on_every_module(self):
    """Switched off by the driver: a module with a row steers by BluePilot's own lateral too, and the panda runs its check."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER), (CAR.FORD_F_150_MK14, UNKNOWN)):
      with self.subTest(car=str(car), module=module):
        sim = _sim(car, module, params=dict(FIRMWARE_OFF), path_angle=None)
        try:
          bp = sim.CI.CC.bp
          self.assertIsNotNone(bp.classic)
          self.assertFalse(bp.active)
          self.assertTrue(bp.steers)
          self.assertEqual(sim.CP_SP.safetyParam & 0x7F, FordSafetyFlagsSP.BP_LATERAL)
          self.assertEqual(bp.status().controller, LateralController.classic)
        finally:
          sim.close()

  def test_firmware_control_on_steers_a_row_and_leaves_the_rest(self):
    for module, firmware in ((F150_2021, True), (UNKNOWN, False), (None, False)):
      with self.subTest(module=module):
        sim = _sim(CAR.FORD_F_150_MK14, module, params=dict(FIRMWARE), path_angle=None)
        try:
          bp = sim.CI.CC.bp
          self.assertEqual(bp.active, firmware)
          self.assertEqual(bp.classic is None, firmware)
          self.assertEqual(bool(sim.CP_SP.safetyParam & FordSafetyFlagsSP.BP_FIRMWARE), firmware)
        finally:
          sim.close()


@unittest.skipUnless(host.NAME == "sunnypilot", "the simulation drives sunnypilot's car interface")
class TestClassicBehindThePanda(unittest.TestCase):
  def _curve(self, sim, v: float, curvature: float, steps: int = 600):
    """Engage on a straight, then a gentle curve at this speed and back, the request following the road."""
    sim.set_panda_allowed(False)
    for _ in range(50):
      sim.run(v, 0., 0., lat_active=False)
    sim.set_panda_allowed(True)
    for i in range(steps):
      k = curvature * min(1., i / 200.) if i < steps // 2 else curvature * max(0., (steps - i) / 200.)
      sim.run(v, k, k)

  def test_curvature_mode(self):
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for v in (8., 20., 30.):
        with self.subTest(car=str(car), v=v):
          sim = _sim(car, module, params=dict(FIRMWARE_OFF), path_angle=None)
          try:
            self._curve(sim, v, 0.8 / v ** 2)
            refused = [f.step for f in sim.frames if not f.accepted]
            self.assertEqual(refused, [])
            self.assertTrue(any(f.mode == 1 for f in sim.frames))
          finally:
            sim.close()

  def test_angle_mode_through_the_panda(self):
    """Angle mode (FordPrefLateralControl 1): path angle does the steering, curvature held at 0, and the host's own
    Lane_Assist_Data1 carries the angle-mode bit, so the panda judges the frames by angle mode's rules."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for v in (8., 20., 30.):
        with self.subTest(car=str(car), v=v):
          sim = _sim(car, module, params=dict(FIRMWARE_OFF), published=dict(ANGLE), path_angle=None)
          try:
            lka, path_angles = [], []
            real_apply = sim.CI.apply

            def apply(CC, CC_SP, t, real_apply=real_apply, lka=lka, path_angles=path_angles, sim=sim):
              out = real_apply(CC, CC_SP, t)
              lka.extend(dat for addr, dat, _ in out[1] if addr == LKA_ADDR)
              path_angles.append(abs(sim.CI.CC.bp.status().pathAngle))
              return out
            sim.CI.apply = apply
            self._curve(sim, v, 0.8 / v ** 2)
            self.assertTrue(sim.CI.CC.bp.classic.angle_mode)
            self.assertGreater(max(path_angles), 0.001)  # path angle steered
            self.assertEqual([f.step for f in sim.frames if not f.accepted], [])
            self.assertTrue(lka)
            self.assertTrue(all(d[fordcan_ext.BP_LKA_ANGLE_MODE_BYTE] & fordcan_ext.BP_LKA_ANGLE_MODE_MASK for d in lka))
          finally:
            sim.close()

  def test_firmware_control_sends_no_angle_mode_bits(self):
    sim = _sim(CAR.FORD_F_150_MK14, F150_2021, published=dict(ANGLE), path_angle=None)
    try:
      self.assertIsNone(sim.CI.CC.bp.lka_bits())
    finally:
      sim.close()

  def _drive(self, sim, v: float, curvature: float, steps: int):
    """steps 10 ms steps in a steady curve, the request following the road. Returns the steering frames the panda saw
    and, for each, the curvature commanded, in wire steps."""
    frames, commands = [], []
    for _ in range(steps):
      sent = sim.run(v, curvature, curvature)
      frames += sent
      commands += [round(sim.status.curvature * CURVATURE_TO_CAN)] * len(sent)
    return frames, commands

  def _engage_in_the_curve(self, sim, v: float, curvature: float, steps: int = 300):
    """Lateral off while the car already takes a steady curve, then on: the controller restarts from zero there.
    Returns _drive's frames and commands from the engagement on."""
    sim.set_panda_allowed(False)
    for _ in range(50):
      sim.run(v, curvature, curvature, lat_active=False)
    sim.set_panda_allowed(True)
    return self._drive(sim, v, curvature, steps)

  def _steer_into_the_curve(self, sim, v: float, curvature: float):
    """Engaged on a straight, then into a steady curve the request follows, and 1 s in it."""
    sim.set_panda_allowed(False)
    for _ in range(50):
      sim.run(v, 0., 0., lat_active=False)
    sim.set_panda_allowed(True)
    for i in range(300):
      k = curvature * min(1., i / 200.)
      sim.run(v, k, k)

  def _assert_settles(self, sim, v: float, curvature: float, commands: list[int]):
    """From SETTLE_FRAMES on, every command is the target (_target) to within two wire steps."""
    target = round(_target(sim, v, curvature) * CURVATURE_TO_CAN)
    self.assertGreater(len(commands), SETTLE_FRAMES)
    self.assertTrue(all(abs(c - target) <= 2 for c in commands[SETTLE_FRAMES:]), (target, commands))

  def test_engage_in_a_curve_across_the_grid(self):
    """Engaging while the car already takes a steady curve, 10-33 m/s at 0.8, 1.5 and 2.5 m/s^2: the panda refuses no
    frame, no frame steps further than the down table's step at that speed, and within SETTLE_FRAMES the command is at
    its target (#8)."""
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for v in GRID_SPEEDS:
        for accel in GRID_LAT_ACCELS:
          with self.subTest(car=str(car), v=v, accel=accel):
            sim = _sim(car, module, params=dict(FIRMWARE_OFF), published=dict(PROFILE), path_angle=None)
            try:
              curvature = accel / v ** 2
              frames, commands = self._engage_in_the_curve(sim, v, curvature)
              self.assertEqual([f.step for f in frames if not f.accepted], [])
              down = interp(v, *BP_ANGLE_LIMITS.ANGLE_RATE_LIMIT_DOWN) * CURVATURE_TO_CAN
              self.assertLessEqual(max(abs(b - a) for a, b in zip([0] + commands, commands, strict=False)), down + 1)
              self._assert_settles(sim, v, curvature, commands)
            finally:
              sim.close()

  def test_engage_inside_the_window_steps_on_the_up_table(self):
    """Engaging at 30 m/s on a curve whose measured curvature is within CURVATURE_ERROR (0.002 1/m) of zero: zero is
    already inside the panda's band, so the command climbs on the up table as before #8, never further per frame."""
    v = 30.
    up = interp(v, *BP_ANGLE_LIMITS.ANGLE_RATE_LIMIT_UP) * CURVATURE_TO_CAN
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      for accel in (0.8, 1.5):
        with self.subTest(car=str(car), accel=accel):
          sim = _sim(car, module, params=dict(FIRMWARE_OFF), published=dict(PROFILE), path_angle=None)
          try:
            curvature = accel / v ** 2
            self.assertLess(curvature, CarControllerParams.CURVATURE_ERROR)
            frames, commands = self._engage_in_the_curve(sim, v, curvature)
            self.assertEqual([f.step for f in frames if not f.accepted], [])
            self.assertLessEqual(max(b - a for a, b in zip([0] + commands, commands, strict=False)), up + 1e-6)
            self._assert_settles(sim, v, curvature, commands)
          finally:
            sim.close()

  def test_held_turn_in_a_curve_across_the_grid(self):
    """Steering in a steady curve, the driver takes the wheel, winds it past 45 degrees and holds it for the latch time,
    then lets go, 10-33 m/s at 0.8, 1.5 and 2.5 m/s^2: the reset sends the inactive frame, the panda refuses no frame,
    and within SETTLE_FRAMES of the release the command is at its target (#8)."""
    for v in GRID_SPEEDS:
      for accel in GRID_LAT_ACCELS:
        with self.subTest(v=v, accel=accel):
          sim = _sim(CAR.FORD_F_150_MK14, F150_2021, params=dict(FIRMWARE_OFF), published=dict(PROFILE), path_angle=None)
          try:
            curvature = accel / v ** 2
            self._steer_into_the_curve(sim, v, curvature)
            sim.steering_angle, sim.steering_torque = 10., 3.  # the driver takes the wheel and winds it through the angle
            self._drive(sim, v, curvature, 20)
            sim.steering_angle = HUMAN_TURN_ANGLE_DEG + 15.
            during, _ = self._drive(sim, v, curvature, int(round((HUMAN_TURN_HOLD_S + 0.5) / DT_CTRL)))
            sim.steering_angle, sim.steering_torque = 0., 0.
            _, after = self._drive(sim, v, curvature, 300)
            self.assertEqual(during[-1].mode, 0, "no reset while the driver turned")
            self.assertEqual([f.step for f in sim.frames if not f.accepted], [])
            self._assert_settles(sim, v, curvature, after)
          finally:
            sim.close()

  def test_a_refused_frame_costs_one_frame(self):
    """A steering frame refused mid-curve (by the panda's curvature check: its last command goes to zero): it is the
    only refused frame, and within SETTLE_FRAMES the command is back at its target (#8)."""
    for v in (14., 20., 30.):
      with self.subTest(v=v):
        sim = _sim(CAR.FORD_F_150_MK14, F150_2021, params=dict(FIRMWARE_OFF), published=dict(PROFILE), path_angle=None)
        try:
          curvature = 1.5 / v ** 2
          self._steer_into_the_curve(sim, v, curvature)
          sim.refuse_next_steering = True
          frames, commands = self._drive(sim, v, curvature, 300)
          refused = [i for i, f in enumerate(frames) if not f.accepted]
          self.assertEqual(refused, [0])
          self.assertTrue(all(f.mode == 1 for f in frames))
          self._assert_settles(sim, v, curvature, commands[1:])
        finally:
          sim.close()

  def test_engage_in_a_curve_between_14_and_18_m_s(self):
    """Engaging while the car already takes a 1.5 m/s^2 curve at 14-18 m/s, with "Database Tuning" on and no row for the
    module, for 4 s: every frame is accepted. Before #8 the controller climbed on its up table (values.BP_ANGLE_LIMITS),
    below the step the panda requires toward its band around the measured curvature (safety/classic/lateral.h, its
    relaxed delta): the first frame was refused, the panda restarted from zero while the controller kept its own last
    value, and every frame after was refused to the end of the curve. The ramp up from zero now steps on
    values.BP_RESTART_LIMITS."""
    for car in (CAR.FORD_F_150_MK14, CAR.FORD_EXPLORER_MK6):
      for v in (14., 16., 18.):
        sim = _sim(car, UNKNOWN, params=dict(FIRMWARE), path_angle=None)
        try:
          curvature = 1.5 / v ** 2
          sim.set_panda_allowed(False)
          for _ in range(50):
            sim.run(v, curvature, curvature, lat_active=False)
          sim.set_panda_allowed(True)
          for _ in range(400):
            sim.run(v, curvature, curvature)
          self.assertEqual([f.step for f in sim.frames if not f.accepted], [])
        finally:
          sim.close()


if __name__ == "__main__":
  unittest.main()
