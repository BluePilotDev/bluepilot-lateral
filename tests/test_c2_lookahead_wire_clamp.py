"""Unit and compiled-panda tests for proactive c2-step lookahead and _path wire-max clamp."""
import unittest

from ...car.ford.values import CAR
from ..core import limits
from ..core.limits import CURVATURE_MAX_CAN
from .harness import EXPLORER, F150_2021, FIRMWARE, MACHE_2021, MAVERICK, car_control, car_state, controller
from .sim import Sim


class TestC2LookaheadAndWireClamp(unittest.TestCase):
  def test_proactive_lookahead_prevents_c2_deadlock_across_all_stock_curves(self):
    """Under a cap-limited curve, fit_path reserves one c2 step under w.cap so c2 climbs to cap and c1 unwinds to 0."""
    v = 20.0  # 72 km/h
    for curve_id, curve in limits.GAIN_CURVES.items():
      for sign in (1, -1):
        with self.subTest(curve=curve_id, sign=sign):
          copies = limits.Copies()
          last_c2 = last_c1 = 0
          curv_state = 0.0
          step = curve.curvature_rate * limits.STEER_DT * limits.CURVATURE_TO_CAN
          pa_step = curve.path_angle_rate * limits.STEER_DT * limits.PATH_ANGLE_TO_CAN
          c2_cap = min(limits.MAX_LATERAL_ACCEL / (v * v) * limits.CURVATURE_TO_CAN, curve.curvature_max_can, CURVATURE_MAX_CAN)
          want = sign * (c2_cap + 20.0)
          stalls = 0
          for _ in range(120):
            curv_state = max(-c2_cap, min(c2_cap, max(curv_state - step, min(curv_state + step, want))))
            w = limits.window(last_c2, last_c1, v, False, curve_id, copies)
            pa_want = max(-pa_step, min(pa_step, (want - curv_state) / max(w.gain, 1e-6) - last_c1)) + last_c1
            cmd = limits.fit_path(curv_state, pa_want, w, path_angle_on=True)
            if abs(last_c2) > 20 and abs(last_c2) < c2_cap - 2 * step and cmd.curvature == last_c2 and sign * cmd.path_angle > 0:
              stalls += 1
            copies = copies.moved(last_c2, last_c1, curve).took(cmd.curvature, cmd.path_angle)
            last_c2, last_c1 = cmd.curvature, cmd.path_angle
            if abs(cmd.curvature - curv_state) > 0.5:
              curv_state = float(cmd.curvature)
          self.assertEqual(stalls, 0)
          self.assertGreater(sign * last_c2, 0.90 * c2_cap)

  def test_compiled_panda_sustained_curve_unwinds_c1_with_zero_refusals(self):
    """Compiled C panda accepts every frame during a 5 s 72 km/h curve and c2 reaches cap with c1 unwound to 0."""
    v = 20.0
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER),
                        (CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_2021), (CAR.FORD_MAVERICK_MK1, MAVERICK)):
      with self.subTest(car=car):
        sim = Sim(car, module, FIRMWARE)
        try:
          bp = sim.CI.CC.bp
          stalls = 0
          prev_c2 = 0
          for i in range(500):
            sent = sim.run(v, 0.0, 0.012, lat_active=True)
            if sent:
              if i >= 50 and bp.last_curvature == prev_c2 and bp.last_path_angle > 0:
                stalls += 1
              prev_c2 = bp.last_curvature
          self.assertEqual(sim.tx_blocked, 0)
          self.assertEqual(stalls, 0)
          self.assertEqual(bp.last_path_angle, 0)
        finally:
          sim.close()

  def test_tight_turn_past_wire_max_spills_to_path_angle_without_false_limited(self):
    """Tight turns past 0.02 1/m (1000 wire steps) clamp c2 in _path so excess spills to c1 without tripping limited."""
    v = 7.0  # 25 km/h
    for car, module in ((CAR.FORD_F_150_MK14, F150_2021), (CAR.FORD_EXPLORER_MK6, EXPLORER)):
      with self.subTest(car=car):
        bp = controller(car=car, module=module)
        limited_after_wire_max = 0
        for _ in range(160):
          bp.step_lateral(car_control(True, 0.030), car_state(v, 0.0))
          if bp.last_curvature == CURVATURE_MAX_CAN and bp.limited:
            limited_after_wire_max += 1
        self.assertEqual(bp.last_curvature, CURVATURE_MAX_CAN)
        self.assertGreater(bp.last_path_angle, 200)
        self.assertEqual(limited_after_wire_max, 0)


if __name__ == "__main__":
  unittest.main()
