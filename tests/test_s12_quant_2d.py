"""Unit and panda-sim tests for 2D nearest-lattice highway quantization in fit_path."""
import math
import unittest

from ...car.ford.values import CAR
from ..core.limits import CURVATURE_TO_CAN, Copies, Window, fit_path
from .harness import EXPLORER, F150_2021, FIRMWARE, MACHE_2021, MAVERICK, car_control, car_state, controller
from .sim import Sim


def _wide_window(gain: float) -> Window:
  wide = Copies(-100.0, 100.0, -100.0, 100.0)
  narrow = Copies(-100.0, 100.0, -100.0, 100.0)
  return Window(
    curvature_low=-100.0,
    curvature_high=100.0,
    implied_low=-100.0,
    implied_high=100.0,
    gain=gain,
    cap=200.0,
    wide=wide,
    narrow=narrow,
    curvature_frame=7.5,
    curvature_max=1000,
  )


class TestHighwayQuant2DLattice(unittest.TestCase):
  def test_monotonic_and_lower_rms_across_highway_gains(self):
    """Monotonic steady-state curvature ramp produces strictly non-decreasing delivered curvature with 0 reversals."""
    for comp_gain in (0.665, 0.732, 0.779, 0.85):
      w = _wide_window(comp_gain)
      prev_deliv = -1e9
      sq_err_2d = 0.0
      sq_err_c2 = 0.0
      n = 0
      for i in range(-200, 201):
        want = i * 0.01
        cmd = fit_path(want, 0.0, w, comp_gain=comp_gain)
        self.assertFalse(cmd.limited)
        deliv = cmd.curvature + comp_gain * cmd.path_angle
        self.assertGreaterEqual(deliv, prev_deliv - 1e-12,
                                f"Backwards jump at gain={comp_gain}, want={want}: {prev_deliv} -> {deliv}")
        prev_deliv = deliv
        sq_err_2d += (deliv - want) ** 2
        sq_err_c2 += (round(want) - want) ** 2
        n += 1
      rms_2d = math.sqrt(sq_err_2d / n)
      rms_c2 = math.sqrt(sq_err_c2 / n)
      self.assertLess(rms_2d, rms_c2, f"Expected lower RMS than pure c2 at gain={comp_gain}")
      if comp_gain <= 0.78:
        self.assertLess(rms_2d, 0.55 * rms_c2, f"Expected >45% RMS reduction at highway gain={comp_gain}")

  def test_half_integer_boundary_is_strictly_forward(self):
    """Across k + 0.50 at comp_gain=0.732, delivered curvature steps forward (+0.268 -> +0.732), never backwards."""
    comp_gain = 0.732
    w = _wide_window(comp_gain)
    cmd_lo = fit_path(10.48, 0.0, w, comp_gain=comp_gain)
    cmd_hi = fit_path(10.52, 0.0, w, comp_gain=comp_gain)
    self.assertEqual((cmd_lo.curvature, cmd_lo.path_angle), (11, -1))
    self.assertEqual((cmd_hi.curvature, cmd_hi.path_angle), (10, 1))
    self.assertFalse(cmd_lo.limited)
    self.assertFalse(cmd_hi.limited)
    self.assertGreater(cmd_hi.curvature + comp_gain * cmd_hi.path_angle,
                       cmd_lo.curvature + comp_gain * cmd_lo.path_angle)

  def test_noop_when_comp_gain_gt_085(self):
    """At slower speeds (comp_gain > 0.85), plain rounding keeps c1 = 0 to avoid unnecessary c1 toggles."""
    for comp_gain in (0.92, 1.25):
      w = _wide_window(comp_gain)
      for i in range(-50, 51):
        want = i * 0.03
        cmd = fit_path(want, 0.0, w, comp_gain=comp_gain)
        self.assertEqual(cmd.path_angle, 0)
        self.assertEqual(cmd.curvature, round(want))
        self.assertFalse(cmd.limited)

  def test_sub_half_gain_and_nonzero_path_angle_residual_routing(self):
    """When comp_gain <= 0.5 or path_angle != 0 (with comp_gain <= 0.85), c2 stays unchanged and residual routes to c1."""
    w_small = _wide_window(0.4)
    cmd = fit_path(10.40, 0.0, w_small, comp_gain=0.4)
    self.assertEqual((cmd.curvature, cmd.path_angle), (10, 1))
    self.assertFalse(cmd.limited)

    w_slew = _wide_window(0.732)
    cmd_slew = fit_path(10.45, 5.0, w_slew, comp_gain=0.732)
    self.assertEqual((cmd_slew.curvature, cmd_slew.path_angle), (10, 6))
    self.assertFalse(cmd_slew.limited)

  def test_respects_tight_panda_window_and_flags_limited_when_clipped(self):
    """Candidate outside c2 or c1 panda window is never chosen; clipped demand reports limited=True."""
    wide = Copies(0.0, 0.0, 0.0, 0.0)
    narrow = Copies(0.0, 0.0, 0.0, 0.0)
    w = Window(
      curvature_low=0.0,
      curvature_high=0.0,
      implied_low=-0.5,
      implied_high=0.5,
      gain=0.732,
      cap=10.0,
      wide=wide,
      narrow=narrow,
      curvature_frame=7.5,
      curvature_max=1000,
    )
    # want=0.45 is unclipped for c2 (round=0 in [0, 0]), but c1=+1 would push implied 0.732 > 0.5 -> stays (0, 0)
    cmd = fit_path(0.45, 0.0, w, comp_gain=0.732)
    self.assertEqual((cmd.curvature, cmd.path_angle), (0, 0))
    self.assertFalse(cmd.limited)

    # want=2.0 is clipped by curvature_high=0 -> limited=True
    cmd_clip = fit_path(2.0, 0.0, w, comp_gain=0.732)
    self.assertEqual(cmd_clip.curvature, 0)
    self.assertTrue(cmd_clip.limited)

  def test_driver_steering_disables_quantization_path_angle(self):
    """While steeringPressed is True, PathController keeps comp_gain = 0 so no quantization c1 is added."""
    bp = controller(car=CAR.FORD_EXPLORER_MK6, module=EXPLORER)
    v = 115.0 / 3.6
    for _ in range(10):
      bp.step_lateral(car_control(True, 10.48 / CURVATURE_TO_CAN), car_state(v, 0.0, steering_pressed=True))
    self.assertEqual(bp.last_path_angle, 0)

  def test_compiled_panda_accepts_highway_ramp_on_stock_vehicles(self):
    """Compiled C panda accepts every frame across a steady 120 km/h highway ramp on stock Ford platforms."""
    v = 120.0 / 3.6
    cases = (
      (CAR.FORD_F_150_MK14, F150_2021, 0.90),
      (CAR.FORD_EXPLORER_MK6, EXPLORER, 0.50),
      (CAR.FORD_MUSTANG_MACH_E_MK1, MACHE_2021, 0.50),
      (CAR.FORD_MAVERICK_MK1, MAVERICK, 0.50),
    )
    for car, module, max_rms_ratio in cases:
      with self.subTest(car=car):
        sim = Sim(car, module, FIRMWARE)
        try:
          bp = sim.CI.CC.bp
          assert bp.row.preview is not None
          bp.preview_time = bp.row.preview.t_max  # settled highway preview time (after startup warm-up)
          prev_pair = None
          prev_cmd = -1e9
          sq_err = 0.0
          sq_c2 = 0.0
          n = 0
          for i in range(400):
            req = -0.00015 + 0.00030 * (i / 399.0)
            sent = sim.run(v, req, req, lat_active=True)
            if sent and i >= 40:
              gain = bp.row.preview.path_angle_gain(v, bp.preview_time) * CURVATURE_TO_CAN / 2000.0
              pair = (bp.last_curvature, bp.last_path_angle)
              commanded = (pair[0] + gain * pair[1]) / CURVATURE_TO_CAN
              if prev_pair is not None and pair != prev_pair:
                self.assertGreaterEqual(commanded, prev_cmd - 1e-9)
              prev_pair = pair
              prev_cmd = commanded
              sq_err += (commanded - req) ** 2
              sq_c2 += (round(req * CURVATURE_TO_CAN) / CURVATURE_TO_CAN - req) ** 2
              n += 1
          self.assertEqual(sim.tx_blocked, 0)
          self.assertGreater(n, 50)
          self.assertLess(math.sqrt(sq_err / n), max_rms_ratio * math.sqrt(sq_c2 / n))
        finally:
          sim.close()


if __name__ == "__main__":
  unittest.main()
