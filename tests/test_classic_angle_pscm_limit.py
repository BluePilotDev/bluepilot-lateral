"""Classic angle-mode regressions for the PSCM LatCtlLim_D_Stat limit clamp."""
import unittest
from types import SimpleNamespace

from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..classic.controller import InputTracker, SharedLateralState
from ..classic.lateral_angle_ext import LateralAngleExt
from ..core.values_ext import FordSafetyFlagsSP


def _angle_controller(platform=CAR.FORD_F_150_LIGHTNING_MK1):
  CP = CarInterface.get_non_essential_params(platform)
  inputs = InputTracker(CP, FordSafetyFlagsSP.BP_LATERAL)
  shared = SharedLateralState()
  angle = LateralAngleExt(CP, inputs, shared)
  angle.update_angle_params(None)
  return angle


class TestClassicAnglePscmLimitClamp(unittest.TestCase):
  def test_zero_last_command_is_never_pinned_by_limit_status(self):
    """When path_angle_last == 0.0, LatCtlLim_D_Stat 1/2/3 must not pin steering at zero."""
    v = 15.65  # 35 mph
    for lim_stat in (1, 2, 3):
      for curvature in (0.0015, -0.0015):
        with self.subTest(lim_stat=lim_stat, curvature=curvature):
          angle = _angle_controller(CAR.FORD_F_150_LIGHTNING_MK1)
          angle.shared.path_angle_last = 0.0
          cs = SimpleNamespace(
            out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=0.0),
            lat_ctl_lim_stat=lim_stat,
          )
          res = angle.update_angle_strategy(SimpleNamespace(latActive=True), cs, SimpleNamespace(curvature=curvature))
          if curvature > 0:
            self.assertGreater(res.path_angle, 0.01)
          else:
            self.assertLess(res.path_angle, -0.01)

  def test_opposite_sign_demand_unwinds_and_never_locks_old_sign(self):
    """Opposite-sign demand under LatCtlLim_D_Stat 1/2/3 must move toward the new direction."""
    v = 15.65
    for lim_stat in (1, 2, 3):
      with self.subTest(lim_stat=lim_stat):
        angle = _angle_controller(CAR.FORD_F_150_LIGHTNING_MK1)
        angle.shared.path_angle_last = -0.05
        cs = SimpleNamespace(
          out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=0.0),
          lat_ctl_lim_stat=lim_stat,
        )
        res = angle.update_angle_strategy(SimpleNamespace(latActive=True), cs, SimpleNamespace(curvature=0.0015))
        if lim_stat == 1:
          # LimitClose does not restrict opposite-sign recovery
          self.assertGreater(res.path_angle, -0.02)
        else:
          # Hard saturation unwinds smoothly toward 0 by 0.02 rad/tick instead of locking at -0.05
          self.assertAlmostEqual(res.path_angle, -0.03, places=4)

  def test_small_nonzero_same_sign_demand_still_clamps_under_limit_status(self):
    """Status 1/2/3 with 0 < |path_angle_last| < 0.15 and growing same-sign demand must still clamp."""
    v = 20.0
    for lim_stat in (1, 2, 3):
      for last_angle in (0.04, 0.08, -0.04, -0.08):
        with self.subTest(lim_stat=lim_stat, last_angle=last_angle):
          angle = _angle_controller(CAR.FORD_F_150_LIGHTNING_MK1)
          angle.shared.path_angle_last = last_angle
          # Request a larger same-sign curvature (~0.15 rad > |last_angle|)
          req_curv = 0.006 if last_angle > 0 else -0.006
          cs = SimpleNamespace(
            out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=-req_curv * v),
            lat_ctl_lim_stat=lim_stat,
          )
          res = angle.update_angle_strategy(SimpleNamespace(latActive=True), cs, SimpleNamespace(curvature=req_curv))
          self.assertAlmostEqual(res.path_angle, last_angle, places=4)

  def test_hard_saturation_still_caps_apex_increase_and_rate_limits_unwind(self):
    """At high-angle hard saturation, hold growing same-sign demand and rate-limit unwind to 0.02/tick."""
    v = 12.0
    angle = _angle_controller(CAR.FORD_EXPLORER_MK6)
    angle.shared.path_angle_last = 0.30
    cs = SimpleNamespace(
      out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=-0.025 * v),
      lat_ctl_lim_stat=2,
    )
    res_grow = angle.update_angle_strategy(SimpleNamespace(latActive=True), cs, SimpleNamespace(curvature=0.025))
    self.assertAlmostEqual(res_grow.path_angle, 0.30, places=4)

    cs_unwind = SimpleNamespace(
      out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=-0.010 * v),
      lat_ctl_lim_stat=2,
    )
    res_unwind = angle.update_angle_strategy(SimpleNamespace(latActive=True), cs_unwind, SimpleNamespace(curvature=0.0))
    self.assertAlmostEqual(res_unwind.path_angle, 0.28, places=4)


if __name__ == "__main__":
  unittest.main()
