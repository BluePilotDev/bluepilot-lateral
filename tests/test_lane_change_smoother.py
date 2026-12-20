import unittest

from ..core.lane_change_smoother import (
  CAP_RELEASE_TIME, LANE_CHANGE_ACCEL_CAP, LANE_CHANGE_JERK, LANE_CHANGE_SPEED_MIN, RELEASE_JERK, LaneChangeSmoother,
)
from ..core.limits import STEER_DT
from ..host_types import LateralInputs, PscmState
from .harness import LIGHTNING, car_control, car_state, controller, pscm_status
from ...car.ford.values import CAR

V = 30.  # m/s, highway speed
V2 = V * V


def drive(sm, accels, lane_change=True, v=V, steering=True):
  """Feed lateral accelerations (m/s^2) as curvature; the outputs as lateral acceleration."""
  return [sm.update(a / (v * v), v, lane_change, steering) * v * v for a in accels]


class TestLaneChangeSmoother(unittest.TestCase):
  def test_outside_a_lane_change_the_request_passes_through(self):
    sm = LaneChangeSmoother()
    for a in (0., 0.8, -1.5, 2.5, 0.):
      self.assertEqual(sm.update(a / V2, V, False, True), a / V2)
    self.assertFalse(sm.active)

  def test_below_highway_speed_the_request_passes_through(self):
    sm = LaneChangeSmoother()
    v = LANE_CHANGE_SPEED_MIN - 1.
    self.assertEqual(sm.update(0.9 / v ** 2, v, True, True), 0.9 / v ** 2)

  def test_the_start_builds_at_the_jerk_limit(self):
    out = drive(LaneChangeSmoother(), [0.] + [0.7] * 20)
    steps = [b - a for a, b in zip(out, out[1:], strict=False)]
    self.assertLessEqual(max(steps), LANE_CHANGE_JERK * STEER_DT + 1e-9)
    self.assertAlmostEqual(out[-1], 0.7, places=6)  # gets there, at the limited rate

  def test_on_a_straight_road_the_push_is_capped(self):
    out = drive(LaneChangeSmoother(), [0.] + [1.0] * 15)  # under CAP_RELEASE_TIME beyond the cap
    self.assertAlmostEqual(max(out), LANE_CHANGE_ACCEL_CAP, places=6)

  def test_the_cap_is_taken_from_where_the_request_was(self):
    sm = LaneChangeSmoother()
    drive(sm, [0.3] * 60, lane_change=False)  # a slight curve before it started
    out = drive(sm, [1.2] * 15)
    self.assertAlmostEqual(max(out), 0.3 + LANE_CHANGE_ACCEL_CAP, places=6)

  def test_a_spike_at_the_start_doesnt_move_the_cap(self):
    sm = LaneChangeSmoother()
    drive(sm, [0.] * 60 + [0.5], lane_change=False)  # straight, then one frame's spike
    out = drive(sm, [-1.0] * 6 + [1.1] * 15)  # the push one way, then the straightening back
    self.assertGreaterEqual(min(out), -LANE_CHANGE_ACCEL_CAP - 0.05)
    self.assertLessEqual(max(out), LANE_CHANGE_ACCEL_CAP + 0.05)

  def test_a_curve_held_beyond_the_cap_releases_it(self):
    n = int(CAP_RELEASE_TIME / STEER_DT) + 20
    out = drive(LaneChangeSmoother(), [0.] + [1.2] * n)
    self.assertAlmostEqual(out[-1], 1.2, places=6)

  def test_no_cap_when_the_lane_change_starts_in_a_curve(self):
    sm = LaneChangeSmoother()
    drive(sm, [0.8] * 60, lane_change=False)
    out = drive(sm, [1.8] * 30)
    self.assertAlmostEqual(out[-1], 1.8, places=6)  # only the jerk limit

  def test_after_the_lane_change_it_catches_up_and_passes_through(self):
    sm = LaneChangeSmoother()
    drive(sm, [0.] + [0.7] * 3)  # still building when the lane change ends
    out = drive(sm, [0.7] * 20, lane_change=False)
    steps = [b - a for a, b in zip(out, out[1:], strict=False)]
    self.assertLessEqual(max(steps), RELEASE_JERK * STEER_DT + 1e-9)
    self.assertEqual(sm.update(0.4 / V2, V, False, True), 0.4 / V2)  # through again, unchanged
    self.assertFalse(sm.active)

  def test_not_steering_resets_at_once(self):
    sm = LaneChangeSmoother()
    drive(sm, [0.] + [0.7] * 3)
    self.assertEqual(sm.update(0.7 / V2, V, True, False), 0.7 / V2)  # the inactive frame
    self.assertFalse(sm.active)
    out = drive(sm, [0.7, 0.7])  # a lane change after it starts from the request, not from the old output
    self.assertAlmostEqual(out[0], 0.7, places=6)

  def test_it_never_asks_for_more_than_the_request(self):
    sm = LaneChangeSmoother()
    reqs = [0., 0.4, 0.9, 0.6, -0.3, -0.5, 0.2, 0.]
    out = drive(sm, reqs)
    for o in out:
      self.assertLessEqual(abs(o), max(abs(x) for x in reqs) + 1e-9)


class TestOnTheLightning(unittest.TestCase):
  """Through the controller, on the Lightning's row with Database Tuning on."""

  def frames(self, lane_change_state, n=10):
    bp = controller(CAR.FORD_F_150_LIGHTNING_MK1, LIGHTNING)
    out = []
    for k in range(n):
      bp.update(LateralInputs(laneChangeState=lane_change_state))
      request = 0. if k == 0 else 0.7 / V2
      _, commanded = bp.step_lateral(car_control(True, request), car_state(V, -request * V, pscm_status(PscmState.active)))
      out.append(commanded * V2)  # what the module steers for: curvature plus path angle in its gain
    return out

  def test_a_lane_change_starts_gently(self):
    plain, eased = self.frames(0), self.frames(2)
    self.assertLess(eased[4], plain[4] - 0.2)  # 0.2 s in: well behind the plain request (the panda's own jerk step)
    self.assertGreater(eased[4], 0.)
    steps = [b - a for a, b in zip(eased, eased[1:], strict=False)]
    self.assertLessEqual(max(steps), LANE_CHANGE_JERK * STEER_DT + 0.02)  # the module's rounding

  def test_lane_keeping_is_unchanged(self):
    self.assertEqual(self.frames(0), self.frames(1))  # preLaneChange: not changing lanes yet


if __name__ == "__main__":
  unittest.main()
