"""Angle mode below about 45 mph (classic/values.py AngleLowSpeed): the Expedition's own values, and no change for any
other platform (issue #65)."""
import unittest
from types import SimpleNamespace

from ...can.packer import CANPacker
from ...car.ford import fordcan
from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..classic.controller import ClassicLateral
from ..classic.lateral_angle_ext import path_angle_speed
from ..classic.lateral_curv_ext import PrimaryLateralControl
from ..classic.values import ANGLE_GAIN_EXPEDITION_CARS, ANGLE_LOW_SPEED_DEFAULT, ANGLE_LOW_SPEED_EXPEDITION, MODEL_T_IDXS
from ..core.values_ext import FordSafetyFlagsSP
from .test_lat_ctl2_checksum import DBC_NAME

MPH = 0.44704
SHARP, GENTLE = 0.004, 0.0004  # 1/m: a 250 m and a 2500 m curve


def _settled(platform, mph, curvature, predicted=None, params=None):
  """path_angle once a steady request has settled, with the car turning as asked. predicted: the model path's curvature."""
  v = mph * MPH
  CP = CarInterface.get_non_essential_params(platform)
  bp = ClassicLateral(CP, FordSafetyFlagsSP.BP_LATERAL, CANPacker(DBC_NAME), fordcan.CanBus(CP))
  bp.angle.update_angle_params(params)
  bp.curv.primary_lateral_control = PrimaryLateralControl.angle
  z = [(curvature if predicted is None else predicted) * v] * len(MODEL_T_IDXS)
  bp.angle.inputs.model = SimpleNamespace(orientationRate=SimpleNamespace(z=z), meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
  CS = SimpleNamespace(out=SimpleNamespace(vEgoRaw=v, steeringPressed=False, steeringAngleDeg=0.0, yawRate=-curvature * v))
  CC = SimpleNamespace(latActive=True)
  for _ in range(60):
    result = bp.angle.update_angle_strategy(CC, CS, SimpleNamespace(curvature=curvature))
  return result.path_angle


class TestAngleLowSpeed(unittest.TestCase):
  def test_only_the_expedition_has_its_own_values(self):
    for platform in CAR:
      with self.subTest(platform=str(platform)):
        CP = CarInterface.get_non_essential_params(platform)
        bp = ClassicLateral(CP, FordSafetyFlagsSP.BP_LATERAL, CANPacker(DBC_NAME), fordcan.CanBus(CP))
        bp.angle.update_angle_params(None)
        own = str(platform) in ANGLE_GAIN_EXPEDITION_CARS
        self.assertEqual(bp.angle.low_speed, ANGLE_LOW_SPEED_EXPEDITION if own else ANGLE_LOW_SPEED_DEFAULT)

  def test_default_command_is_curvature_times_speed_times_gain(self):
    """The defaults are the values this code held fixed: gain 1.30 (sharp) and 1.0 (gentle) up to 30 mph, blend 0.5."""
    for mph in (5, 15, 25, 30):
      with self.subTest(mph=mph):
        self.assertAlmostEqual(_settled(CAR.FORD_F_150_MK14, mph, SHARP), SHARP * mph * MPH * 1.30, places=9)
        self.assertAlmostEqual(_settled(CAR.FORD_F_150_MK14, mph, GENTLE), GENTLE * mph * MPH, places=9)
    halved = _settled(CAR.FORD_F_150_MK14, 25, SHARP, predicted=SHARP / 2)
    self.assertAlmostEqual(halved, 0.75 * _settled(CAR.FORD_F_150_MK14, 25, SHARP), places=9)

  def test_expedition_command_does_not_shrink_with_speed(self):
    """From 9 m/s to the floor the same curve gets the same path angle: sharp ones at 1.30, gentle ones at 1.2."""
    floor = 42 * MPH  # written out: the value the drives measured
    for mph in (21, 25, 30):
      with self.subTest(mph=mph):
        self.assertAlmostEqual(_settled(CAR.FORD_EXPEDITION_MK4, mph, SHARP), SHARP * floor * 1.30, places=9)
        self.assertAlmostEqual(_settled(CAR.FORD_EXPEDITION_MK4, mph, GENTLE), GENTLE * floor * 1.2, places=9)

  def test_expedition_follows_the_request_not_the_lagging_path_at_low_speed(self):
    for mph, share in ((25, 0.0), (40, 0.0), (47.5, 0.25), (55, 0.5), (70, 0.5)):
      with self.subTest(mph=mph):
        full = _settled(CAR.FORD_EXPEDITION_MK4, mph, SHARP / 2)
        lagging = _settled(CAR.FORD_EXPEDITION_MK4, mph, SHARP / 2, predicted=SHARP / 4)
        self.assertAlmostEqual(lagging / full, 1.0 - share / 2, places=6)

  def test_floor_fades_out_at_a_crawl_and_ends_at_the_floor(self):
    floor = ANGLE_LOW_SPEED_EXPEDITION.floor
    for v in (-1.0, 0.0, 2.0, 4.5):
      self.assertEqual(path_angle_speed(v, floor), max(v, 0.0))
    self.assertAlmostEqual(path_angle_speed(6.75, floor), (6.75 + floor) / 2)  # halfway through the fade
    for v in (9.0, 12.0, floor):
      self.assertAlmostEqual(path_angle_speed(v, floor), floor)
    for v in (floor + 0.1, 30.0):
      self.assertEqual(path_angle_speed(v, floor), v)
    speeds = [path_angle_speed(v / 100, floor) for v in range(4000)]
    self.assertEqual(speeds, sorted(speeds))
    for v in (0.0, 5.0, 20.0):
      self.assertEqual(path_angle_speed(v, 0.0), v)

  def test_gentle_gain_stops_at_the_owners_sharp_gain(self):
    """An owner who turned Low Speed Adjustment Factor down gets no more than the sharp gain on a gentle curve, except that
    the gentle gain never goes under every platform's 1.0 (so under 0.77 the gentle one is the larger, as before)."""
    floor = ANGLE_LOW_SPEED_EXPEDITION.floor
    for factor, gain in ((0.5, 1.0), (0.8, 1.04), (0.9, 1.17), (1.0, 1.2), (1.25, 1.2)):
      with self.subTest(factor=factor):
        sent = _settled(CAR.FORD_EXPEDITION_MK4, 25, GENTLE, params={"FordLowSpeedFactor_ang": factor})
        self.assertAlmostEqual(sent, GENTLE * floor * gain, places=9)

  def test_command_grows_with_the_curve_at_the_default_settings(self):
    for mph in (15, 25, 35, 45):
      with self.subTest(mph=mph):
        sent = [_settled(CAR.FORD_EXPEDITION_MK4, mph, k * 1e-5) for k in range(20, 200, 6)]
        self.assertEqual(sent, sorted(sent))

  def test_command_does_not_shrink_as_the_car_speeds_up_at_the_default_settings(self):
    for curvature in (SHARP, GENTLE, 0.0009):
      with self.subTest(curvature=curvature):
        sent = [_settled(CAR.FORD_EXPEDITION_MK4, mph, curvature) for mph in range(21, 71)]
        self.assertEqual(sent, sorted(sent))

  def test_a_raised_low_speed_factor_fades_out_from_30_to_60_mph(self):
    """Low Speed Adjustment Factor scales the sharp-curve command in full up to 30 mph and not at all from 60 mph, on the
    Expedition as on every platform. The Expedition's command no longer grows with speed below 42 mph, so with the factor
    raised the fade shows: the same curve gets less as the car speeds up from 30 to 42 mph, 11% less at the highest
    setting. With the factor at 1.0 or under it never shrinks (the test above)."""
    def sent(mph, factor):
      return _settled(CAR.FORD_EXPEDITION_MK4, mph, SHARP, params={"FordLowSpeedFactor_ang": factor})
    for factor in (0.5, 1.3, 1.5):
      with self.subTest(factor=factor):
        for mph in (21, 30):
          self.assertAlmostEqual(sent(mph, factor) / sent(mph, 1.0), factor, places=6)
        for mph in (60, 70):
          self.assertAlmostEqual(sent(mph, factor), sent(mph, 1.0), places=9)
    lowered = [sent(mph, 0.5) for mph in range(21, 71)]
    self.assertEqual(lowered, sorted(lowered))
    self.assertAlmostEqual(sent(42, 1.5) / sent(30, 1.5), 0.893, places=3)
    self.assertLess(sent(30, 1.5), sent(60, 1.5))  # and it is back above its 30 mph value by 60


if __name__ == "__main__":
  unittest.main()
