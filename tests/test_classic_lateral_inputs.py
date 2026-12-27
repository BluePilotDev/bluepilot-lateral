import unittest
from types import SimpleNamespace
from typing import Any, cast

from . import host
from .harness import CLASSIC, car_params
from ..classic.controller import InputTracker
from ..classic.values import MODEL_T_IDXS
from ..core.values_ext import FordSafetyFlagsSP


def _cc(valid=True):
  cc = host.CarControlX()
  li = cc.lateralInputs
  li.valid = valid
  li.pathYawRate = [0.01 * i for i in range(33)]
  li.pathX = [float(i) for i in range(33)]
  li.pathY = [0.1 * i for i in range(33)]
  li.laneLineLeftX = li.laneLineRightX = [float(i) for i in range(33)]
  li.laneLineLeftY = [-1.8] * 33
  li.laneLineRightY = [1.8] * 33
  li.laneLineProbs = [0.1, 0.9, 0.8, 0.1]
  li.laneLineStds = [1.0, 0.1, 0.1, 1.0]
  li.laneChangeState = 2
  li.laneChangeDirection = 1
  li.steerRatio = 15.5
  li.stiffnessFactor = 0.9
  li.roll = 0.02
  li.angleOffsetDeg = 0.3
  li.lateralDelay = 0.12
  return cc


class _FakeInputs:
  """Bare object carrying only the attributes InputTracker.update touches."""
  def __init__(self):
    self.model: Any = None  # what InputTracker.update stores: a ModelView, a VehicleParamsView
    self.lp: Any = None
    self.lateral_delay = 0.0
    self.VM = self
    self.updated = None

  def update_params(self, x, sr):
    self.updated = (x, sr)


def _update(ext: _FakeInputs, li):
  InputTracker.update(cast(InputTracker, ext), li)


class TestInputTracker(unittest.TestCase):
  def test_model_view_has_modelv2_shape(self):
    ext = _FakeInputs()
    _update(ext, _cc().lateralInputs)
    m = ext.model
    self.assertEqual(len(m.orientationRate.z), 33)
    self.assertEqual(m.position.y[10], 1.0)
    self.assertEqual(m.laneLines[1].y[0], -1.8)
    self.assertEqual(m.laneLines[2].y[0], 1.8)
    self.assertEqual(m.laneLineProbs[2], 0.8)
    self.assertEqual(m.laneLineStds[1], 0.1)
    self.assertEqual(m.meta.laneChangeState, 2)
    self.assertEqual(m.meta.laneChangeDirection, 1)

  def test_vehicle_params_and_delay(self):
    ext = _FakeInputs()
    _update(ext, _cc().lateralInputs)
    self.assertEqual(ext.lp.angleOffsetDeg, 0.3)
    self.assertEqual(ext.lp.roll, 0.02)
    self.assertEqual(ext.lateral_delay, 0.12)
    self.assertEqual(ext.updated, (0.9, 15.5))

  def test_invalid_inputs_leave_previous_values(self):
    ext = _FakeInputs()
    _update(ext, _cc().lateralInputs)
    _update(ext, _cc(valid=False).lateralInputs)
    self.assertEqual(ext.lateral_delay, 0.12)
    self.assertIsNotNone(ext.model)

  def test_default_cc_is_not_valid(self):
    self.assertFalse(host.CarControlX().lateralInputs.valid)

  def test_t_idxs_matches_modeld(self):
    # openpilot ModelConstants: index_function(i, max_val=10.0) = 10 * (i/32)^2, 33 points
    self.assertEqual(len(MODEL_T_IDXS), 33)
    self.assertEqual(MODEL_T_IDXS[0], 0.0)
    self.assertAlmostEqual(MODEL_T_IDXS[16], 2.5)
    self.assertEqual(MODEL_T_IDXS[32], 10.0)

  def test_short_arrays_are_ignored_even_if_valid(self):
    # fuzzed / partial host CarControl: valid=True but arrays not the modelV2 shape -> frame ignored
    ext = _FakeInputs()
    _update(ext, _cc().lateralInputs)
    bad = _cc()
    bad.lateralInputs.laneLineLeftY = []
    _update(ext, bad.lateralInputs)
    self.assertEqual(ext.model.laneLines[1].y[0], -1.8)  # previous inputs kept
    empty = _cc()
    empty.lateralInputs.pathYawRate = [0.0] * 10
    _update(_FakeInputs(), empty.lateralInputs)  # must not raise
    fresh = _FakeInputs()
    _update(fresh, empty.lateralInputs)
    self.assertIsNone(fresh.model)

  def test_non_finite_inputs_are_ignored(self):
    # a NaN or inf anywhere in the frame -> frame ignored, previous inputs kept
    for field, index in (("laneLineProbs", 1), ("laneLineStds", 2), ("pathYawRate", 5), ("pathY", 0), ("laneLineRightY", 32)):
      for bad_value in (float("nan"), float("inf")):
        ext = _FakeInputs()
        _update(ext, _cc().lateralInputs)
        model, lp = ext.model, ext.lp
        bad = _cc()
        values = list(getattr(bad.lateralInputs, field))
        values[index] = bad_value
        setattr(bad.lateralInputs, field, values)
        _update(ext, bad.lateralInputs)
        self.assertIs(ext.model, model, field)
        self.assertIs(ext.lp, lp, field)
    for field in ("steerRatio", "lateralDelay"):
      ext = _FakeInputs()
      _update(ext, _cc().lateralInputs)
      bad = _cc()
      setattr(bad.lateralInputs, field, float("nan"))
      _update(ext, bad.lateralInputs)
      self.assertEqual(ext.lp.steerRatio, 15.5, field)
      self.assertEqual(ext.lateral_delay, 0.12, field)


class TestCurrentCurvatureSource(unittest.TestCase):
  """Which yaw rate classic measures the car's curvature on (#102): the compensated one (0x077, the car state's
  yaw_rate_meas) with startup bit COMPENSATED_YAW, where the host supplies it; the restraints module's (0x091,
  CarState.yawRate) otherwise. The pinion source wins over both."""
  # the truck turns at 0.002 1/m left at 20 m/s (0.04 rad/s); 0x091 reads it with a zero offset of +0.016 rad/s
  SPEED, YAW, OFFSET = 20.0, 0.04, 0.016
  PINION = FordSafetyFlagsSP.STEER_ANGLE_CURVATURE | (8 << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT)  # the F-150's row

  def _measure(self, bits: int, supplied: bool = True) -> float:
    out = SimpleNamespace(vEgoRaw=self.SPEED, yawRate=self.YAW + self.OFFSET, steeringAngleDeg=0.0)  # wheel centered
    CS = SimpleNamespace(out=out, yaw_rate_meas=self.YAW) if supplied else SimpleNamespace(out=out)
    return InputTracker(car_params(), CLASSIC | bits).get_current_curvature(CS)

  def test_with_the_bit_it_follows_0x077_and_ignores_the_offset_on_0x091(self):
    self.assertAlmostEqual(self._measure(FordSafetyFlagsSP.COMPENSATED_YAW), -0.002)

  def test_without_the_bit_it_follows_0x091(self):
    self.assertAlmostEqual(self._measure(0), -0.0028)  # -(0.04 + 0.016) / 20

  def test_with_the_bit_and_no_0x077_from_the_host_it_follows_0x091(self):
    self.assertAlmostEqual(self._measure(FordSafetyFlagsSP.COMPENSATED_YAW, supplied=False), -0.0028)

  def test_the_pinion_wins_in_both_cases(self):
    # the wheel is centered: the pinion measures a straight, neither yaw rate's turn
    for bits in (self.PINION, self.PINION | FordSafetyFlagsSP.COMPENSATED_YAW):
      with self.subTest(bits=bits):
        self.assertAlmostEqual(self._measure(bits), 0.0)


if __name__ == "__main__":
  unittest.main()
