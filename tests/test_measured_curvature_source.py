"""The logged measured curvature (layer/lateral.py status measuredCurvature): on firmware control's frame it is the
brake module's compensated yaw rate (0x077) over vEgoRaw where the host's car state reads it (yaw_rate_meas), the body
yaw rate otherwise. Classic's frame under the layer keeps the body yaw rate: without startup bit 12 the host reads 0x077
only when firmware control was selected at car start, so its yaw_rate_meas is a constant 0 (with the bit, classic's own
measurement moves to 0x077, test_classic_lateral_inputs.py; this log does not)."""
import unittest

from .harness import CLASSIC, F150_2021, car_control, car_state, controller

V, YAW_RATE, YAW_RATE_MEAS = 20., 0.04, 0.05  # body yaw rate and the 0x077 sample, rad/s


def measured(bp, yaw_rate_meas=None) -> float:
  CS = car_state(V, YAW_RATE)
  if yaw_rate_meas is not None:
    CS.yaw_rate_meas = yaw_rate_meas
  bp.step_lateral(car_control(True, 0.002), CS)
  return bp.status().measuredCurvature


class TestMeasuredCurvatureSource(unittest.TestCase):
  def test_firmware_control_logs_the_0x077_sample(self):
    bp = controller(module=F150_2021)
    self.assertIsNone(bp.classic)
    self.assertAlmostEqual(measured(bp, YAW_RATE_MEAS), -0.0025)  # -0.05 / 20
    self.assertNotAlmostEqual(measured(bp, YAW_RATE_MEAS), -0.002)  # not the body yaw rate's -0.04 / 20

  def test_firmware_control_without_0x077_logs_the_body_yaw_rate(self):
    bp = controller(module=F150_2021)
    self.assertAlmostEqual(measured(bp), -0.002)  # -0.04 / 20

  def test_classic_under_the_layer_ignores_0x077(self):
    bp = controller(module=F150_2021, bits=CLASSIC)
    self.assertIsNotNone(bp.classic)
    self.assertAlmostEqual(measured(bp, 0.0), -0.002)  # the host's constant 0 is not logged
    self.assertAlmostEqual(measured(bp, YAW_RATE_MEAS), -0.002)


if __name__ == "__main__":
  unittest.main()
