"""Classic on the compensated yaw rate (0x077, startup bit 12, #102): the command stays inside the band the panda applies,
not only inside its own window around the measured curvature (#106).

Both sides measure on the same 0x077 sample, but the controller divides it by the car state's newest speed (vEgoRaw)
and the panda by the speed sample it held when the yaw frame arrived. In a curve a small speed difference moves the
edge by a few units, and a command on the controller's edge was refused. The host's car state gives the speeds the
panda can have used for the sample (CarState.yaw_rate_meas_speeds); classic keeps its command inside the band at every
one of them, less COMPENSATED_YAW_BAND_MARGIN, in both modes. On 0x091 (bit 12 clear), or from a host that gives no
speeds, nothing changes."""
import unittest
from types import SimpleNamespace

from ...can import CANPacker
from ...car.ford import fordcan
from ...car.ford.values import CarControllerParams
from ..classic.controller import ClassicLateral
from ..classic.lateral_curv_ext import PrimaryLateralControl
from ..core.limits import CURVATURE_TO_CAN
from ..core.values_ext import FordSafetyFlagsSP
from .harness import CLASSIC, DBC, car_params

E = CarControllerParams.CURVATURE_ERROR  # 1/m: the panda's band around its measurement (100 units)
MARGIN = 2 / CURVATURE_TO_CAN  # 1/m: the 2 units the command keeps inside the panda's band
BIT_12 = CLASSIC | FordSafetyFlagsSP.COMPENSATED_YAW
CURVATURE = 0.0095  # 1/m, left: the measured outlier's curve, 25 mph
PANDA_SPEED = 10.74  # m/s: the speed the panda divided the sample by
YAW = -CURVATURE * PANDA_SPEED  # the 0x077 sample, rad/s in the car's sign (curvature = -yaw / speed)
WIDE = 3 * CURVATURE  # a request far past the window on the turning side
UNWIND = -0.01  # and one far past it on the other


def classic(bits: int) -> ClassicLateral:
  CP = car_params()
  bp = ClassicLateral(CP, bits, CANPacker(DBC), fordcan.CanBus(CP))
  bp.angle.update_angle_params(None)
  bp.angle.path_angle_blend_ratio = 0.0  # no model plan here: angle mode's command is the request
  return bp


def car_state(v_ego: float, speeds=(PANDA_SPEED,), yaw: float = YAW, yaw_rate_0x091: float | None = None):
  """speeds None: a host whose car state gives no speeds list. yaw_rate_0x091: what 0x091 reads (None: the same as 0x077)."""
  out = SimpleNamespace(vEgoRaw=v_ego, yawRate=yaw if yaw_rate_0x091 is None else yaw_rate_0x091, steeringPressed=False,
                        steeringAngleDeg=0.0)
  CS = SimpleNamespace(out=out, yaw_rate_meas=yaw)
  if speeds is not None:
    CS.yaw_rate_meas_speeds = speeds
  return CS


def curvature_mode(bp: ClassicLateral, request: float, states, last: float = CURVATURE) -> list[float]:
  """Curvature mode's command, frame after frame, for each car state, from a last command on the curve."""
  out = []
  for CS in states:
    last = float(bp.curv.update(SimpleNamespace(latActive=True), CS, SimpleNamespace(curvature=request), last, bp.CP).apply_curvature)
    out.append(last)
  return out


def angle_mode(bp: ClassicLateral, request: float, states) -> list[float]:
  """Angle mode's command (kappa_cmd, the shadow the panda checks), frame after frame, for each car state."""
  out = []
  for CS in states:
    bp.angle.update_angle_strategy(SimpleNamespace(latActive=True), CS, SimpleNamespace(curvature=request))
    out.append(bp.angle.bp_kappa_cmd)
  return out


def modes(bp: ClassicLateral, request: float, states) -> dict[str, list[float]]:
  return {"curvature": curvature_mode(bp, request, states), "angle": angle_mode(bp, request, states)}


def wire(bp: ClassicLateral, angle: bool, request: float, states) -> list[bytes]:
  """The steering frames' bytes, frame after frame, from step_lateral in either mode."""
  if angle:
    bp.curv.primary_lateral_control = PrimaryLateralControl.angle
  out, last = [], CURVATURE
  for CS in states:
    sends, last = bp.step_lateral(SimpleNamespace(latActive=True), CS, SimpleNamespace(curvature=request), last)
    out += [dat for _, dat, _ in sends]
  return out


class TestCommandInsideThePandasBand(unittest.TestCase):
  def assertInsidePandaBand(self, kappa: float, speeds, yaw: float = YAW):
    """kappa (OP sign) is at least MARGIN inside the panda's band at every speed it can have divided the sample by."""
    for v in speeds:
      panda = -yaw / v
      self.assertGreaterEqual(kappa, panda - E + MARGIN - 1e-12, f"{(kappa - panda + E) * CURVATURE_TO_CAN:.2f} units in at {v} m/s")
      self.assertLessEqual(kappa, panda + E - MARGIN + 1e-12, f"{(panda + E - kappa) * CURVATURE_TO_CAN:.2f} units in at {v} m/s")

  def test_edge_commands_with_a_speed_mismatch(self):
    """The controller's speed 0.3 m/s over and under the panda's for the sample, a request past either edge, both modes:
    the command settles inside the panda's band by the margin. Without this it settled on the controller's own edge,
    13 units outside on one side."""
    for v_ego in (PANDA_SPEED + 0.31, PANDA_SPEED - 0.3):
      for request in (WIDE, UNWIND):
        for mode, out in modes(classic(BIT_12), request, [car_state(v_ego)] * 60).items():
          with self.subTest(v_ego=v_ego, request=request, mode=mode):
            self.assertEqual(out[-1], out[-2])  # settled
            self.assertInsidePandaBand(out[-1], (PANDA_SPEED,))

  def test_every_speed_the_panda_can_have_used(self):
    """Two speeds for the sample (a speed frame came with it): inside the band at both."""
    speeds = (PANDA_SPEED, PANDA_SPEED + 0.1)
    for request in (WIDE, UNWIND):
      for mode, out in modes(classic(BIT_12), request, [car_state(PANDA_SPEED + 0.31, speeds)] * 60).items():
        with self.subTest(request=request, mode=mode):
          self.assertInsidePandaBand(out[-1], speeds)

  def test_the_measured_outlier(self):
    """The drive's worst episode (25 mph, about 0.0095 1/m): the controller's speed 10.84, then a single frame of 11.05,
    then 10.88, while the panda holds the sample over 10.74. Every frame, the jump's included, is inside its band."""
    states = [car_state(10.84)] * 40 + [car_state(11.05), car_state(10.88), car_state(10.88)]
    for request in (WIDE, UNWIND):
      for mode, out in modes(classic(BIT_12), request, states).items():
        with self.subTest(request=request, mode=mode):
          for kappa in out[38:]:
            self.assertInsidePandaBand(kappa, (PANDA_SPEED,))


class TestUnchangedWithoutTheBand(unittest.TestCase):
  """On 0x091, from a host that gives no speeds, and at or below the band's minimum speed, the frames are the window's
  alone, as before #106: no margin, and the same bytes whatever the speeds list says."""
  V_EGO = PANDA_SPEED + 0.31

  def test_0x091_ignores_the_speeds_list(self):
    """Bit 12 clear: the same frames with a speeds list, without one, and with no 0x077 sample at all, and the command
    settles on the window's edge around 0x091 exactly."""
    for angle in (False, True):
      for request in (WIDE, UNWIND):
        with self.subTest(angle=angle, request=request):
          with_speeds = wire(classic(CLASSIC), angle, request, [car_state(self.V_EGO)] * 60)
          without = wire(classic(CLASSIC), angle, request, [car_state(self.V_EGO, speeds=None)] * 60)
          bare = car_state(self.V_EGO, speeds=None)
          del bare.yaw_rate_meas
          self.assertEqual(with_speeds, without)
          self.assertEqual(with_speeds, wire(classic(CLASSIC), angle, request, [bare] * 60))
    for request in (WIDE, UNWIND):
      edge = -YAW / self.V_EGO + (E if request > 0 else -E)
      for mode, out in modes(classic(CLASSIC), request, [car_state(self.V_EGO)] * 60).items():
        with self.subTest(request=request, mode=mode):
          self.assertEqual(out[-1], edge)

  def test_bit_12_without_speeds_is_0x091s(self):
    """Bit 12 from a host that gives the sample and no speeds: the same frames as on 0x091 reading the same yaw rate."""
    for angle in (False, True):
      for request in (WIDE, UNWIND):
        with self.subTest(angle=angle, request=request):
          states = [car_state(self.V_EGO, speeds=None)] * 60
          self.assertEqual(wire(classic(BIT_12), angle, request, states), wire(classic(CLASSIC), angle, request, states))

  def test_at_or_below_the_bands_minimum_speed(self):
    """At or below 9.5 m/s (values.PANDA_BAND_MIN_SPEED, under the panda's 10) the speeds list changes nothing."""
    for v_ego in (8.0, 9.0, 9.4, 9.5):
      for angle in (False, True):
        for request in (WIDE, UNWIND):
          with self.subTest(v_ego=v_ego, angle=angle, request=request):
            yaw = -CURVATURE * (v_ego - 0.3)
            listed = wire(classic(BIT_12), angle, request, [car_state(v_ego, (v_ego - 0.3,), yaw)] * 60)
            self.assertEqual(listed, wire(classic(BIT_12), angle, request, [car_state(v_ego, None, yaw)] * 60))


class TestMarginInATightBand(unittest.TestCase):
  """The margin never turns the band over: where the speeds the panda can have used leave it under two margins wide, it
  shrinks to the band's middle, and the command stays inside the panda's band at every one of them."""
  YAW, V_EGO = -0.12, 10.5  # 0.012 1/m at 10 m/s

  def _band(self, speeds):
    return classic(BIT_12).inputs.panda_band(car_state(self.V_EGO, speeds, self.YAW))

  def test_three_units_wide(self):
    speeds = (10.0, -self.YAW / (0.012 - 197 / CURVATURE_TO_CAN))  # 0.012 and 197 units less: a band of 3 units
    low, high = self._band(speeds)
    self.assertLessEqual(low, high)
    self.assertAlmostEqual(low, 0.012 - E + 1.5 / CURVATURE_TO_CAN, places=12)  # the middle of 0.01 .. 0.01006
    self.assertAlmostEqual(high, low, places=12)
    for request in (WIDE, UNWIND):
      for mode, out in modes(classic(BIT_12), request, [car_state(self.V_EGO, speeds, self.YAW)] * 300).items():
        with self.subTest(request=request, mode=mode):
          self.assertEqual(out[-1], out[-2])  # settled
          for v in speeds:
            self.assertLessEqual(abs(out[-1] - -self.YAW / v), E + 1e-12)

  def test_five_units_wide_keeps_the_whole_margin(self):
    speeds = (10.0, -self.YAW / (0.012 - 195 / CURVATURE_TO_CAN))  # a band of 5 units: 1 left between the margins
    low, high = self._band(speeds)
    self.assertAlmostEqual(low, 0.012 - E + MARGIN, places=12)
    self.assertAlmostEqual(high, low + 1 / CURVATURE_TO_CAN, places=12)


if __name__ == "__main__":
  unittest.main()
