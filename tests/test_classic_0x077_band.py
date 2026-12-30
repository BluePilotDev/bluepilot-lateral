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
from unittest import mock

from ...can import CANPacker
from ...car.ford import fordcan
from ...car.ford.values import CAR, CarControllerParams
from ..classic.controller import ClassicLateral
from ..classic.lateral_curv_ext import PrimaryLateralControl
from ..classic.lateral_inputs import VehicleParamsView
from ..classic.values import FORD_PINION_GEOMETRY_INDEX
from ..core.limits import CURVATURE_TO_CAN
from ..core.values_ext import FordSafetyFlagsSP
from . import host
from .harness import CLASSIC, DBC, F150_2021, FIRMWARE_OFF, car_params

E = CarControllerParams.CURVATURE_ERROR  # 1/m: the panda's band around its measurement (100 units)
MARGIN = 2 / CURVATURE_TO_CAN  # 1/m: the 2 units the command keeps inside the panda's band
BIT_12 = CLASSIC | FordSafetyFlagsSP.COMPENSATED_YAW
CURVATURE = 0.0095  # 1/m, left: the measured outlier's curve, 25 mph
PANDA_SPEED = 10.74  # m/s: the speed the panda divided the sample by
YAW = -CURVATURE * PANDA_SPEED  # the 0x077 sample, rad/s in the car's sign (curvature = -yaw / speed)
WIDE = 3 * CURVATURE  # a request far past the window on the turning side
UNWIND = -0.01  # and one far past it on the other


def classic(bits: int, car: str | None = None) -> ClassicLateral:
  CP = car_params() if car is None else car_params(car, None)
  bp = ClassicLateral(CP, bits, CANPacker(DBC), fordcan.CanBus(CP))
  bp.angle.update_angle_params(None)
  bp.angle.path_angle_blend_ratio = 0.0  # no model plan here: angle mode's command is the request
  return bp


def car_state(v_ego: float, speeds=(PANDA_SPEED,), yaw: float = YAW, yaw_rate_0x091: float | None = None,
              pressed: bool = False, angle_deg: float = 0.0):
  """speeds None: a host whose car state gives no speeds list. yaw_rate_0x091: what 0x091 reads (None: the same as 0x077)."""
  out = SimpleNamespace(vEgoRaw=v_ego, yawRate=yaw if yaw_rate_0x091 is None else yaw_rate_0x091, steeringPressed=pressed,
                        steeringAngleDeg=angle_deg)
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
    the command settles inside the panda's band by the margin. On one edge for each speed (faster: the unwind, slower:
    the lead) the panda's edge is inside the controller's, and without this the command settled on the controller's,
    13 units outside; on the other edge the controller's own window is the narrower, and those subtests only show the
    command stays there."""
    for v_ego in (PANDA_SPEED + 0.31, PANDA_SPEED - 0.3):
      for request in (WIDE, UNWIND):
        for mode, out in modes(classic(BIT_12), request, [car_state(v_ego)] * 60).items():
          with self.subTest(v_ego=v_ego, request=request, mode=mode):
            self.assertEqual(out[-1], out[-2])  # settled
            self.assertInsidePandaBand(out[-1], (PANDA_SPEED,))

  def test_every_speed_the_panda_can_have_used(self):
    """Two speeds for the sample (a speed frame came with it): inside the band at both. With the controller slower than
    both the second speed sets the lead's edge, and faster than both the first sets the unwind's, so neither speed
    alone is enough."""
    speeds = (PANDA_SPEED, PANDA_SPEED + 0.1)
    for v_ego in (PANDA_SPEED - 0.24, PANDA_SPEED + 0.31):
      for request in (WIDE, UNWIND):
        for mode, out in modes(classic(BIT_12), request, [car_state(v_ego, speeds)] * 60).items():
          with self.subTest(v_ego=v_ego, request=request, mode=mode):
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
    """Bit 12 from a host that gives the sample and no speeds (none, or an empty list): the same frames as on 0x091
    reading the same yaw rate."""
    for speeds in (None, ()):
      for angle in (False, True):
        for request in (WIDE, UNWIND):
          with self.subTest(speeds=speeds, angle=angle, request=request):
            states = [car_state(self.V_EGO, speeds=speeds)] * 60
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


class TestShadowOfTheMeasurement(unittest.TestCase):
  """What angle mode publishes as shadow while nothing is steered from it (inactive, the driver pressing): on 0x077 the
  measurement kept inside the same margined band as the command, so the frame that follows is one the panda accepts; on
  0x091 the raw measurement. Here the controller's speed is 1.5 m/s over the panda's in a 0.02 1/m curve, which puts
  the raw measurement 130 units off the panda's: outside the margined band, the deviation windows still overlapping."""
  YAW, SPEED, V_EGO = -0.2, 10.0, 11.5  # 0.02 1/m at the panda's 10 m/s

  def _shadow(self, bits: int, lat_active: bool, pressed: bool) -> float:
    bp = classic(bits)
    bp.curv.primary_lateral_control = PrimaryLateralControl.angle
    CS = car_state(self.V_EGO, (self.SPEED,), self.YAW, pressed=pressed)
    for _ in range(5):
      bp.angle.update_angle_strategy(SimpleNamespace(latActive=lat_active), CS, SimpleNamespace(curvature=0.02))
    return bp.angle.bp_kappa_cmd

  def test_inactive_and_pressed(self):
    panda, measured = -self.YAW / self.SPEED, -self.YAW / self.V_EGO
    self.assertGreater((panda - measured) * CURVATURE_TO_CAN, 100 - 2)  # outside the margined band
    for lat_active, pressed in ((False, False), (True, True)):
      with self.subTest(lat_active=lat_active, pressed=pressed):
        self.assertAlmostEqual(self._shadow(BIT_12, lat_active, pressed), panda - E + MARGIN, places=12)  # the band's edge
        self.assertEqual(self._shadow(CLASSIC, lat_active, pressed), measured)


class TestCurvatureModeWithThePinion(unittest.TestCase):
  """With the pinion source curvature mode keeps its window alone, as before #106 (values.PINION_SHADOW_BAND): on the
  Expedition's fitted row, with a learned angle offset that moves the window's lead 32 units past the panda's pinion band,
  the frames are the same as from a controller whose panda clip does nothing. Angle mode in the same place is held
  inside the band, so the offset does move it."""
  EXPEDITION = "FORD_EXPEDITION_MK4"
  BITS = (FordSafetyFlagsSP.BP_LATERAL | FordSafetyFlagsSP.STEER_ANGLE_CURVATURE |
          (FORD_PINION_GEOMETRY_INDEX[EXPEDITION] << FordSafetyFlagsSP.PINION_GEOMETRY_SHIFT))
  SPEED, ANGLE, OFFSET = 10.5, 60.0, -5.0  # the panda measures -741 units, the controller -803: its lead -903, the band -871

  def _frames(self, angle: bool, clip: bool) -> list[bytes]:
    bp = classic(self.BITS, self.EXPEDITION)
    bp.inputs.lp = VehicleParamsView(SimpleNamespace(steerRatio=17.0, stiffnessFactor=1.0, roll=0.0, angleOffsetDeg=self.OFFSET))
    if not clip:
      bp.inputs.clip_command_to_panda_band = lambda kappa, low, high, CS: kappa
    CS = car_state(self.SPEED, None, 0.0, angle_deg=self.ANGLE)
    return wire(bp, angle, -0.05, [CS] * 60)

  def test_curvature_mode_keeps_the_window(self):
    self.assertEqual(self._frames(angle=False, clip=True), self._frames(angle=False, clip=False))

  def test_angle_mode_is_held_inside_the_band(self):
    self.assertNotEqual(self._frames(angle=True, clip=True), self._frames(angle=True, clip=False))


# needs a sunnypilot host whose panda and car state measure classic on 0x077 with bit 12 (BluePilot's Ford car code,
# BluePilotDev/opendbc bp-full): this repo's own CI tree (bp-opendbc) skips it, bp-full's ./test.sh runs it
SIM_SKIP = "the host's panda and car state don't measure classic on 0x077 (tests/host.py CLASSIC_ON_0X077; BluePilotDev/opendbc bp-full)"


@unittest.skipUnless(host.NAME == "sunnypilot" and host.CLASSIC_ON_0X077, SIM_SKIP)
class TestBehindTheCompiledPanda(unittest.TestCase):
  """Curvature mode with bit 12 behind the compiled panda (sim.py: the speed every 10 ms, 0x077 every 20 ms), in a steady
  turn at 13 m/s, the request past the band's edge while the speed changes: the panda takes every frame. Bit 12 is ORed
  into the startup bits, as BluePilot's Ford car code sets it from the fingerprint. Before #106 the panda refused frames
  in the cells slowing while asking wide, and with a single-frame speed jump (0.3 m/s, every 37 steps)."""
  # (name, speed change per step, single-frame jump, request as a multiple of the car's curvature)
  CASES = (("slowing, asking wide", -0.02, 0.0, 3.0), ("speeding up, asking straight", 0.02, 0.0, 0.0),
           ("jump up, asking straight", 0.0, 0.3, 0.0), ("jump down, asking wide", 0.0, -0.3, 3.0))

  def _refused(self, yaw: float, dv: float, jump: float, ask: float) -> tuple[int, int, int]:
    from .sim import Sim
    real_init_car = host.init_car

    def init_car(CP, CP_SP, params):
      real_init_car(CP, CP_SP, params)
      CP_SP.safetyParam |= FordSafetyFlagsSP.COMPENSATED_YAW

    with mock.patch.object(host, "init_car", init_car):
      sim = Sim(CAR.FORD_F_150_MK14, F150_2021, params=dict(FIRMWARE_OFF), path_angle=None)
    try:
      self.assertTrue(sim.CI.CC.bp.classic.inputs.compensated_yaw)
      v = 13.0
      for _ in range(150):  # 1.5 s settled in the turn, asking for it
        sim.run(v, -yaw / v, -yaw / v, yaw_rate_077=yaw)
      start = len(sim.frames)
      for i in range(300):  # 3 s asking past the edge
        v += dv
        sim.run(v + (jump if i % 37 == 1 else 0.0), -yaw / v, ask * -yaw / v, yaw_rate_077=yaw)
      frames = sim.frames[start:]
      return sum(not f.accepted for f in frames), len(frames), frames[-1].mode
    finally:
      sim.close()

  def test_no_frame_refused_at_the_bands_edge(self):
    for yaw in (0.1, -0.1, 0.15, -0.15):
      for name, dv, jump, ask in self.CASES:
        with self.subTest(yaw=yaw, case=name):
          self.assertEqual(self._refused(yaw, dv, jump, ask), (0, 60, 1))  # none refused, still steering


if __name__ == "__main__":
  unittest.main()
