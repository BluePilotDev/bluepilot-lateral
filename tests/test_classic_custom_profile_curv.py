"""#14: in curvature mode the custom tuning profile's blend ratios apply only while the profile is 1. Switching it to
any other value brings back the defaults (0.40 / 0.40) on the next steering frame."""
import unittest
from types import SimpleNamespace

from ...can import CANPacker
from ...car.ford import fordcan
from ...car.ford.interface import CarInterface
from ...car.ford.values import CAR
from ..classic.controller import ClassicLateral as BluePilotLateral
from ..core.values_ext import FordSafetyFlagsSP
from ..params.param_store import ParamStore

DEFAULTS = [0.40, 0.40]


def _lateral():
  CP = CarInterface.get_non_essential_params(CAR.FORD_F_150_MK14)
  return BluePilotLateral(CP, FordSafetyFlagsSP.BP_LATERAL, CANPacker("ford_lincoln_base_pt"), fordcan.CanBus(CP))


def _steer(bp, profile):
  """One steering frame in curvature mode with the custom ratios set to 0.8; returns the blend ratios it used."""
  bp.curv.update_lateral_params(ParamStore(dict(custom_profile_curv=str(profile).encode(), pc_blend_ratio_low_C_UI_curv=b"0.8",
                                                pc_blend_ratio_high_C_UI_curv=b"0.8").items()))
  CS = SimpleNamespace(out=SimpleNamespace(vEgoRaw=20.0, steeringPressed=False, steeringAngleDeg=0.0, yawRate=0.0))
  bp.step_lateral(SimpleNamespace(latActive=True), CS, SimpleNamespace(curvature=0.0), 0.0)
  return list(bp.curv.pc_blend_ratio_v)


class TestCustomProfileCurv(unittest.TestCase):
  def test_profile_on_uses_the_custom_ratios(self):
    self.assertEqual(_steer(_lateral(), 1), [0.8, 0.8])

  def test_profile_off_restores_the_defaults(self):
    bp = _lateral()
    _steer(bp, 1)
    self.assertEqual(_steer(bp, 0), DEFAULTS)

  def test_any_other_profile_value_means_defaults(self):
    bp = _lateral()
    _steer(bp, 1)
    self.assertEqual(_steer(bp, 2), DEFAULTS)


if __name__ == "__main__":
  unittest.main()
