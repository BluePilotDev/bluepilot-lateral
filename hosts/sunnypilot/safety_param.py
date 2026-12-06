"""
BluePilot: car init on sunnypilot (HOSTS.md): the steering module's part numbers into CarParams and the
startup safety bits onto CarParamsSP. Its own module, so car init imports only what it needs, not the
whole lateral.
"""
from typing import Any

from ....car import structs
from ...core.strategy import fill_from_last_answer, match_car
from ...core.values_ext import ford_lateral_flags, ford_safety_param
from ...host_types import SupportLevel
from ...params.manifest import startup_value

# The param that holds what this car's steering module last answered (bluepilot/selfdrive/car/ford_lateral_support.py),
# in sunnypilot's init params (sunnypilot/selfdrive/car/interfaces.py initialize_params)
LAST_ANSWER_PARAM = "FordLateralSupport"


def init_ford_lateral_sp(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, Any]) -> None:
  """Called from sunnypilot's setup_interfaces at car init, after the firmware query (CP.carFw: the steering
  module's F188, F10A and F124, never cached for a Ford; the ones it last answered on this car are given back when
  it missed them), sets the startup bits from the settings and the row. With "Database Tuning" on, a module the table marks not
  supported takes no lane message built here, stock's included, so the car runs dashcam only.
  CP_SP.safetyParam reaches the panda as current_safety_param_sp (USB 0xdf); lateralInputsRequired tells
  the host to fill CarControlSP.lateralInputs, for every Ford (BluePilot lateral on or off).
  CP.steerActuatorDelay stays openpilot's: its delay learner starts at 0.4 s on every row and learns the rest; no
  number from logged drives sets where it starts."""
  if CP.brand != 'ford':
    return
  # the steering module didn't answer its part numbers at this start: the ones it last answered on this car (VIN)
  fill_from_last_answer(CP, params_dict.get(LAST_ANSWER_PARAM))
  # with firmware control on: a module the table marks not supported (no lane centering in its software) runs dashcam
  # only. With it off, BluePilot's own lateral steers it, as bp-dev does
  if match_car(CP).level == SupportLevel.not_supported and startup_value(params_dict, "FordPrefFirmwareLateral"):
    CP.dashcamOnly = True
  bits = ford_safety_param(CP, params_dict)
  CP_SP.safetyParam |= bits
  CP_SP.flags |= ford_lateral_flags(CP, params_dict)
  CP_SP.lateralInputsRequired = True
