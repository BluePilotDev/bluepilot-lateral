from ...car import structs
from ..params.manifest import startup_value
from .strategy import FALLBACK_ROW, match_car


class FordSafetyFlagsSP:
  """BluePilot's Ford safety flags: the bits of the second safety param a host sends the panda
  (current_safety_param_sp, USB control 0xdf), not the main safetyConfigs[].safetyParam (HOSTS.md).
  ford_bp_init reads it with GET_FLAG(current_safety_param_sp, ...), same pattern as Subaru
  STOP_AND_GO (subaru_common.h). Plain int constants, not IntFlag: the param must stay a plain int
  through the host's serialization. Pinned to ford_bp_init by tests/test_safety_param_bits.py.

  Three checks, chosen at car init, and at most one runs:
    - bit 6 set: firmware control, the panda's check for this car's steering module (safety/ford.h ford_bp_lmc_tx), with
      the module's bound in bits 7-11;
    - else bit 5 set: BluePilot's own lateral (classic/), its check (safety/classic/ford.h ford_bpc_lmc_tx), with bits
      0-4 its pinion source, in bp-dev's layout (BluePilotDev/bluepilot-lateral);
    - neither: the host's stock check, verbatim.
  """
  # classic (bp-dev's layout, unchanged): bit 0 the pinion-sourced curvature measurement, bits 1-4 its geometry index
  # (classic/values.py FORD_PINION_GEOMETRY_INDEX), bit 5 BluePilot's own check
  STEER_ANGLE_CURVATURE = 1
  PINION_GEOMETRY_SHIFT = 1
  PINION_GEOMETRY = 0xF << PINION_GEOMETRY_SHIFT
  BP_LATERAL = 1 << 5
  # bit 6: firmware control, the panda runs the check for this car's steering module (ford_bp_lmc_tx). It wins over bit 5
  BP_FIRMWARE = 1 << 6
  # bits 7-11: the number of the panda's bound for this car's steering module (StrategyRow.panda_bound; core/module_tables.py
  # PANDA_BOUNDS, safety/ford_bounds.h). Each number names one pair, the module's own path angle gain curve and its own
  # CAN FD lateral acceleration table, that was extracted, executed and reviewed; the panda, not the host, holds the pair.
  # 0, or a number the panda doesn't have: no bound, so no path angle and comma's cap on CAN FD. Numbers are
  # assigned once and never reused (tests/test_safety_param_bits.py pins each to its pair). One contiguous field and no
  # marker bit: pandad flashes the panda from the same tree before it sets the safety mode, so the panda and the host
  # always read one layout. Read only with bit 6
  BP_BOUND_SHIFT = 7
  BOUND_MAX = 0x1F              # 31 numbers
  BP_BOUND = BOUND_MAX << BP_BOUND_SHIFT


def bound_of(bits: int) -> int:
  """The bound number these startup bits name, as safety/ford.h ford_bp_init reads it (0: none)."""
  return (bits & FordSafetyFlagsSP.BP_BOUND) >> FordSafetyFlagsSP.BP_BOUND_SHIFT


def firmware_control(bits: int) -> bool:
  """These startup bits run firmware control (the panda's check for the module, core/carcontroller_ext.py)."""
  return bool(bits & FordSafetyFlagsSP.BP_FIRMWARE)


def classic_control(bits: int) -> bool:
  """These startup bits run BluePilot's own lateral (classic/): bit 5 without bit 6."""
  return bool(bits & FordSafetyFlagsSP.BP_LATERAL) and not firmware_control(bits)


class FordLateralFlagsSP:
  """BluePilot's Ford bits in CarParamsSP.flags (the host's car-specific flags, never sent to the panda), set at car
  init by the host adapter."""
  # "Disable BP Lateral Control" was on at car init: comma's stock car controller runs exactly as comma wrote it,
  # its smoothing (anti_overshoot) included. Clear, with no BluePilot lateral: the fallback, which leaves that out
  BP_LATERAL_SWITCHED_OFF = 1 << 0


def ford_lateral_flags(CP: structs.CarParams, params_dict: dict[str, str]) -> int:
  """The bits of FordLateralFlagsSP for this car, from the startup setting."""
  if CP.brand != 'ford':
    return 0
  return FordLateralFlagsSP.BP_LATERAL_SWITCHED_OFF if startup_value(params_dict, "disable_BP_lat_UI") else 0


def firmware_row_matched(CP: structs.CarParams, params_dict: dict[str, str]) -> bool:
  """Firmware control steers this car: the setting is on and the steering module has a row of its own (not the
  fallback). Call it after the firmware query (CP.carFw)."""
  if CP.brand != 'ford' or startup_value(params_dict, "disable_BP_lat_UI"):
    return False
  if not startup_value(params_dict, "FordPrefFirmwareLateral"):
    return False
  return match_car(CP).plan is not FALLBACK_ROW


def ford_safety_param(CP: structs.CarParams, params_dict: dict[str, str]) -> int:
  """The startup safety bits for this car, from the startup settings (HOSTS.md). A host ORs them into the
  second safety param it sends the panda (current_safety_param_sp, USB 0xdf) at car init. The controller
  reads the same bits (layer/lateral.py), so the two layers run the same check for the whole drive: a setting changed
  while driving takes effect at the next start. Call it after the firmware query (CP.carFw).
    - "Disable BP Lateral Control": 0, comma's stock controller and check;
    - "Database Tuning" on and a row for the steering module: bit 6 and the row's bound (bits 7-11);
    - otherwise (the setting off, or no row: no answer, software not in the table, a row kept on the fallback):
      BluePilot's own lateral, bit 5 and its pinion source (classic/values.py)."""
  from ..classic.values import classic_safety_param  # classic/ imports this module
  if CP.brand != 'ford' or startup_value(params_dict, "disable_BP_lat_UI"):
    return 0
  if firmware_row_matched(CP, params_dict):
    plan = match_car(CP).plan
    return FordSafetyFlagsSP.BP_FIRMWARE | ((plan.panda_bound & FordSafetyFlagsSP.BOUND_MAX) << FordSafetyFlagsSP.BP_BOUND_SHIFT)
  return classic_safety_param(CP, params_dict)
