/**
 * BluePilot Ford lateral-control extensions: state and implementations.
 * See ford_declarations.h in this directory for the declarations.
 */

#pragma once

#include "../safety/ford_declarations.h"
#include "../safety/lateral.h"
#include "../safety/ford_limit_tables.h"
#include "../safety/ford_bounds.h"
// BluePilot's own lateral (classic/, bp-dev's): its check, beside this one; ford_bp_init picks at most one
#include "../safety/classic/ford.h"

// BluePilot: the limit sets ford_bp_lmc_tx picks from. base is comma's Ford set (modes/ford.h
// FORD_STEERING_LIMITS), repeated here because a host's struct may be narrower. The path angle signal
// (LatCtlPath_An_Actl) is 0.0005 rad per wire step, bounded at 0.5 rad either way.
#define FORD_BP_LIMITS(max_lat_accel) {                                                          \
  .base = {                                                                                      \
    .max_curvature = 1000,              /* 0.02 rad/m * curvature_to_can */                      \
    .curvature_to_can = 50000,          /* CAN units per rad/m */                                \
    .frequency = 20U,                   /* Hz */                                                 \
  },                                                                                             \
  .max_lateral_accel = (max_lat_accel),                                                          \
  .max_path_angle = 1000,               /* 0.5 rad * path_angle_to_can */                        \
  .path_angle_to_can = 2000,            /* CAN units per rad */                                  \
}

// BluePilot: LateralMotionControl (CAN) or LateralMotionControl2 (CAN FD) with BluePilot lateral on.
// ford_tx_hook decodes the raw values. Curvature may steer, and path angle too on a steering module
// whose table row uses it (car init gave its gain curve), bounded together by ford_bp_path_cmd_checks. On every
// other module path angle must be inactive, as in comma's Ford safety: the bound on it rests on that module's
// own gain and rates. Path offset and curvature rate must be inactive on every module: BluePilot doesn't send
// them and no limit for them has been tested.
static inline bool ford_bp_lmc_tx(bool canfd, unsigned int raw_curvature, unsigned int raw_curvature_rate,
                                  unsigned int raw_path_offset, unsigned int raw_path_angle, bool steer_control_enabled) {
  // static inside the one function that reads them (MISRA 8.9)
  // comma's cap, ISO_LATERAL_ACCEL plus the average road roll (~3.6 m/s^2): on CAN, and on CAN FD without a table
  static const FordBpPathLimits FORD_BP_STEERING_LIMITS = FORD_BP_LIMITS(ISO_LATERAL_ACCEL + (EARTH_G * AVERAGE_ROAD_ROLL));

  const unsigned int inactive_curvature_rate = canfd ? FORD_CANFD_INACTIVE_CURVATURE_RATE : FORD_INACTIVE_CURVATURE_RATE;
  bool violation = (raw_curvature_rate != inactive_curvature_rate) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);
  violation |= (BP_HOST_STATE.path_check.curve == NULL) && (raw_path_angle != FORD_INACTIVE_PATH_ANGLE);

  // a frame the relay-malfunction flag blocks never goes out either (safety.h safety_tx_hook): it must not become the
  // last frame sent
  violation |= safety.relay_malfunction;

  int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);
  int desired_path_angle = raw_path_angle - FORD_INACTIVE_PATH_ANGLE;
  // CAN FD, on a car whose row names its module's own lateral acceleration limit (the row table): that limit, never
  // above comma's cap. Read at the check's own speed, its lowest recent sample less 1 m/s: every table falls or stays
  // flat with speed, so that is at least what the module allows at the car's speed (generated, ford_limit_tables.h)
  FordBpPathLimits limits = FORD_BP_STEERING_LIMITS;
  if (canfd && (BP_HOST_STATE.limit != NULL)) {
    static const float BP_KPH_PER_MPS_LIMIT = 3.6;
    const float speed_kph = safety_max_float((safety.vehicle_speed.min / VEHICLE_SPEED_FACTOR) - 1.0, 1.0) * BP_KPH_PER_MPS_LIMIT;
    limits.max_lateral_accel = ford_bp_min_float(FORD_BP_STEERING_LIMITS.max_lateral_accel, ford_bp_limit_at(BP_HOST_STATE.limit, speed_kph));
  }
  violation = ford_bp_path_cmd_checks(desired_curvature, desired_path_angle, steer_control_enabled, violation, &limits);
  return violation;
}

// BluePilot: read the startup bits and reset BluePilot's own state. param_sp is current_safety_param_sp,
// delivered via USB 0xdf before the safety model is set (a separate uint16 from ford_init's param;
// pattern: subaru_common.h). Three checks, at most one of them on (core/values_ext.py FordSafetyFlagsSP):
//   - bit 6: firmware control, this check (ford_bp_lmc_tx). Bits 7-11: the number of this car's steering module's bound
//     (ford_bounds.h): its own gain curve (path angle accepted only with one; else it must be inactive) and its own CAN
//     FD lateral acceleration table (none: comma's cap). 0, or a number the panda doesn't have: no bound. The host names
//     the number; only the panda holds the pairs, each one extracted, executed and reviewed;
//   - else bit 5: BluePilot's own lateral, its check (classic/ford.h ford_bpc_lmc_tx), with bits 0-4 its pinion source;
//   - neither: the host's stock lateral safety, verbatim.
// The last curvature command is the host's and is reset by its set_safety_hooks. Returns whether the classic check's
// pinion source is on, i.e. whether ford_init applies its pinion RX check (classic/ford.h ford_bpc_init).
static inline bool ford_bp_init(uint16_t param_sp) {
  const uint16_t FORD_PARAM_SP_BP_FIRMWARE = 64;
  const uint16_t FORD_PARAM_SP_BP_BOUND_SHIFT = 7;
  const uint16_t FORD_PARAM_SP_BP_BOUND = 31;  // bits 7-11, one field, no marker bit
  // the bits classic/ford.h reads (0-5): clear while firmware control runs, so its check is off
  const uint16_t FORD_PARAM_SP_BPC_BITS = 63;
  // The bounds, by the number car init sends: generated with core/module_tables.py PANDA_BOUNDS (safety/ford_bounds.h;
  // tests/test_limits.py pins the two to each other).
  static const FordBpBound FORD_BP_BOUNDS[FORD_BP_BOUND_COUNT] = FORD_BP_BOUNDS_INIT;
  BP_HOST_STATE.firmware = GET_FLAG(param_sp, FORD_PARAM_SP_BP_FIRMWARE);
  const uint16_t number = BP_HOST_STATE.firmware ? ((param_sp >> FORD_PARAM_SP_BP_BOUND_SHIFT) & FORD_PARAM_SP_BP_BOUND) : 0U;
  // a copy, read by index, so a number past the table is caught by the array's bounds (no bound: curve and table 0)
  FordBpBound bound = {.gain_curve = 0U, .limit_table = 0U};
  if ((number >= 1U) && (number <= FORD_BP_BOUND_COUNT)) {
    bound = FORD_BP_BOUNDS[number - 1U];
  }
  // Each module's own lateral acceleration limit, by its bound: generated from its measurements, executed
  // (safety/ford_limit_tables.h with core/module_tables.py; tests/test_limits.py pins the two to each other).
  static const FordBpLimitTable FORD_BP_LIMIT_TABLES[FORD_BP_LIMIT_TABLE_COUNT] = FORD_BP_LIMIT_TABLES_INIT;
  const uint16_t limit = bound.limit_table;
  // Each module's own gain curve and rates with its preview time when it starts, by its bound: generated from its
  // measurements and its executed start-up (safety/ford_gain_curves.h with core/module_tables.py; tests/test_limits.py pins the two).
  static const FordBpGainCurve FORD_BP_GAIN_CURVES[FORD_BP_GAIN_CURVE_COUNT] = FORD_BP_GAIN_CURVES_INIT;
  const uint16_t curve = bound.gain_curve;
  const bool path_angle = (curve >= 1U) && (curve <= FORD_BP_GAIN_CURVE_COUNT);
  BP_HOST_STATE.limit = ((limit >= 1U) && (limit <= FORD_BP_LIMIT_TABLE_COUNT)) ? &FORD_BP_LIMIT_TABLES[limit - 1U] : NULL;
  // the module's copies start at zero, as its own do at power-up
  BP_HOST_STATE.path_check = (FordBpLateralState){0};
  BP_HOST_STATE.path_check.curve = path_angle ? &FORD_BP_GAIN_CURVES[curve - 1U] : NULL;
  // the last hook's time, the same in both state copies (each copy's own timer read would differ); the ranges start
  // at zero, so the first frame's elapsed time moves nothing
  BP_HOST_STATE.path_check.ts = safety_ts;
  return ford_bpc_init(BP_HOST_STATE.firmware ? 0U : (param_sp & FORD_PARAM_SP_BPC_BITS));
}
