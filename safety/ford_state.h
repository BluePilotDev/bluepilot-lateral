/**
 * BluePilot Ford lateral-control extensions: the library's mutable safety state.
 * The host keeps one FordBpSafetyState in each of its redundant safety state copies (upstream's SafetyState,
 * as `bp`), so both copies run every check on their own state and the redundancy check compares it. The
 * library reaches it through BP_HOST_STATE (lateral_declarations.h). Only standard types here: the host
 * includes this from its declarations, before its own types exist.
 */

#ifndef BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
#define BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H

#include <stdbool.h>
#include <stdint.h>

// Firmware control's tables (lateral_declarations.h), static and const: a pointer to one is the same in both copies.
struct FordBpGainCurve;
struct FordBpLimitTable;

// BluePilot: firmware control's check state (lateral.h ford_bp_path_cmd_checks), reset at init (ford.h ford_bp_init).
typedef struct {
  const struct FordBpGainCurve *curve;  // this car's steering module, from the startup bits; NULL: no path angle
  int path_angle_last;           // the last path angle command, wire steps, beside the host's last curvature command
  float curvature_low;           // where the module's own copies of the two signals can be, wire steps: it moves each
  float curvature_high;          // toward the last frame it was sent at its own rate, or drops it to zero, so a copy
  float path_angle_low;          // can be anywhere between where it was, that frame and zero (low <= 0 <= high)
  float path_angle_high;
  int curvature_sent;            // the last frame the module was sent
  int path_angle_sent;
  uint32_t ts;                   // when the ranges were last moved, us
  uint32_t init_ts;              // when the first inactive frame since the safety mode was set went out, us
  bool inactive_sent;            // an inactive frame went out since the mode was set: the module has dropped its copies
  bool started;                  // the hold after that frame is over
} FordBpLateralState;

typedef struct {
  // BluePilot's own lateral (classic/, startup bit 5)
  // last commanded values for the path_angle / path_offset rate-of-change checks
  int desired_path_angle_last;
  int desired_path_offset_last;
  // angle mode's shadow curvature from Lane_Assist_Data1, wire units, scale 1e-6 1/m (LANE_ASSIST_DATA1.md)
  int16_t shadow_curvature_raw;
  // row of ford_bpc_pinion_geometry for the pinion angle_meas source, 0 (the invalid row) while it is off
  uint8_t pinion_geometry_index;
  bool lateral;             // SP safety-param bit 5: BP 4-signal lateral checks instead of stock
  bool pinion_curvature;    // the pinion angle_meas source is on (bit 0, with a valid geometry index)
  bool angle_mode_engaged;  // angle mode, from Lane_Assist_Data1's unused bits

  // firmware control (startup bit 6, ford.h ford_bp_init)
  bool firmware;            // the panda runs firmware control's steering check instead of the host's stock one
  // the bound's own lateral acceleration table for the CAN FD cap (ford.h ford_bp_lmc_tx); NULL: comma's cap (a row
  // whose limit did not run, or no bound)
  const struct FordBpLimitTable *limit;
  FordBpLateralState path_check;
} FordBpSafetyState;

#endif  // BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
