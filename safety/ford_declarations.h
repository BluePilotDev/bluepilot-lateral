/**
 * BluePilot Ford lateral-control extensions: declarations.
 * See ford.h in this directory for the implementations.
 */

#pragma once

#include "../../safety/declarations.h"
#include "../safety/lateral_declarations.h"
#include "../safety/ford_state.h"

// BluePilot: startup bit 6 (ford_bp_init) sets BP_HOST_STATE.firmware: the panda runs firmware control's steering check
// instead of the host's stock one (or BluePilot's own, BP_HOST_STATE.lateral, classic/ford.h). The bound the startup
// bits 7-11 name (ford_bounds.h) sets BP_HOST_STATE.limit, its module's own lateral acceleration table for the CAN FD
// cap (NULL: comma's cap), and BP_HOST_STATE.path_check.curve, its gain curve (path angle on this car's steering
// module). All in ford_state.h, in both of the host's redundant state copies.

// Called from modes/ford.h's tx hook and ford_init -- see bluepilot_lateral/safety/ford.h.
static inline bool ford_bp_lmc_tx(bool canfd, unsigned int raw_curvature, unsigned int raw_curvature_rate,
                                  unsigned int raw_path_offset, unsigned int raw_path_angle, bool steer_control_enabled);
static inline bool ford_bp_init(uint16_t param_sp);
