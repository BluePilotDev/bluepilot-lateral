"""
BluePilot Ford lateral: the driver's own turn (a "human turn"), and the reset it calls for.

The steering module filters the curvature signal and takes up to about 3 s to let go of what it built up. When the
driver takes the wheel for a real turn and lets go, that filter still holds the turn, so the truck keeps turning
after the driver has straightened. The controller's own command doesn't (the path angle takes back what the curvature
signal still holds, carcontroller_ext._path); what is left is inside the module. What clears it is a reset of the
module: BluePilot has used one since 2023 (bp-dev: lateral_curv_ext.py and lateral_angle_ext.py, the detector in
human_turn.py, ported here as it is).

Here the reset is the inactive frame (mode 0), held for as long as the driver's turn lasts: the panda takes an
inactive frame at any time and restarts from zero after it, while an active frame that drops to zero at once is over
its jerk limit and refused (safety/lateral.h). On release the command ramps back in from zero, as after any inactive
frame. A nudge is not a turn: the driver must hold the wheel past HUMAN_TURN_ANGLE_DEG for HUMAN_TURN_HOLD_S, longer
when the wheel was already past it as they took hold (lateral control had it turned in a curve).
"""
from .limits import STEER_DT

# Sustained hands-on AND a large angle (no reset on a small correction in a curve).
HUMAN_TURN_ANGLE_DEG = 45.0
HUMAN_TURN_HOLD_S = 1.5
# When the wheel was already past HUMAN_TURN_ANGLE_DEG at first contact (lateral control had it turned mid-curve) the
# angle condition is met from the start, so a brief corrective touch would latch after HUMAN_TURN_HOLD_S and drop
# steering mid-curve: hold longer there. A road test (2026-07-14): all 7 deliberate turns began with the
# wheel below the threshold; only mid-maneuver grabs and nudges began beyond it.
HUMAN_TURN_HOLD_PRETURNED_S = 3.0


class HumanTurnDetector:
  """Latches ``active`` once the driver holds steering pressure AND |wheel angle| > HUMAN_TURN_ANGLE_DEG continuously
  for HUMAN_TURN_HOLD_S (HUMAN_TURN_HOLD_PRETURNED_S if the wheel was past the angle when the press began). It clears
  on the first frame either condition fails. One update per steering frame."""

  def __init__(self):
    self.hold_timer_s = 0.
    self.active = False
    self._pressed_last = False
    self._press_started_preturned = False

  def update(self, enabled: bool, steering_pressed: bool, steering_angle_deg: float) -> bool:
    if steering_pressed and not self._pressed_last:
      self._press_started_preturned = abs(steering_angle_deg) > HUMAN_TURN_ANGLE_DEG
    self._pressed_last = steering_pressed
    if enabled and steering_pressed and abs(steering_angle_deg) > HUMAN_TURN_ANGLE_DEG:
      self.hold_timer_s += STEER_DT
    else:
      self.hold_timer_s = 0.
    hold = HUMAN_TURN_HOLD_PRETURNED_S if self._press_started_preturned else HUMAN_TURN_HOLD_S
    # compare in frames' worth of time with a half-frame margin, so float accumulation can't add a frame
    self.active = self.hold_timer_s >= hold - STEER_DT / 2
    return self.active
