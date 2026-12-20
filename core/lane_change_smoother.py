"""
BluePilot: soften the start of a lane change the way Ford's BlueCruise does.

The model plans a lane change front-loaded: on the F-150 Lightning its request reached about 0.73 m/s^2 of lateral
acceleration within 0.5 s, a jerk near 3.9 m/s^3 (14 lane changes, Database Tuning on). BlueCruise 1.4 on the same truck
builds its request over about 1.5 s to 0.55 m/s^2 (21 lane changes, the camera's 0x3D6), and the truck peaked near
0.74 m/s^2. While a lane change is in progress this filter, ahead of everything else the controller does:
  - limits how fast the requested lateral acceleration may change (LANE_CHANGE_JERK), and
  - on a road that was close to straight when the lane change started, limits how far the request may move from the
    road's own curve then (LANE_CHANGE_ACCEL_CAP), taken as the request's average over the second before (ROAD_TAU), not
    one frame's, which can be a spike. If the request stays beyond that for CAP_RELEASE_TIME (a curve, not the lane
    change, asking for it), the cap lets go and only the jerk limit is left.
After the lane change, the output catches up with the request at RELEASE_JERK, a few frames; it passes the request
through unchanged once it has. Not steering (an inactive frame, a disengage, the driver's own turn) resets it at once.
It only ever slows or limits the request: the panda's window and the module's own limits still apply after it.
"""
# ---- plain-English guide ----
# Lane changes on BluePilot start with a snap: the model asks for most of the sideways push in the first half second.
# BlueCruise eases into it. This takes the request openpilot sends during a lane change and lets it build at most so
# fast, and (on a near-straight road) no further than BlueCruise goes. When the lane change ends it hands back to the
# plain request within a few frames. Off a lane change, or below highway speed, it changes nothing.
# ---------------------------------
from .limits import STEER_DT  # time between two steering frames, s

LANE_CHANGE_SPEED_MIN = 15.  # m/s (about 34 mph): below this the request passes through unchanged
LANE_CHANGE_JERK = 1.5  # m/s^3: the most the requested lateral acceleration may change per second during a lane change
LANE_CHANGE_ACCEL_CAP = 0.75  # m/s^2: the most the request may move from where it was when the lane change started
STRAIGHT_ACCEL = 0.5  # m/s^2: the cap is used only if the request was below this when the lane change started
CAP_RELEASE_TIME = 1.0  # s: the request held beyond the cap this long is a curve: the cap lets go
RELEASE_JERK = 6.0  # m/s^3: how fast the output catches up with the request after the lane change
CAUGHT_UP = 0.01  # m/s^2: this close to the request, the output is the request again
ROAD_TAU = 1.0  # s: the road's own curve is the request averaged over about this long before the lane change


class LaneChangeSmoother:
  """Called once per frame (dt, by default a steering frame, STEER_DT) with the planner's curvature; returns the
  curvature to steer for. The host runs it on its own plan (openpilot's controlsd, every DT_CTRL), so that what it
  steers for and what it checks the car against are the same eased curve."""

  def __init__(self, dt: float = STEER_DT):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self._last = None  # the curvature returned last frame while easing (1/m); None: passing the request through
    self._sent = None  # the curvature returned last frame, eased or not (1/m); None: no steering frame yet
    self._base = 0.  # the road's own lateral acceleration when the lane change started, m/s^2
    self._road = None  # the request averaged over the last ROAD_TAU outside a lane change, m/s^2 (None: not yet seen)
    self._cap = False  # the cap is in use for this lane change
    self._over = 0.  # how long the request has been beyond the cap on one side, s
    self._over_side = 0  # that side: +1 or -1
    self._in_change = False  # a lane change was in progress last frame
    self.active = False  # the output differs from the request this frame (for the log)

  def update(self, request: float, v_ego: float, lane_change: bool, steering: bool) -> float:
    """request: the planner's curvature, 1/m. lane_change: a lane change is in progress (laneChangeStarting or
    laneChangeFinishing). steering: this frame steers (False: the inactive frame, which resets the filter)."""
    if not steering:
      self.reset()
      return request
    v2 = max(v_ego, 1.) ** 2
    want = request * v2  # the request as lateral acceleration, m/s^2
    changing = lane_change and v_ego >= LANE_CHANGE_SPEED_MIN
    if not changing:  # the road's own curve: the request, averaged (a lane change's own push is left out)
      self._road = want if self._road is None else self._road + (want - self._road) * min(1., self.dt / ROAD_TAU)
    if changing and not self._in_change:  # the lane change starts: remember the road's curve
      self._base = self._road if self._road is not None else want
      self._cap = abs(self._base) < STRAIGHT_ACCEL
      self._over = 0.
    self._in_change = changing
    if not changing and self._last is None:  # nothing to catch up with
      self.active = False
      self._sent = request
      return request

    # from the last frame's command (on a lane change's first frame, the plain request it passed through)
    last = want if self._sent is None else self._sent * v2
    if changing:
      if self._cap:
        excess = want - self._base
        side = (excess > 0) - (excess < 0)
        if abs(excess) > LANE_CHANGE_ACCEL_CAP:
          # time beyond the cap on one side without a break: the push and the straightening back are two sides
          self._over = (self._over if side == self._over_side else 0.) + self.dt
          self._over_side = side
          if self._over >= CAP_RELEASE_TIME:
            self._cap = False  # a curve is asking for it: let it go
        else:
          self._over = 0.
      target = want
      if self._cap:
        target = min(max(want, self._base - LANE_CHANGE_ACCEL_CAP), self._base + LANE_CHANGE_ACCEL_CAP)
      step = LANE_CHANGE_JERK * self.dt
    else:
      target, step = want, RELEASE_JERK * self.dt
    out = min(max(target, last - step), last + step)
    if not changing and abs(out - want) <= CAUGHT_UP:  # caught up: pass through from here on
      self._last = None
      self.active = False
      self._sent = request
      return request
    self._last = self._sent = out / v2
    self.active = abs(out - want) > 1e-9
    return self._last
