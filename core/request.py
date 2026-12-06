"""
BluePilot: when to ask the steering module for lane centering.

The rule: ask only while the module says it can take a request or is already controlling, and while
the panda allows lateral control. In every other case send the inactive frame.

Why not simply ask whenever openpilot wants to steer:
  - A module configured for hands-free driving stops answering after a fault or a dropped frame, and
    stays Unavailable for as long as a request keeps arriving. One inactive frame releases it
   . Asking only when it says Available can't hold it there.
  - A frame that asks while the panda doesn't allow lateral control is refused, and a refused frame
    is a missing frame to the module. The inactive frame is always accepted, so the module keeps
    hearing from us, and the command restarts from zero on both sides when the panda allows again.
  - Denied is the module's answer for a vehicle built or configured without lane centering. Asking
    doesn't change it, and it deserves its own name in the UI rather than a steering fault.

On a car whose module doesn't report its status (CAN), the request follows openpilot and the panda.
"""
from ..host_types import PscmState, PscmStatus, RequestState

REQUEST_STATES = frozenset({RequestState.requesting, RequestState.active})


def request_state(lat_active: bool, status: PscmStatus | None, panda_allowed: bool) -> RequestState:
  if not lat_active:
    return RequestState.off
  if not panda_allowed:
    return RequestState.waiting_panda
  if status is None:
    return RequestState.requesting
  if status.state == PscmState.denied:
    return RequestState.denied
  if status.state == PscmState.active:
    return RequestState.active
  if status.state == PscmState.available:
    return RequestState.requesting
  return RequestState.waiting_pscm  # Unavailable, RampOut or an unused value
