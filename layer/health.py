"""
BluePilot: what the steering module itself says about lane centering on this truck, for a line in Settings. Read-only:
nothing here changes the command.

  - the steering module answering Denied while asked: lane centering isn't configured on this truck as built (or a
    fault is latched for the drive). Held for the rest of the drive;
  - the steering module reporting its lane-centering inputs invalid (capability Faulty) while asked: our steering
    frames, or another input it checks, such as a vehicle sensor. CAN FD only: on CAN cars the module reports no
    lane-centering status.

How well the car follows the command is not estimated here: commandedCurvature and measuredCurvature are in the status
every frame, so a route gives it. The gain windows and other checks were removed.
"""
from ..core.request import REQUEST_STATES
from ..host_types import PscmCapability, PscmStatus, RequestState

PSCM_REASON = "The steering module reports its lane-centering inputs as invalid (our steering messages or a vehicle sensor)"
NOT_CONFIGURED_REASON = "Lane centering is not configured on this truck: the steering module answers Denied (or it latched a fault for that drive)"


class HealthMonitor:
  def __init__(self):
    self.pscm_faulty = False
    self.not_configured = False

  def update(self, state: RequestState, status: PscmStatus | None) -> None:
    """Every steering frame: the request state and the module's lane-centering status (None where it reports none)."""
    steering = state in REQUEST_STATES
    self.pscm_faulty = steering and status is not None and status.capability == PscmCapability.faulty
    self.not_configured = self.not_configured or state == RequestState.denied

  @property
  def degraded_reason(self) -> str:
    """Why support is degraded, or "" when nothing says it is."""
    if self.not_configured:
      return NOT_CONFIGURED_REASON
    if self.pscm_faulty:
      return PSCM_REASON
    return ""
