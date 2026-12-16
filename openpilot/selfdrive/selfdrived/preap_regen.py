"""Pre-AP pedal-long helpers used by selfdrived.

Deceleration is clamped to the regen envelope (get_preap_accel_limits) before
the car ever sees it, so a demand the envelope cannot cover is invisible to the
pedal controller. This check prompts the driver to add friction brake when the
demand sits meaningfully below the envelope floor. The carstate pedalMaxRegen
flag covers the other failure shape: a request inside the envelope that weak
battery regen fails to deliver.

The demand is read from two independent places. The plan's aTarget catches
anything the MPC asks for beyond the floor. Since the MPC now solves inside the
Pre-AP regen envelope it can no longer produce such a request on its own, so
the closing geometry to the lead is measured directly as well: that is what
still reports "regen cannot cover this" when a lead brakes harder than the
envelope allows, or when the car is engaged already too close to one.

update_preap_chimes edge-detects lat and long engage/disengage. Long
follows FSM intent (enableLongControl), not interceptor handshake, so a
stalk engage chimes immediately. Gas override is not an engagement edge:
enableLongControl stays true while the driver is on the pedal, so press
and release are silent.
"""
import math
from typing import NamedTuple

from openpilot.common.realtime import DT_CTRL
from opendbc.car.tesla.preap.interface import get_preap_accel_limits
from opendbc.car.tesla.preap.regen_cap import regen_decel_limit

# Evidence accumulates in a saturating up/down counter so a single MPC sample
# cannot flash a driver prompt, while brief dropouts do not restart the clock.
REGEN_DEMAND_EVIDENCE_COUNT = int(0.3 / DT_CTRL)
REGEN_DEMAND_TRIGGER_MARGIN = 0.2  # m/s² below the envelope floor
REGEN_DEMAND_CLEAR_MARGIN = 0.05  # m/s²
REGEN_DEMAND_MIN_SPEED = 2.0  # m/s; do not prompt for a stopped/settling car
REGEN_DEMAND_CLEAR_SPEED = 1.0  # m/s
# Gap to leave behind the lead, matching the MPC's STOP_DISTANCE, and a floor on
# the remaining distance so a lead already inside it cannot divide by zero.
REGEN_DEMAND_STOP_DISTANCE = 6.0  # m
REGEN_DEMAND_MIN_GAP = 1.0  # m


def required_lead_decel(v_ego: float, lead) -> float:
  """Constant deceleration that would kill the closing speed within the gap.

  Relative, not absolute: what has to be shed is the speed difference to the
  lead, over the distance that separates them. Using absolute speeds instead
  would read a gentle overtake of a fast-moving lead as an emergency.

  Returns 0.0 when there is no lead, nothing is closing, or the radar values
  are unusable -- the caller treats it as one of two demand sources, so an
  absent one must not read as a satisfied one.
  """
  if lead is None or not lead.present:
    return 0.0

  d_rel = float(lead.dRel)
  v_lead = float(lead.vLead)
  if not all(math.isfinite(value) for value in (v_ego, d_rel, v_lead)):
    return 0.0

  closing_speed = v_ego - max(v_lead, 0.0)
  if closing_speed <= 0.0:
    return 0.0

  gap = max(d_rel - REGEN_DEMAND_STOP_DISTANCE, REGEN_DEMAND_MIN_GAP)
  return -(closing_speed ** 2) / (2.0 * gap)


class PreAPChimeState(NamedTuple):
  lat_engaged: bool = False
  long_engaged: bool = False


class PreAPChimes(NamedTuple):
  lat_engage: bool = False
  lat_disengage: bool = False
  long_engage: bool = False
  long_disengage: bool = False


def update_preap_chimes(*, lat_engaged: bool, long_engaged: bool,
                        prev: PreAPChimeState) -> tuple[PreAPChimes, PreAPChimeState]:
  """Rising/falling edges for Pre-AP lat and long driver prompts."""
  chimes = PreAPChimes(
    lat_engage=lat_engaged and not prev.lat_engaged,
    lat_disengage=(not lat_engaged) and prev.lat_engaged,
    long_engage=long_engaged and not prev.long_engaged,
    long_disengage=(not long_engaged) and prev.long_engaged,
  )
  return chimes, PreAPChimeState(lat_engaged, long_engaged)


class RegenDemandCheck:
  """Prompt when planned deceleration exceeds what the regen envelope allows."""

  def __init__(self):
    self.active = False
    self.evidence_updates = 0

  def reset(self):
    self.active = False
    self.evidence_updates = 0

  def update(self, *, pedal_long_active: bool, brake_pressed: bool,
             a_target: float, v_ego: float, lead=None, regen_cap_kw: float = 0.0) -> bool:
    if not pedal_long_active or brake_pressed or not math.isfinite(a_target):
      self.reset()
      return False

    accel_floor, _ = get_preap_accel_limits(v_ego)
    # The fixed envelope is what full regen gives at town speeds. The measured
    # power cap says what it gives now: less at speed (power, not force, is
    # what is limited) and much less on a cold battery. Never stronger than
    # the envelope, since that is all the actuator is ever asked for.
    measured_floor = regen_decel_limit(v_ego, regen_cap_kw)
    if measured_floor is not None:
      accel_floor = max(accel_floor, measured_floor)
    demand = min(a_target, required_lead_decel(v_ego, lead))

    if self.active:
      keep_prompting = (
        v_ego > REGEN_DEMAND_CLEAR_SPEED
        and demand <= accel_floor - REGEN_DEMAND_CLEAR_MARGIN
      )
      if not keep_prompting:
        self.reset()
      return self.active

    demanding = (
      v_ego >= REGEN_DEMAND_MIN_SPEED
      and demand <= accel_floor - REGEN_DEMAND_TRIGGER_MARGIN
    )
    if demanding:
      self.evidence_updates = min(self.evidence_updates + 1, REGEN_DEMAND_EVIDENCE_COUNT)
    else:
      self.evidence_updates = max(self.evidence_updates - 1, 0)
    self.active = self.evidence_updates >= REGEN_DEMAND_EVIDENCE_COUNT
    return self.active


# No-pedal ACC hands braking to the driver with a single CANCEL edge (the stock
# CC has no friction brakes to ask for). It shares the pedal-mode "regen limit,
# press brake" prompt rather than a sound of its own, held long enough to read
# and dropped once the plan stops asking to slow.
NO_PEDAL_HANDOFF_PROMPT_MIN = int(0.5 / DT_CTRL)
NO_PEDAL_HANDOFF_PROMPT_MAX = int(3.0 / DT_CTRL)
NO_PEDAL_HANDOFF_CLEAR_ACCEL = -0.3  # m/s²


class NoPedalHandoffPrompt:
  """Holds the brake prompt for a while after a no-pedal ACC braking hand-off."""

  def __init__(self):
    self.frames_left = 0
    self.elapsed = 0

  def update(self, handoff_edge: bool, a_target: float) -> bool:
    if handoff_edge:
      self.frames_left = NO_PEDAL_HANDOFF_PROMPT_MAX
      self.elapsed = 0
    if self.frames_left <= 0:
      return False
    self.frames_left -= 1
    self.elapsed += 1
    if self.elapsed > NO_PEDAL_HANDOFF_PROMPT_MIN and a_target > NO_PEDAL_HANDOFF_CLEAR_ACCEL:
      self.frames_left = 0
      return False
    return True
