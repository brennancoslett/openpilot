import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

# NAP: time the lane change stays armed waiting for steering input.
LANE_CHANGE_ARM_TIME = 7.0

# NAP: cap on how many same-direction lane changes can be queued from repeated taps.
MAX_QUEUED_LANE_CHANGES = 3


class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none

    self.arm_timer = 0.0
    self.signals_remaining = math.ceil(LANE_CHANGE_ARM_TIME)

    # Lever history is independent of lane-change state. Resetting it would
    # turn a held lever into a second tap.
    self.prev_turn_lever = 0

    # Includes the lane change currently armed or in progress.
    self.queued_changes = 0
    self.lane_changes_remaining = 0

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def _reset(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.arm_timer = 0.0
    self.queued_changes = 0
    self.lane_changes_remaining = 0

  def update(self, carstate, lateral_active, lane_change_prob):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # only count steering presses that start after engaging
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # NAP: the indicator lamp stays on while openpilot drives it, so driver taps
    # must be detected from the physical lever. The lever is a level signal and
    # remains asserted long enough to survive conflated carState reads.
    lever = carstate.turnSignalStalkState
    left_tap = lever == 1 and self.prev_turn_lever != 1
    right_tap = lever == 2 and self.prev_turn_lever != 2
    self.prev_turn_lever = lever

    if self.lane_change_direction == LaneChangeDirection.left:
      same_direction_tap, opposite_direction_tap = left_tap, right_tap
    elif self.lane_change_direction == LaneChangeDirection.right:
      same_direction_tap, opposite_direction_tap = right_tap, left_tap
    else:
      same_direction_tap, opposite_direction_tap = False, False

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self._reset()
    else:
      just_cancelled = False
      if self.lane_change_state != LaneChangeState.off:
        if opposite_direction_tap:
          self._reset()
          just_cancelled = True
        elif same_direction_tap:
          self.queued_changes = min(self.queued_changes + 1, MAX_QUEUED_LANE_CHANGES)

      if not just_cancelled and self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker \
         and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)
        # Start a fresh arming window. The first tap queues one change.
        self.arm_timer = 0.0
        self.queued_changes = 1

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # The direction is fixed at arming: openpilot may be driving the lamp.
        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        self.arm_timer += DT_MDL

        if below_lane_change_speed:
          self._reset()
        elif torque_applied and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
        elif self.arm_timer > LANE_CHANGE_ARM_TIME:
          # Window expired with no wheel nudge: cancel everything.
          self._reset()

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          # One change just completed.
          self.queued_changes = max(self.queued_changes - 1, 0)
          if self.queued_changes > 0:
            # More queued: keep the direction, re-arm a fresh window and wait
            # for the next wheel nudge.
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_timer = 0.0
            self.arm_timer = 0.0
          else:
            self._reset()

    # NAP: kept for the UI; the stock alert text does not show them.
    if self.lane_change_state == LaneChangeState.preLaneChange:
      self.signals_remaining = max(math.ceil(LANE_CHANGE_ARM_TIME - self.arm_timer), 0)
    else:
      self.signals_remaining = math.ceil(LANE_CHANGE_ARM_TIME)
    self.lane_changes_remaining = max(self.queued_changes - 1, 0)

    self.prev_one_blinker = one_blinker and lateral_active

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
