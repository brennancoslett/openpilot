#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.dynamic_experimental_control import DynamicExperimentalController
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  COMFORT_BRAKE,
  LongitudinalMpc,
  LongitudinalPlanSource,
  get_safe_obstacle_distance,
  get_stopped_equivalence_factor,
  get_T_FOLLOW,
)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
NAP_FOLLOW_DISTANCE_RANGE = range(1, 8)

# Pre-AP adaptive accel blends from this open-road profile toward the follow
# limit. It is the pre-1.0 planner's cruise accel ceiling, which upstream
# dropped; the blend was tuned against it.
PREAP_OPEN_ROAD_ACCEL_BP = [0., 10.0, 25., 40.]
PREAP_OPEN_ROAD_ACCEL_V = [1.6, 1.2, 0.8, 0.6]


def get_preap_open_road_accel(v_ego):
  return float(np.interp(v_ego, PREAP_OPEN_ROAD_ACCEL_BP, PREAP_OPEN_ROAD_ACCEL_V))


# Pre-AP regen envelope: imported lazily to avoid circular deps
_preap_regen_max_cache = None
def _get_preap_regen_max():
  """The only deceleration a pedal-mode Pre-AP Tesla has.

  There is no friction brake under openpilot on this car: every deceleration is
  regen through the Comma Pedal, and VirtualDAS clips the effort at REGEN_MAX.
  Planning the MPC against the generic ACCEL_MIN, more than twice that, and
  sizing gaps from a COMFORT_BRAKE it can never reach, tells the solver it can
  afford to wait: it defers braking, then the request is clipped on the way out.
  """
  global _preap_regen_max_cache
  if _preap_regen_max_cache is None:
    try:
      from opendbc.car.tesla.preap.nap_conf import REGEN_MAX
      _preap_regen_max_cache = float(REGEN_MAX)
    except ImportError:
      _preap_regen_max_cache = ACCEL_MIN
  return _preap_regen_max_cache


# Pre-AP follow-mode accel cap: imported lazily to avoid circular deps
_preap_follow_cache = None
def _get_preap_follow_limit(v_ego):
  global _preap_follow_cache
  if _preap_follow_cache is None:
    try:
      from opendbc.car.tesla.preap.constants import ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW
      _preap_follow_cache = (ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW)
    except ImportError:
      _preap_follow_cache = (None, None)
  bp, v = _preap_follow_cache
  if bp is None:
    return None
  return float(np.interp(v_ego, bp, v))


def get_preap_follow_cap_strength(v_ego, lead_distance, lead_speed, t_follow,
                                  comfort_brake=COMFORT_BRAKE):
  lead_obstacle_distance = lead_distance + get_stopped_equivalence_factor(max(lead_speed, 0.0),
                                                                         comfort_brake)
  safe_obstacle_distance = get_safe_obstacle_distance(v_ego, t_follow, comfort_brake)
  equivalent_ratio = lead_obstacle_distance / max(safe_obstacle_distance, 1.0)
  return float(np.clip(1.0 - (equivalent_ratio - 1.2) / 0.3, 0.0, 1.0))


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL, params=None):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self._is_preap = (CP.brand == "tesla" and CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                       and CP.openpilotLongitudinalControl and not CP.pcmCruise)
    self._params = params if params is not None else (Params() if self._is_preap else None)
    self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True) if self._is_preap else None
    self.nap_adaptive_accel = self._params.get_bool("NAPAdaptiveAccel") if self._is_preap else False
    self.active_nap_follow_dist = self.nap_follow_dist if self._is_preap and self.nap_follow_dist in NAP_FOLLOW_DISTANCE_RANGE else None
    self.t_follow = get_T_FOLLOW(nap_follow_dist=self.active_nap_follow_dist)
    self._frame = 0

    # Pre-AP: the MPC plans inside the regen envelope and sizes its gaps from the
    # same deceleration. The published aTarget is not clamped to it: the model's
    # own plan (Autospeed) can still ask for more, controlsd clips the actuator to
    # the envelope, and the regen prompt in selfdrived needs to see that demand.
    self.plan_accel_min = _get_preap_regen_max() if self._is_preap else ACCEL_MIN
    self.plan_comfort_brake = -self.plan_accel_min if self._is_preap else COMFORT_BRAKE

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

    # Dynamic Experimental Control: lets the driving model's own acceleration
    # bind the plan only when it is needed (a predicted stop or slowdown,
    # standstill, an FCW). Off, or on any car but the pre-AP Tesla, the model
    # is always in the min() below.
    self.dec = DynamicExperimentalController(CP, self.mpc, self._params) if self._is_preap else None

  def dec_active(self):
    return self.dec is not None and self.dec.active()

  def e2e_binds(self):
    return not self.dec_active() or self.dec.mode() == 'blended'

  def update(self, sm):
    self._frame += 1
    if self._is_preap and self._frame % 20 == 0:
      self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True)
      self.nap_adaptive_accel = self._params.get_bool("NAPAdaptiveAccel")

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    self.active_nap_follow_dist = self.nap_follow_dist if self._is_preap and self.nap_follow_dist in NAP_FOLLOW_DISTANCE_RANGE else None
    self.t_follow = get_T_FOLLOW(personality, self.active_nap_follow_dist)
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      # seed the solver inside its own a_min, which the unclamped pre-AP output can be below
      self.mpc.set_cur_state(self.v_desired_filter.x, max(self.output_a_target, self.plan_accel_min))
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, t_follow=self.t_follow,
                      a_min=self.plan_accel_min, comfort_brake=self.plan_comfort_brake)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, t_follow=self.t_follow)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if self.dec is not None:
      self.dec.update(sm)
    if self.e2e_binds():
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))
    elif curve_offset < 0.0:
      # ACC mode still slows for a curve the model sees coming; the offset only
      # ever subtracts, so this can't add acceleration.
      candidates.append((output_a_target_mpc + curve_offset, self.mpc.source, output_should_stop_mpc))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])

    # Pre-AP adaptive accel: only limit accel when the lead's obstacle-equivalent
    # distance is close. Above 1.5x the safe obstacle distance, use the full
    # profile for gap closing. Below 1.2x, cap acceleration to follow limits to
    # prevent overshoot -> regen -> overshoot oscillation. Blend in between.
    if self._is_preap and self.nap_adaptive_accel and sm['radarState'].leadOne.present:
      follow_limit = _get_preap_follow_limit(v_ego)
      if follow_limit is not None:
        lead = sm['radarState'].leadOne
        cap_strength = get_preap_follow_cap_strength(v_ego, lead.dRel, lead.vLead, self.t_follow,
                                                    self.plan_comfort_brake)
        if cap_strength > 0:
          open_road = get_preap_open_road_accel(v_ego)
          output_a_target = min(output_a_target, open_road * (1.0 - cap_strength) + follow_limit * cap_strength)
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.napFollowDistance = self.active_nap_follow_dist or 0
    longitudinalPlan.tFollow = self.t_follow
    longitudinalPlan.decActive = self.dec_active()
    longitudinalPlan.decBlended = self.dec_active() and self.dec.mode() == 'blended'

    pm.send('longitudinalPlan', plan_send)
