#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP, \
  LongitudinalPlanSource as LongitudinalPlanSourceSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# ===== ACC 加速度控制器：定速只滑行、不主動煞車（2026-12-05）=====
#   控制器開啟、且目前目標是使用者的設定速度（longitudinalPlanSP 來源 = cruise）時，
#   定速候選的減速下限改為該設定檔的滑行阻力（eco / normal / sport 約 −0.03～−0.28 m/s²），
#   例如調低設定速度、或略超過設定速度時，只放開油門滑行，不踩煞車。
#   不受影響：前車跟車（MPC）、SCC-V / SCC-M / SLA / DTSC / LDS / PDM（經 MPC 起點加速度減速）、E2E 模式的模型減速。
#   超過設定速度 COAST_OVERSPEED_BAND 以上（例如長下坡）時恢復原本的定速煞車（最多 −0.5 m/s²），避免無限制超速。
#   只在車速 130 km/h 以下限制：125 km/h 以下完全只滑行，125～130 km/h 之間線性放寬到原本的定速煞車，130 km/h 以上不限制。
COAST_OVERSPEED_BAND = 2.5  # m/s（約 9 km/h）
COAST_FULL_SPEED = 125. * CV.KPH_TO_MS  # 以下完全只滑行
COAST_MAX_SPEED = 130. * CV.KPH_TO_MS   # 以上不限制定速煞車

# ===== 最短前車距離保護（見 update() 末段）=====
CLOSE_LEAD_GAP = 4.0             # m：MPC 目標停車距離 6 m，少留 2 m 才介入
CLOSE_LEAD_ACCEL = -1.5          # m/s²：至少這麼大的煞車
CLOSE_LEAD_OPENING_SPEED = 0.5   # m/s：前車比自車快超過這個值（正在拉開）就不介入
CLOSE_LEAD_STOP_SPEED = 1.0      # m/s：低於此車速直接要求停車

# ===== 輕鬆模式（chill）限制：沿用舊版 openpilot（實驗模式移除前）=====
#   E2E 模式（舊稱實驗模式）= 目前的新版行為：MPC、定速、模型加速度（e2e）三者取最小。
#   輕鬆模式 = 舊版非實驗模式：不加入 e2e 候選；定速加速度另受下列三項限制。
#   與 ACC 加速度控制器（AccelPersonalityController，eco / normal / sport）的整合：
#     - 控制器開啟時，由它的設定檔決定加速度上限，取代舊版的車速上限表（避免兩張表疊加把 sport 壓成舊版數值）；
#       彎道總加速度限制與「模型判斷不該給油 → 滑行」兩項照樣套用。
#     - 控制器關閉時，完全照舊版：車速上限表 + 彎道限制 + 滑行。
#     - 兩種模式下控制器都只限制定速（cruise）候選；E2E 模式的模型加速度候選不受控制器限制（與改版前相同）。
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5
# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20.0, 40.0]


def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)


def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


def get_chill_max_accel(v_ego, angle_steers, CP, accel_coast, allow_throttle, use_speed_table=True):
  """舊版非實驗模式的定速加速度上限：依車速的上限表、彎道總加速度限制、模型判斷不該給油時改滑行。
  use_speed_table=False：ACC 加速度控制器開啟時不用舊版車速上限表（上限交給控制器）。"""
  max_accel = get_max_accel(v_ego) if use_speed_table else ACCEL_MAX
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))
  max_accel = min(max_accel, a_x_allowed)
  if not allow_throttle:
    clipped_accel_coast = max(accel_coast, ACCEL_MIN)
    coast_limit = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [max_accel, clipped_accel_coast])
    max_accel = min(max_accel, coast_limit)
  return float(max_accel)


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt):
  target_accel = smooth_value(v_cruise - v_ego, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, A_CRUISE_MIN, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    self.experimental_mode = False
    self.close_lead = False
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    # E2E 模式（舊稱實驗模式）；false = 輕鬆模式
    self.experimental_mode = sm['selfdriveState'].experimentalMode

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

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

    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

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

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, prev_output_a_target, self.dt)

    # ACC 控制器：定速只滑行、不主動煞車（只在目標為使用者設定速度、超速未達門檻時）
    coast_accel = LongitudinalPlannerSP.get_coast_accel(self, v_ego)
    if coast_accel is not None and self.source == LongitudinalPlanSourceSP.cruise and v_ego - v_cruise < COAST_OVERSPEED_BAND:
      # 125 km/h 以下 = 滑行阻力；130 km/h 以上 = A_CRUISE_MIN（定速本來的最大減速，等於不限制）
      coast_floor = float(np.interp(v_ego, [COAST_FULL_SPEED, COAST_MAX_SPEED], [coast_accel, A_CRUISE_MIN]))
      self.a_cruise = max(self.a_cruise, coast_floor)

    # ACC 限制（AccelPersonalityController；關閉時為 None）
    max_accel = LongitudinalPlannerSP.get_accel(self, v_ego)
    if max_accel is not None:
      self.a_cruise = np.clip(self.a_cruise, ACCEL_MIN, max_accel)

    # 輕鬆模式限制：控制器開啟時不再疊加舊版車速上限表
    if not self.experimental_mode:
      chill_max = get_chill_max_accel(v_ego, steer_angle_without_offset, self.CP, accel_coast, self.allow_throttle,
                                      use_speed_table=max_accel is None)
      self.a_cruise = min(self.a_cruise, chill_max)

    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if self.experimental_mode:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    # 最短前車距離保護（2026-12-05；master-dev 偶爾離前車過近的修正）：
    #   前車距離小於 CLOSE_LEAD_GAP、且前車沒有比自車快（不是正在拉開）時，至少以 CLOSE_LEAD_ACCEL 煞車；
    #   車速已很低時直接要求停車（shouldStop），交給 longcontrol 的停車狀態把車停住。
    #   MPC 的目標停車距離是 STOP_DISTANCE（6 m），這裡在 MPC 已經少留 2 m 時才介入，正常跟車不會觸發。
    self.close_lead = False
    if self.CP.openpilotLongitudinalControl and sm.valid['radarState']:
      for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
        if lead.present and lead.dRel < CLOSE_LEAD_GAP and lead.vLead < v_ego + CLOSE_LEAD_OPENING_SPEED and v_ego > 0.1:
          self.close_lead = True
      if self.close_lead:
        self.output_a_target = min(float(self.output_a_target), CLOSE_LEAD_ACCEL)
        if v_ego < CLOSE_LEAD_STOP_SPEED:
          self.output_should_stop = True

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

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
