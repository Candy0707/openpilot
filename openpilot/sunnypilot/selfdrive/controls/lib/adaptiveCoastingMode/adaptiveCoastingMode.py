import numpy as np

from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (LongitudinalMpc, LongitudinalPlanSource, MPC_SOURCES, STOP_DISTANCE)
from openpilot.common.filter_simple import FirstOrderFilter

# ACM 最大滑行減速度下限 (m/s^2)：避免 d_avail → 0+ 時衝到 ACCEL_MIN 重煞；
# 若真的需要更強的煞車，交由 candidates 中的 MPC 自然接管。
ACM_MIN_ACCEL = -1.0
# 進入跟車距離前的線性淡出緩衝距離 (m)：0 < d_avail < ACM_FADE_DIST 時平滑交棒回 MPC。
ACM_FADE_DIST = 5.0
# 依「所需減速度」漸進介入 (m/s^2)：a_req 比 [0] 還輕時完全不介入（讓車子正常追上前車），到 [1] 才完全由 ACM 接手。
# 沒有這段的話，只要比前車快一點點就會被鎖在 0 加速度，車距拉開後永遠追不回來，輸出也會在 0 與 MPC 之間跳動。
ACM_ENGAGE_ACCEL = [0.10, 0.30]
# ACM 介入時減速度加深的最大變化率 (m/s^3)；只限制 ACM 自己，MPC 的煞車不受影響。
ACM_MAX_JERK = 1.0


class ACM:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    self.CP = CP
    self.CP_SP = CP_SP
    self.mpc = mpc
    # 從已初始化完成的 MPC 取得控制週期 dt（避免 LongitudinalPlanner.dt 尚未賦值）
    self.dt = self.mpc.dt
    self.action_t = self.CP.longitudinalActuatorDelay + self.dt
    # 一階低通濾波器：平滑相對速度，時間常數 rc = action_t
    self.vRel_desired_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.dRel_desired_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.vLead_desired_filter = FirstOrderFilter(0.0, self.action_t, self.dt)

    self.active = False
    self.a_target = 0.0
    self.d_avail = 0.0
    self.a_out_prev = 0.0

  def reset(self):
    """重置濾波器與 ACM 狀態，避免殘留上一台前車的負相對速度。"""
    self.vRel_desired_filter.x = 0.0
    self.dRel_desired_filter.x = 0.0
    self.vLead_desired_filter.x = 0.0
    self.active = False
    self.a_target = 0.0
    self.d_avail = 0.0
    self.a_out_prev = 0.0

  def update(self, sm: messaging.SubMaster):
    pass

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """
    於 mpc.update() 之後呼叫，確保 self.mpc.source 與 self.mpc.params 皆為當幀最新值。
    步驟：
      1. 確認介入條件：前方有車且對應 MPC 當前鎖定的前車 (lead0 / lead1)
      2. 對相對速度 lead.vRel 做一階低通濾波 (rc = action_t)
      3. 計算與 MPC 穩態等速跟車目標一致的距離 (t_follow * v_lead + STOP_DISTANCE) 與可用淨距離 d_avail
      4. 計算在 d_avail 內將相對速度降至 0 所需的減速度
      5. 限制加速度上限在 0.0（只減速、不加速），並以 ACM_MIN_ACCEL 作為滑行下限保護
    """
    source = self.mpc.source
    if source not in MPC_SOURCES:
      self.reset()
      return

    radar = sm['radarState']
    # 依據 MPC 當前選擇的目標車切換 leadOne / leadTwo
    lead = radar.leadOne if source == LongitudinalPlanSource.lead0 else radar.leadTwo
    if not lead.present or lead.vRel >= 0.0:
      self.reset()
      return

    self.vRel_desired_filter.update(lead.vRel)
    self.dRel_desired_filter.update(lead.dRel)
    self.vLead_desired_filter.update(lead.vLead)

    # 從 MPC 取得當幀跟車時間參數（params[:, 4] 為 t_follow）
    t_follow = float(self.mpc.params[0, 4])

    # 減速結束時自車已與前車同速，所以用「前車車速」算穩態跟車距離；
    # 用 v_ego 會在高速接近慢車 / 靜止車時多留距離、提早減速
    desired_dist = t_follow * max(self.vLead_desired_filter.x, 0.0) + STOP_DISTANCE
    self.d_avail = self.dRel_desired_filter.x - desired_dist

    # 已進入跟車距離內（d_avail <= 0）時不介入，交回原本 MPC 控制
    if self.d_avail <= 0.0:
      self.reset()
      return

    # 由 v_f^2 - v_i^2 = 2 * a * d（v_f = 0, v_i = v_rel_filtered）求所需減速度
    a_req = -(self.vRel_desired_filter.x ** 2) / (2.0 * self.d_avail)

    # 上限鎖在 0.0（只減速、不加速），下限鎖在 ACM_MIN_ACCEL（溫和滑行、不搶 MPC 重煞）
    self.a_target = max(ACM_MIN_ACCEL, min(0.0, a_req))
    self.active = True

  def get_acm_ctrl_acc(self, output_a_target_mpc: float) -> float:
    """
    回傳 ACM 目標加速度：
      - 未介入時原樣回傳 output_a_target_mpc，讓 min(candidates) 保留 MPC 原有 source
      - d_avail >= ACM_FADE_DIST 時完全使用 self.a_target
      - 0 < d_avail < ACM_FADE_DIST 時線性淡出交回 output_a_target_mpc，消除邊界跳變
      - 所需減速度很小時不介入，並限制 ACM 減速度加深的變化率
    """
    if not self.active:
      self.reset()
      self.a_out_prev = output_a_target_mpc
      return output_a_target_mpc

    w_dist = min(1.0, max(0.0, self.d_avail / ACM_FADE_DIST))
    lo, hi = ACM_ENGAGE_ACCEL
    w_accel = min(1.0, max(0.0, (-self.a_target - lo) / (hi - lo)))
    w = w_dist * w_accel
    a_out = (1.0 - w) * output_a_target_mpc + w * self.a_target

    step = ACM_MAX_JERK * self.dt
    a_out = float(np.clip(a_out, self.a_out_prev - step, self.a_out_prev + step))
    self.a_out_prev = a_out
    return a_out
