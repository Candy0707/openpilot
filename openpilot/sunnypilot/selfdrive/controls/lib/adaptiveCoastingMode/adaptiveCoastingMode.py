"""
Copyright (c) 2021-, Candy, and other contributors.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""
import numpy as np

from opendbc.car import structs
from openpilot.cereal import messaging
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LongitudinalMpc,
  LongitudinalPlanSource,
  MPC_SOURCES,
  STOP_DISTANCE,
)

# ==============================================================================
# ACM (Adaptive Coasting Mode) 控制常數
# ==============================================================================
# 最大滑行減速度下限 (m/s²)：避免 d_avail → 0+ 時重煞，更強的煞車交由 candidates 中的 MPC 接管
ACM_MIN_ACCEL    = -1.0
# 進入跟車距離前的線性淡出緩衝距離 (m)：0 < d_avail < ACM_FADE_DIST 時平滑交棒回 MPC
ACM_FADE_DIST    = 5.0
# 依所需減速度漸進介入區間 (m/s²)：[0] 以下不介入讓車正常追上前車，達 [1] 完全由 ACM 接手
ACM_ENGAGE_ACCEL = [0.10, 0.30]
# ACM 輸出加速度變化率上限 (m/s³)：只平滑 ACM 自身輸出，不影響 MPC 重煞
ACM_MAX_JERK     = 1.0


class ACM:
  """
  自適應滑行模式 (Adaptive Coasting Mode)
  在接近較慢前車且尚未進入穩態跟車距離前，計算等減速滑行所需的溫和減速度，
  以減少接近前車時的急煞感並提升滑行效率。
  """

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    self.CP = CP
    self.CP_SP = CP_SP
    self.mpc = mpc

    # 從已初始化完成的 MPC 取得控制週期 dt（避免 LongitudinalPlanner.dt 尚未賦值）
    self.dt = self.mpc.dt
    self.action_t = self.CP.longitudinalActuatorDelay + self.dt

    # 一階低通濾波器（時間常數 rc = action_t），平滑前車雷達訊號
    self.vRel_desired_filter  = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.dRel_desired_filter  = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.vLead_desired_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self._filter_initialized  = False

    self.active     = False
    self.a_target   = 0.0
    self.d_avail    = 0.0
    self.a_out_prev = 0.0

  def reset(self):
    """重置濾波器與 ACM 狀態，避免殘留上一台前車的距離或相對速度。"""
    self.vRel_desired_filter.x  = 0.0
    self.dRel_desired_filter.x  = 0.0
    self.vLead_desired_filter.x = 0.0
    self._filter_initialized    = False

    self.active     = False
    self.a_target   = 0.0
    self.d_avail    = 0.0
    self.a_out_prev = 0.0

  def update(self, sm: messaging.SubMaster):
    pass

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """
    於 mpc.update() 之後呼叫，確保 self.mpc.source 與 self.mpc.params 皆為當幀最新值。
    步驟：
      1. 確認 MPC 當前鎖定前車 (lead0 / lead1) 且正在接近前車 (vRel < 0)
      2. 首幀直接初始化濾波器，後續以一階低通濾波平滑 vRel / dRel / vLead
      3. 計算穩態等速跟車距離 (t_follow * v_lead + STOP_DISTANCE) 與可用淨距離 d_avail
      4. 由運動學公式計算在 d_avail 內將相對速度降至 0 所需的減速度 a_req
      5. 將目標限制在 [ACM_MIN_ACCEL, 0.0]（只溫和減速、不加速也不搶 MPC 重煞）
    """
    source = self.mpc.source
    if source not in MPC_SOURCES:
      self.reset()
      return

    radar = sm['radarState']
    lead = radar.leadOne if source == LongitudinalPlanSource.lead0 else radar.leadTwo
    if not lead.present or lead.vRel >= 0.0:
      self.reset()
      return

    # 首幀直接寫入避免從 0.0 濾波導致 d_avail <= 0 反覆觸發 reset
    if not self._filter_initialized:
      self.vRel_desired_filter.x  = lead.vRel
      self.dRel_desired_filter.x  = lead.dRel
      self.vLead_desired_filter.x = lead.vLead
      self._filter_initialized    = True
    else:
      self.vRel_desired_filter.update(lead.vRel)
      self.dRel_desired_filter.update(lead.dRel)
      self.vLead_desired_filter.update(lead.vLead)

    # 從 MPC 取得當幀跟車時間參數（params[:, 4] 為 t_follow）
    t_follow = float(self.mpc.params[0, 4])

    # 減速結束時自車將與前車同速，以前車車速計算穩態跟車距離
    desired_dist = t_follow * max(self.vLead_desired_filter.x, 0.0) + STOP_DISTANCE
    self.d_avail = self.dRel_desired_filter.x - desired_dist

    # 已進入跟車距離內時不介入，交回原本 MPC 控制
    if self.d_avail <= 0.0:
      self.reset()
      return

    # 由 v_f² - v_i² = 2 * a * d（v_f = 0, v_i = vRel_filtered）求所需減速度
    a_req = -(self.vRel_desired_filter.x ** 2) / (2.0 * self.d_avail)

    self.a_target = max(ACM_MIN_ACCEL, min(0.0, a_req))
    self.active = True

  def get_acm_ctrl_acc(self, output_a_target_mpc: float) -> float:
    """
    回傳 ACM 目標加速度：
      - 未介入或權重為 0 時原樣回傳 output_a_target_mpc，不干擾 MPC 原有輸出
      - 依距離 (ACM_FADE_DIST) 與所需減速度 (ACM_ENGAGE_ACCEL) 平滑混合並限制變化率
    """
    if not self.active:
      self.reset()
      self.a_out_prev = output_a_target_mpc
      return output_a_target_mpc

    w_dist = min(1.0, max(0.0, self.d_avail / ACM_FADE_DIST))
    lo, hi = ACM_ENGAGE_ACCEL
    w_accel = min(1.0, max(0.0, (-self.a_target - lo) / (hi - lo)))
    w = w_dist * w_accel

    # 權重為 0 時不介入也不套用 jerk 限制，避免拖慢 MPC 正常加速
    if w <= 0.0:
      self.a_out_prev = output_a_target_mpc
      return output_a_target_mpc

    a_out = (1.0 - w) * output_a_target_mpc + w * self.a_target
    step = ACM_MAX_JERK * self.dt
    a_out = float(np.clip(a_out, self.a_out_prev - step, self.a_out_prev + step))
    self.a_out_prev = a_out
    return a_out
