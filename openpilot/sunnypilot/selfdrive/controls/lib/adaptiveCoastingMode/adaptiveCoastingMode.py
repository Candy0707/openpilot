from opendbc.car import structs
from openpilot.cereal import messaging, custom
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (LongitudinalMpc, LongitudinalPlanSource, MPC_SOURCES, LEAD_DANGER_FACTOR,
                                                                            get_safe_obstacle_distance, get_stopped_equivalence_factor)
from openpilot.common.filter_simple import FirstOrderFilter

# ACM 最大滑行減速度下限 (m/s^2)：避免 d_avail → 0+ 時衝到 ACCEL_MIN 重煞；
# 若真的需要更強的煞車，交由 candidates 中的 MPC 自然接管。
ACM_MIN_ACCEL = -1.0
# 進入跟車距離前的線性淡出緩衝距離 (m)：0 < d_avail < ACM_FADE_DIST 時平滑交棒回 MPC。
ACM_FADE_DIST = 5.0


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

    self.active = False
    self.a_target = 0.0
    self.d_avail = 0.0

  def reset(self):
    """重置濾波器與 ACM 狀態，避免殘留上一台前車的負相對速度。"""
    self.vRel_desired_filter.x = 0.0
    self.active = False
    self.a_target = 0.0
    self.d_avail = 0.0

  def update(self, sm: messaging.SubMaster):
    pass

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """
    於 mpc.update() 之後呼叫，確保 self.mpc.source 與 self.mpc.params 皆為當幀最新值。
    步驟：
      1. 確認介入條件：前方有車且對應 MPC 當前鎖定的前車 (lead0 / lead1)
      2. 對相對速度 lead.vRel 做一階低通濾波 (rc = action_t)
      3. 從 MPC 取得含 LEAD_DANGER_FACTOR 的跟車距離，計算可用淨距離 d_avail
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
    if not lead.present:
      self.reset()
      return

    self.vRel_desired_filter.update(lead.vRel)

    # 只有前車比我們慢時才介入
    if self.vRel_desired_filter.x >= 0.0:
      self.active = False
      self.a_target = 0.0
      self.d_avail = 0.0
      return

    # 從 MPC 取得當幀跟車參數（params[:, 4] 為 t_follow，params[:, 5] 為 LEAD_DANGER_FACTOR）
    t_follow = float(self.mpc.params[0, 4])
    lead_danger_factor = float(self.mpc.params[0, 5]) if self.mpc.params[0, 5] > 0.0 else LEAD_DANGER_FACTOR

    # 與 long_mpc.py 約束條件一致：比較等價靜止障礙物距離與含 LEAD_DANGER_FACTOR 的安全距離
    x_obstacle = lead.dRel + get_stopped_equivalence_factor(lead.vLead)
    desired_dist_comfort = get_safe_obstacle_distance(v_ego, t_follow)
    self.d_avail = x_obstacle - lead_danger_factor * desired_dist_comfort

    # 已進入跟車距離內（d_avail <= 0）時不介入，交回原本 MPC 控制
    if self.d_avail <= 0.0:
      self.active = False
      self.a_target = 0.0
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
    """
    if not self.active:
      return output_a_target_mpc

    w = min(1.0, max(0.0, self.d_avail / ACM_FADE_DIST))
    return (1.0 - w) * output_a_target_mpc + w * self.a_target
