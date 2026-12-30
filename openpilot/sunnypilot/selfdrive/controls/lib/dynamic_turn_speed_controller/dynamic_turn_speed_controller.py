# Copyright (c) 2026 Candy
# Licensed under the MIT License.
"""
動態過彎速度控制器 (Dynamic Turn Speed Controller - DTSC)

本模組繼承自 TargetsBase, 負責在車輛行駛與即將過彎時提供動態降速目標:
1. 統一透過 calc_v_by_curvature 物理公式 (支援純量與陣列), 將當前曲率、目標曲率、預測曲率與地圖曲率換算為舒適過彎速限
2. 當前曲率與目標曲率結合當下車身側傾角 (vehicleParameters.roll) 進行超高/反超高補償
3. 預測曲率對齊 modelV2 更新率 (DT_MDL = 0.05s, 20 Hz) 之 200 格 (10 秒) 信心表, 僅於 sm.updated['modelV2'] 時位移與插值
4. 地圖曲率直接讀取 liveMapDataSP.roadPath (x, c), 依車速調整 MAP_SPEED_RATIO_V 並排除速限 >= v_cruise 之緩彎
5. 轉向限制透過目標與實際橫向加速度比值搭配分母阻尼 (+0.2) 過濾直路雜訊, 於 [1.02, 1.20] 區間提早降速
"""

import math
import numpy as np

from opendbc.car import structs
from openpilot.cereal import messaging, log
from openpilot.common.realtime import DT_MDL, DT_CTRL
from openpilot.common.constants import CV, ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.sunnypilot.selfdrive.controls.lib.targetsbase import TargetsBase

LongitudinalPersonality = log.LongitudinalPersonality

# 個性化模式 (Eco / Normal / Sport)
TARGET_LAT_G = {
  LongitudinalPersonality.aggressive: 0.25,                      # 目標橫向向心 G 值 (0.25G)
  LongitudinalPersonality.standard:   0.20,                      # 目標橫向向心 G 值 (0.20G)
  LongitudinalPersonality.relaxed:    0.15,                      # 目標橫向向心 G 值 (0.15G)
}

# ==========================================
# 全域物理常數與演算法參數定義
# ==========================================
MAX_LAT_G = 0.05                                                 # 內傾/超高彎道容許橫向向心 G 值上限
MIN_LAT_G = 0.05                                                 # 外傾/下坡彎道容許橫向向心 G 值下限
DOWNHILL_G_FACTOR = 0.5                                          # 下坡重力分量折減權重 (k_g)
MIN_CURVATURE = 0.0015                                           # 最小有效曲率門檻
MIN_SPEED = 0.3                                                  # 最小有效速度 (防除零下限)
MIN_CURVE_SPEED = 3.0                                            # 預測曲率與地圖曲率啟用車速門檻 (m/s, 約 10.8 km/h)
PRED_LEAD_TIME = 1.0                                             # 預測減速提前到達減速目標時間 (秒)

# 運動學減速參數
CONVERGENCE_TAU = 1.5                                            # 動態距離下限之時間常數 (秒)

# 200 格時空網格參數 (時間跨度 10 秒)
NUM_SLOTS = 200                                                  # 時空網格總數
LINEAR_T = np.arange(NUM_SLOTS, dtype=float) * DT_MDL            # 等間距時間軸 (0.00 .. 9.95s)
MODEL_T = np.array(ModelConstants.T_IDXS)
CONF_THRESHOLD = 0.60                                            # 信心度確認門檻 (60%)
PRED_LEAD_SLOTS = int(round(PRED_LEAD_TIME / DT_MDL))            # 預測提前量對應之網格數 (20 格)

# Map 減速預測
MAP_LAT_G = 0.05                                                 # 地圖曲率基準容許橫向 G 值
# Map 根據車速做比例調整
MAP_SPEED_RATIO_BP = [0.0, 30.0]
MAP_SPEED_RATIO_V = [0.8, 1.0]


class DynamicTurnSpeedController(TargetsBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    super().__init__(CP, CP_SP, mpc)
    # 主控制迴圈步長
    self.dt = mpc.dt

    # --- 控制狀態記憶體配置 ---
    self._personality = LongitudinalPersonality.standard
    self.latAction = False
    self.curvature = 0.0
    self.desiredCurvature = 0.0
    self.roll = 0.0

    self.targets: dict[str, list[float]] = {
      '當前曲率': [float(V_CRUISE_MAX), 0.0],
      '目標曲率': [float(V_CRUISE_MAX), 0.0],
      '預測曲率': [float(V_CRUISE_MAX), 0.0],
      '地圖曲率': [float(V_CRUISE_MAX), 0.0],
      '轉向限制': [float(V_CRUISE_MAX), 0.0],
    }

    # --- 200 格時空信心表 ---
    self.confidence_table = np.zeros(NUM_SLOTS)

    # --- 轉向不足濾波器 ---
    # x0=1.0 (初值基準), rc=0.5s (時間常數), dt=self.dt
    self.steer_filter = FirstOrderFilter(1.0, 0.5, self.dt)

    # --- Map 目標車速平滑濾波 ---
    # x0=0.0 (初值基準), rc=1.0s (時間常數), dt=self.dt
    self.map_speed_filter = FirstOrderFilter(0.0, 1.0, self.dt, initialized=False)

  @staticmethod
  def calc_v_by_curvature(curvature: float | np.ndarray, max_lat_g: float | np.ndarray = TARGET_LAT_G[LongitudinalPersonality.standard]) -> float | np.ndarray:
    """
    依據向心加速度物理公式換算目標車速:
      a_lat = v^2 / R = kappa * v^2
      => v = sqrt(a_lat / kappa) = sqrt((max_lat_g * g) / kappa)

    參數:
      curvature (float | np.ndarray): 路徑曲率 (1/m)
      max_lat_g (float | np.ndarray): 容許橫向加速度 G 值, 預設為 TARGET_LAT_G (0.15G)

    回傳:
      float | np.ndarray: 物理速限 (m/s); 小於 MIN_CURVATURE 時回傳 V_CRUISE_MAX
    """
    if isinstance(curvature, np.ndarray) or isinstance(max_lat_g, np.ndarray):
      curv_abs = np.abs(curvature)
      a_lat_limit = np.asarray(max_lat_g, dtype=float) * ACCELERATION_DUE_TO_GRAVITY
      return np.where(curv_abs < MIN_CURVATURE, float(V_CRUISE_MAX), np.sqrt(a_lat_limit / np.maximum(curv_abs, MIN_CURVATURE)))

    curv_abs = abs(curvature)
    if curv_abs < MIN_CURVATURE:
      return float(V_CRUISE_MAX)
    a_lat_limit = float(max_lat_g) * ACCELERATION_DUE_TO_GRAVITY
    return math.sqrt(a_lat_limit / curv_abs)

  @staticmethod
  def calc_kinematic_target(v_ego: float, v_end: float, d_end: float, dt: float = DT_CTRL) -> list[float]:
    """
    依據動態運動學公式計算單步目標車速與起始加速度

    核心公式:
      a_req = (v_end^2 - v_ego^2) / (2 * d_end)

    參數:
      v_ego (float): 當前車速 (m/s)
      v_end (float): 目標車速 (m/s)
      d_end (float): 目標距離 (m)
      dt (float): 控制步長 (秒), 預設為 DT_CTRL

    回傳:
      list[float]: [目標車速 v_target, 目標加速度 a_target]
    """
    # 目標速度大於等於當前車速, 無需減速, 直接回傳目標速限維持彎中遲滯鎖定
    if v_end >= v_ego:
      return [v_end, 0.0]
    # 動態距離下限保護
    d_calc = max(d_end, v_ego * CONVERGENCE_TAU, MIN_SPEED * CONVERGENCE_TAU)
    # 動態運動學公式求解所需等減速度
    a_target = (v_end**2 - v_ego**2) / (2.0 * d_calc)
    v_target = v_ego + a_target * dt
    return [v_target, a_target]

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """
    核心目標車速與加速度運算迴圈
    """
    # 取得 selfdriveState 資料
    if sm.valid['selfdriveState']:
      ss = sm['selfdriveState']
      self._personality = ss.personality.raw
    target_lat_g = TARGET_LAT_G[self._personality]
    max_lat_g = target_lat_g + MAX_LAT_G
    min_lat_g = target_lat_g - MIN_LAT_G
    map_lat_g = target_lat_g + MAP_LAT_G

    # 取得 controlsState 資料
    if sm.valid['controlsState']:
      cs = sm['controlsState']
      lac = getattr(cs.lateralControlState, cs.lateralControlState.which())
      self.latAction = lac.active
      self.curvature = cs.curvature
      self.desiredCurvature = cs.desiredCurvature

    # 取得車身當下側傾角 (roll) 資料, 專供當下 (t=0) 之當前曲率與目標曲率進行超高/反超高補償
    if sm.valid['vehicleParameters']:
      self.roll = float(sm['vehicleParameters'].roll)

    # 橫向控制未啟用時, 重置內部目標、信心表、濾波器狀態, 避免重新啟用瞬間殘留舊幀數值
    if not self.latAction:
      self.action = False
      self.confidence_table.fill(0.0)
      self.map_speed_filter.x = v_ego
      self.map_speed_filter.initialized = False
      self.steer_filter.x = 1.0
      for key in self.targets:
        self.targets[key] = [float(V_CRUISE_MAX), 0.0]
      self.v_target = float(V_CRUISE_MAX)
      self.a_target = a_ego
      self.msg = 'None'
      return super().update_target(sm, v_ego, a_ego, v_cruise)

    # 算出當前曲率與目標曲率限制速度 (結合當下 self.roll 進行超高/反超高補償)
    # 依 a_lat_felt = v^2 * kappa - g * roll, 同號(內傾超高)提高容許 G 值, 異號(外傾反超高)降低容許 G 值
    roll_g = math.sin(self.roll)
    lat_g_curv = float(np.clip(target_lat_g + (math.copysign(1.0, self.curvature) * roll_g if self.curvature != 0.0 else 0.0), min_lat_g, max_lat_g))
    v_curvature = float(self.calc_v_by_curvature(self.curvature, lat_g_curv))
    self.targets['當前曲率'] = self.calc_kinematic_target(v_ego, v_curvature, 0.0, self.dt)

    lat_g_des = float(np.clip(target_lat_g + (math.copysign(1.0, self.desiredCurvature) * roll_g if self.desiredCurvature != 0.0 else 0.0), min_lat_g, max_lat_g))
    v_desiredCurvature = float(self.calc_v_by_curvature(self.desiredCurvature, lat_g_des))
    self.targets['目標曲率'] = self.calc_kinematic_target(v_ego, v_desiredCurvature, 0.0, self.dt)

    # 計算「前方預測彎道」動態減速
    # 僅在 modelV2 更新 (20 Hz) 時平移信心表並執行 33 點 -> 200 格插值, 中間幀直接沿用快取
    if sm.valid['modelV2'] and sm.alive['modelV2']:
      if sm.updated['modelV2']:
        # 200 格信心表時空物理平移 (每幀向左平移 1 格, 尾端補 0.0)
        self.confidence_table[:-1] = self.confidence_table[1:]
        self.confidence_table[-1] = 0.0

        model = sm['modelV2']
        x_raw = np.array(model.position.x)
        v_raw_orig = np.array(model.velocity.x)
        v_raw = np.maximum(v_raw_orig, MIN_SPEED)
        y_rate_raw = np.abs(np.array(model.orientationRate.z))
        pitch_raw = np.array(model.orientation.y)

        # 於 33 點先完成曲率、下坡折減與物理速限計算
        curvatures_33 = y_rate_raw / v_raw
        pitch_down_33 = np.maximum(0.0, -pitch_raw)
        lat_g_eff_33 = np.clip(target_lat_g * np.cos(pitch_raw) - DOWNHILL_G_FACTOR * np.sin(pitch_down_33), min_lat_g, max_lat_g)
        v_33_limit = self.calc_v_by_curvature(curvatures_33, lat_g_eff_33)

        # 將 33 點結果插值至 200 格 (10 秒) 時空網格
        x_200 = np.interp(LINEAR_T, MODEL_T, x_raw)
        v_200 = np.interp(LINEAR_T, MODEL_T, v_raw_orig)
        k_200 = np.interp(LINEAR_T, MODEL_T, curvatures_33)
        v_200_limit = np.interp(LINEAR_T, MODEL_T, v_33_limit)

        curve_mask = (v_ego > MIN_CURVE_SPEED) & (v_200 > MIN_CURVE_SPEED) & (k_200 > MIN_CURVATURE) & (v_200_limit < v_cruise)

        # 滿足條件信心累積 (+0.10), 未滿足則衰減 (-0.05)
        self.confidence_table[curve_mask] += 0.10
        self.confidence_table[~curve_mask] -= 0.05
        self.confidence_table = np.clip(self.confidence_table, 0.0, 1.0)

        valid_indices = np.where(self.confidence_table > CONF_THRESHOLD)[0]
        if len(valid_indices) > 0:
          # 取「最低速限」瓶頸點
          v_valid_limits = v_200_limit[valid_indices]
          min_v_pos = int(np.argmin(v_valid_limits))
          best_idx = valid_indices[min_v_pos]

          v_curve_pred = float(v_valid_limits[min_v_pos])
          # 提前 PRED_LEAD_TIME (1.0s = 20 格) 到達指定速度, 並防止負索引繞回
          d_pred_max = max(0.0, float(x_200[max(0, best_idx - PRED_LEAD_SLOTS)]))
          self.targets['預測曲率'] = self.calc_kinematic_target(v_ego, v_curve_pred, d_pred_max, self.dt)
        else:
          self.targets['預測曲率'] = [float(V_CRUISE_MAX), 0.0]
    else:
      self.targets['預測曲率'] = [float(V_CRUISE_MAX), 0.0]

    # 地圖減速 (讀取 osm_mapd 平滑樣條輸出之 x 與解析曲率 c)
    self.targets['地圖曲率'] = [float(V_CRUISE_MAX), 0.0]
    best_map_v_end: float | None = None
    best_map_d = 0.0
    if sm.valid['liveMapDataSP'] and sm.alive['liveMapDataSP']:
      rp = sm['liveMapDataSP'].roadPath
      if rp.valid and v_ego > MIN_CURVE_SPEED:
        rp_x_raw = np.asarray(rp.x, dtype=float)
        rp_c_raw = np.asarray(rp.c, dtype=float)
        n_pts = min(len(rp_x_raw), len(rp_c_raw))
        if n_pts > 0:
          rp_x = rp_x_raw[:n_pts]
          rp_c = rp_c_raw[:n_pts]

          v_map_limits = self.calc_v_by_curvature(rp_c, map_lat_g)
          v_map_ratio = float(np.interp(v_ego, MAP_SPEED_RATIO_BP, MAP_SPEED_RATIO_V))
          v_map_eff = v_map_limits * v_map_ratio
          map_indices = np.where((rp_x >= 0.0) & (np.abs(rp_c) >= MIN_CURVATURE) & (v_map_eff < v_cruise))[0]
          if len(map_indices) > 0:
            cand_x = rp_x[map_indices]
            cand_v = v_map_eff[map_indices]
            # 向量化評分+單次 np.argmin 挑出最約束點 (與逐點 calc_kinematic_target 等價)
            need_decel = cand_v < v_ego
            if np.any(need_decel):
              d_min = max(v_ego * CONVERGENCE_TAU, MIN_SPEED * CONVERGENCE_TAU)
              d_calc = np.maximum(cand_x, d_min)
              a_req = np.where(need_decel, (cand_v**2 - v_ego**2) / (2.0 * d_calc), np.inf)
              best_pos = int(np.argmin(a_req))
            else:
              # 所有候選點皆處於彎中遲滯區 (v_ego <= v_end < v_cruise), 取最低速限點
              best_pos = int(np.argmin(cand_v))
            best_map_v_end = float(cand_v[best_pos])
            best_map_d = float(cand_x[best_pos])

    if best_map_v_end is not None:
      # 入彎首幀直接貼合原始目標速限, 彎中與連續彎才進行 1.0s 平滑濾波
      v_map_filtered = float(self.map_speed_filter.update(best_map_v_end))
      self.targets['地圖曲率'] = self.calc_kinematic_target(v_ego, v_map_filtered, best_map_d, self.dt)
    else:
      # 無有效彎道、斷訊或低速時重置濾波器, 避免下次入彎殘留舊速限
      self.map_speed_filter.initialized = False

    # 轉向限制 (分母阻尼 +0.2 過濾直路微調雜訊, 同時保留非彎道變道/閃避之推頭保護)
    clipped_speed = max(v_ego, MIN_SPEED)
    actual_lateral_accel = self.curvature * (clipped_speed ** 2)
    desired_lateral_accel = self.desiredCurvature * (clipped_speed ** 2)
    steer_raw = abs(desired_lateral_accel) / (abs(actual_lateral_accel) + 0.2)
    steer_input = float(np.clip(steer_raw, 0.8, 1.2))
    self.steer_filter.update(steer_input)
    steer_factor = float(np.interp(self.steer_filter.x, [1.02, 1.20], [1.0, 0.0]))
    if steer_factor < 1.0:
      v_steer = v_ego * steer_factor
      self.targets['轉向限制'] = self.calc_kinematic_target(v_ego, v_steer, 0.0, self.dt)
    else:
      self.targets['轉向限制'] = [float(V_CRUISE_MAX), 0.0]

    # 仲裁結果 (取最低目標車速; 同速時取最保守加速度)
    best_source, best_target = min(
      self.targets.items(),
      key=lambda item: (item[1][0], item[1][1]),
    )
    self.v_target = best_target[0]
    self.a_target = best_target[1]
    # 判定介入狀態 (action): 上鎖看 v_ego, 解鎖看 v_cruise
    self.action = bool((self.action or (self.v_target < v_ego)) and (self.v_target < v_cruise))
    self.msg = f'source:{best_source}, vEgo:{round(self.v_target * CV.MS_TO_KPH, 2)}, aEgo:{round(self.a_target, 2)}'

    return super().update_target(sm, v_ego, a_ego, v_cruise)
