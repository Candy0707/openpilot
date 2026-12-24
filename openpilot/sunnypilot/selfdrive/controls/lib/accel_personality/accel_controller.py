"""
Copyright (c) 2021-, rav4kumar, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import messaging, custom
from openpilot.common.params import Params
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc



# 定義加速度個性化設定的列舉型態 (Eco, Normal, Sport)
AccelPersonality = custom.LongitudinalPlanSP.AccelerationPersonality
ACCEL_PERSONALITY_OPTIONS = [AccelPersonality.eco, AccelPersonality.normal, AccelPersonality.sport]

# ==============================================================================
# 加速度與減速度設定檔 (Profiles & Breakpoints)
# ==============================================================================

# 加速度上限的中斷點 (車速, 單位: m/s)
A_MAX_BP = [0.0,  0.5,  1.0,  4.0,   6.0,  9.0,  11.0, 16.0,  20.0, 25.0, 30.0, 55.0]
# 各種個性化設定下的最大加速度值 (對應 A_MAX_BP)
A_MAX_V = {
  AccelPersonality.eco:       [ACCEL_MAX, 0.80, 1.00, 1.40,  1.20, 1.00, 0.80, 0.60,  0.50, 0.40, 0.12, 0.08],
  AccelPersonality.normal:    [ACCEL_MAX, 1.00, 1.20, 1.80,  1.40, 1.20, 1.00, 0.80,  0.70, 0.60, 0.24, 0.10],
  AccelPersonality.sport:     [ACCEL_MAX, 1.20, 1.40, 2.00,  1.60, 1.40, 1.20, 1.00,  0.90, 0.80, 0.36, 0.12],
}

# 滑行阻力 (Coast Drag) 的中斷點 (車速, 單位: m/s)
COAST_DRAG_BP = [0.0, 10.0, 25.0, 40.0]
# 各種個性化設定下的滑行減速度值 (對應 COAST_DRAG_BP，模擬放開油門時的自然減速)
COAST_DRAG_V = {
  AccelPersonality.eco:    [-0.03, -0.05, -0.08, -0.12],
  AccelPersonality.normal: [-0.04, -0.07, -0.12, -0.18],
  AccelPersonality.sport:  [-0.06, -0.10, -0.18, -0.28],
}

# 煞車底線 (A_MIN Floor) 的中斷點 (車速, 單位: m/s)
A_MIN_FLOOR_BP =    [3,     4.5,   7.,    9.,     25]
# 各種個性化設定下的最大允許減速度值 (對應 A_MIN_FLOOR_BP)
A_MIN_FLOOR_V = {
  AccelPersonality.eco:    [-.003, -0.25, -0.35, -0.44, ACCEL_MIN],
  AccelPersonality.normal: [-.004, -0.27, -0.37, -0.46, ACCEL_MIN],
  AccelPersonality.sport:  [-.005, -0.29, -0.39, -0.48, ACCEL_MIN],
}

# ==============================================================================
# 控制模型常數設定
# ==============================================================================
DEFICIT_TO_FLOOR = 8.5  # 當車速低於巡航速度在此範圍內時，逐漸過渡到煞車底線
COAST_DEADBAND = 1.6    # 巡航死區 (m/s)，在此速差範圍內優先進入滑行狀態以維持車速穩定
RAMP_OFF_RANGE = 1.6    # 接近巡航速度時，加速度上限開始線性遞減的緩衝範圍 (m/s)

# 非對稱變化率限制 (Rate Limiting)
A_MIN_TIGHTEN_RATE = 1.5  # 煞車加重時的變化率上限 (m/s³，對應原本的 MAX_DECEL_INCREASE_RATE)
A_MIN_RELAX_RATE = 0.6    # 煞車放鬆時的變化率上限 (m/s³，對應原本的 MAX_DECEL_DECREASE_RATE)
A_MAX_RATE = 0.6          # 加速度上限的變化率 (m/s³)

# 動態安全廊道間距 (Dynamic Safety Corridor Gap)
# 確保最小加速度永遠嚴格小於最大加速度，防止解算器崩潰 (Solver Crash)
MIN_MAX_GAP = 0.05

class AccelPersonalityController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    self.CP = CP
    self.CP_SP = CP_SP
    self.mpc = mpc

    self.dt = self.mpc.dt
    self.action_t = self.CP.longitudinalActuatorDelay + self.dt

    self.params = Params()
    self.frame = 0

    # 從系統參數讀取當前的個性化設定與啟用狀態
    val = self.params.get('AccelPersonality')
    self._personality = val if val is not None else AccelPersonality.normal
    self._enabled = self.params.get_bool('AccelPersonalityEnabled')

    # 初始化巡航速度與當前加減速限制值
    self._vEgo: float = 0.0
    self._vCruise: float = 0.0
    self.vEgo_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.vCruise_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self._a_min = ACCEL_MIN
    self._a_max = ACCEL_MAX

    # 效能優化快取機制 (Caching)
    self._cache_a_min = self._a_min
    self._cache_a_max = self._a_max


  def update(self, sm: messaging.SubMaster):
    self.frame += 1

    # 定期刷新外部參數
    if self.frame % int(1.0 / self.dt) == 0:
      self._personality = self.params.get('AccelPersonality', return_default=True)
      self._enabled = self.params.get_bool('AccelPersonalityEnabled')

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    self.vEgo_filter.update(v_ego)
    self.vCruise_filter.update(v_cruise)

    self._vEgo = self.vEgo_filter.x
    self._vCruise = self.vCruise_filter.x

    # 執行實際的步進計算
    self._cache_a_min, self._cache_a_max = self._step(self._vEgo)

  def is_enabled(self) -> bool:
    return self._enabled

  def get_accel_personality(self) -> int:
    return int(self._personality)

  def reset(self):
    self.frame = 0
    self.vEgo_filter.x = 0.0
    self.vCruise_filter.x = 0.0
    self._a_min = ACCEL_MIN
    self._a_max = ACCEL_MAX
    self._cache_a_min = ACCEL_MIN
    self._cache_a_max = ACCEL_MAX

  def get_accel_limits(self, v_ego: float) -> tuple[float, float]:
    return self._cache_a_min, self._cache_a_max

  def get_min_accel(self, v_ego: float) -> float:
    return self.get_accel_limits(v_ego)[0]

  def get_max_accel(self, v_ego: float) -> float:
    return self.get_accel_limits(v_ego)[1]

  def _ramp_off(self, v_ego: float) -> float:
    if self._vCruise <= 0.0:
      return 1.0
    return float(np.clip((self._vCruise - v_ego) / RAMP_OFF_RANGE, 0.0, 1.0))

  def _target_max(self, v_ego: float) -> float:
    base = float(np.interp(v_ego, A_MAX_BP, A_MAX_V[self._personality]))
    return base * self._ramp_off(v_ego)

  def _target_min(self, v_ego: float) -> float:
    coast = float(np.interp(v_ego, COAST_DRAG_BP, COAST_DRAG_V[self._personality]))
    if v_ego >= self._vCruise:
      return coast

    floor = float(np.interp(v_ego, A_MIN_FLOOR_BP, A_MIN_FLOOR_V[self._personality]))
    deficit = self._vCruise - v_ego
    t = float(np.clip(deficit / DEFICIT_TO_FLOOR, 0.0, 1.0)) ** 1.5
    return coast + t * (floor - coast)

  def _apply_coast_deadband(self, v_ego: float, t_min: float, t_max: float) -> tuple[float, float]:
    if self._vCruise <= 0.0 or abs(v_ego - self._vCruise) >= COAST_DEADBAND:
      return t_min, t_max
    coast = float(np.interp(v_ego, COAST_DRAG_BP, COAST_DRAG_V[self._personality]))
    return coast, max(0.05, t_max * 0.25)

  def _rate_limit(self, last: float, target: float, rate_down: float, rate_up: float) -> float:
    rate = rate_up if target > last else rate_down
    step = rate * self.dt
    return float(np.clip(target, last - step, last + step))

  def _step(self, v_ego: float) -> tuple[float, float]:
    # 1. 計算目標極值
    t_max = self._target_max(v_ego)
    t_min = self._target_min(v_ego)

    # 2. 應用巡航死區修正
    t_min, t_max = self._apply_coast_deadband(v_ego, t_min, t_max)

    # 3. 應用嚴格的線性變化率限制 (替代舊版的 EMA 濾波)
    self._a_max = self._rate_limit(self._a_max, t_max, rate_down=A_MAX_RATE, rate_up=A_MAX_RATE)
    self._a_min = self._rate_limit(self._a_min, t_min, rate_down=A_MIN_TIGHTEN_RATE, rate_up=A_MIN_RELAX_RATE)

    # 4. 確保 min 永遠小於 max 減去最小間距
    self._a_min = min(self._a_min, self._a_max - MIN_MAX_GAP)

    return self._a_min, self._a_max
