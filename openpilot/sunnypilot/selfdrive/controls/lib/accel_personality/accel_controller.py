"""
Copyright (c) 2021-, rav4kumar, Haibin Wen, sunnypilot, Candy, and other contributors.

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
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.cereal import messaging, log
from openpilot.common.params import Params
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc

LongitudinalPersonality = log.LongitudinalPersonality

# ==============================================================================
# 加速度與減速度查表設定 (Breakpoints & Values)
# ==============================================================================

# 加速上限斷點 (車速, m/s) 與各模式最大加速度 (m/s²):0 m/s 起步使用 ACCEL_MAX,隨車速單調平滑遞減
A_MAX_BP =                            [0.0,        0.5,  1.0,  4.0,  6.0,  9.0, 11.0, 16.0, 20.0, 25.0, 30.0, 40.0]
A_MAX_V = {
  LongitudinalPersonality.aggressive: [ACCEL_MAX, 1.95, 1.90, 1.85, 1.65, 1.42, 1.22, 0.98, 0.80, 0.60, 0.38, 0.12],
  LongitudinalPersonality.standard:   [ACCEL_MAX, 1.85, 1.75, 1.65, 1.42, 1.20, 1.02, 0.78, 0.62, 0.44, 0.26, 0.10],
  LongitudinalPersonality.relaxed:    [ACCEL_MAX, 1.75, 1.55, 1.35, 1.18, 0.98, 0.82, 0.60, 0.45, 0.28, 0.16, 0.08],
}

# 滑行阻力斷點 (車速, m/s) 與各模式自然滑行減速度 (m/s²)
COAST_DRAG_BP =                       [0.0,    10.0,  25.0,  40.0]
COAST_DRAG_V = {
  LongitudinalPersonality.aggressive: [-0.06, -0.10, -0.18, -0.28],
  LongitudinalPersonality.standard:   [-0.04, -0.07, -0.12, -0.18],
  LongitudinalPersonality.relaxed:    [-0.03, -0.05, -0.08, -0.12],
}

# 煞車底線斷點 (車速, m/s) 與各模式最大允許減速度 (m/s²):40 m/s 放開至 ACCEL_MIN
A_MIN_FLOOR_BP =                      [3.0,     4.0,   7.0,   9.0,  25.0,  30.0,      40.0]
A_MIN_FLOOR_V = {
  LongitudinalPersonality.aggressive: [-0.08, -0.16, -0.38, -0.56, -2.15, -2.70, ACCEL_MIN],
  LongitudinalPersonality.standard:   [-0.06, -0.14, -0.34, -0.50, -1.95, -2.50, ACCEL_MIN],
  LongitudinalPersonality.relaxed:    [-0.05, -0.12, -0.30, -0.44, -1.75, -2.30, ACCEL_MIN],
}

# ==============================================================================
# 控制模型常數
# ==============================================================================
DEFICIT_TO_FLOOR = 8.5  # 低於巡航速達此速差 (m/s) 時完全展開至煞車底線
COAST_DEADBAND = 0.5    # 巡航死區半徑 (m/s),±0.5 m/s 內鎖定滑行阻力避免頻繁煞車
RAMP_OFF_RANGE = 2.0    # 接近巡航速前開始線性遞減加速上限的緩衝範圍 (m/s)

# 非對稱變化率限制 (m/s³)
A_MIN_TIGHTEN_RATE = 1.6  # 減速下限加深斜率上限
A_MIN_RELAX_RATE = 0.6    # 減速下限放鬆斜率上限
A_MAX_RATE = 0.6          # 加速上限升降斜率上限

# 動態安全廊道最小間距 (m/s²),確保 a_max - a_min >= MIN_MAX_GAP
MIN_MAX_GAP = 1e-3


class AccelPersonalityController:
  """
  縱向加減速個性化控制器
  依車速與巡航速差動態計算巡航律可用的 [a_min, a_max] 範圍:
  - 加速上限:基礎查表 × 接近巡航速線性緩和
  - 減速下限:滑行阻力與煞車底線 1.5 次方平滑過渡 + 巡航死區鎖定滑行
  - 輸出保護:非對稱斜率限制 + 安全廊道間距防護
  """

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    self.CP = CP
    self.CP_SP = CP_SP
    self.mpc = mpc

    self.dt = self.mpc.dt
    self.action_t = self.CP.longitudinalActuatorDelay + self.dt

    self.params = Params()
    self.frame = 0

    # 讀取初始加速模式與啟用開關
    self._personality = LongitudinalPersonality.standard
    self._enabled = self.params.get_bool('AccelPersonalityEnabled')

    # 車速與巡航速濾波器(時間常數 rc = action_t)
    self._vEgo: float = 0.0
    self._vCruise: float = 0.0
    self.vEgo_filter = FirstOrderFilter(0.0, self.action_t, self.dt)
    self.vCruise_filter = FirstOrderFilter(0.0, self.action_t, self.dt)

    # 內部狀態與快取輸出
    self._a_min = ACCEL_MIN
    self._a_max = ACCEL_MAX
    self._cache_a_min = self._a_min
    self._cache_a_max = self._a_max

  def update(self, sm: messaging.SubMaster):
    """每幀遞增計數,約每秒刷新一次 Params 設定避免 I/O 負擔."""
    self.frame += 1
    if self.frame % int(1.0 / self.dt) == 0:
      self._enabled = self.params.get_bool('AccelPersonalityEnabled')

    # 取得 selfdriveState 資料
    if sm.valid['selfdriveState']:
      ss = sm['selfdriveState']
      self._personality = ss.personality

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """更新濾波後車速與巡航速,並執行單幀加減速限制步進計算(v_ego / v_cruise 單位為 m/s)."""
    self.vEgo_filter.update(v_ego)
    self.vCruise_filter.update(v_cruise)

    self._vEgo = self.vEgo_filter.x
    self._vCruise = self.vCruise_filter.x

    self._cache_a_min, self._cache_a_max = self._step(self._vEgo)

  def is_enabled(self) -> bool:
    return self._enabled

  def get_accel_personality(self) -> int:
    return int(self._personality)

  def reset(self):
    """重置濾波器、內部狀態與輸出快取."""
    self.frame = 0
    self._vEgo = 0.0
    self._vCruise = 0.0
    self.vEgo_filter.x = 0.0
    self.vCruise_filter.x = 0.0
    self._a_min = ACCEL_MIN
    self._a_max = ACCEL_MAX
    self._cache_a_min = ACCEL_MIN
    self._cache_a_max = ACCEL_MAX

  def get_accel_limits(self, v_ego: float) -> tuple[float, float]:
    """回傳最新一幀計算完成的 (a_min, a_max)."""
    return self._cache_a_min, self._cache_a_max

  def get_min_accel(self, v_ego: float) -> float:
    return self.get_accel_limits(v_ego)[0]

  def get_max_accel(self, v_ego: float) -> float:
    return self.get_accel_limits(v_ego)[1]

  def _ramp_off(self, v_ego: float) -> float:
    """接近巡航速前線性調降加速上限增益 (1.0 → 0.0),避免衝過目標速."""
    if self._vCruise <= 0.0:
      return 1.0
    return float(np.clip((self._vCruise - v_ego) / RAMP_OFF_RANGE, 0.0, 1.0))

  def _target_max(self, v_ego: float) -> float:
    """依車速查表並乘上接近巡航緩和增益,計算目標最大加速度."""
    base = float(np.interp(v_ego, A_MAX_BP, A_MAX_V[self._personality]))
    return base * self._ramp_off(v_ego)

  def _target_min(self, v_ego: float) -> float:
    """計算目標最小加速度:超速時維持滑行阻力,低於巡航速時以 1.5 次方曲線過渡至煞車底線."""
    coast = float(np.interp(v_ego, COAST_DRAG_BP, COAST_DRAG_V[self._personality]))
    if v_ego >= self._vCruise:
      return coast

    floor = float(np.interp(v_ego, A_MIN_FLOOR_BP, A_MIN_FLOOR_V[self._personality]))
    deficit = self._vCruise - v_ego
    t = float(np.clip(deficit / DEFICIT_TO_FLOOR, 0.0, 1.0)) ** 1.5
    return coast + t * (floor - coast)

  def _apply_coast_deadband(self, v_ego: float, t_min: float, t_max: float) -> tuple[float, float]:
    """巡航死區內將減速下限鎖定為滑行阻力,加速上限保持連續不硬切."""
    if self._vCruise <= 0.0 or abs(v_ego - self._vCruise) >= COAST_DEADBAND:
      return t_min, t_max
    coast = float(np.interp(v_ego, COAST_DRAG_BP, COAST_DRAG_V[self._personality]))
    return coast, t_max

  def _rate_limit(self, last: float, target: float, rate_down: float, rate_up: float) -> float:
    """依變化方向套用非對稱線性斜率限制,確保加減速過渡平順."""
    rate = rate_up if target > last else rate_down
    step = rate * self.dt
    return float(np.clip(target, last - step, last + step))

  def _step(self, v_ego: float) -> tuple[float, float]:
    """核心單幀計算:目標值 → 死區修正 → 斜率限制 → 安全廊道防護."""
    # 1. 計算目標極值
    t_max = self._target_max(v_ego)
    t_min = self._target_min(v_ego)

    # 2. 巡航死區修正
    t_min, t_max = self._apply_coast_deadband(v_ego, t_min, t_max)

    # 3. 非對稱線性變化率限制
    limit_a_max = self._rate_limit(self._a_max, t_max, rate_down=A_MAX_RATE, rate_up=A_MAX_RATE)
    limit_a_min = self._rate_limit(self._a_min, t_min, rate_down=A_MIN_TIGHTEN_RATE, rate_up=A_MIN_RELAX_RATE)

    # 4. 安全廊道防護:保證 a_max >= 0、a_min <= 0 且 a_max - a_min >= MIN_MAX_GAP
    self._a_max = max(0.0, limit_a_max, limit_a_min + MIN_MAX_GAP)
    self._a_min = min(0.0, limit_a_min, limit_a_max - MIN_MAX_GAP)

    return self._a_min, self._a_max
