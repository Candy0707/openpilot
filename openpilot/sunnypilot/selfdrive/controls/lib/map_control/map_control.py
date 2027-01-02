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
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.sunnypilot.selfdrive.controls.lib.targetsbase import TargetsBase

# 最小車速
MIN_SPEED = 10.0
# 目標減速度
TARGET_DECEL = -2.0
# 車速節點
TARGET_DIST_BP = [0.0, 2.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0]
# 停煞距離
TARGET_DIST_V = [(v ** 2) / (2.0 * abs(TARGET_DECEL)) for v in TARGET_DIST_BP]


def calc_target_dist(v_ego: float, v_target: float = 0.0) -> float:
  """計算從當前車速減速至動態目標速度所需的目標距離 (m)

  透過基準停煞表相減 D(v_ego) - D(v_target) 取得區間減速距離;
  當 v_ego 小於等於 v_target 時不需要減速, 直接回傳 0.0
  """
  if v_ego <= v_target:
    return 0.0

  d_ego = np.interp(v_ego, TARGET_DIST_BP, TARGET_DIST_V)
  d_target = np.interp(v_target, TARGET_DIST_BP, TARGET_DIST_V)
  return float(max(0.0, d_ego - d_target))


class Map_Control(TargetsBase):
  """依據 liveMapDataSP 地圖事件(停止牌. 紅綠燈. 測速照相)"""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc: LongitudinalMpc):
    super().__init__(CP, CP_SP, mpc)
    # 主控制迴圈步長
    self.dt = mpc.dt

    # liveMapDataSP 資料紀錄
    # 道路速限
    self.speedLimitValid = False
    self.speedLimit = 0.0
    # 停止牌
    self.stopSignValid = False
    self.stopSignDistance = 0.0
    # 紅綠燈
    self.trafficLightValid = False
    self.trafficLightDistance = 0.0
    # 測速照相
    self.speedCameraValid = False
    self.speedCameraDistance = 0.0
    self.speedCameraSpeedLimit = 0.0

  def update(self, sm: messaging.SubMaster):
    """同步 liveMapDataSP 最新地圖事件"""
    super().update(sm)
    service = 'liveMapDataSP'
    if sm.valid[service] and sm.alive[service] and sm[service]:
      liveMap = sm[service]
      self.speedLimitValid = bool(liveMap.speedLimitValid)
      self.speedLimit = float(liveMap.speedLimit)

      stop = liveMap.stopSignAhead
      self.stopSignValid = bool(stop.valid)
      self.stopSignDistance = float(stop.distance)

      traffic = liveMap.trafficLightAhead
      self.trafficLightValid = bool(traffic.valid)
      self.trafficLightDistance = float(traffic.distance)

      camera = liveMap.speedCameraAhead
      self.speedCameraValid = bool(camera.valid)
      self.speedCameraDistance = float(camera.distance)
      self.speedCameraSpeedLimit = float(camera.speedLimit)
    else:
      self.speedLimitValid = False
      self.stopSignValid = False
      self.trafficLightValid = False
      self.speedCameraValid = False

  def update_target(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float):
    """計算各地圖事件是否進入減速觸發距離, 並於測速照相觸發時輸出目標減速度與速限"""
    if not (self.available and self.enable):
      self.action = False
      self.v_target = V_CRUISE_MAX
      self.a_target = a_ego
      return super().update_target(sm, v_ego, a_ego, v_cruise)

    # 元素格式: (事件類型, 是否觸發, 剩餘距離, 目標速度)
    dist_list = []
    # 最小車速 10 m/s 限制
    v_calc = max(MIN_SPEED, v_ego)
    if self.stopSignValid:
      dist = self.stopSignDistance
      speed = 0.0
      target_dist = calc_target_dist(v_calc, speed)
      active = dist > 0.0 and target_dist > dist
      dist_list.append(('stop', active, dist, speed))

    if self.trafficLightValid:
      dist = self.trafficLightDistance
      speed = 0.0
      target_dist = calc_target_dist(v_calc, speed)
      active = dist > 0.0 and target_dist > dist
      dist_list.append(('traffic', active, dist, speed))

    if self.speedCameraValid:
      dist = self.speedCameraDistance
      speed_limit = self.speedLimit if self.speedLimitValid else 0.0
      speed = self.speedCameraSpeedLimit if self.speedCameraSpeedLimit > 0.0 else speed_limit
      # 無有效速限時直接略過該測速照相, 避免誤判為 0 m/s 煞停
      if speed > 0.0:
        target_dist = calc_target_dist(v_calc, speed)
        active = dist > 0.0 and target_dist > dist
        dist_list.append(('camera', active, dist, speed))

    # 任一有效地圖目標進入減速距離即設為 True
    self.action = any(item[1] for item in dist_list)

    # 維持僅針對已觸發的測速照相介入縱向目標
    for target_type, active, dist, speed in dist_list:
      if target_type == 'camera' and active:
        a_raw = (speed ** 2 - v_ego ** 2) / (2.0 * max(dist, 1e-3))
        self.v_target = min(v_cruise, speed)
        self.a_target = float(np.clip(a_raw, TARGET_DECEL, 0.0))
        return super().update_target(sm, v_ego, a_ego, v_cruise)

    self.v_target = V_CRUISE_MAX
    self.a_target = a_ego
    return super().update_target(sm, v_ego, a_ego, v_cruise)
