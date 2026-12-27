"""
MIT License

Copyright (c) 2026 Candy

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

檔案說明：
  擴充 LatControlAngle，在 100 Hz 角度輸出端加入時間常數為 DT_MDL (0.05 s) 的
  一階低通濾波器，用以抹平 20 Hz 模型曲率更新所造成的階梯跳動與高頻角速率尖峰，
  同時維持原有的飽和判斷邏輯與平滑接管特性。
"""

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle

class LatControlAngleExt(LatControlAngle):

  def __init__(self, CP, CP_SP, CI, dt):
    super().__init__(CP, CP_SP, CI, dt)
    # 控制來源是模型 rc = DT_MDL
    self.steer_angle_des_filter = FirstOrderFilter(0.0, DT_MDL, dt, initialized=False)

  def reset(self):
    super().reset()
    self.steer_angle_des_filter.x = 0.0
    self.steer_angle_des_filter.initialized = False

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    steer, angle, log = super().update(active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay)

    if not active:
      self.steer_angle_des_filter.x = float(CS.steeringAngleDeg)
      self.steer_angle_des_filter.initialized = True
    else:
      self.steer_angle_des_filter.update(float(angle))

    angle_steers_des = float(self.steer_angle_des_filter.x)
    log.steeringAngleDesiredDeg = angle_steers_des
    return steer, angle_steers_des, log
