import numpy as np

from openpilot.common.params import Params

# 低速(10m/s 36km/h)
LOW_SPEED_VALUE = 10.0
# 高速(14m/s 50.4km/h)
HIGH_SPEED_VALUE = 14.0

PARAM_REFRESH_FRAMES = 20

class LongBlend:
  def __init__(self):
    self.params = Params()
    self.frame = 0
    self.enabled = self.params.get_bool("LongBlend")

  def is_enabled(self):
    return self.enabled

  def get_blend(self, v_ego, a_target_cruise, a_target_e2e):
    # 低速時使用 e2e 的加速度，高速時使用 cruise 的加速度
    return float(np.interp(v_ego, [LOW_SPEED_VALUE, HIGH_SPEED_VALUE], [a_target_e2e, a_target_cruise]))

  def update(self):
    self.frame += 1
    # 定期刷新外部參數，避免每幀讀取 Params 造成 I/O 負擔
    if self.frame % PARAM_REFRESH_FRAMES == 0:
      self.enabled = self.params.get_bool("LongBlend")


