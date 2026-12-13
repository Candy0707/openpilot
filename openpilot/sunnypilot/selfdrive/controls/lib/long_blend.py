import numpy as np

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.filter_simple import FirstOrderFilter

# 低速(10m/s 36km/h)
LOW_SPEED_VALUE = 10.0
# 高速(14m/s 50.4km/h)
HIGH_SPEED_VALUE = 14.0

PARAM_REFRESH_FRAMES = 20

class LongBlend:
  def __init__(self):
    self.params = Params()
    self.frame = 0
    self.enabled = False
    self.BlendRatio = 0.0
    self.ratio_desired_filter = FirstOrderFilter(0.0, 0.5, DT_MDL)

  def is_enabled(self):
    return self.enabled

  def get_blend(self, v_ego, a_target_cruise, a_target_e2e):
    #return float(np.interp(v_ego, [LOW_SPEED_VALUE, HIGH_SPEED_VALUE], [a_target_e2e, a_target_cruise]))
    return float((1 - self.BlendRatio) * a_target_cruise + self.BlendRatio * a_target_e2e)

  def update(self, sm):
    self.frame += 1
    # 定期刷新外部參數，避免每幀讀取 Params 造成 I/O 負擔
    if self.frame % PARAM_REFRESH_FRAMES == 0:
      self.enabled = self.params.get_bool("LongBlend")

    carState = sm['carState']
    model = sm['modelV2']
    meta = model.meta
    disengagePredictions = meta.disengagePredictions
    brakeDisengageProbs = disengagePredictions.brakeDisengageProbs
    brakeProbs = np.interp(sum(brakeDisengageProbs) / len(brakeDisengageProbs), [0.2, 0.6],[0.0, 1.0])
    brakeProbs = brakeProbs if not meta.hardBrakePredicted else 1.0
    ratio = brakeProbs if not carState.vEgo < LOW_SPEED_VALUE else 1.0
    self.ratio_desired_filter.update(ratio)
    self.BlendRatio = float(self.ratio_desired_filter.x)
