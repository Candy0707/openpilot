from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5
# [sptest] 連續變道冷卻：一次變道完成後若方向燈仍亮、回到 preLaneChange，需等待此秒數才允許下一次變道。
#   Toyota 方向燈要等方向盤回正才自動熄滅，前一次變道收尾時駕駛手上的同向扭力常會立刻觸發第二次變道；
#   方向燈隨即熄滅，但 laneChangeStarting 不會因方向燈熄滅而中止（cp 設計），車會往下一線偏移數秒。
#   cp 為 0（立即允許）。
CONSECUTIVE_LANE_CHANGE_DELAY = 1.5
# [sptest] 反向扭力取消變道：變道中駕駛朝反方向施力超過門檻並持續一段時間，視為駕駛不要這次變道，立即取消。
#   取消後 desire 回到 none，模型與 Blendful 會回到車道置中，而不是 LTA 因駕駛扭力 > 150 退出力後停在半路。
#   門檻依 rlog 實測（Toyota STEER_TORQUE_DRIVER 原始單位）：正常變道的反向扭力最大 138 / 157，
#   駕駛抵抗非預期變道時最大 233（> 200 持續 0.24 s）。扭力單位依車廠而異，僅 Toyota 啟用。cp 無此功能。
LANE_CHANGE_CANCEL_TORQUE_TOYOTA = 200.0
LANE_CHANGE_CANCEL_TIME = 0.15  # s

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self, CP=None):
    # [sptest] 反向扭力取消變道門檻；None = 停用（非 Toyota 或未提供 CarParams）
    self.cancel_torque = LANE_CHANGE_CANCEL_TORQUE_TOYOTA if CP is not None and CP.brand == "toyota" else None
    self.cancel_timer = 0.0
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.consecutive_delay = 0.0
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.consecutive_delay = 0.0  # [sptest] 新打方向燈的變道不受冷卻影響
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = (((carstate.leftBlindspot or left_edge_detected) and self.lane_change_direction == LaneChangeDirection.left) or
                              ((carstate.rightBlindspot or right_edge_detected) and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, carstate.brakePressed)
        self.consecutive_delay = max(0.0, self.consecutive_delay - DT_MDL)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or self.alc.auto_lane_change_allowed) and not blindspot_detected and self.consecutive_delay == 0.0:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        # [sptest] 反向扭力取消變道
        opposing = self.cancel_torque is not None and carstate.steeringPressed and \
                   ((self.lane_change_direction == LaneChangeDirection.left and carstate.steeringTorque < -self.cancel_torque) or
                    (self.lane_change_direction == LaneChangeDirection.right and carstate.steeringTorque > self.cancel_torque))
        self.cancel_timer = self.cancel_timer + DT_MDL if opposing else 0.0

        if self.cancel_timer >= LANE_CHANGE_CANCEL_TIME - 1e-6:
          # 方向燈若仍亮，prev_one_blinker 保持 True，不會立刻再進入 preLaneChange；需重新打方向燈才會再變道
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self.cancel_timer = 0.0

        elif lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
            self.consecutive_delay = CONSECUTIVE_LANE_CHANGE_DELAY  # [sptest] 連續變道冷卻
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    if self.lane_turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.lane_turn_direction]
    else:
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
