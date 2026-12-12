"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

from openpilot.sunnypilot.selfdrive.controls.lib.accel_personality.accel_controller import AccelPersonalityController
from openpilot.sunnypilot.selfdrive.controls.lib.dynamic_turn_speed_controller.dynamic_turn_speed_controller import DynamicTurnSpeedController
from openpilot.sunnypilot.selfdrive.controls.lib.path_deviation_monitor.path_deviation_monitor import PathDeviationMonitor
from openpilot.sunnypilot.selfdrive.controls.lib.lead_departure_smoother.lead_departure_smoother import LeadDepartureSmoother
from openpilot.sunnypilot.selfdrive.controls.lib.long_blend import LongBlend
from openpilot.system.opview.common import exp_command_mode_from_sm

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.accel_controller = AccelPersonalityController()
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.dtsc = DynamicTurnSpeedController(CP, mpc)
    self.pdm = PathDeviationMonitor(CP, mpc)
    self.lds = LeadDepartureSmoother(CP, mpc)
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    self.longblend = LongBlend()
    self.opview_mode: str | None = None   # 動態E2E模式-OSM判定：opview 手機的 E2E 指令（cereal opviewIntersection，update() 更新）

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def get_long_blend(self, v_ego, a_target_cruise, a_target_e2e) -> float | None:
    # 動態E2E模式-OSM判定：opview 手機用 GPS＋OSM 道路資料判斷有號誌的路口前（依車速與手機設定的短 / 中 / 長距離），
    # 有效時間內（1.5 秒）送來 'blended' → 不混合，直接用模型 E2E 加速度（呼叫端改放 e2e 候選）；
    # 通過路口 10 m 後手機不再要求（none）或指令過期 → 照 long_blend.py 的車速混合。'acc' 在這個分支不做事。
    # 2026-12-09：指令改由 cereal 訊息 opviewIntersection 傳（opviewd 發、plannerd 收），不再讀 /dev/shm 檔案
    if self.opview_mode == 'blended':
      return None
    if self.longblend.is_enabled():
      return self.longblend.get_blend(v_ego, a_target_cruise, a_target_e2e)
    return None

  def get_accel(self, v_ego: float) -> float | None:
    if self.accel_controller.is_enabled():
      return self.accel_controller.get_max_accel(v_ego)
    return None

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)
    self.dtsc.update_target(sm, v_ego, a_ego, v_cruise)
    self.pdm.update_target(sm, v_ego, a_ego, v_cruise)
    self.lds.update_target(sm, v_ego, a_ego, v_cruise)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
      LongitudinalPlanSource.dtsc: (self.dtsc.output_v_target, self.dtsc.output_a_target),
      LongitudinalPlanSource.pdm: (self.pdm.output_v_target, self.pdm.output_a_target),
      LongitudinalPlanSource.lds: (self.lds.output_v_target, self.lds.output_a_target),    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    self.opview_mode = exp_command_mode_from_sm(sm)
    self.longblend.update()
    self._update_curve_speed()
    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)
    self.accel_controller.update(sm)
    self.dtsc.update(sm)
    self.pdm.update(sm)
    self.lds.update(sm)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # ==========================================
    # 優雅寫入 targets 列表邏輯
    # ==========================================

    # 1. 取得 Enum (動態適應 custom.capnp 的變更)
    source = LongitudinalPlanSource.schema.enumerants

    # 2. 動態初始化 targets 陣列長度
    targets_list = longitudinalPlanSP.init('targets', len(source))

    # 3. 自動動態對應：遍歷 Enum 中的每一個定義
    for name, enum_value in source.items():
      # 使用 getattr 動態從 self 抓取同名的控制器實例
      controller = getattr(self, name, None)

      # 確保該屬性存在，且具有 write_to_msg 方法 (即繼承自 TargetsBase)
      if controller is not None and hasattr(controller, 'write_to_msg'):
        idx = enum_value
        controller.write_to_msg(targets_list[idx])

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # Accel Personality
    longitudinalPlanSP.accelPersonality = int(self.accel_controller.get_accel_personality())

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    pm.send('longitudinalPlanSP', plan_sp_send)
