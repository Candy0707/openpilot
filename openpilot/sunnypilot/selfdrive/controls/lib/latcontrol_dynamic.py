from opendbc.car import structs
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle

class LatControlDynamic(LatControl):
  def __init__(self, CP, CP_SP, CI, dt, lac: LatControl):
    super().__init__(CP, CP_SP, CI, dt)

    self.lac_ctrl = lac
    self.angle_ctrl = LatControlAngle(CP, CP_SP, CI, dt)
    self.use_angle = (CP.steerControlType == structs.CarParams.SteerControlType.angle)

  @property
  def extension(self):
    return self.lac_ctrl.extension

  def update_torque_parameters(self, latAccelFactor, latAccelOffset, frictionCoefficient):
    self.lac_ctrl.update_torque_parameters(latAccelFactor, latAccelOffset, frictionCoefficient)

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay):
    # 定義「安全直行狀態」：方向盤打角小於 10 度，且轉動速率小於 5 度/秒
    is_safe_to_switch = abs(CS.steeringAngleDeg) < 10.0 and abs(CS.steeringRateDeg) < 5.0

    # 1. 判斷主控權與遲滯區間，並且鎖死過彎時的切換
    if CS.vEgo > 22.0 and not self.use_angle and is_safe_to_switch:
      self.use_angle = True
      self.angle_ctrl.reset()

    elif CS.vEgo < 16.0 and self.use_angle and is_safe_to_switch:
      self.use_angle = False
      self.lac_ctrl.reset()

    # lca 控制器
    t_steer, _, t_log = self.lac_ctrl.update(active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay)

    # Angle 控制器
    _, a_steer, a_log = self.angle_ctrl.update(active, CS, VM, params, steer_limited_by_safety, desired_curvature, calibrated_pose, curvature_limited, lat_delay)

    return t_steer, a_steer, a_log if self.use_angle else t_log

  def reset(self):
    super().reset()
    self.lac_ctrl.reset()
    self.angle_ctrl.reset()

