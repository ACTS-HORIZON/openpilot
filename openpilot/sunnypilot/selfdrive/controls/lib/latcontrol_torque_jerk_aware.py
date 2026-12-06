"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.car.lateral import FRICTION_THRESHOLD
from opendbc.sunnypilot.car.interfaces import LatControlInputs
from opendbc.sunnypilot.car.lateral_ext import get_friction as get_friction_in_torque_space
from openpilot.common.params import Params

from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_ext_base import LatControlTorqueExtBase


class LatControlTorqueJerkAware(LatControlTorqueExtBase):
  def __init__(self, lac_torque, CP, CP_SP, CI):
    super().__init__(lac_torque, CP, CP_SP, CI)
    self.params = Params()
    self._jerk_aware_enabled = self.params.get_bool("LateralJerkTorqueController")
    # Car-specific speed-aware friction compensation (None for cars without one, or when switched off)
    self._friction_in_torque_space = CI.friction_in_torque_space() if self.params.get_bool("LateralFrictionSpeedAware") else None
    # More friction compensation the harder the steering is loaded in a corner (part of the car's friction model)
    self._friction_load_aware = self.params.get_bool("LateralFrictionLoadAware")

  def update_limits(self):
    if not self._jerk_aware_enabled:
      return
    self._pid.set_limits(self.lac_torque.steer_max, -self.lac_torque.steer_max)

  def update_jerk_aware_torque_control(self, CS, VM, roll_compensation, gravity_adjusted_lateral_accel):
    if not self._jerk_aware_enabled:
      return

    # BUGFIX: self._pid is the stock controller's PIDController (rebound in
    # latcontrol_torque_ext.py), whose limits are set by the stock accel-space
    # update_limits() to +/-steer_max*latAccelFactor. This path runs it in
    # TORQUE space, so without this the integrator winds to ~latAccelFactor x
    # the actuator limit and whipsaws through the clip band on unwind,
    # momentarily commanding zero or reversed torque mid-corner.
    self._pid.set_limits(self.lac_torque.steer_max, -self.lac_torque.steer_max)

    torque_from_setpoint = self.torque_from_lateral_accel_in_torque_space(
      LatControlInputs(self._setpoint, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params, gravity_adjusted=False
    )
    torque_from_measurement = self.torque_from_lateral_accel_in_torque_space(
      LatControlInputs(self._measurement, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params, gravity_adjusted=False
    )

    self._pid_log.error = float(torque_from_setpoint - torque_from_measurement)  # ty: ignore[invalid-assignment]
    self._ff = self.torque_from_lateral_accel_in_torque_space(
      LatControlInputs(gravity_adjusted_lateral_accel, roll_compensation, CS.vEgo, CS.aEgo), self.torque_params, gravity_adjusted=True
    )

    friction_input = self.update_friction_input(self._desired_lateral_accel, self._actual_lateral_accel)
    if self._friction_in_torque_space is not None:
      # lateral accel one degree of steering wheel is worth at this speed, so the car's friction model can
      # work in steering wheel degrees (where the friction physically is) instead of a fixed lateral accel
      lat_accel_per_steer_deg = abs(VM.calc_curvature(math.radians(1.0), CS.vEgo, 0.0)) * CS.vEgo ** 2
      # the feedforward so far is the torque that holds the requested lateral accel: how hard the steering is loaded
      load_torque = float(self._ff) if self._friction_load_aware else 0.0
      self._ff += self._friction_in_torque_space(friction_input, self._lateral_accel_deadzone, CS.vEgo, CS.aEgo,
                                                 lat_accel_per_steer_deg, self.torque_params, load_torque)
    else:
      self._ff += get_friction_in_torque_space(friction_input, self._lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params)

    self.update_output_torque(CS)
