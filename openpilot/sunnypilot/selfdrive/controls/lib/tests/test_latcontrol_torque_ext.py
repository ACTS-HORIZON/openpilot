"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import numpy as np
import pytest

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque, speed_change_factor
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_deviceMotion
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.test import OpenpilotTestCase


def _make_controller(enhanced=False, nnlc=False, car_name=HONDA.HONDA_CIVIC, friction_speed_aware=True, speed_change_compensation=True,
                     friction_load_aware=True):
  params = Params()
  params.put_bool("EnforceTorqueControl", True, block=True)
  params.put_bool("LateralJerkTorqueController", enhanced, block=True)
  params.put_bool("NeuralNetworkLateralControl", nnlc, block=True)
  params.put_bool("LateralFrictionSpeedAware", friction_speed_aware, block=True)
  params.put_bool("LateralFrictionLoadAware", friction_load_aware, block=True)
  params.put_bool("LateralSpeedChangeCompensation", speed_change_compensation, block=True)

  CarInterface = interfaces[car_name]
  CP = CarInterface.get_non_essential_params(car_name)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
  CI = CarInterface(CP, CP_SP)
  sunnypilot_interfaces.setup_interfaces(CI, params)
  CP_SP = convert_to_capnp(CP_SP)
  VM = VehicleModel(CP)
  controller = LatControlTorque(CP.as_reader(), CP_SP.as_reader(), CI, DT_CTRL)
  return controller, VM, CP


def _make_model_v2():
  model = messaging.new_message('modelV2')
  position = log.XYZTData.new_message()
  position.x = [float(x) for x in 30.0 * np.array(ModelConstants.T_IDXS)]
  model.modelV2.position = position
  orientation = log.XYZTData.new_message()
  orientation.x = [0.0 for _ in ModelConstants.T_IDXS]
  orientation.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.orientation = orientation
  velocity = log.XYZTData.new_message()
  velocity.x = [30.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.velocity = velocity
  acceleration = log.XYZTData.new_message()
  acceleration.x = [0.0 for _ in ModelConstants.T_IDXS]
  acceleration.y = [0.0 for _ in ModelConstants.T_IDXS]
  model.modelV2.acceleration = acceleration
  return model


def _run_update(controller, VM, v_ego=30, desired_curvature=0.5, a_ego=0.0, steering_angle_deg=0.0):
  CS = car.CarState.new_message()
  CS.vEgo = v_ego
  CS.aEgo = a_ego
  CS.steeringAngleDeg = steering_angle_deg
  CS.steeringPressed = False
  lp = generate_deviceMotion()
  pose = Pose.from_device_motion(lp.deviceMotion)
  params = log.VehicleParameters.new_message()
  model_v2 = _make_model_v2().modelV2
  controller.extension.update_model_v2(model_v2)
  controller.extension.update_lateral_lag(0.2)
  return controller.update(True, CS, VM, params, False, desired_curvature, pose, False, 0.2)


class TestLatControlTorqueExt(OpenpilotTestCase):
  def test_init_enhanced_only(self):
    controller, _, _ = _make_controller(enhanced=True, nnlc=False)
    assert controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled  # NNLC disabled

  def test_init_nnlc_only(self):
    controller, _, _ = _make_controller(enhanced=False, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert controller.extension.enabled

  def test_init_neither(self):
    controller, _, _ = _make_controller(enhanced=False, nnlc=False)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_init_both_no_crash(self):
    controller, _, _ = _make_controller(enhanced=True, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_update_enhanced_only(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=False)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_neither(self):
    controller, VM, _ = _make_controller(enhanced=False, nnlc=False)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_both_no_crash(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=True)
    _, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_friction_speed_aware_selection(self):
    # only cars that provide a friction model use it, and only with the toggle on
    controller, _, _ = _make_controller(enhanced=True)
    assert controller.extension._friction_in_torque_space is None
    controller, _, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN)
    assert controller.extension._friction_in_torque_space is not None
    controller, _, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN, friction_speed_aware=False)
    assert controller.extension._friction_in_torque_space is None

  def _gv60_torque(self, friction_speed_aware, friction_load_aware=True, **kwargs):
    controller, VM, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN, friction_speed_aware=friction_speed_aware,
                                         friction_load_aware=friction_load_aware)
    output_torque, _, pid_log = _run_update(controller, VM, **kwargs)
    assert pid_log.active
    return output_torque

  def test_friction_speed_aware_highway_unchanged(self):
    # the speed tables alone change nothing on the highway (the load-aware part is its own toggle)
    for desired_curvature in (1e-5, 1e-4, 1e-3):
      kwargs = dict(v_ego=30, desired_curvature=desired_curvature)
      assert self._gv60_torque(True, False, **kwargs) == self._gv60_torque(False, False, **kwargs)

  def test_friction_speed_aware_steady_crawl_unchanged(self):
    kwargs = dict(v_ego=1.5, desired_curvature=2e-3, a_ego=0.0)
    assert self._gv60_torque(True, **kwargs) == self._gv60_torque(False, **kwargs)

  def test_friction_speed_aware_low_speed_and_launch(self):
    # about 2.5 degrees of steering wheel error: more help at city speed and when pulling away
    for kwargs in (dict(v_ego=8, desired_curvature=8.7e-4), dict(v_ego=1.5, desired_curvature=2e-3, a_ego=1.5)):
      stock = self._gv60_torque(False, **kwargs)
      speed_aware = self._gv60_torque(True, **kwargs)
      assert np.sign(speed_aware) == np.sign(stock)
      assert abs(speed_aware) > abs(stock) + 0.02

  def test_friction_load_aware_straight_unchanged(self):
    # small requests around straight ahead: steering load is below the deadzone, so the toggle changes nothing
    for v in (8.0, 16.5, 30.0):
      for desired_curvature in (-0.15 / v ** 2, 0.02 / v ** 2, 0.25 / v ** 2):
        kwargs = dict(v_ego=v, desired_curvature=desired_curvature)
        assert self._gv60_torque(True, True, **kwargs) == self._gv60_torque(True, False, **kwargs)

  def test_friction_load_aware_corner(self):
    # asking for 1.5 m/s^2 with the wheel well short of it: more compensation in the direction of the request
    for v in (12.0, 16.5, 25.0):
      for sign in (-1.0, 1.0):
        kwargs = dict(v_ego=v, desired_curvature=sign * 1.5 / v ** 2)
        flat = self._gv60_torque(True, False, **kwargs)
        load_aware = self._gv60_torque(True, True, **kwargs)
        assert np.sign(load_aware) == np.sign(flat)
        assert 0.02 < abs(load_aware) - abs(flat) < 0.081

  def test_friction_load_aware_needs_speed_aware(self):
    kwargs = dict(v_ego=16.5, desired_curvature=1.5 / 16.5 ** 2)
    assert self._gv60_torque(False, True, **kwargs) == self._gv60_torque(False, False, **kwargs)

  def test_speed_change_factor(self):
    # same curvature at a different speed needs lateral accel scaled by the speed ratio squared
    assert speed_change_factor(20.0, 20.0) == 1.0
    assert speed_change_factor(20.0, 22.0) == pytest.approx((22.0 / 20.0) ** 2)
    assert speed_change_factor(22.0, 20.0) == pytest.approx((20.0 / 22.0) ** 2)
    # bounded, and off at low speed
    assert speed_change_factor(10.0, 20.0) == pytest.approx(1.3)
    assert speed_change_factor(20.0, 10.0) == pytest.approx(0.75)
    assert speed_change_factor(2.0, 4.0) == 1.0
    assert speed_change_factor(0.0, 3.0) == 1.0

  def _coast_through_turn(self, speed_change_compensation, accel, v0=18.0, curvature=5e-3, seconds=3.0):
    # hold the wheel exactly on the requested curvature while the speed changes; the controller should see no error
    controller, VM, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN, friction_speed_aware=False,
                                         speed_change_compensation=speed_change_compensation)
    errors = []
    v = v0
    for _ in range(int(seconds / DT_CTRL)):
      # sunnypilot convention in this controller: measured curvature = -VM.calc_curvature(angle)
      angle = -np.degrees(VM.get_steer_from_curvature(curvature, v, 0.0))
      _, _, pid_log = _run_update(controller, VM, v_ego=v, desired_curvature=curvature, a_ego=accel, steering_angle_deg=float(angle))
      errors.append(pid_log.desiredLateralAccel - pid_log.actualLateralAccel)
      v += accel * DT_CTRL
    return np.array(errors[int(1.0 / DT_CTRL):])

  def test_speed_change_compensation_removes_false_error(self):
    for accel in (-2.0, 2.5):
      stale = self._coast_through_turn(False, accel)
      fixed = self._coast_through_turn(True, accel)
      # without it the controller believes it is off by several percent of the request, in the direction that
      # makes the car run wide when accelerating and tighten when slowing
      assert np.all(np.sign(stale) == -np.sign(accel))
      assert np.min(np.abs(stale)) > 0.03
      assert np.max(np.abs(fixed)) < 0.005

  def test_speed_change_compensation_steady_speed_unchanged(self):
    for v in (10.0, 20.0, 30.0):
      on = self._coast_through_turn(True, 0.0, v0=v, seconds=1.5)
      off = self._coast_through_turn(False, 0.0, v0=v, seconds=1.5)
      assert np.array_equal(on, off)

  def test_low_speed_gain_bounded(self):
    for kwargs in ({"nnlc": True}, {"enhanced": True}):
      controller, VM, _ = _make_controller(**kwargs)
      one_degree = -VM.calc_curvature(math.radians(1.0), 2.0, 0.0)
      output_torque, _, _ = _run_update(controller, VM, v_ego=2.0, desired_curvature=one_degree)
      assert controller.extension._nnlc_enabled or controller.extension._jerk_aware_enabled
      assert controller.extension._pid is not controller.pid
      assert abs(output_torque) < 0.3, kwargs
