"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.vehicle_model import VehicleModel
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_deviceMotion
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.test import OpenpilotTestCase


def _make_controller(enhanced=False, nnlc=False, car_name=HONDA.HONDA_CIVIC, friction_speed_aware=True):
  params = Params()
  params.put_bool("EnforceTorqueControl", True, block=True)
  params.put_bool("LateralJerkTorqueController", enhanced, block=True)
  params.put_bool("NeuralNetworkLateralControl", nnlc, block=True)
  params.put_bool("LateralFrictionSpeedAware", friction_speed_aware, block=True)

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


def _run_update(controller, VM, v_ego=30, desired_curvature=0.5, a_ego=0.0):
  CS = car.CarState.new_message()
  CS.vEgo = v_ego
  CS.aEgo = a_ego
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
    controller, VM, _ = _make_controller(enhanced=True, nnlc=False)
    assert controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled  # NNLC disabled

  def test_init_nnlc_only(self):
    controller, VM, _ = _make_controller(enhanced=False, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert controller.extension.enabled

  def test_init_neither(self):
    controller, VM, _ = _make_controller(enhanced=False, nnlc=False)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_init_both_no_crash(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=True)
    assert not controller.extension._jerk_aware_enabled
    assert not controller.extension.enabled

  def test_update_enhanced_only(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=False)
    output_torque, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_neither(self):
    controller, VM, _ = _make_controller(enhanced=False, nnlc=False)
    output_torque, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_update_both_no_crash(self):
    controller, VM, _ = _make_controller(enhanced=True, nnlc=True)
    output_torque, _, pid_log = _run_update(controller, VM)
    assert pid_log.active

  def test_friction_speed_aware_selection(self):
    # only cars that provide a friction model use it, and only with the toggle on
    controller, _, _ = _make_controller(enhanced=True)
    assert controller.extension._friction_in_torque_space is None
    controller, _, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN)
    assert controller.extension._friction_in_torque_space is not None
    controller, _, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN, friction_speed_aware=False)
    assert controller.extension._friction_in_torque_space is None

  def _gv60_torque(self, friction_speed_aware, **kwargs):
    controller, VM, _ = _make_controller(enhanced=True, car_name=HYUNDAI.GENESIS_GV60_EV_1ST_GEN, friction_speed_aware=friction_speed_aware)
    output_torque, _, pid_log = _run_update(controller, VM, **kwargs)
    assert pid_log.active
    return output_torque

  def test_friction_speed_aware_highway_unchanged(self):
    for desired_curvature in (1e-5, 1e-4, 1e-3):
      kwargs = dict(v_ego=30, desired_curvature=desired_curvature)
      assert self._gv60_torque(True, **kwargs) == self._gv60_torque(False, **kwargs)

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
