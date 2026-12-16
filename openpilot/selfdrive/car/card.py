#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp

from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.car.hyundai_precond import PrecondRequester
from openpilot.sunnypilot.selfdrive.car.hyundai_park_probe import ParkProbe
from openpilot.sunnypilot.selfdrive.car.hyundai_park_startup_check import RUNNING as STARTUP_RUNNING, StartupCheck
from openpilot.sunnypilot.selfdrive.car.hyundai_park_condition_hunt import ConditionHunt
from openpilot.sunnypilot.selfdrive.car.hyundai_park_ign_disable import IgnDisable, arm_is_fresh, set_mux_with_timeout

REPLAY = "REPLAY" in os.environ


def wall_time() -> float:
  """horizonpilot: wall clock on purpose, the parking unit arm must survive a power cycle."""
  return time.time()  # noqa: TID251


EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def hunt_can_recv():
  """horizonpilot TEST: the Condition Hunt thread's own CAN reader (card's socket stays card's)."""
  sock = messaging.sub_sock('can', timeout=20)
  def recv():
    return [[(m.address, m.dat, m.src) for m in can.can] for can in messaging.drain_sock(sock, wait_for_one=True)]
  return recv


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = self.params.get("CarParamsCache")
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)

    # horizonpilot: battery preconditioning request, driven by the HyundaiPrecondCmd param
    self.precond = PrecondRequester(self.CP, self.CP_SP)
    self.precond_cmd: str | None = None
    self.precond_status_last_put = 0.
    self.params.remove("HyundaiPrecondStatus")

    # horizonpilot TEST: parked-only parking-assist steering probe (UDS + 0x165 / 0x16A), driven by HyundaiParkProbeCmd
    self.park_probe = ParkProbe(self.CP, self.CP_SP)
    self.park_probe_cmd: tuple[str, str | None] | None = None
    self.park_probe_status_last_put = 0.
    self.params.remove("HyundaiParkProbeStatus")
    self.params.remove("HyundaiParkProbeObd")
    self.park_probe_obd_put: bool | None = None
    # horizonpilot TEST: startup-style check of the parking unit, in the startup query's ELM327 / OBD mode
    self.startup_check = StartupCheck(self.park_probe.available, self.park_probe.bus)
    self.startup_status_last_put = 0.
    self.params.remove("HyundaiParkStartupStatus")
    self.params.remove("HyundaiParkProbeElm")
    self.startup_elm_put: bool | None = None
    # horizonpilot TEST: Condition Hunt (session sweep / DIDs / 28 forms on the parking unit), own thread
    self.hunt = ConditionHunt(self.park_probe.available, self.park_probe.bus)
    self.hunt_status_last_put = 0.

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)
    self.precond.update_can(can_list)
    self.park_probe.update_can(can_list)
    self.startup_check.update_can(can_list)

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    CS_SP = convert_to_capnp(CS_SP)
    self.park_probe.update_state(CS)
    self.startup_check.update_state(CS)
    self.hunt.update_state(CS)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)
    # horizonpilot TEST: bus 0 health for the parking probe's reach test (stops on transmit errors / bus-off)
    if self.park_probe.available and self.sm.updated['pandaStates'] and len(self.sm['pandaStates']):
      can0 = self.sm['pandaStates'][0].canState0
      self.park_probe.update_bus0(can0.transmitErrorCnt, can0.busOffCnt)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev:
      # horizonpilot TEST: armed parking unit disable, at the Ioniq 6 patch's spot (still ELM327 mode, before READY)
      self.park_ign_disable(CS)
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
      # signal pandad to switch to car safety mode
      self.params.put_bool("ControlsReady", True)

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.last_actuators_output, can_sends = self.CI.apply(CC, CC_SP, now_nanos)

      # horizonpilot: battery preconditioning request burst
      precond_cmd, self.precond_cmd = self.precond_cmd, None
      if precond_cmd is not None:
        accepted = self.precond.command(precond_cmd, now_nanos)
        cloudlog.event("precond command", cmd=precond_cmd, accepted=accepted, available=self.precond.available)
      can_sends = can_sends + self.precond.update(now_nanos)

      # horizonpilot TEST: parking-assist steering probe (UDS frames, then 0x165 / 0x16A at 50 Hz while sending)
      park_probe_cmd, self.park_probe_cmd = self.park_probe_cmd, None
      if park_probe_cmd is not None:
        probe_running = self.park_probe.phase in ("diag", "check", "sending", "winding_down", "holding")
        startup_running = self.startup_check.phase in STARTUP_RUNNING
        hunt_running = self.hunt.phase == "running"
        if park_probe_cmd[0] == "stop":
          self.startup_check.command("stop", now_nanos)
          self.hunt.command("stop", hunt_can_recv)
          accepted = self.park_probe.command("stop", now_nanos, park_probe_cmd[1])
        elif park_probe_cmd[0] in ("hunt", "didscan"):
          accepted = not probe_running and not startup_running and self.hunt.command(park_probe_cmd[0], hunt_can_recv)
          self.hunt.changed = True
        elif park_probe_cmd[0] == "startup":
          accepted = not probe_running and not hunt_running and self.startup_check.command("startup", now_nanos)
          self.startup_check.changed = True
        else:
          accepted = not startup_running and not hunt_running and self.park_probe.command(park_probe_cmd[0], now_nanos, park_probe_cmd[1])
        cloudlog.event("park probe command", cmd=park_probe_cmd[0], diag=park_probe_cmd[1], accepted=accepted,
                       available=self.park_probe.available, status=self.park_probe.status())
        self.park_probe.changed = True
      can_sends = can_sends + self.park_probe.update(now_nanos) + self.startup_check.update(now_nanos) + self.hunt.pop_sends()
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def park_ign_disable(self, CS) -> None:
    """One shot, armed from Settings > Vehicle (HyundaiParkIgnArm). See hyundai_park_ign_disable.py."""
    if not self.park_probe.available:
      return
    arm = self.params.get("HyundaiParkIgnArm")
    if arm is None:
      return
    self.params.remove("HyundaiParkIgnArm")
    if not arm_is_fresh(arm, wall_time()):
      cloudlog.warning(f"park ign disable: stale arm {arm}, ignored")
      return
    can_recv, can_send = self.can_callbacks
    try:
      res = IgnDisable(can_recv, can_send, set_mux_with_timeout(self.params), self.park_probe.bus).run(CS.gearShifter, CS.vEgo)
    except Exception as e:
      cloudlog.exception("park ign disable failed")
      res = {"ran": True, "holding": False, "verdict": f"error: {e}", "steps": [], "replies": []}
      set_mux_with_timeout(self.params)(False, 2.0)
    res["when"] = int(wall_time())
    self.params.put("HyundaiParkIgnStatus", res)
    cloudlog.event("park ign disable", **res)
    if res["holding"]:
      self.park_probe.hold(int(time.monotonic() * 1e9))

  def step(self):
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def params_thread(self, evt):
    while not evt.is_set():
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()

      # horizonpilot: one-shot preconditioning command, consumed here; status for the UI, on change or 1 Hz while active
      if self.precond.available:
        precond_cmd = self.params.get("HyundaiPrecondCmd")
        if precond_cmd:
          self.params.remove("HyundaiPrecondCmd")
          self.precond_cmd = precond_cmd.strip().lower()

        now = time.monotonic()
        active = self.precond.phase in ("requesting", "preparing", "on")
        if self.precond.changed or (active and now - self.precond_status_last_put > 1.0):
          self.params.put("HyundaiPrecondStatus", self.precond.status(int(now * 1e9)))
          self.precond_status_last_put = now

      # horizonpilot TEST: park probe command and status, on change or 4 Hz while running
      if self.park_probe.available:
        probe_cmd = self.params.get("HyundaiParkProbeCmd")
        if probe_cmd:
          self.params.remove("HyundaiParkProbeCmd")
          self.park_probe_cmd = (probe_cmd.strip().lower(), self.params.get("HyundaiParkProbeDiag"))

        # bus 1 on the OBD port for the parking unit's diagnostics: we ask, pandad switches and confirms
        want_obd = self.park_probe.want_obd
        if want_obd != self.park_probe_obd_put:
          self.params.put_bool("HyundaiParkProbeObd", want_obd)
          self.park_probe_obd_put = want_obd
        obd_on = self.params.get_bool("HyundaiParkProbeObdOn")
        if obd_on != self.park_probe.obd_on:
          self.park_probe.obd_on = obd_on
          self.park_probe.changed = True

        # startup-style check: card asks for the ELM327 / OBD mode, pandad switches and confirms
        want_elm = self.startup_check.want_elm or self.hunt.want_elm
        if want_elm != self.startup_elm_put:
          self.params.put_bool("HyundaiParkProbeElm", want_elm)
          self.startup_elm_put = want_elm
        elm_on = self.params.get_bool("HyundaiParkProbeElmOn")
        if elm_on != self.startup_check.elm_on:
          self.startup_check.elm_on = elm_on
          self.startup_check.changed = True
        self.hunt.elm_on = elm_on

        now = time.monotonic()
        startup_running = self.startup_check.phase in STARTUP_RUNNING
        if self.startup_check.changed or (startup_running and now - self.startup_status_last_put > 0.25) or \
           now - self.startup_status_last_put > 2.0:
          changed = self.startup_check.changed
          st = self.startup_check.status()
          self.params.put("HyundaiParkStartupStatus", st)
          if startup_running or changed:
            cloudlog.event("park startup check status", **st)
          self.startup_status_last_put = now

        hunt_running = self.hunt.phase == "running"
        if self.hunt.changed or (hunt_running and now - self.hunt_status_last_put > 0.5):
          st = self.hunt.status()
          self.params.put("HyundaiParkHuntStatus", st)
          if not hunt_running and st["phase"] in ("done", "aborted"):
            cloudlog.event("park condition hunt", **st)
          self.hunt_status_last_put = now

        running = self.park_probe.phase in ("diag", "check", "sending", "winding_down", "holding")
        if self.park_probe.changed or (running and now - self.park_probe_status_last_put > 0.25) or \
           now - self.park_probe_status_last_put > 2.0:
          st = self.park_probe.status()
          self.params.put("HyundaiParkProbeStatus", st)
          if running or st["phase"] in ("done", "checked", "aborted"):
            cloudlog.event("park probe status", **st)
          self.park_probe_status_last_put = now

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
