"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, dual_button_item_sp, multiple_button_item_sp, simple_button_item_sp, toggle_item_sp
from opendbc.car.hyundai.values import CAR, UNSUPPORTED_LONGITUDINAL_CAR


def wall_time() -> float:
  """horizonpilot: wall clock on purpose, the parking unit arm must survive a power cycle."""
  return time.time()  # noqa: TID251


class HyundaiSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.alpha_long_available = False

    tuning_texts = [tr("Off"), tr("Dynamic"), tr("Predictive")]
    self.longitudinal_tuning_item = multiple_button_item_sp(tr("Custom Longitudinal Tuning"), "", tuning_texts,
                                                            button_width=300, callback=self._on_tuning_selected,
                                                            param="HyundaiLongitudinalTuning", inline=False)
    # horizonpilot: battery preconditioning test (GV60). card sends the request and writes HyundaiPrecondStatus
    self.precond_available = False
    self.precond_status: dict | None = None
    self.precond_frame_format: dict | None = None
    self.precond_status_read_t = 0.
    self.precond_status_item = ListItemSP(title=lambda: tr("Battery Preconditioning"), description=self._precond_description)
    self.precond_status_item.set_right_value(self._precond_right_value)
    self.precond_buttons = dual_button_item_sp(
      left_text=lambda: tr("Start"),
      left_callback=lambda: self._precond_command("start"),
      right_text=lambda: tr("Cancel"),
      right_callback=lambda: self._precond_command("cancel"),
    )

    self.precond_classic_item = toggle_item_sp(
      title=lambda: tr("Send Request as Classic CAN"),
      description=self._precond_classic_description,
      callback=lambda state: ui_state.params.put_bool("HyundaiPrecondClassicCan", state),
    )

    # horizonpilot TEST: parked-only parking-assist steering probe (0x165 / 0x16A). card runs it, writes HyundaiParkProbeStatus
    self.probe_status: dict | None = None
    self.probe_diag = ""
    self.probe_status_item = ListItemSP(title=lambda: tr("Parking Steering Probe (parked test)"), description=self._probe_description)
    self.probe_status_item.set_right_value(self._probe_right_value)
    self.probe_buttons = dual_button_item_sp(
      left_text=lambda: tr("Quiet Check Only"),
      left_callback=lambda: self._probe_command("check"),
      right_text=lambda: tr("Full Test"),
      right_callback=lambda: self._probe_command("start"),
    )
    self.probe_stop = simple_button_item_sp(lambda: tr("Stop"), callback=lambda: self._probe_command("stop"))

    # horizonpilot TEST: startup-style check of the parking unit, in the startup query's OBD mode. Writes HyundaiParkStartupStatus
    self.startup_status: dict | None = None
    self.startup_status_item = ListItemSP(title=lambda: tr("Startup-style Check (parking unit)"), description=self._startup_description)
    self.startup_status_item.set_right_value(self._startup_right_value)
    self.startup_button = simple_button_item_sp(lambda: tr("Startup-style Check"), callback=lambda: self._probe_command("startup"),
                                                button_width=500)

    # horizonpilot TEST: arm-for-next-start disable of the parking unit (card runs it once at the next start)
    self.ign_arm: int | None = None
    self.ign_status: dict | None = None
    self.ign_status_item = ListItemSP(title=lambda: tr("Arm for Next Start (parking unit)"), description=self._ign_description)
    self.ign_status_item.set_right_value(self._ign_right_value)
    self.ign_buttons = dual_button_item_sp(
      left_text=lambda: tr("Arm for next start"),
      left_callback=self._ign_arm,
      right_text=lambda: tr("Disarm"),
      right_callback=self._ign_disarm,
    )

    # horizonpilot TEST: Condition Hunt on the parking unit (sessions, IDs, every 28 form, gateway check). Writes HyundaiParkHuntStatus
    self.hunt_status: dict | None = None
    self.hunt_status_item = ListItemSP(title=lambda: tr("Condition Hunt (parking unit)"), description=self._hunt_description)
    self.hunt_status_item.set_right_value(self._hunt_right_value)
    self.hunt_button = simple_button_item_sp(lambda: tr("Hunt"), callback=lambda: self._probe_command("hunt"), button_width=500)

    # horizonpilot TEST: bus-0 reach test (parking handshake on bus 0, parking unit left running). Same card probe, mode "reach"
    self.reach_status_item = ListItemSP(title=lambda: tr("Bus-0 Reach Test (parked)"), description=self._reach_description)
    self.reach_status_item.set_right_value(self._reach_right_value)
    self.reach_button = simple_button_item_sp(lambda: tr("Reach Test"), callback=lambda: self._probe_command("reach"), button_width=500)

    # horizonpilot TEST: Angle Test (handshake + hold + +-5 deg on bus 0, parking unit left running). Same card probe, mode "angle"
    self.angle_status_item = ListItemSP(title=lambda: tr("Angle Test (parked, unit running)"), description=self._angle_description)
    self.angle_status_item.set_right_value(self._angle_right_value)
    self.angle_button = simple_button_item_sp(lambda: tr("Angle Test"), callback=lambda: self._probe_command("angle"), button_width=500)

    # horizonpilot TEST: DID Read Scan: 22 only (read), EPS + parking unit, through the OBD port. Hunt thread, mode "didscan"
    self.scan_status_item = ListItemSP(title=lambda: tr("DID Read Scan (EPS, read only)"), description=self._scan_description)
    self.scan_status_item.set_right_value(self._scan_right_value)
    self.scan_button = simple_button_item_sp(lambda: tr("Read Scan"), callback=lambda: self._probe_command("didscan"), button_width=500)

    # horizonpilot TEST: Reset Test (try 4): 10 03 + 11 01 to the parking unit, compressed angle test while it reboots
    self.reset_status_item = ListItemSP(title=lambda: tr("Reset Test (parked, unit rebooted)"), description=self._reset_description)
    self.reset_status_item.set_right_value(lambda: self._angle_right_value("reset"))
    self.reset_button = simple_button_item_sp(lambda: tr("Reset Test"), callback=lambda: self._probe_command("reset"), button_width=500)

    self.items = [self.longitudinal_tuning_item, self.scan_status_item, self.scan_button, self.reset_status_item, self.reset_button,
                  self.angle_status_item, self.angle_button, self.reach_status_item, self.reach_button,
                  self.hunt_status_item, self.hunt_button, self.ign_status_item, self.ign_buttons,
                  self.probe_status_item, self.probe_buttons, self.probe_stop,
                  self.startup_status_item, self.startup_button,
                  self.precond_status_item, self.precond_buttons, self.precond_classic_item]

  def _scan_right_value(self) -> str:
    st = self.hunt_status
    if st is None or st.get("mode") != "didscan":
      return ""
    if st.get("phase") == "running":
      sc = st.get("scan") or {}
      return tr("{} / {}").format(sc.get("done", 0), sc.get("total", 0))
    return {"done": tr("Done"), "aborted": tr("Stopped"), "refused": tr("Not started")}.get(st.get("phase"), "")

  def _scan_description(self) -> str:
    lines = [tr("Car in P, READY, parked. Read only: sends only 22 (read data by ID) through the OBD port, no session " +
                "change, nothing written. Reads the EPS (0x7D4) IDs F100-F1FF, then the parking unit's, then every other " +
                "EPS ID 0000-FFFF (about 25 min). Stop any time; what it found stays. An openpilot alert may show while " +
                "it runs. Screenshot when it stops (scroll for the list).")]
    st = self.hunt_status
    if st is None or st.get("mode") != "didscan":
      return "\n".join(lines)
    sc = st.get("scan") or {}
    if st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    if st.get("verdict"):
      lines.append(tr("VERDICT: {}").format(st.get("verdict")))
    if sc:
      lines.append(tr("Step {}   at {}   {} / {} asked   {}/s").format(sc.get("step"), sc.get("did"), sc.get("done"),
                                                                       sc.get("total"), sc.get("rate")))
      lines.append(tr("Readable {}   refused {}   not there {}   no reply {}").format(
        sc.get("readable"), sc.get("refused"), sc.get("absent"), sc.get("noreply")))
    pos = st.get("positives") or []
    if pos:
      lines.append(tr("READABLE ({}):").format(len(pos)))
      lines += pos
    locked = st.get("locked") or []
    if locked:
      lines.append(tr("EXIST BUT REFUSED ({}):").format(len(locked)))
      lines += locked
    return "\n".join(lines)

  def _hunt_right_value(self) -> str:
    st = self.hunt_status
    if st is None or st.get("mode") == "didscan":
      return ""
    return {"running": tr("Running"), "done": tr("Done"), "aborted": tr("Stopped"), "refused": tr("Not started")}.get(st.get("phase"), "")

  def _hunt_description(self) -> str:
    lines = [tr("Car in P, parked. No steering frames. Looks for the condition behind the parking unit's F3: talks to it " +
                "straight on bus 0 and bus 2 (around the gateway), reads its part numbers, versions and stored faults, " +
                "tries every form of 28 in the extended session, and sweeps the factory sessions (10 04, 10 40-7E, never " +
                "10 02), trying 28 in each one that exists, pings 0x730 (read only), then checks whether the gateway passes 28 " +
                "at all with a harmless 28 00 01 to the rear corner radar, via the OBD port and on bus 0 (a blind-spot warning may show " +
                "until the car restarts). Ends with 10 01 to everything it touched. About 30 s; " +
                "an openpilot alert may show while it runs. Run Hunt once as is, then hold the parking sensor button " +
                "until Parking Collision-avoidance Assist turns off and run it again. " +
                "Screenshot when it says Done (scroll for the full list).")]
    st = self.hunt_status
    if st is None or st.get("mode") == "didscan":
      return "\n".join(lines)
    if st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    if st.get("verdict"):
      lines.append(tr("VERDICT: {}").format(st.get("verdict")))
    lines.append(tr("Mode: {}   time {} s   startup mode {}").format(st.get("mode"), st.get("t"),
                                                                        tr("on") if st.get("elm_on") else tr("off")))
    lines += st.get("lines") or []
    return "\n".join(lines)

  def _reach_right_value(self) -> str:
    st = self.probe_status
    if st is None or st.get("mode") != "reach":
      return ""
    phase = st.get("phase")
    if phase == "done" and (st.get("verdict") or "").startswith("REACHED"):
      return tr("Reached")
    if phase == "done":
      return tr("No reaction")
    return {"check": tr("Watching"), "sending": tr("Sending"), "winding_down": tr("Ending"),
            "aborted": tr("Stopped"), "refused": tr("Not started")}.get(phase, "")

  def _angle_right_value(self, mode: str = "angle") -> str:
    st = self.probe_status
    if st is None or st.get("mode") != mode:
      return ""
    verdict = (st.get("verdict") or "").split(":", maxsplit=1)[0]
    if verdict:
      return {"STEERED": tr("Steered"), "PARTLY": tr("Partly"), "HELD, NO MOVE": tr("No move"), "DROPPED": tr("Dropped"),
              "NOT ACTIVE": tr("Not active"), "EPS ABORTED": tr("EPS aborted"), "NO RESET": tr("No reset"),
              "RESET REFUSED": tr("Refused")}.get(verdict, tr("Stopped"))
    return {"diag": tr("Resetting"), "check": tr("Watching"), "sending": tr("Sending"), "winding_down": tr("Ending"),
            "aborted": tr("Stopped"), "refused": tr("Not started")}.get(st.get("phase"), "")

  def _reset_description(self) -> str:
    lines = [tr("Car in P, foot on the brake, hands OFF, wheel within 5 deg of center. Try 4. Resets the parking unit " +
                "(10 03 then 11 01 through the OBD port) so its own frames stop, and the moment they stop sends our parking " +
                "frames on bus 0 for about 4 s: ready, handshake, active, +5 deg, back, -5 deg, back. THE WHEEL WILL TURN by " +
                "itself, up to 5 deg each way: keep hands and knees clear. Stops if the EPS doesn't go active or drops out, " +
                "the wheel goes more than 8 deg from the start, you touch the wheel, leave P, or bus errors. The parking " +
                "sensors and cluster parking display may drop out or show a warning while the unit reboots; a car " +
                "restart clears it. Screenshot when it shows a result.")]
    st = self.probe_status
    if st is None:
      lines.append(tr("Turn the car on and wait for onroad.") if ui_state.is_offroad() else tr("Waiting for car..."))
      return "\n".join(lines)
    if st.get("mode") != "reset":
      lines.append(tr("EPS parking mode now: {}   parking frames from the car, last 1 s: {}").format(
        st.get("eps_b5") or "--", st.get("car_frames_1s")))
      return "\n".join(lines)
    lines += self._spas_lines(st)
    lines.append(tr("Reset: 11 01 {}   unit quiet {} s after it   its frames back at {} s ({})").format(
      st.get("reset_reply") or tr("no answer"), st.get("quiet_t"), st.get("back_t"), st.get("back_frame") or "--"))
    lines += self._eps_lines(st)
    lines += [tr("Diag: {}").format(d) for d in st.get("diag_log") or []]
    return "\n".join(lines)

  def _eps_lines(self, st: dict) -> list[str]:
    return [
      tr("EPS first 4 at {} s, first 5 at {} s; at 4 for {}% of the handshake, fell back {} time(s)").format(
        st.get("eps_t4"), st.get("eps_t5"), st.get("hs_at4_pct"), st.get("hs_drops")),
      tr("0x0F5 b24 at 05 in {} of {} frames while we asked 4/5").format(st.get("f5_on"), st.get("f5_n")),
      tr("Brake side: {}").format("; ".join(st.get("brake_changes") or []) or tr("no change")),
      tr("Wheel vs start while asking: furthest left +{}  furthest right {} deg (asked +5 / -5)").format(
        st.get("angle_max"), st.get("angle_min")),
    ]

  def _angle_description(self) -> str:
    lines = [tr("Car in P, foot on the brake, hands OFF, wheel within 5 deg of center. Leaves the parking unit running " +
                "(no diagnostics) and sends our parking frames on bus 0 for about 11 s: ready, handshake held 1 s, then active at " +
                "the angle the wheel is at, then +5 deg, back, -5 deg, back. THE WHEEL WILL TURN by itself, up to 5 deg " +
                "each way: keep hands and knees clear. Stops if the EPS doesn't go active or drops out, the wheel goes more " +
                "than 8 deg from the start, you touch the wheel, leave P, or bus errors. The cluster's parking display may " +
                "flash and the right turn signal blinks (the real unit asks for it too). Try 3: holds the handshake 1 s and " +
                "reports which frames the steering saw and whether the brake side joined. " +
                "Screenshot when it shows a result. A car restart clears anything odd.")]
    st = self.probe_status
    if st is None:
      lines.append(tr("Turn the car on and wait for onroad.") if ui_state.is_offroad() else tr("Waiting for car..."))
      return "\n".join(lines)
    if st.get("mode") != "angle":
      lines.append(tr("EPS parking mode now: {}   parking frames from the car, last 1 s: {}").format(
        st.get("eps_b5") or "--", st.get("car_frames_1s")))
      return "\n".join(lines)
    lines += self._spas_lines(st)
    lines += self._eps_lines(st)
    return "\n".join(lines)

  def _spas_lines(self, st: dict) -> list[str]:
    lines = []
    if st.get("verdict"):
      lines.append(tr("VERDICT: {}").format(st.get("verdict")))
    if st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    if st.get("phase") in ("sending", "winding_down"):
      lines.append(tr("{} s  {}  state {}  request {} deg").format(st.get("t"), st.get("step"), st.get("state"), st.get("req")))
    lines.append(tr("EPS parking mode: start {}  now {}").format(st.get("reach_b5") or "--", st.get("eps_b5") or "--"))
    for c in st.get("eps_changes") or []:
      lines.append("  " + c)
    lines.append(tr("Sent (panda confirmed): 0x165 {}  0x16A {}   right after the car's frame: {}  on our own clock: {}").format(
      st.get("tx_spas1"), st.get("tx_spas2"), st.get("lead_sent"), st.get("own_sent")))
    lines.append(tr("Parking frames from the car, last 1 s: {} (before {})").format(st.get("car_frames_1s"), st.get("car_frames_before")))
    if st.get("car_165_changes"):
      lines.append(tr("Car's own 0x165 changed: {}").format("; ".join(st.get("car_165_changes"))))
    lines.append(tr("Wheel now {} deg (start {}), biggest move {} deg, driver torque {}").format(
      st.get("angle"), st.get("start_angle"), st.get("max_move"), st.get("torque")))
    lines.append(tr("Bus 0 transmit errors: now {}  highest {}").format(st.get("bus0_tec"), st.get("bus0_tec_max")))
    if st.get("phase") in ("sending", "done") and not st.get("tx_spas1") and (st.get("t") or 0) > 1.0:
      lines.append(tr("WARNING: nothing transmitted. Panda blocked it or has old firmware."))
    return lines

  def _reach_description(self) -> str:
    lines = [tr("Car in P, foot on the brake, hands OFF, wheel within 5 deg of center. Leaves the parking unit running " +
                "(no diagnostics) and sends a parking handshake on bus 0 for about 6 s: ready, then 3 -> 4 -> 5 twice, " +
                "asking for the angle the wheel is already at, so nothing should move. Watches the EPS's own parking " +
                "mode (0x0EA b5, normally 0x43). If it changes at all, our bus-0 frames reach the steering and the test " +
                "stops at once. Touching the wheel, leaving P or bus errors stop it. Screenshot when it says Reached, " +
                "No reaction or Stopped. A car restart clears anything odd.")]
    st = self.probe_status
    if st is None:
      lines.append(tr("Turn the car on and wait for onroad.") if ui_state.is_offroad() else tr("Waiting for car..."))
      return "\n".join(lines)
    if st.get("mode") != "reach":
      lines.append(tr("EPS parking mode now: {}   parking frames from the car, last 1 s: {}").format(
        st.get("eps_b5") or "--", st.get("car_frames_1s")))
      return "\n".join(lines)
    if st.get("verdict"):
      lines.append(tr("VERDICT: {}").format(st.get("verdict")))
    if st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    if st.get("phase") in ("sending", "winding_down"):
      lines.append(tr("{} s  {}  state {}  request {} deg").format(st.get("t"), st.get("step"), st.get("state"), st.get("req")))
    lines.append(tr("EPS parking mode: start {}  now {}").format(st.get("reach_b5") or "--", st.get("eps_b5") or "--"))
    for c in st.get("eps_changes") or []:
      lines.append("  " + c)
    lines.append(tr("Sent (panda confirmed): 0x165 {}  0x16A {}   right after the car's frame: {}  on our own clock: {}").format(
      st.get("tx_spas1"), st.get("tx_spas2"), st.get("lead_sent"), st.get("own_sent")))
    lines.append(tr("Parking frames from the car, last 1 s: {} (before {})").format(st.get("car_frames_1s"), st.get("car_frames_before")))
    if st.get("car_165_changes"):
      lines.append(tr("Car's own 0x165 changed: {}").format("; ".join(st.get("car_165_changes"))))
    lines.append(tr("Wheel now {} deg (start {}), biggest move {} deg, driver torque {}").format(
      st.get("angle"), st.get("start_angle"), st.get("max_move"), st.get("torque")))
    lines.append(tr("Bus 0 transmit errors: now {}  highest {}").format(st.get("bus0_tec"), st.get("bus0_tec_max")))
    if st.get("phase") in ("sending", "done") and not st.get("tx_spas1") and (st.get("t") or 0) > 1.0:
      lines.append(tr("WARNING: nothing transmitted. Panda blocked it or has old firmware."))
    return "\n".join(lines)

  def _ign_arm(self):
    ui_state.params.put("HyundaiParkIgnArm", int(wall_time()))
    self.precond_status_read_t = 0.

  def _ign_disarm(self):
    ui_state.params.remove("HyundaiParkIgnArm")
    self.precond_status_read_t = 0.

  def _ign_right_value(self) -> str:
    if self.ign_arm:
      return tr("Armed")
    if self.probe_status is not None and self.probe_status.get("phase") == "holding":
      return tr("Holding")
    st = self.ign_status
    if st is None:
      return ""
    if st.get("holding"):
      return tr("Worked")
    return tr("Refused") if st.get("ran") else tr("Not run")

  def _ign_description(self) -> str:
    lines = [tr("Sends the Ioniq 6 disable (10 03, then 28 03 01) to the parking unit once, right after the NEXT car " +
                "start, before READY, the way the Ioniq 6 patch did. No steering frames. 1. Press Arm (car in P). " +
                "2. Car fully off, wait for the comma to go offroad. 3. Power on WITHOUT the brake (ON, not READY), " +
                "wait for onroad, open this screen. If it worked, the parking unit is held quiet: then brake + start " +
                "for READY, wheel centered, hands off, and press Full Test below. Parking sensors stay off until the " +
                "test ends or the car restarts.")]
    if self.ign_arm:
      lines.append(tr("ARMED: runs on the next start."))
    probe = self.probe_status
    if probe is not None and probe.get("phase") == "holding":
      lines.append(tr("HOLDING: parking unit quiet for {} s, 0x165 from it last 1 s: {}, OBD port {}").format(
        probe.get("hold_s"), probe.get("car_frames_1s"), tr("on") if probe.get("obd_on") else tr("off")))
      if probe.get("reason"):
        lines.append(probe.get("reason"))
    st = self.ign_status
    if st is not None:
      when = time.strftime("%b %d %H:%M", time.localtime(st.get("when", 0))) if st.get("when") else "?"
      lines.append(tr("Last run {}: {}").format(when, st.get("verdict") or "--"))
      lines.append(tr("0x165 before: {}").format(st.get("baseline_165")))
      for i, step in enumerate(st.get("steps") or []):
        lines.append(f"{i + 1}. {step}")
      lines.append(tr("Every reply from 0x7B9: {}").format("; ".join(st.get("replies") or []) or tr("none")))
    return "\n".join(lines)

  def _probe_command(self, cmd: str):
    ui_state.params.put("HyundaiParkProbeCmd", cmd)
    self.precond_status_read_t = 0.  # refresh right away

  def _probe_right_value(self) -> str:
    st = self.probe_status
    if st is None:
      return ""
    return {"idle": tr("Ready"), "holding": tr("Held quiet"), "diag": tr("Quieting"), "check": tr("Checking"), "sending": tr("Sending"),
            "winding_down": tr("Ending"), "done": tr("Done"), "checked": tr("Checked"),
            "aborted": tr("Stopped"), "refused": tr("Not started")}.get(st.get("phase"), "")

  def _probe_description(self) -> str:
    st = self.probe_status
    if st is None:
      if ui_state.is_offroad():
        return tr("Turn the car on and wait for onroad.")
      return tr("Waiting for car... (needs this branch's panda firmware)")
    lines = [tr("Car in P, foot on the brake, hands OFF the wheel, wheel near center. Quiet Check Only: silences the " +
                "parking unit, counts its frames for 1 s, wakes it. Full Test: the same, then sends the parking " +
                "steering frames for ~18 s (+5 deg, back, -5 deg, back). Touching the wheel or leaving P stops it. " +
                "The comma talks to the parking unit through the OBD port during the test. " +
                "Parking sensors and parking assist are off during the test; everything comes back a few seconds " +
                "after it ends, and always after you turn the car off and on.")]
    phase = st.get("phase")
    if phase in ("refused", "aborted", "holding") and st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    diag = self.probe_diag or "7B1 (default)"
    lines.append(tr("Parking unit address {}: {}").format(diag, "; ".join(st.get("diag_log") or []) or "--"))
    lines.append(tr("OBD port (bus 1): {}{}").format(
      tr("on") if st.get("obd_on") else tr("off"), tr(" (requested)") if st.get("obd_wanted") and not st.get("obd_on") else ""))
    lines.append(tr("Bus 1 car frames, last 1 s: {}   replies from unit: {}").format(
      st.get("bus1_frames_1s"), "; ".join(st.get("replies") or []) or "none"))
    lines.append(tr("0x165/0x16A from car, last 1 s: {}   before: {}   after quieting: {}").format(
      st.get("car_frames_1s"), st.get("car_frames_before"),
      "--" if st.get("car_frames_check") is None else st.get("car_frames_check")))
    if phase in ("sending", "winding_down"):
      lines.append(tr("{} s  {}  state {}  request {} deg").format(st.get("t"), st.get("step"), st.get("state"), st.get("req")))
    lines.append(tr("Wheel now {} deg (start {}), biggest move {} deg, driver torque {}").format(
      st.get("angle"), st.get("start_angle"), st.get("max_move"), st.get("torque")))
    lines.append(tr("EPS parking mode (0x0EA b5): now {}  highest {}  reached 5 after {} s").format(
      st.get("eps_state"), st.get("eps_max"), "--" if st.get("eps_t5") is None else st.get("eps_t5")))
    for c in st.get("eps_changes") or []:
      lines.append("  " + c)
    lines.append(tr("Frames sent (panda confirmed): 0x165 {}  0x16A {}  diag {}").format(
      st.get("tx_spas1"), st.get("tx_spas2"), st.get("tx_uds")))
    if phase in ("sending", "done") and not st.get("tx_spas1") and (st.get("t") or 0) > 1.0:
      lines.append(tr("WARNING: nothing transmitted. Panda blocked it or has old firmware."))
    return "\n".join(lines)

  def _startup_right_value(self) -> str:
    st = self.startup_status
    if st is None:
      return ""
    phase = st.get("phase")
    if phase in ("switching", "settle", "baseline", "tp", "ext", "bus0", "quiet", "wake"):
      return tr("Running")
    return {"idle": tr("Ready"), "releasing": tr("Ending"), "done": tr("Done"), "aborted": tr("Stopped"),
            "refused": tr("Not started")}.get(phase, "")

  def _startup_description(self) -> str:
    st = self.startup_status
    if st is None:
      if ui_state.is_offroad():
        return tr("Turn the car on and wait for onroad.")
      return tr("Waiting for car...")
    lines = [tr("Car in P. Talks to the parking unit the way openpilot does at startup (tester present, then 10 03), " +
                "then tries each known way to turn its frames off (StarPilot's 28 83 01, 28 03 01, 28 01 01, 85 02, " +
                "a 27 01 seed read with no key), quiets it 3 s if one works, then restores everything. No steering " +
                "frames. Takes about 10 s. Run it once with the car on but not READY, and once in READY. openpilot " +
                "may show an alert while it runs; it clears when the check ends. Screenshot this when it says Done.")]
    if st.get("reason"):
      lines.append(tr("Reason: {}").format(st.get("reason")))
    if st.get("verdict"):
      lines.append(tr("VERDICT: {}").format(st.get("verdict")))
    for i, step in enumerate(st.get("steps") or []):
      lines.append(f"{i + 1}. {step}")
    lines.append(tr("Startup mode: {}   frames sent (panda confirmed): OBD {}  bus 0 {}   time {} s").format(
      tr("on") if st.get("elm_on") else tr("off"), st.get("sent_obd"), st.get("sent_bus0"), st.get("t")))
    lines.append(tr("Every reply from 0x7B9: {}").format("; ".join(st.get("replies") or []) or tr("none")))
    return "\n".join(lines)

  def _precond_command(self, cmd: str):
    ui_state.params.put("HyundaiPrecondCmd", cmd)
    self.precond_status_read_t = 0.  # refresh right away

  def _precond_right_value(self) -> str:
    st = self.precond_status
    if st is None:
      return ""
    return {
      "idle": tr("Ready"),
      "requesting": tr("Requested"),
      "preparing": tr("Preparing"),
      "on": tr("Heating"),
      "done": tr("Done"),
      "declined": tr("Declined"),
      "cancelled": tr("Cancel sent"),
    }.get(st.get("phase"), "")

  def _precond_description(self) -> str:
    st = self.precond_status
    if st is None:
      if ui_state.is_offroad():
        return tr("Turn the car on and wait for onroad. Start sends the same request nav sends when routing to a DC charger.")
      return tr("Waiting for car... (not seen yet: needs the updated panda firmware and a GV60 camera harness)")

    def temp(key):
      v = st.get(key)
      return "--" if v is None else f"{v} C / {round(v * 9 / 5 + 32)} F"

    phase = st.get("phase")
    t = st.get("since_request_s")
    lines = []
    if phase == "requesting":
      lines.append(tr("Request burst {} of 3 sent, waiting for the BMS ({} s)").format(st.get("bursts"), t))
    elif phase == "declined":
      lines.append(tr("No response from the BMS within 15 s of the first request."))
    elif phase in ("preparing", "on", "done") and t is not None:
      lines.append(tr("BMS reacted. {} s since first request.").format(t))

    bms = st.get("bms")
    bms_text = "--" if bms is None else f"{st.get('bms_name')} ({bms})"
    lines.append(tr("BMS: {}   Heater: {}   0x360: {}").format(bms_text, st.get("heater", "--"), st.get("x360", "--")))
    lines.append(tr("Coolant in: {}   Pack min: {}   max: {}").format(temp("inlet"), temp("pack_min"), temp("pack_max")))

    if st.get("bursts", 0) and phase != "idle":
      echoed = st.get("tx_echoed", 0)
      if echoed:
        lines.append(tr("Sent {} frames (panda TX confirmed).").format(echoed))
      elif t is not None and t > 1.0:
        lines.append(tr("WARNING: nothing was transmitted. Panda blocked it or has old firmware."))
    if st.get("car_requests"):
      lines.append(tr("Head unit also sent {} request frames.").format(st.get("car_requests")))
    return "\n".join(lines)

  def _precond_classic_description(self) -> str:
    ff = self.precond_frame_format or {}
    names = {"classic": tr("classic CAN"), "fd": tr("CAN-FD")}
    lines = [
      tr("Test: openpilot normally sends everything on this bus as CAN-FD. On: the 0xC7 request goes out as classic CAN."),
      tr("Switches only while openpilot is not engaged, and turns off on reboot."),
      tr("Mode: {}").format(tr("classic") if ff.get("classic_mode") else tr("CAN-FD (default)")),
      tr("0xC7 seen on the wire: car (nav) = {}, ours = {}").format(names.get(ff.get("car"), tr("not seen yet")),
                                                                    names.get(ff.get("ours"), tr("not seen yet"))),
    ]
    return "\n".join(lines)

  def _update_precond(self):
    platform = None
    if bundle := ui_state.params.get("CarPlatformBundle"):
      platform = bundle.get("platform")
    elif ui_state.CP is not None:
      platform = ui_state.CP.carFingerprint
    self.precond_available = platform == CAR.GENESIS_GV60_EV_1ST_GEN

    if self.precond_available and time.monotonic() - self.precond_status_read_t > 0.5:
      self.precond_status_read_t = time.monotonic()
      self.precond_status = None if ui_state.is_offroad() else ui_state.params.get("HyundaiPrecondStatus")
      self.probe_status = None if ui_state.is_offroad() else ui_state.params.get("HyundaiParkProbeStatus")
      self.startup_status = None if ui_state.is_offroad() else ui_state.params.get("HyundaiParkStartupStatus")
      self.probe_diag = ui_state.params.get("HyundaiParkProbeDiag") or ""
      self.ign_arm = ui_state.params.get("HyundaiParkIgnArm")
      self.ign_status = ui_state.params.get("HyundaiParkIgnStatus")
      self.hunt_status = ui_state.params.get("HyundaiParkHuntStatus")
      self.precond_frame_format = ui_state.params.get("HyundaiPrecondFrameFormat")
      self.precond_classic_item.action_item.set_state(ui_state.params.get_bool("HyundaiPrecondClassicCan"))

    self.angle_status_item.set_visible(self.precond_available)
    self.angle_status_item.show_description(True)
    self.angle_button.set_visible(self.precond_available)
    self.angle_button.action_item.set_enabled(self.probe_status is not None)
    self.reach_status_item.set_visible(self.precond_available)
    self.reach_status_item.show_description(True)
    self.reach_button.set_visible(self.precond_available)
    self.reach_button.action_item.set_enabled(self.probe_status is not None)
    self.scan_status_item.set_visible(self.precond_available)
    self.scan_status_item.show_description(True)
    self.scan_button.set_visible(self.precond_available)
    self.scan_button.action_item.set_enabled(self.probe_status is not None)
    self.hunt_status_item.set_visible(self.precond_available)
    self.hunt_status_item.show_description(True)
    self.hunt_button.set_visible(self.precond_available)
    self.hunt_button.action_item.set_enabled(self.probe_status is not None)
    self.ign_status_item.set_visible(self.precond_available)
    self.ign_status_item.show_description(True)
    self.ign_buttons.set_visible(self.precond_available)
    self.ign_buttons.action_item.right_button.set_enabled(bool(self.ign_arm))
    self.probe_status_item.set_visible(self.precond_available)
    self.probe_status_item.show_description(True)
    self.probe_buttons.set_visible(self.precond_available)
    probe_ready = self.probe_status is not None
    self.probe_buttons.action_item.left_button.set_enabled(probe_ready)
    self.probe_buttons.action_item.right_button.set_enabled(probe_ready)
    self.probe_stop.set_visible(self.precond_available)
    self.startup_status_item.set_visible(self.precond_available)
    self.startup_status_item.show_description(True)
    self.startup_button.set_visible(self.precond_available)
    self.startup_button.action_item.set_enabled(self.startup_status is not None)

    self.precond_status_item.set_visible(self.precond_available)
    self.precond_status_item.show_description(True)
    self.precond_buttons.set_visible(self.precond_available)
    self.precond_classic_item.set_visible(self.precond_available)
    self.precond_classic_item.show_description(True)
    precond_ready = self.precond_status is not None
    self.precond_buttons.action_item.left_button.set_enabled(precond_ready)
    self.precond_buttons.action_item.right_button.set_enabled(precond_ready)

  @staticmethod
  def _on_tuning_selected(index):
    ui_state.params.put("HyundaiLongitudinalTuning", index)

  def update_settings(self):
    self._update_precond()

    self.alpha_long_available = False
    bundle = ui_state.params.get("CarPlatformBundle")
    if bundle:
      platform = bundle.get("platform")
      self.alpha_long_available = CAR[platform] not in set().union(*UNSUPPORTED_LONGITUDINAL_CAR.values())
    elif ui_state.CP is not None:
      self.alpha_long_available = ui_state.CP.alphaLongitudinalAvailable

    tuning_param = int(ui_state.params.get("HyundaiLongitudinalTuning") or "0")
    long_enabled = ui_state.has_longitudinal_control

    long_tuning_descs = [
      tr("Your vehicle will use the Default longitudinal tuning."),
      tr("Your vehicle will use the Dynamic longitudinal tuning."),
      tr("Your vehicle will use the Predictive longitudinal tuning."),
    ]
    long_tuning_desc = long_tuning_descs[tuning_param] if tuning_param < len(long_tuning_descs) else long_tuning_descs[0]

    longitudinal_tuning_disabled = not ui_state.is_offroad() or not long_enabled
    if longitudinal_tuning_disabled:
      if not ui_state.is_offroad():
        long_tuning_desc = tr("This feature is unavailable while the car is onroad.")
      elif not long_enabled:
        long_tuning_desc = tr("This feature is unavailable because sunnypilot Longitudinal Control (Alpha) is not enabled.")

    self.longitudinal_tuning_item.action_item.set_enabled(not longitudinal_tuning_disabled)
    self.longitudinal_tuning_item.set_description(long_tuning_desc)
    self.longitudinal_tuning_item.show_description(True)
    self.longitudinal_tuning_item.action_item.set_selected_button(tuning_param)
    self.longitudinal_tuning_item.set_visible(self.alpha_long_available)
