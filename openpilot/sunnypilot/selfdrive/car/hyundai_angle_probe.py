"""
horizonpilot TEST: parked-only probe of the GV60 EPS angle-control interface.

Question: does the EPS follow an angle request on 0xCB (LFA_ALT, official name ADAS_CMD_35_10ms) when the
comma sends one? 0x0EA says MDPS_ADASAciPluginSta = 0 ("angle control not plugged in") on every frame so far,
so the expected answer is no. This settles it.

Started by writing the HyundaiAngleProbeCmd param ("start" or "stop"), from Settings > Vehicle or over SSH.
card consumes it, sends one 0xCB frame per control cycle (100 Hz) on E-CAN and writes HyundaiAngleProbeStatus.

Safety, in two layers:
- here: only starts in P, at a standstill, hands off, wheel within 5 deg of center. Aborts the moment any of
  those stop holding (gear out of P, any speed, driver torque over the threshold), then sends inactive frames.
- panda (opendbc HyundaiSafetyFlagsSP.ANGLE_PROBE): blocks any frame asking for angle control unless the car is
  at a standstill, driver torque is within 150 and |angle| <= 15 deg.

Profile (offsets from the wheel angle at start, ~31 s total, then it stops on its own):
  pass 1 (ADAS_ActvACISta = 2 ACTIVE, Lvl2 = 1 INACTIVE): +5 deg, back to 0, -5 deg, back to 0
  pass 2 (ADAS_ActvACISta = 2, Lvl2 = 2 ACTIVE):          +5 deg, back to 0
Torque reduction gain ramps 0 -> 1 over 1 s at the start of each pass and back to 0 at the end.
"""
import numpy as np

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

GearShifter = structs.CarState.GearShifter  # card hands us the opendbc CarState, before capnp conversion

PROBE_ADDR = 0xCB
MDPS_ADDR = 0xEA
DBC_NAME = "hyundai_canfd_generated"

MAX_DRIVER_TORQUE = 120   # abort above this (panda blocks above 150); same units as carState.steeringTorque
MAX_START_ANGLE = 5.0     # deg from center to allow a start
MAX_SPEED = 0.05          # m/s
STEP_DEG = 5.0
INACTIVE_TAIL_S = 0.5     # inactive frames after an abort

# (t_start, t_end, sta, lvl2, offset_from, offset_to, gain_from, gain_to)
INACTIVE, ACTIVE = 1, 2
PROFILE = [
  (0.0, 1.0, INACTIVE, INACTIVE, 0, 0, 0, 0),
  # pass 1: level 1 angle control
  (1.0, 2.0, ACTIVE, INACTIVE, 0, 0, 0, 1),
  (2.0, 5.0, ACTIVE, INACTIVE, 0, STEP_DEG, 1, 1),
  (5.0, 7.0, ACTIVE, INACTIVE, STEP_DEG, STEP_DEG, 1, 1),
  (7.0, 10.0, ACTIVE, INACTIVE, STEP_DEG, 0, 1, 1),
  (10.0, 13.0, ACTIVE, INACTIVE, 0, -STEP_DEG, 1, 1),
  (13.0, 15.0, ACTIVE, INACTIVE, -STEP_DEG, -STEP_DEG, 1, 1),
  (15.0, 18.0, ACTIVE, INACTIVE, -STEP_DEG, 0, 1, 1),
  (18.0, 19.0, ACTIVE, INACTIVE, 0, 0, 1, 0),
  (19.0, 20.0, INACTIVE, INACTIVE, 0, 0, 0, 0),
  # pass 2: level 1 + level 2 angle control
  (20.0, 21.0, ACTIVE, ACTIVE, 0, 0, 0, 1),
  (21.0, 24.0, ACTIVE, ACTIVE, 0, STEP_DEG, 1, 1),
  (24.0, 26.0, ACTIVE, ACTIVE, STEP_DEG, STEP_DEG, 1, 1),
  (26.0, 29.0, ACTIVE, ACTIVE, STEP_DEG, 0, 1, 1),
  (29.0, 30.0, ACTIVE, ACTIVE, 0, 0, 1, 0),
  (30.0, 31.0, INACTIVE, INACTIVE, 0, 0, 0, 0),
]
PROFILE_END_S = PROFILE[-1][1]


def profile_at(t: float) -> tuple[int, int, float, float, str]:
  """(sta, lvl2, offset_deg, gain, segment name) at t seconds into the run."""
  for i, (t0, t1, sta, lvl2, o0, o1, g0, g1) in enumerate(PROFILE):
    if t0 <= t < t1:
      f = (t - t0) / (t1 - t0)
      name = "pass 1" if t0 < 20.0 else "pass 2"
      if sta == INACTIVE:
        name = "inactive"
      return sta, lvl2, o0 + (o1 - o0) * f, g0 + (g1 - g0) * f, f"{name} step {i}"
  return INACTIVE, INACTIVE, 0., 0., "end"


def angle_probe_available(CP, CP_SP) -> bool:
  return CP.brand == "hyundai" and bool(CP_SP.safetyParam & HyundaiSafetyFlagsSP.ANGLE_PROBE)


class AngleProbe:
  """phase: idle -> running -> done, or -> aborted / refused (with reason)"""

  def __init__(self, CP, CP_SP):
    self.available = angle_probe_available(CP, CP_SP)
    self.bus = CanBus(CP).ECAN if self.available else 0
    self.packer = CANPacker(DBC_NAME) if self.available else None

    self.phase = "idle"
    self.reason = ""
    self.start_ns: int | None = None
    self.tail_until_ns = 0
    self.a0 = 0.
    self.last: dict = {}
    self.tx_echoed = 0
    self.car_cb_seen = 0
    self.mdps: dict[str, int] = {}
    self.mdps_first: dict[str, int] = {}
    self.mdps_changes: list[str] = []
    self.max_angle_move = 0.
    self.changed = True

    self.cs_gear = None
    self.cs_v = 0.
    self.cs_torque = 0.
    self.cs_angle = 0.

  # *** inputs ***
  def update_can(self, can_list) -> None:
    if not self.available:
      return
    for _, frames in can_list:
      for addr, dat, src in frames:
        if addr == PROBE_ADDR:
          if src == self.bus + 128:
            self.tx_echoed += 1
          elif src in (0, 1, 2):
            self.car_cb_seen += 1
        elif addr == MDPS_ADDR and src == self.bus and len(dat) > 18:
          vals = {"b5": dat[5], "b15": dat[15], "b18": dat[18]}
          for k, v in vals.items():
            if k not in self.mdps_first:
              self.mdps_first[k] = v
            if self.mdps.get(k) != v:
              if k in self.mdps and self.phase == "running" and len(self.mdps_changes) < 30:
                t = self._t(None)
                self.mdps_changes.append(f"{k} {self.mdps[k]:#04x}->{v:#04x} @ {t:.1f}s")
              self.mdps[k] = v
              self.changed = True

  def update_state(self, CS) -> None:
    self.cs_gear = CS.gearShifter
    self.cs_v = CS.vEgo
    self.cs_torque = CS.steeringTorque
    self.cs_angle = CS.steeringAngleDeg

  # *** commands ***
  def _blockers(self) -> list[str]:
    out = []
    if self.cs_gear != GearShifter.park:
      out.append("not in P")
    if abs(self.cs_v) > MAX_SPEED:
      out.append("moving")
    if abs(self.cs_torque) > MAX_DRIVER_TORQUE:
      out.append("hands on wheel")
    return out

  def command(self, cmd: str, now_nanos: int) -> bool:
    if not self.available:
      return False
    if cmd == "stop":
      if self.phase == "running":
        self._abort("stopped by you", now_nanos)
      return True
    if cmd != "start" or self.phase == "running":
      return False

    blockers = self._blockers()
    if abs(self.cs_angle) > MAX_START_ANGLE:
      blockers.append(f"wheel at {self.cs_angle:.1f} deg, center it")
    if blockers:
      self.phase, self.reason = "refused", ", ".join(blockers)
      self.changed = True
      return False

    self.phase, self.reason = "running", ""
    self.start_ns = now_nanos
    self.a0 = self.cs_angle
    self.tx_echoed = 0
    self.mdps_first = dict(self.mdps)
    self.mdps_changes = []
    self.max_angle_move = 0.
    self.changed = True
    return True

  def _abort(self, reason: str, now_nanos: int) -> None:
    self.phase, self.reason = "aborted", reason
    self.tail_until_ns = now_nanos + int(INACTIVE_TAIL_S * 1e9)
    self.changed = True

  def _t(self, now_nanos: int | None) -> float:
    if self.start_ns is None:
      return 0.
    if now_nanos is None:
      return self.last.get("t", 0.)
    return (now_nanos - self.start_ns) / 1e9

  # *** output, once per control cycle ***
  def update(self, now_nanos: int) -> list[CanData]:
    if not self.available:
      return []

    if self.phase == "running":
      blockers = self._blockers()
      if blockers:
        self._abort(", ".join(blockers), now_nanos)
      elif self._t(now_nanos) >= PROFILE_END_S:
        self.phase = "done"
        self.changed = True
        return []
      else:
        t = self._t(now_nanos)
        sta, lvl2, offset, gain, seg = profile_at(t)
        angle = float(np.clip(self.a0 + offset, -14.5, 14.5))
        self.max_angle_move = max(self.max_angle_move, abs(self.cs_angle - self.a0))
        if seg != self.last.get("seg"):
          self.changed = True
        self.last = {"t": round(t, 2), "seg": seg, "sta": sta, "lvl2": lvl2, "req": round(angle, 1), "gain": round(gain, 2)}
        return [self._msg(sta, lvl2, angle, gain)]

    if self.phase == "aborted" and now_nanos < self.tail_until_ns:
      return [self._msg(INACTIVE, INACTIVE, float(np.clip(self.cs_angle, -14.5, 14.5)), 0.)]
    return []

  def _msg(self, sta: int, lvl2: int, angle: float, gain: float) -> CanData:
    values = {
      "ADAS_ActvACISta": sta,
      "ADAS_ActvACILvl2Sta": lvl2,
      "ADAS_StrAnglReqVal": angle,
      "ADAS_ACIAnglTqRedcGainVal": gain,
      "FCA_ESA_ActvSta": 0,
      "FCA_ESA_TqBstGainVal": 0,
    }
    addr, dat, bus = self.packer.make_can_msg("LFA_ALT", self.bus, values)
    return CanData(addr, dat, bus)

  def status(self) -> dict:
    self.changed = False
    return {
      "phase": self.phase,
      "reason": self.reason,
      **self.last,
      "start_angle": round(self.a0, 1),
      "angle": round(self.cs_angle, 1),
      "max_move": round(self.max_angle_move, 1),
      "torque": round(self.cs_torque, 0),
      "tx_echoed": self.tx_echoed,
      "car_0xcb": self.car_cb_seen,
      "mdps": {k: f"{v:#04x}" for k, v in self.mdps.items()},
      "mdps_changes": self.mdps_changes[-8:],
    }
