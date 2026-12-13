"""
horizonpilot TEST: startup-style check of the GV60 parking unit (0x7B1 -> 0x7B9). Sends no steering frames.

Why: in route 0000023f the parking unit answered openpilot's startup firmware query through the OBD port (3E 00 ->
7E 00, 22 F100 -> 7F 22 31), but stayed silent to 10 03 from the parking steering probe, even though the probe's bus
1 really was on the OBD port (harness radar traffic dropped to 0). The probe talks while the car's own safety mode
is on; the startup query talks in the ELM327 safety mode. This check talks to the unit in that same ELM327 mode,
so its answer to 10 03 settles whether the unit refuses 10 03 or whether the probe's way of sending is the problem.

Started by writing "startup" to HyundaiParkProbeCmd (Settings > Vehicle > Startup-style Check). card writes the
results to HyundaiParkStartupStatus. Steps:
  1. ask pandad for the ELM327 mode with bus 1 on the OBD port (HyundaiParkProbeElm / HyundaiParkProbeElmOn)
  2. 1 s baseline: car frames on bus 1 (0 = on the OBD port) and 0x165 from the car on bus 0 (about 50)
  3. tester present 02 3E 00 to the unit on bus 1 (the startup query got 7E 00 back)
  4. 02 10 03 on bus 1, two tries
  5. if 50 03: 03 28 83 01 (parking frames off, no reply), count 0x165 on bus 0 for 3 s with 3E 80 each second,
     then 02 10 01 (wake) and count 2 s more. If no 50 03: one 02 10 03 on bus 0.
  6. give the car's safety mode back, wait for pandad to confirm
Leaving P or moving stops it (waking the unit first if it was quieted). The unit also wakes by itself a few
seconds after tester present stops, and always after a car restart.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData

GearShifter = structs.CarState.GearShifter

UNIT_ADDR = 0x7B1
REPLY_ADDR = UNIT_ADDR + 8
SPAS1_ADDR = 0x165

TP_RESP = b"\x02\x3e\x00"
TP_QUIET = b"\x02\x3e\x80"
EXT_SESSION = b"\x02\x10\x03"
DEFAULT_SESSION = b"\x02\x10\x01"
COMM_OFF = b"\x03\x28\x83\x01"

SWITCH_TIMEOUT_S = 3.0
SETTLE_S = 0.3
BASELINE_S = 1.0
TP_WAIT_S = 0.3
EXT_WAIT_S = 0.5
PENDING_WAIT_S = 2.0
QUIET_SETTLE_S = 0.2
QUIET_COUNT_S = 3
WAKE_COUNT_S = 2.0
MAX_SPEED = 0.05

RUNNING = ("switching", "settle", "baseline", "tp", "ext", "bus0", "quiet", "wake", "releasing")


def frame(bus: int, payload: bytes) -> CanData:
  return CanData(UNIT_ADDR, payload.ljust(8, b"\x00"), bus)


class StartupCheck:
  def __init__(self, available: bool, ecan: int = 0):
    self.available = available
    self.ecan = ecan
    self.phase = "idle"
    self.reason = ""
    self.want_elm = False   # card mirrors this to HyundaiParkProbeElm
    self.elm_on = False     # card mirrors HyundaiParkProbeElmOn into this
    self.changed = True
    self.now_ns = 0
    self.phase_ns = 0
    self.cs_gear = None
    self.cs_v = 0.
    self._reset()

  def _reset(self) -> None:
    self.steps: list[str] = []
    self.replies: list[str] = []    # every frame from 0x7B9, any bus, with time
    self.echoes = {0: 0, 1: 0}      # our frames confirmed sent, per bus
    self.bus1_car = 0
    self.spas_count = 0
    self.tp_reply: str | None = None
    self.ext_reply: str | None = None
    self.ext_pending = False
    self.ext_tries = 0
    self.bus0_reply: str | None = None
    self.quieted = False
    self.quiet_counts: list[int] = []
    self.wake_count: int | None = None
    self.baseline: tuple[int, int] | None = None
    self.verdict = ""
    self.start_ns: int | None = None
    self.next_tp_s = 0.
    self.quiet_counting = False

  # *** inputs ***
  def update_can(self, can_list) -> None:
    if not self.available or self.phase not in RUNNING:
      return
    for _, frames in can_list:
      for addr, dat, src in frames:
        if src == 1 and not 0x700 <= addr < 0x800:
          self.bus1_car += 1
        elif addr == SPAS1_ADDR and src == self.ecan:
          self.spas_count += 1
        elif addr == UNIT_ADDR and src in (128, 129):
          self.echoes[src - 128] += 1
        elif addr == REPLY_ADDR and src in (0, 1, 2):
          raw = bytes(dat).hex()
          if len(self.replies) < 12:
            self.replies.append(f"{self._t():.2f}s bus {src}: {raw}")
          self._on_reply(src, bytes(dat))

  def _on_reply(self, src: int, dat: bytes) -> None:
    if len(dat) < 3:
      return
    sid = dat[1]
    if self.phase == "tp" and src == 1:
      if sid == 0x7E:
        self.tp_reply = dat[:3].hex()
      elif sid == 0x7F:
        self.tp_reply = f"{dat[:4].hex()} (refused)"
    elif self.phase in ("ext", "bus0") and src == (1 if self.phase == "ext" else 0):
      if sid == 0x50 and dat[2] == 0x03:
        text = f"{dat[:8].hex()} (yes, extended session)"
      elif sid == 0x7F and dat[2] == 0x10 and len(dat) >= 4:
        if dat[3] == 0x78:
          self.ext_pending = True
          return
        text = f"{dat[:4].hex()} (refused, code {dat[3]:#04x})"
      else:
        return
      if self.phase == "ext":
        self.ext_reply = text
      else:
        self.bus0_reply = text

  def update_state(self, CS) -> None:
    self.cs_gear = CS.gearShifter
    self.cs_v = CS.vEgo

  # *** commands ***
  def command(self, cmd: str, now_nanos: int) -> bool:
    if not self.available:
      return False
    if cmd == "stop":
      if self.phase in RUNNING and self.phase != "releasing":
        self._stop("stopped by you")
      return True
    if cmd != "startup" or self.phase in RUNNING:
      return False
    blockers = []
    if self.cs_gear != GearShifter.park:
      blockers.append("not in P")
    if abs(self.cs_v) > MAX_SPEED:
      blockers.append("moving")
    self._reset()
    self.reason = ""
    if blockers:
      self.phase, self.reason = "refused", ", ".join(blockers)
      self.changed = True
      return False
    self.start_ns = now_nanos
    self.now_ns = now_nanos
    self.want_elm = True
    self._set("switching")
    return True

  # *** 100 Hz ***
  def _t(self) -> float:
    return (self.now_ns - self.start_ns) / 1e9 if self.start_ns is not None else 0.

  def _dt(self) -> float:
    return (self.now_ns - self.phase_ns) / 1e9

  def _set(self, phase: str) -> None:
    self.phase = phase
    self.phase_ns = self.now_ns
    self.changed = True

  def _stop(self, reason: str) -> list[CanData]:
    self.reason = reason
    out = []
    if self.quieted:
      out.append(frame(1, DEFAULT_SESSION))
      self.quieted = False
      self.steps.append("woke the parking unit (10 01)")
    self._release()
    return out

  def _release(self) -> None:
    self.want_elm = False
    self._set("releasing")

  def update(self, now_nanos: int) -> list[CanData]:
    if not self.available or self.phase not in RUNNING:
      return []
    self.now_ns = now_nanos
    out: list[CanData] = []

    if self.phase != "releasing" and (self.cs_gear != GearShifter.park or abs(self.cs_v) > MAX_SPEED):
      return self._stop("left P" if self.cs_gear != GearShifter.park else "car moved")

    if self.phase == "switching":
      if self.elm_on:
        self.steps.append(f"startup mode on after {self._dt():.1f} s")
        self._set("settle")
      elif self._dt() > SWITCH_TIMEOUT_S:
        self.reason = "the panda never switched to the startup mode (openpilot engaged, or this branch's pandad not built)"
        self._release()

    elif self.phase == "settle":
      if self._dt() >= SETTLE_S:
        self.bus1_car, self.spas_count = 0, 0
        self._set("baseline")

    elif self.phase == "baseline":
      if self._dt() >= BASELINE_S:
        self.baseline = (self.bus1_car, self.spas_count)
        on_obd = "on the OBD port" if self.bus1_car < 20 else "NOT on the OBD port"
        self.steps.append(f"1 s: bus 1 car frames {self.bus1_car} ({on_obd}), 0x165 from car {self.spas_count} (about 50 normal)")
        out.append(frame(1, TP_RESP))
        self._set("tp")

    elif self.phase == "tp":
      if self.tp_reply is not None or self._dt() >= TP_WAIT_S:
        self.steps.append(f"tester present 3E 00: {self.tp_reply or 'no reply'}")
        out.append(frame(1, EXT_SESSION))
        self.ext_tries = 1
        self._set("ext")

    elif self.phase == "ext":
      wait = PENDING_WAIT_S if self.ext_pending else EXT_WAIT_S
      if self.ext_reply is not None:
        self.steps.append(f"10 03 on the OBD port: {self.ext_reply}")
        if self.ext_reply.endswith("(yes, extended session)"):
          out.append(frame(1, COMM_OFF))
          self.quieted = True
          self.quiet_counting = False
          self._set("quiet")
        else:
          out.append(frame(0, EXT_SESSION))
          self._set("bus0")
      elif self._dt() >= wait:
        if self.ext_tries < 2:
          self.ext_tries += 1
          self.ext_pending = False
          out.append(frame(1, EXT_SESSION))
          self._set("ext")
        else:
          self.steps.append("10 03 on the OBD port: no reply (2 tries)")
          out.append(frame(0, EXT_SESSION))
          self._set("bus0")

    elif self.phase == "bus0":
      wait = PENDING_WAIT_S if self.ext_pending else EXT_WAIT_S
      if self.bus0_reply is not None or self._dt() >= wait:
        self.steps.append(f"10 03 on bus 0: {self.bus0_reply or 'no reply'}")
        if self.bus0_reply and self.bus0_reply.endswith("(yes, extended session)"):
          out.append(frame(0, DEFAULT_SESSION))
        self._finish()

    elif self.phase == "quiet":
      dt = self._dt()
      if not self.quiet_counting:
        if dt >= QUIET_SETTLE_S:
          self.spas_count = 0
          self.quiet_counting = True
          self.next_tp_s = QUIET_SETTLE_S + 1.0
      elif dt >= self.next_tp_s:
        self.quiet_counts.append(self.spas_count)
        self.spas_count = 0
        if len(self.quiet_counts) < QUIET_COUNT_S:
          out.append(frame(1, TP_QUIET))
          self.next_tp_s += 1.0
        else:
          self.steps.append(f"after 28 83 01, 0x165 from car per second: {', '.join(map(str, self.quiet_counts))} (0 = quiet)")
          out.append(frame(1, DEFAULT_SESSION))
          self.quieted = False
          self.spas_count = 0
          self._set("wake")

    elif self.phase == "wake":
      if self._dt() >= WAKE_COUNT_S:
        self.wake_count = self.spas_count
        self.steps.append(f"after 10 01, 0x165 in 2 s: {self.wake_count} (about 100 = back)")
        self._finish()

    elif self.phase == "releasing":
      if not self.elm_on:
        self.steps.append("car safety mode back on")
        self.phase = "aborted" if self.reason else "done"
        self.changed = True
      elif self._dt() > SWITCH_TIMEOUT_S:
        self.reason = (self.reason + "; " if self.reason else "") + "pandad hasn't confirmed the switch back, reboot to be sure"
        self.phase = "aborted"
        self.changed = True

    return out

  def _finish(self) -> None:
    self.verdict = self._verdict()
    self._release()

  def _verdict(self) -> str:
    if self.baseline is not None and self.baseline[0] >= 20:
      return "bus 1 never reached the OBD port, so this run says nothing about the unit"
    if self.ext_reply and self.ext_reply.endswith("(yes, extended session)"):
      quiet = bool(self.quiet_counts) and max(self.quiet_counts) == 0
      back = (self.wake_count or 0) > 0
      if quiet and back:
        return "the unit takes 10 03 in startup mode and goes quiet: the probe's onroad sending is what needs fixing"
      if quiet:
        return "the unit takes 10 03 and goes quiet, but hadn't come back 2 s after 10 01 (it will by itself)"
      return "the unit takes 10 03 in startup mode but kept sending 0x165 after 28 83 01"
    if self.bus0_reply and self.bus0_reply.endswith("(yes, extended session)"):
      return "the unit takes 10 03 on bus 0 (not the OBD port) in startup mode"
    if self.ext_reply:
      return "the unit refuses 10 03 even in startup mode (see the code above)"
    if self.tp_reply:
      return "the unit answers tester present but ignores 10 03: it, or the gateway, drops session requests"
    return "no answer to anything: the unit didn't hear us in startup mode either"

  def status(self) -> dict:
    self.changed = False
    return {
      "phase": self.phase,
      "reason": self.reason,
      "t": round(self._t(), 1),
      "elm_wanted": self.want_elm,
      "elm_on": self.elm_on,
      "steps": self.steps[-10:],
      "replies": self.replies,
      "sent_obd": self.echoes[1],
      "sent_bus0": self.echoes[0],
      "verdict": self.verdict,
    }
