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
  5. if 50 03, wait 50 ms, then try the ways prior art turns an ECU's frames off, one at a time, 3E 80 each second
     to keep the session open, stopping at the first one the unit accepts:
       a. 28 83 01  exactly what upstream openpilot and StarPilot send at startup (reply suppressed)
       b. 28 03 01  same request, reply asked for (Collin's Jan 2026 Ioniq 6 patch, from WhoFP)
       c. 28 01 01  stop sending only, keep listening
       d. 85 02     turn off fault code setting, then 28 03 01 again
       e. 27 01     ask for a security seed and log it (never sends a key)
     If one is accepted: count 0x165 on bus 0 for 3 s (3E 80 each second). Then always restore: 28 00 01,
     85 01 if 85 02 was sent, 10 01, and count 0x165 for 2 s. If no 50 03: one 02 10 03 on bus 0.
     Run it once with the car on but NOT READY (Collin's patch says the disable only works before READY) and once
     in READY.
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
COMM_RESTORE = b"\x03\x28\x00\x01"
DTC_ON = b"\x02\x85\x01"

# (label, payload, positive reply first bytes or None for suppressed, does it silence the unit)
ATTEMPTS = (
  ("28 83 01 (upstream/StarPilot)", COMM_OFF, None, True),
  ("28 03 01 (reply asked for)", b"\x03\x28\x03\x01", b"\x68\x03", True),
  ("28 01 01 (stop sending only)", b"\x03\x28\x01\x01", b"\x68\x01", True),
  ("85 02 (fault codes off)", b"\x02\x85\x02", b"\xc5\x02", False),
  ("28 03 01 after 85 02", b"\x03\x28\x03\x01", b"\x68\x03", True),
  ("27 01 (seed only, no key)", b"\x02\x27\x01", b"\x67\x01", False),
)

SWITCH_TIMEOUT_S = 3.0
SETTLE_S = 0.3
BASELINE_S = 1.0
TP_WAIT_S = 0.3
EXT_WAIT_S = 0.5
PENDING_WAIT_S = 2.0
QUIET_SETTLE_S = 0.2
POST_EXT_DELAY_S = 0.05
ATTEMPT_WAIT_S = 0.4
SUPPRESSED_WATCH_S = 0.6
QUIET_COUNT_S = 3
WAKE_COUNT_S = 2.0
MAX_SPEED = 0.05

RUNNING = ("switching", "settle", "baseline", "tp", "ext", "bus0", "comm", "quiet", "restore", "wake", "releasing")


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
    self.in_session = False
    self.attempt_i = -1
    self.attempt_sent = False
    self.attempt_reply: bytes | None = None
    self.attempt_pending = False
    self.attempt_results: list[str] = []
    self.accepted: str | None = None
    self.dtc_off = False
    self.restore_i = 0
    self.restore_reply: bytes | None = None
    self.restore_sent = False
    self.restore_results: list[str] = []
    self.last_tp_ns = 0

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
          if len(self.replies) < 20:
            self.replies.append(f"{self._t():.2f}s bus {src}: {raw}")
          self._on_reply(src, bytes(dat))

  def _on_reply(self, src: int, dat: bytes) -> None:
    if len(dat) < 3:
      return
    sid = dat[1]
    if sid == 0x7F and dat[2] == 0x3E:
      return
    if self.phase == "comm" and src == 1 and self.attempt_sent:
      if sid == 0x7F and len(dat) >= 4 and dat[3] == 0x78:
        self.attempt_pending = True
      elif sid != 0x7E:
        self.attempt_reply = dat[1:1 + max(1, min(dat[0], 7))]
      return
    if self.phase == "restore" and src == 1:
      if not (sid == 0x7F and len(dat) >= 4 and dat[3] == 0x78) and sid != 0x7E:
        self.restore_reply = dat[1:1 + max(1, min(dat[0], 7))]
      return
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
    if self.in_session:
      out.append(frame(1, COMM_RESTORE))
      if self.dtc_off:
        out.append(frame(1, DTC_ON))
        self.dtc_off = False
      out.append(frame(1, DEFAULT_SESSION))
      self.quieted = False
      self.in_session = False
      self.steps.append("restored the parking unit (28 00 01, 85 01 if needed, 10 01)")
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
          self.in_session = True
          self.attempt_i = 0
          self.attempt_sent = False
          self.last_tp_ns = self.now_ns
          self._set("comm")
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

    elif self.phase == "comm":
      out += self._comm()

    elif self.phase == "restore":
      out += self._restore()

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
          self.steps.append(f"after {self.accepted}, 0x165 from car per second: {', '.join(map(str, self.quiet_counts))} (0 = quiet)")
          self._start_restore()

    elif self.phase == "wake":
      if self._dt() >= WAKE_COUNT_S:
        self.wake_count = self.spas_count
        self.steps.append(f"after restore, 0x165 in 2 s: {self.wake_count} (about 100 = back)")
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

  def _keep_alive(self) -> list[CanData]:
    if (self.now_ns - self.last_tp_ns) / 1e9 >= 1.0:
      self.last_tp_ns = self.now_ns
      return [frame(1, TP_QUIET)]
    return []

  @staticmethod
  def _describe(reply: bytes | None, positive: bytes | None) -> str:
    if reply is None:
      return "no reply"
    if reply[0] == 0x7F and len(reply) >= 3:
      return f"refused, code {reply[2]:02X}"
    if positive is not None and reply[:len(positive)] == positive:
      return f"ACCEPTED ({reply.hex(' ')})"
    return f"other reply {reply.hex(' ')}"

  def _comm(self) -> list[CanData]:
    out = self._keep_alive()
    label, payload, positive, silences = ATTEMPTS[self.attempt_i]
    if not self.attempt_sent:
      if self.attempt_i > 0 or self._dt() >= POST_EXT_DELAY_S:
        if payload == ATTEMPTS[3][1]:
          self.dtc_off = True
        self.spas_count = 0
        self.attempt_reply, self.attempt_pending = None, False
        self.attempt_sent = True
        self.phase_ns = self.now_ns
        out.append(frame(1, payload))
      return out

    wait = PENDING_WAIT_S if self.attempt_pending else (SUPPRESSED_WATCH_S if positive is None else ATTEMPT_WAIT_S)
    if self.attempt_reply is None and self._dt() < wait:
      return out

    if positive is None:
      # suppressed: silence means accepted only if 0x165 actually stopped
      if self.attempt_reply is not None:
        result = self._describe(self.attempt_reply, None)
      else:
        rate = self.spas_count / max(self._dt(), 1e-3)
        result = f"no refusal, 0x165 at {rate:.0f}/s" + (" (ACCEPTED, quiet)" if rate < 5 else " (still sending)")
      ok = result.endswith("(ACCEPTED, quiet)")
    else:
      result = self._describe(self.attempt_reply, positive)
      ok = result.startswith("ACCEPTED")
    if payload[1] == 0x27 and self.attempt_reply is not None and self.attempt_reply[:2] == b"\x67\x01":
      result = f"seed {self.attempt_reply[2:].hex(' ')} (no key sent)"
    self.attempt_results.append(f"{label}: {result}")
    self.steps.append(f"{label}: {result}")

    if ok and silences:
      self.accepted = label.split(" (")[0]
      self.quieted = True
      self.quiet_counting = False
      self._set("quiet")
      return out
    self.attempt_i += 1
    self.attempt_sent = False
    if self.attempt_i >= len(ATTEMPTS):
      self._start_restore()
    return out

  def _restore_frames(self) -> list[tuple[str, bytes, bytes]]:
    steps = [("28 00 01", COMM_RESTORE, b"\x68\x00")]
    if self.dtc_off:
      steps.append(("85 01", DTC_ON, b"\xc5\x01"))
    steps.append(("10 01", DEFAULT_SESSION, b"\x50\x01"))
    return steps

  def _start_restore(self) -> None:
    self.restore_i = 0
    self.restore_reply = None
    self.restore_sent = False
    self.restore_results = []
    self._set("restore")

  def _restore(self) -> list[CanData]:
    plan = self._restore_frames()
    label, payload, positive = plan[self.restore_i]
    if not self.restore_sent:
      self.restore_sent = True
      self.restore_reply = None
      self.phase_ns = self.now_ns
      return [frame(1, payload)]
    if self.restore_reply is None and self._dt() < ATTEMPT_WAIT_S:
      return []
    self.restore_results.append(f"{label} {self._describe(self.restore_reply, positive).replace('ACCEPTED', 'ok')}")
    self.restore_i += 1
    self.restore_sent = False
    if self.restore_i >= len(plan):
      self.steps.append("restore: " + ", ".join(self.restore_results))
      self.quieted = False
      self.in_session = False
      self.dtc_off = False
      self.spas_count = 0
      self._set("wake")
    return []

  def _finish(self) -> None:
    self.verdict = self._verdict()
    self._release()

  def _verdict(self) -> str:
    if self.baseline is not None and self.baseline[0] >= 20:
      return "bus 1 never reached the OBD port, so this run says nothing about the unit"
    if self.ext_reply and self.ext_reply.endswith("(yes, extended session)"):
      back = (self.wake_count or 0) > 0
      if self.accepted:
        quiet = bool(self.quiet_counts) and max(self.quiet_counts) == 0
        if quiet:
          return f"{self.accepted} silenced the unit" + ("" if back else " (not back 2 s after restore yet, it will on its own)")
        return f"the unit accepted {self.accepted} but kept sending 0x165"
      codes = sorted({r.split("code ")[1][:2] for r in self.attempt_results if "code " in r})
      return "every way of turning the unit's frames off was refused" + (f" (codes {', '.join(codes)})" if codes else "") + \
        ": run it again with the car on but not READY if this run was in READY"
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
      "steps": self.steps[-16:],
      "replies": self.replies,
      "sent_obd": self.echoes[1],
      "sent_bus0": self.echoes[0],
      "verdict": self.verdict,
    }
