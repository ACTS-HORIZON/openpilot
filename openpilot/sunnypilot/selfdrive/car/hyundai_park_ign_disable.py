"""
horizonpilot TEST: arm-for-next-start disable of the GV60 parking unit (0x7B1 -> 0x7B9). Sends no steering frames.

Why: Collin's Jan 2026 Ioniq 6 patch (opendbc 2eb5a791) turned the ADAS unit 0x730 off with 10 03, 50 ms, 28 03 01,
no security access, and its comment says it only works in IGN ON (P) before READY. On the Ioniq 6 it ran in
CarInterface.init, which card calls on the first controls cycle: right after the startup firmware query, while the
panda is still in the ELM327 mode with the relay open and well before READY. The Startup-style Check sent the same
bytes to 0x7B1 with the car on for minutes (READY and not READY) and got F3 every time. The one thing left to match
is the timing, so this runs at exactly that spot, once, after Collin arms it.

Armed by writing the current unix time to HyundaiParkIgnArm (Settings > Vehicle > Arm for next start). On the next
start, card calls run() on the first controls cycle, just before CarInterface.init and ControlsReady. It clears the
arm first, so it runs once. Steps (synchronous, about 3-4 s, card waits for it like an ECU knockout):
  1. in P and not moving, or it does not run
  2. ObdMultiplexingEnabled on (pandad: ELM327 mode, bus 1 on the OBD port), settle
  3. 0.5 s baseline: 0x165 from the parking unit on the E-CAN bus (about 25 at 50 Hz)
  4. 02 3E 00 (what the startup query sends; got 7E 00), then 02 10 03, up to 5 tries
  5. 50 ms, then 28 03 01 (the Ioniq 6 bytes), 28 01 01, 28 83 01 (reply suppressed), stopping at the first one
     that works. "Works" = a positive reply and then no 0x165 for 1 s, or for 28 83 01 just no 0x165 for 1 s.
  6. works: 3E 80, leave bus 1 on the OBD port, return holding=True. card hands the unit to ParkProbe.hold(),
     which keeps it quiet (3E 80 every second) into READY until Collin runs the Full Test, presses Stop, leaves P,
     or 10 minutes pass; then it wakes the unit (10 01).
     doesn't work: 28 00 01, 10 01, ObdMultiplexingEnabled off, return holding=False.
The result goes to HyundaiParkIgnStatus (kept until the next run) for the screen.
"""
import time

from opendbc.car import structs
from opendbc.car.can_definitions import CanData

GearShifter = structs.CarState.GearShifter

UNIT_ADDR = 0x7B1
REPLY_ADDR = UNIT_ADDR + 8
SPAS1_ADDR = 0x165
OBD_BUS = 1               # panda bus 1, switched to the OBD port by the ELM327 mode with multiplexing on

ARM_MAX_AGE_S = 12 * 3600  # an arm older than this is ignored (and cleared)

TP_RESP = b"\x02\x3e\x00"
TP_QUIET = b"\x02\x3e\x80"
EXT_SESSION = b"\x02\x10\x03"
DEFAULT_SESSION = b"\x02\x10\x01"
COMM_RESTORE = b"\x03\x28\x00\x01"

# (label, payload, positive reply bytes or None when the reply is suppressed)
ATTEMPTS = (
  ("28 03 01 (Ioniq 6 bytes)", b"\x03\x28\x03\x01", b"\x68\x03"),
  ("28 01 01 (stop sending only)", b"\x03\x28\x01\x01", b"\x68\x01"),
  ("28 83 01 (upstream, no reply)", b"\x03\x28\x83\x01", None),
)

MUX_TIMEOUT_S = 2.0
MUX_SETTLE_S = 0.2
BASELINE_S = 0.5
EXT_TRIES = 5
REPLY_TIMEOUT_S = 0.25
PENDING_EXTRA_S = 1.0
GAP_S = 0.05              # 10 03 -> 28, as in the Ioniq 6 patch
SUPPRESSED_SETTLE_S = 0.3
VERIFY_S = 1.0
MAX_SPEED = 0.05


def frame(payload: bytes) -> CanData:
  return CanData(UNIT_ADDR, payload.ljust(8, b"\x00"), OBD_BUS)


def arm_is_fresh(arm, now_s: float) -> bool:
  try:
    t = int(arm)
  except (TypeError, ValueError):
    return False
  return t > 0 and (now_s - t < ARM_MAX_AGE_S or t > now_s)


class IgnDisable:
  def __init__(self, can_recv, can_send, set_mux, spas_bus: int, clock=time.monotonic, sleep=time.sleep):
    self.can_recv, self.can_send, self.set_mux = can_recv, can_send, set_mux
    self.spas_bus = spas_bus
    self.clock, self.sleep = clock, sleep
    self.t0 = 0.
    self.steps: list[str] = []
    self.replies: list[str] = []
    self.spas_count = 0

  def _t(self) -> float:
    return round(self.clock() - self.t0, 2)

  def _step(self, s: str) -> None:
    self.steps.append(f"{self._t():.2f}s {s}")

  def _pump(self, until: float, want: tuple[int, ...] | None = None) -> bytes | None:
    """Read CAN until `until` (monotonic). Counts 0x165 on the E-CAN bus, logs every 0x7B9 frame. Returns the first
    reply whose service byte is in `want` (positive or 7F for it) and stops there; 7F xx 78 pushes the wait out."""
    while self.clock() < until:
      for frames in self.can_recv(wait_for_one=True):
        for addr, dat, src in frames:
          if addr == SPAS1_ADDR and src == self.spas_bus:
            self.spas_count += 1
          elif addr == REPLY_ADDR and src in (0, 1) and len(dat) >= 3:
            d = bytes(dat)
            if len(self.replies) < 16:
              self.replies.append(f"{self._t():.2f}s bus {src}: {d[1:1 + min(d[0], 7)].hex(' ')}")
            if want is None:
              continue
            if d[1] == 0x7F and len(d) >= 4 and d[2] in want:
              if d[3] == 0x78:
                until = max(until, self.clock() + PENDING_EXTRA_S)
                continue
              return d
            if d[1] - 0x40 in want:
              return d
    return None

  def _count_spas(self, seconds: float) -> int:
    self.spas_count = 0
    self._pump(self.clock() + seconds)
    return self.spas_count

  def _ask(self, payload: bytes, timeout: float = REPLY_TIMEOUT_S) -> bytes | None:
    self.can_send([frame(payload)])
    return self._pump(self.clock() + timeout, want=(payload[1],))

  @staticmethod
  def _describe(d: bytes | None) -> str:
    if d is None:
      return "no reply"
    body = d[1:1 + min(d[0], 7)]
    if body[0] == 0x7F:
      return f"refused, NRC {body[2]:#04x} ({body.hex(' ')})"
    return f"accepted ({body.hex(' ')})"

  def run(self, gear, v_ego: float) -> dict:
    self.t0 = self.clock()
    res = {"ran": False, "holding": False, "verdict": "", "steps": self.steps, "replies": self.replies,
           "baseline_165": None, "after_165": None, "accepted": None}
    if gear != GearShifter.park or abs(v_ego) > MAX_SPEED:
      res["verdict"] = "Not run: car was not in P at a standstill when openpilot started. Arm it again."
      return res
    res["ran"] = True

    # 2. bus 1 to the OBD port, the way the startup firmware query talks to the car
    try:
      ok = self.set_mux(True, MUX_TIMEOUT_S)
    except Exception as e:
      ok = False
      self._step(f"OBD switch error: {e}")
    if not ok:
      self._step("pandad did not confirm the OBD port in 2 s, stopped")
      res["verdict"] = "Not run: the OBD port switch was not confirmed."
      self._mux_off()
      return res
    self._step("bus 1 on the OBD port (ELM327 mode, relay still open)")
    self._pump(self.clock() + MUX_SETTLE_S)

    # 3. baseline
    base = self._count_spas(BASELINE_S)
    res["baseline_165"] = base
    self._step(f"0x165 from the parking unit in {BASELINE_S} s: {base}")

    # 4. 3E 00, then 10 03
    self._step(f"3E 00: {self._describe(self._ask(TP_RESP))}")
    ext, tries = None, 0
    while ext is None and tries < EXT_TRIES:
      tries += 1
      ext = self._ask(EXT_SESSION)
    self._step(f"10 03 ({tries} tries): {self._describe(ext)}")
    if ext is None or ext[1] != 0x50:
      res["verdict"] = "10 03 not accepted, nothing else sent."
      self._restore(session_only=True)
      return res

    # 5. the disable, Ioniq 6 timing
    self.sleep(GAP_S)
    accepted = None
    for label, payload, positive in ATTEMPTS:
      if positive is None:
        self.can_send([frame(payload)])
        self._pump(self.clock() + SUPPRESSED_SETTLE_S)
        n = self._count_spas(VERIFY_S)
        self._step(f"{label}: 0x165 in the next {VERIFY_S} s: {n}")
        if n == 0 and base > 0:
          accepted = label
          break
        continue
      d = self._ask(payload)
      self._step(f"{label}: {self._describe(d)}")
      if d is not None and d[1:1 + len(positive)] == positive:
        self.can_send([frame(TP_QUIET)])
        n = self._count_spas(VERIFY_S)
        self._step(f"  0x165 in the next {VERIFY_S} s: {n}")
        if n == 0:
          accepted = label
          break
        self._step("  accepted, but the parking unit kept sending")

    res["accepted"] = accepted
    if accepted is not None and base == 0:
      self._step("note: no 0x165 before either, so quiet can't be confirmed by counting")
    if accepted is not None:
      self.can_send([frame(TP_QUIET)])
      res["after_165"] = 0
      res["holding"] = True
      res["verdict"] = f"WORKED: {accepted}. Parking unit quiet; openpilot keeps it quiet into READY."
      self._step("holding: 3E 80 every second from here")
      return res

    res["verdict"] = "Nothing held the parking unit quiet at startup either. Restored."
    self._restore()
    return res

  def _restore(self, session_only: bool = False) -> None:
    if not session_only:
      self._step(f"restore 28 00 01: {self._describe(self._ask(COMM_RESTORE))}")
    self._step(f"10 01: {self._describe(self._ask(DEFAULT_SESSION))}")
    self._mux_off()

  def _mux_off(self) -> None:
    try:
      self.set_mux(False, MUX_TIMEOUT_S)
    except Exception as e:
      self._step(f"OBD switch back error: {e}")


def set_mux_with_timeout(params):
  """Like card's obd_callback, but gives up after `timeout` s instead of blocking card forever."""
  def set_mux(on: bool, timeout: float) -> bool:
    if params.get_bool("ObdMultiplexingEnabled") == on:
      return True
    params.remove("ObdMultiplexingChanged")
    params.put_bool("ObdMultiplexingEnabled", on)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
      if params.get_bool("ObdMultiplexingChanged"):
        return True
      time.sleep(0.02)
    return False
  return set_mux
