"""
horizonpilot TEST: parked-only probe of the GV60 parking-assist steering path.

Question: will the EPS follow a steering angle that the comma sends on the parking-assist frames (SPAS1 0x165,
SPAS2 0x16A), the way it follows the parking ECU during Remote Smart Parking / parking assist? In route
00000238--b9a422cad3 the EPS tracked those frames within a degree at a standstill.

The parking ECU sends 0x165 / 0x16A itself at 50 Hz on E-CAN (bus 0), so it has to be quiet first, or the EPS
would see two senders. This is the same trick upstream opendbc uses (CANFD_ENABLE_BLINKERS): UDS extended session
(10 03), then "disable rx and tx, no reply" (28 83 01), then tester present (3E 80) to keep it that way. On the
GV60 the parking ECU (0x7B1 -> 0x7B9) answers diagnostics only through the OBD port: in route 0000021f's boot
query it replied to tester present and to 22 F100 (with "not supported") only while bus 1 was switched to the OBD
port, never on bus 0 or harness bus 1. So the probe first asks pandad to put panda bus 1 on the OBD port
(HyundaiParkProbeObd; pandad answers in HyundaiParkProbeObdOn), talks to the unit there, keeps it there for tester
present during the whole test, and switches back after waking the unit. Bus 0 is tried next if the OBD path gets
no answer. The address comes from a setting (HyundaiParkProbeDiag, default 7B1).

Started by writing HyundaiParkProbeCmd ("check", "start" or "stop"), from Settings > Vehicle or over SSH.
card consumes it and writes HyundaiParkProbeStatus.

  check: silence the parking ECU, count 0x165 / 0x16A from the car for 1 s, wake it again. Sends no steering frames.
  start: the same, and if the car went quiet: idle frames (2 s), parking-ready frames (1 s), the 3 -> 4 -> 5
         handshake (state 4 for 3 frames, as logged), then the angle request: hold, +5 deg, hold, back, -5 deg, hold, back (from the wheel angle at
         start), then ready and idle frames, then wake the parking ECU. About 20 s.

Safety, in two layers:
- here: only in P, at a standstill, hands off, wheel within 5 deg of center. Leaving P, any speed, driver torque
  over 120, the EPS dropping out of parking mode (state 7) or the parking ECU talking again end it early: a few
  ready / idle frames, then the parking ECU is woken (10 01).
- panda (opendbc HyundaiSafetyFlagsSP.PARK_PROBE): everything only at a standstill; a 0x165 steering request
  (state 4 or 5) only hands off and |angle| <= 15 deg; 0x16A never a gear request (turn signal bits allowed); UDS only the
  four frames above, only to 0x780-0x7BF.

The parking ECU comes back by itself a few seconds after tester present stops, and always after a car restart.

  reach: bus-0 reach test (Dec 13). No UDS, the parking unit keeps sending. The GV60's parking unit is not on E-CAN
         (the gateway never routes 0x7B1 diagnostics there), so the 0x165 / 0x16A on bus 0 are likely gateway copies
         and ours may never get to the steering. This sends a parking handshake on bus 0 anyway (ready, 3 -> 4 -> 5
         twice, angle = the wheel angle at start, so nothing should move) and watches 0x0EA b5, the EPS's own parking
         mode, which idles at 0x43. Any change = our bus-0 frames reach the steering; it stops at once. Counter lead:
         each of our frames goes out right after a car frame, with the car's counter + 1, so a receiver that drops
         repeated counters keeps ours and drops the car's next one, and our frames never start at the same moment as
         the car's (two senders colliding on one ID is what took a bus down on an Ioniq 5 PE). Stops on bus-0
         transmit errors too.
         Result Dec 13 (route not yet uploaded): REACHED, b5 0x43 -> 0x44 one frame after our first state-4 frame.

  angle: Angle Test (Dec 13). Same as reach (no UDS, parking unit keeps sending, counter lead), but goes through:
         ready 1 s, handshake, active at the start angle 1.44 s, then +5 deg over 1 s, hold 1 s, back, -5 deg, hold,
         back, then ready / idle. It needs the EPS to reach 5 (active) within 0.5 s of the handshake and stay at 5:
         any drop, 7, the wheel more than 8 deg from where it started, hands, leaving P or bus errors stop it. Answers
         whether the EPS holds active mode and follows our angle while the real unit's frames are still on the bus.
         Result Dec 13, try 1: NOT ACTIVE, 0x43 -> 0x44 at 1.03 s, back to 0x43 at 1.09 s, 30 ms after our first state-5
         frame. Diff against all 3 real activations in route 238 (seg 5 333.2 s, seg 6 378.4 s and 401.1 s): SPAS1 and
         the 3 -> 4 -> 5 timing matched, but the real SPAS2 keeps its handshake form (b5 0x1a, b15 0x14, b22-23 30 0c)
         after SPAS1 says 5 and only switches to active (b5 0x15, b15 0x15, b18 0x06) 30-60 ms after the EPS shows 5;
         we switched both at once. The real SPAS2 also carries a turn signal request in b16 (0x80 / 0x60) from before
         the handshake, and SPAS1 b12-13 carries the wheel angle in every state. Try 2 copies all three.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

GearShifter = structs.CarState.GearShifter  # card hands us the opendbc CarState, before capnp conversion

SPAS1_ADDR = 0x165
SPAS2_ADDR = 0x16A
MDPS_ADDR = 0xEA

DEFAULT_DIAG_ADDR = 0x7B1
DIAG_ADDR_MIN, DIAG_ADDR_MAX = 0x780, 0x7BF  # panda allows UDS only here
# Diag paths tried in order: (panda bus, bus 1 switched to the OBD port). The unit answered only on the OBD port.
DIAG_PATHS = ((1, True), (0, False))
OBD_CONFIRM_S = 2.0       # wait this long for pandad to say bus 1 is on the OBD port
OBD_SETTLE_S = 0.2        # then this long before the first frame
OBD_RELEASE_S = 0.5       # keep the OBD port this long after the last frame to the unit (10 01)

UDS_EXT_SESSION = b"\x02\x10\x03"
UDS_DEFAULT_SESSION = b"\x02\x10\x01"
UDS_COMM_DISABLE = b"\x03\x28\x83\x01"       # disable rx + tx, normal messages, suppress the reply
UDS_TESTER_PRESENT = b"\x02\x3e\x80"         # suppress the reply
UDS_ECU_RESET = b"\x02\x11\x01"              # hard reset: the unit reboots and stops sending while it does

MAX_DRIVER_TORQUE = 120   # abort above this (panda blocks a request above 150)
MAX_START_ANGLE = 5.0     # deg from center to allow a start
MAX_SPEED = 0.05          # m/s
STEP_DEG = 5.0

DIAG_TRIES_PER_BUS = 3
DIAG_REPLY_TIMEOUT_S = 0.25
CHECK_SETTLE_S = 0.2      # after 28 83 01, before counting
CHECK_WINDOW_S = 1.0
TESTER_PRESENT_S = 1.0
WIND_DOWN_READY_S = 0.3
WIND_DOWN_IDLE_S = 0.2
CAR_FRAMES_ABORT = 5      # parking ECU frames seen while we send -> it woke up, stop
HOLD_MAX_S = 600.         # the startup hold lets the unit go after this

# Bus-0 reach test
REACH_BASELINE_S = 1.0    # watch 0x0EA b5 and the car's 0x165 this long first
REACH_MIN_CAR_FRAMES = 40 # car 0x165 + 0x16A in the last second needed to start (about 100 normally)
REACH_LEAD_TIMEOUT_S = 0.06  # no car frame this long: send on our own 50 Hz clock with our own counter
REACH_TEC_ABORT = 96      # bus 0 transmit error counter at or above this (error warning) -> stop
REACH_SCHEDULE = [
  (0.0, 1.0, "ready", 3),
  (1.0, 1.06, "handshake", 4),
  (1.06, 2.56, "active hold", 5),
  (2.56, 3.56, "ready", 3),
  (3.56, 3.62, "handshake", 4),
  (3.62, 5.12, "active hold", 5),
  (5.12, 5.42, "ready", 3),
  (5.42, 5.62, "idle", 3),
]
REACH_END_S = REACH_SCHEDULE[-1][1]

# Angle test (unit left running): (t_start, t_end, step, spas1 state, angle offset from, to)
# Try 3: the handshake is held 1 s (the car holds it 60 ms) to see whether the EPS stays at 4 while the parking unit's own
# "system off" frames are still on the bus. Then active, as before.
ANGLE_HANDSHAKE_S = (1.0, 2.0)
ANGLE_SCHEDULE = [
  (0.0, 1.0, "ready", 3, 0., 0.),
  (1.0, 2.0, "handshake", 4, 0., 0.),
  (2.0, 3.0, "active hold", 5, 0., 0.),
  (3.0, 4.0, "active +5", 5, 0., STEP_DEG),
  (4.0, 5.0, "active hold +5", 5, STEP_DEG, STEP_DEG),
  (5.0, 6.0, "active back", 5, STEP_DEG, 0.),
  (6.0, 7.0, "active -5", 5, 0., -STEP_DEG),
  (7.0, 8.0, "active hold -5", 5, -STEP_DEG, -STEP_DEG),
  (8.0, 9.0, "active back", 5, -STEP_DEG, 0.),
  (9.0, 9.5, "active hold", 5, 0., 0.),
  (9.5, 10.0, "ready", 3, 0., 0.),
  (10.0, 10.2, "idle", 3, 0., 0.),
]
ANGLE_END_S = ANGLE_SCHEDULE[-1][1]
ANGLE_ACTIVE_WAIT_S = 0.5   # EPS must show 5 this soon after our first state-5 frame
# Other units that react when the real parking unit steers (route 238, all 3 runs): 0x0F5 b24 03 -> 05 10-20 ms after the
# unit's state 4, before the EPS; TCS 0x175 b17 03 -> 05 with the EPS's 4 (the brake side joining parking control).
BRAKE_WATCH = {0x0F5: 24, 0x175: 17}
ANGLE_MAX_MOVE = 8.0        # wheel this far from the start angle -> stop (we ask for 5 at most)

# Try 4, Reset Test. Try 3's logs (route 0000024a): every receiver takes every 0x165, ours and the parking unit's, in bus
# order (0x0F5 b24 flipped 05 / 03 on every frame, the EPS 0x44 / 0x43 every 20-40 ms). The unit's own frames are what
# keep the EPS out of 5. 28 is blocked from the OBD port (F3), so this test resets the unit (10 03, then 11 01) and runs a
# compressed angle test in the gap while it reboots, the car's timing: ready, handshake 60 ms, active, +5, back, -5, back.
RESET_GAP_S = 0.035         # no car 0x165 this long after 11 01 = the unit is rebooting (it sends every 20 ms)
RESET_WAIT_S = 2.0          # no gap this long after 11 01 -> the reset didn't take
RESET_HANDSHAKE_S = (0.2, 0.26)
RESET_SCHEDULE = [
  (0.0, 0.2, "ready", 3, 0., 0.),
  (0.2, 0.26, "handshake", 4, 0., 0.),
  (0.26, 0.6, "active hold", 5, 0., 0.),
  (0.6, 1.0, "active +5", 5, 0., STEP_DEG),
  (1.0, 1.5, "active hold +5", 5, STEP_DEG, STEP_DEG),
  (1.5, 1.9, "active back", 5, STEP_DEG, 0.),
  (1.9, 2.3, "active -5", 5, 0., -STEP_DEG),
  (2.3, 2.8, "active hold -5", 5, -STEP_DEG, -STEP_DEG),
  (2.8, 3.2, "active back", 5, -STEP_DEG, 0.),
  (3.2, 3.4, "active hold", 5, 0., 0.),
  (3.4, 3.7, "ready", 3, 0., 0.),
  (3.7, 3.9, "idle", 3, 0., 0.),
]

# Frame bodies copied from route 00000238--b9a422cad3 (bytes 0-1 checksum, byte 2 counter are filled in).
# SPAS1: b3 0x48 idle / 0x4B parking system on, b11 bits 2-4 state, b12-13 angle (0.1 deg, signed, + = left), b14 0x02
# SPAS2: b15 low nibble mirrors the state, b16 gear (bits 0-3) / turn signal (bits 5-7) request. The reach test
#        sends 0; the angle test sends turn signal 4 (0x80) like the real unit, never a gear request.
SPAS1_IDLE_B3, SPAS1_ON_B3 = 0x48, 0x4B
#                              b0-2   b3-5     b6-7  b8-13             b14 b15 b16 b17 b18 b19 b20 b21 b22-23 b24-31
SPAS2_IDLE = bytes.fromhex("000000 014115 0000 000000000000 02 03 00 00 00 00 50 00 0000 " + "00" * 8)
SPAS2_READY = bytes.fromhex("000000 1a411a 0405 000000000000 02 13 00 00 00 00 50 00 300c " + "00" * 8)
SPAS2_HANDSHAKE = bytes.fromhex("000000 1a411a 0405 000000000000 02 14 00 00 00 00 50 00 300c " + "00" * 8)
SPAS2_ACTIVE = bytes.fromhex("000000 1a4115 0405 000000000000 02 15 00 00 06 00 50 00 0000 " + "00" * 8)
assert len(SPAS2_IDLE) == len(SPAS2_READY) == len(SPAS2_HANDSHAKE) == len(SPAS2_ACTIVE) == 32
assert SPAS2_IDLE[16] == SPAS2_READY[16] == SPAS2_HANDSHAKE[16] == SPAS2_ACTIVE[16] == 0
SPAS2_BLINKER = 0x80  # real unit: 0x80 (or 0x60) in b16 from before the handshake through active, in all 3 logged runs

# Sending schedule, seconds from the first frame: (t_start, t_end, step, spas1 state, angle offset from, to)
# step: idle / ready / handshake / active. Angle is only sent in handshake and active.
SCHEDULE = [
  (0.0, 2.0, "idle", 3, 0., 0.),
  (2.0, 3.0, "ready", 3, 0., 0.),
  (3.0, 3.06, "handshake", 4, 0., 0.),
  (3.06, 4.0, "active hold", 5, 0., 0.),
  (4.0, 6.0, "active +5", 5, 0., STEP_DEG),
  (6.0, 8.0, "active hold +5", 5, STEP_DEG, STEP_DEG),
  (8.0, 10.0, "active back", 5, STEP_DEG, 0.),
  (10.0, 12.0, "active -5", 5, 0., -STEP_DEG),
  (12.0, 14.0, "active hold -5", 5, -STEP_DEG, -STEP_DEG),
  (14.0, 16.0, "active back", 5, -STEP_DEG, 0.),
  (16.0, 17.0, "active hold", 5, 0., 0.),
  (17.0, 17.5, "ready", 3, 0., 0.),
  (17.5, 18.0, "idle", 3, 0., 0.),
]
SCHEDULE_END_S = SCHEDULE[-1][1]


def schedule_at(t: float) -> tuple[str, int, float]:
  """(step, spas1 state, angle offset) at t seconds into sending."""
  for t0, t1, step, state, o0, o1 in SCHEDULE:
    if t0 <= t < t1:
      return step, state, o0 + (o1 - o0) * (t - t0) / (t1 - t0)
  return "end", 3, 0.


def angle_at(t: float) -> tuple[str, int, float]:
  """(step, spas1 state, angle offset) at t seconds into the angle test."""
  for t0, t1, step, state, o0, o1 in ANGLE_SCHEDULE:
    if t0 <= t < t1:
      return step, state, o0 + (o1 - o0) * (t - t0) / (t1 - t0)
  return "end", 3, 0.


def reset_at(t: float) -> tuple[str, int, float]:
  """(step, spas1 state, angle offset) at t seconds into the reset test's sending (from the unit going quiet)."""
  for t0, t1, step, state, o0, o1 in RESET_SCHEDULE:
    if t0 <= t < t1:
      return step, state, o0 + (o1 - o0) * (t - t0) / (t1 - t0)
  return "end", 3, 0.


def reach_at(t: float) -> tuple[str, int]:
  for t0, t1, step, state in REACH_SCHEDULE:
    if t0 <= t < t1:
      return step, state
  return "end", 3


def path_name(path: tuple[int, bool]) -> str:
  return "the OBD port" if path[1] else f"bus {path[0]}"


def parse_diag_setting(raw) -> tuple[int, tuple[int, bool] | None] | str:
  """'7B1' or '0x7b1' (try every path), 'obd:7B1', '0:7B1' or '1:7B1' (only that path; 1 = harness bus 1)
  -> (addr, path or None). A string means it is not valid."""
  s = (raw or "").strip().lower() if isinstance(raw, str) else (raw.decode().strip().lower() if raw else "")
  if not s:
    return DEFAULT_DIAG_ADDR, None
  path = None
  if ":" in s:
    b, s = s.split(":", 1)
    b = b.strip()
    if b not in ("0", "1", "obd"):
      return f"path '{b}' must be obd, 0 or 1"
    path = (1, True) if b == "obd" else (int(b), False)
  try:
    addr = int(s.strip(), 16)
  except ValueError:
    return f"address '{s}' is not hex"
  if not DIAG_ADDR_MIN <= addr <= DIAG_ADDR_MAX:
    return f"address {addr:#x} is outside 0x780-0x7BF"
  return addr, path


def park_probe_available(CP, CP_SP) -> bool:
  return CP.brand == "hyundai" and bool(CP_SP.safetyParam & HyundaiSafetyFlagsSP.PARK_PROBE)


def uds_frame(addr: int, bus: int, payload: bytes) -> CanData:
  return CanData(addr, payload.ljust(8, b"\x00"), bus)


class ParkProbe:
  """phase: idle -> diag -> check -> sending -> winding_down -> done / checked, or aborted / refused (with reason)"""

  def __init__(self, CP, CP_SP):
    self.available = park_probe_available(CP, CP_SP)
    self.bus = CanBus(CP).ECAN if self.available else 0

    self.phase = "idle"
    self.mode = ""            # "check" or "start"
    self.reason = ""
    self.diag_addr = DEFAULT_DIAG_ADDR
    self.diag_paths: list[tuple[int, bool]] = []
    self.diag_bus: int | None = None  # the bus the parking ECU answered on
    self.diag_obd = False             # it answered through the OBD port
    self.want_obd = False             # card mirrors this to HyundaiParkProbeObd for pandad
    self.obd_on = False               # card mirrors HyundaiParkProbeObdOn (pandad) into this
    self.obd_since_ns = 0             # when we asked for the OBD port / when it was confirmed
    self.obd_confirmed_ns = 0
    self.obd_release_ns = 0
    self.diag_log: list[str] = []
    self.silenced = False
    self.frame = 0

    self.phase_start_ns = 0
    self.next_tx_ns = 0
    self.tries = 0
    self.bus_idx = 0
    self.reply: str | None = None

    self.counting = False
    self.car_frames = 0       # 0x165 / 0x16A from the car during the current count
    self.car_frames_check: int | None = None
    self.car_frames_before = 0  # last second before silencing, for comparison
    self._car_1s: list[int] = []
    self._car_window = 0
    self._bus1_1s: list[int] = []   # non-diag frames on panda bus 1: ~480/s from the harness, ~0 once on the OBD port
    self._bus1_window = 0
    self.bus1_since_ready = 0       # bus 1 car frames since the OBD port was confirmed and settled
    self.obd_ready_ns = 0
    self.replies: list[str] = []    # every frame from the unit's reply address, raw

    self.hold_start_ns = 0
    self.from_hold = False
    self.send_start_ns = 0
    self.send_frame0 = 0
    self.wind_down_ns = 0
    self.end_phase = "done"
    self.a0 = 0.
    self.counters = {SPAS1_ADDR: 0, SPAS2_ADDR: 0}
    self.tx_echoed = {SPAS1_ADDR: 0, SPAS2_ADDR: 0, "uds": 0}
    self.last: dict = {}
    self.max_angle_move = 0.

    self.mdps_state: int | None = None
    self.mdps_raw: int | None = None   # whole 0x0EA b5 (0x43 at rest)
    self.reach_b5: int | None = None   # b5 at the start of the reach test
    self.reach_verdict = ""
    self.real_cnt: dict[int, int | None] = {SPAS1_ADDR: None, SPAS2_ADDR: None}
    self.real_new = {SPAS1_ADDR: False, SPAS2_ADDR: False}
    self.real_last_ns = {SPAS1_ADDR: 0, SPAS2_ADDR: 0}
    self.own_next_ns = {SPAS1_ADDR: 0, SPAS2_ADDR: 0}
    self.real_165: tuple[int, int] | None = None   # car 0x165 (b3, b11)
    self.real_165_changes: list[str] = []
    self.reach_sent = {"lead": 0, "own": 0}
    self.angle_max = 0.   # angle test: furthest left / right of the start angle while we asked for 4 / 5
    self.angle_min = 0.
    self.bus0_tec = 0
    self.bus0_tec_max = 0
    self.bus0_busoff: int | None = None
    self.bus0_busoff_start: int | None = None
    self.mdps_changes: list[str] = []
    self.t4: float | None = None
    self.hs_loops = self.hs_loops4 = self.hs_drops = 0
    self._hs_prev: int | None = None
    self.brake_seen: dict[int, int] = {}
    self.brake_changes: list[str] = []
    self.f5 = {"n": 0, "on": 0}     # 0x0F5 frames while we ask for 4 / 5, and how many had b24 = 0x05
    self.reset_reply = ""            # reset test: the unit's answer to 11 01
    self.reset_sent_ns = 0
    self.quiet_t: float | None = None   # s from 11 01 to the unit going quiet
    self.back_t: float | None = None    # s into sending when the unit's frames came back
    self.back_frame = ""
    self.mdps_max = 0
    self.handshake_ns = 0
    self.t5: float | None = None   # seconds from handshake until the EPS showed 5

    self.changed = True
    self.cs_gear = None
    self.cs_v = 0.
    self.cs_torque = 0.
    self.cs_angle = 0.
    self.now_ns = 0

  # *** inputs ***
  def update_can(self, can_list) -> None:
    if not self.available:
      return
    reply_addr = self.diag_addr + 8
    for _, frames in can_list:
      for addr, dat, src in frames:
        if addr == 0x0F5 and src == self.bus and len(dat) > 24 and self.phase == "sending" and self.last.get("state", 3) >= 4:
          self.f5["n"] += 1
          self.f5["on"] += dat[24] == 0x05
        if addr == SPAS1_ADDR and src == self.bus and self.mode == "reset" and self.phase in ("sending", "winding_down") \
           and self.back_t is None and len(dat) > 11:
          self.back_t = round(self._t_send(), 2)
          self.back_frame = f"b3 {dat[3]:#04x} state {(dat[11] >> 2) & 7}"
          self.changed = True
        if addr in BRAKE_WATCH and src == self.bus and len(dat) > BRAKE_WATCH[addr]:
          v = dat[BRAKE_WATCH[addr]]
          old = self.brake_seen.get(addr)
          if old is not None and v != old and self.phase in ("check", "sending", "winding_down") and len(self.brake_changes) < 12:
            self.brake_changes.append(f"{addr:#05x} b{BRAKE_WATCH[addr]} {old:#04x}->{v:#04x} @ {self._t_send():.2f}s")
          self.brake_seen[addr] = v
        if addr in (SPAS1_ADDR, SPAS2_ADDR):
          if src == self.bus:
            self.car_frames += 1
            self._car_window += 1
            if len(dat) > 2:
              self.real_cnt[addr], self.real_new[addr], self.real_last_ns[addr] = dat[2], True, self.now_ns
            if addr == SPAS1_ADDR and len(dat) > 11:
              key = (dat[3], dat[11])
              if key != self.real_165:
                if self.real_165 is not None and self.mode in ("reach", "angle", "reset") and self.phase in ("check", "sending", "winding_down") \
                   and len(self.real_165_changes) < 8:
                  self.real_165_changes.append(f"b3 {self.real_165[0]:#04x}->{key[0]:#04x} b11 {self.real_165[1]:#04x}->{key[1]:#04x}" +
                                               f" @ {self._t_send():.2f}s")
                self.real_165 = key
          elif src == self.bus + 128:
            self.tx_echoed[addr] += 1
        elif addr == MDPS_ADDR and src == self.bus and len(dat) > 5:
          st = dat[5] & 0xF
          if dat[5] != self.mdps_raw:
            if self.mdps_raw is not None and self.phase not in ("idle", "refused") and len(self.mdps_changes) < 20:
              self.mdps_changes.append(f"{self.mdps_raw:#04x}->{dat[5]:#04x} @ {self._t_send():.2f}s")
            self.mdps_raw = dat[5]
            self.changed = True
          if st != self.mdps_state:
            if self.phase in ("sending", "winding_down"):
              self.mdps_max = max(self.mdps_max, st)
              if st == 5 and self.t5 is None and self.handshake_ns:
                self.t5 = round((self.now_ns - self.handshake_ns) / 1e9, 2)
              if st == 4 and self.t4 is None and self.handshake_ns:
                self.t4 = round((self.now_ns - self.handshake_ns) / 1e9, 2)
            self.mdps_state = st
            self.changed = True
        elif src == 1 and not 0x700 <= addr < 0x800:
          self._bus1_window += 1
          self.bus1_since_ready += 1
        if addr == reply_addr and src in (0, 1) and len(self.replies) < 6:
          self.replies.append(f"bus {src}: {bytes(dat).hex()}")
        if addr == reply_addr and src in (0, 1) and len(dat) >= 3 and self.mode == "reset" and self.reset_sent_ns and \
           not self.reset_reply:
          if dat[1] == 0x51 and dat[2] == 0x01:
            self.reset_reply = "accepted (51 01)"
          elif dat[1] == 0x7F and dat[2] == 0x11 and len(dat) >= 4 and dat[3] != 0x78:
            self.reset_reply = f"refused (7F 11 {dat[3]:02X})"
          self.changed = True
        if addr == reply_addr and src in (0, 1) and len(dat) >= 4:
          if self.phase == "diag" and self.bus_idx < len(self.diag_paths) and src == self.diag_paths[self.bus_idx][0]:
            if dat[1] == 0x50 and dat[2] == 0x03:
              self.reply = "ok"
            elif dat[1] == 0x7F and dat[2] == 0x10:
              self.reply = "pending" if dat[3] == 0x78 else f"refused (NRC {dat[3]:#04x})"
        elif addr == self.diag_addr and src in (128, 129):
          self.tx_echoed["uds"] += 1

  def update_bus0(self, tec: int, bus_off_cnt: int) -> None:
    """Bus 0 health from pandaStates (card), for the reach test's error stop."""
    self.bus0_tec = tec
    self.bus0_busoff = bus_off_cnt
    if self.phase in ("check", "sending", "winding_down") and self.mode in ("reach", "angle", "reset"):
      self.bus0_tec_max = max(self.bus0_tec_max, tec)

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

  def command(self, cmd: str, now_nanos: int, diag_setting=None) -> bool:
    if not self.available:
      return False
    if cmd == "stop":
      if self.phase in ("diag", "check", "sending", "holding"):
        self._abort("stopped by you", now_nanos)
      return True
    if cmd not in ("check", "start", "reach", "angle", "reset") or self.phase in ("diag", "check", "sending", "winding_down"):
      return False
    if cmd in ("reach", "angle", "reset"):
      return self._start_reach(now_nanos, cmd)
    from_hold = self.phase == "holding"

    blockers = self._blockers()
    if cmd == "start" and abs(self.cs_angle) > MAX_START_ANGLE:
      blockers.append(f"wheel at {self.cs_angle:.1f} deg, center it")
    parsed = parse_diag_setting(diag_setting)
    if isinstance(parsed, str):
      blockers.append(f"diag setting: {parsed}")
    if blockers:
      if from_hold:
        self.reason = f"Full Test not started: {', '.join(blockers)} (still holding)"
        self.changed = True
        return False
      self.phase, self.mode, self.reason = "refused", cmd, ", ".join(blockers)
      self.changed = True
      return False

    if from_hold:
      # already quiet: straight to the 1 s count, then sending. Tester present keeps going.
      self.mode, self.reason = cmd, ""
      self.car_frames_check, self.car_frames_before = None, sum(self._car_1s)
      self.tx_echoed = {SPAS1_ADDR: 0, SPAS2_ADDR: 0, "uds": 0}
      self.mdps_changes, self.mdps_max, self.handshake_ns, self.t5 = [], 0, 0, None
      self.max_angle_move, self.last = 0., {}
      self.a0 = self.cs_angle
      self.counting, self.car_frames = False, 0
      self.diag_log.append(f"{cmd} from the hold")
      self.from_hold = True
      self._set_phase("check", now_nanos)
      return True

    self.diag_addr, forced_path = parsed
    self.from_hold = False
    self.diag_paths = [forced_path] if forced_path is not None else list(DIAG_PATHS)
    self.mode, self.reason = cmd, ""
    self.diag_bus, self.diag_obd, self.diag_log, self.silenced = None, False, [], False
    self.replies = []
    self.obd_since_ns, self.obd_confirmed_ns, self.obd_release_ns, self.obd_ready_ns = 0, 0, 0, 0
    self.car_frames_check, self.car_frames_before = None, sum(self._car_1s)
    self.tx_echoed = {SPAS1_ADDR: 0, SPAS2_ADDR: 0, "uds": 0}
    self.mdps_changes, self.mdps_max, self.handshake_ns, self.t5 = [], 0, 0, None
    self.max_angle_move, self.last = 0., {}
    self.a0 = self.cs_angle
    self.bus_idx, self.tries, self.reply, self.next_tx_ns = 0, 0, None, now_nanos
    self._set_phase("diag", now_nanos)
    return True

  def _start_reach(self, now_nanos: int, mode: str = "reach") -> bool:
    name = {"reach": "Reach Test", "angle": "Angle Test", "reset": "Reset Test"}[mode]
    if self.phase == "holding":
      self.reason = f"{name} not started: the parking unit is held quiet, press Stop first (still holding)"
      self.changed = True
      return False
    blockers = self._blockers()
    if abs(self.cs_angle) > MAX_START_ANGLE:
      blockers.append(f"wheel at {self.cs_angle:.1f} deg, center it")
    if sum(self._car_1s) < REACH_MIN_CAR_FRAMES:
      blockers.append(f"only {sum(self._car_1s)} parking frames from the car in the last second (needs it running)")
    if self.mdps_raw is None:
      blockers.append("no 0x0EA from the EPS yet")
    if blockers:
      self.phase, self.mode, self.reason = "refused", mode, ", ".join(blockers)
      self.changed = True
      return False
    self.mode, self.reason, self.reach_verdict = mode, "", ""
    self.from_hold, self.silenced, self.replies = False, False, []
    self.diag_log = [f"{name}: 10 03 + 11 01 to the parking unit (OBD port)"] if mode == "reset" else \
                    [f"{name}: no UDS, parking unit keeps sending"]
    self.angle_max, self.angle_min = 0., 0.
    self.car_frames_check, self.car_frames_before = None, sum(self._car_1s)
    self.tx_echoed = {SPAS1_ADDR: 0, SPAS2_ADDR: 0, "uds": 0}
    self.mdps_changes, self.mdps_max, self.handshake_ns, self.t5 = [], 0, 0, None
    self.max_angle_move, self.last = 0., {}
    self.real_165_changes, self.reach_sent = [], {"lead": 0, "own": 0}
    self.t4, self.hs_loops, self.hs_loops4, self.hs_drops, self._hs_prev = None, 0, 0, 0, None
    self.brake_changes, self.f5 = [], {"n": 0, "on": 0}
    self.reset_reply, self.reset_sent_ns, self.quiet_t, self.back_t, self.back_frame = "", 0, None, None, ""
    self.bus0_tec_max, self.bus0_busoff_start = self.bus0_tec, self.bus0_busoff
    self.a0 = self.cs_angle
    self.reach_b5 = self.mdps_raw
    self.send_start_ns = 0
    if mode == "reset":
      self.diag_addr, self.diag_paths, self.bus_idx, self.tries, self.reply = DEFAULT_DIAG_ADDR, [(1, True)], 0, 0, None
      self.diag_bus, self.diag_obd = None, False
      self.obd_since_ns, self.obd_confirmed_ns, self.obd_release_ns, self.obd_ready_ns = 0, 0, 0, 0
      self.next_tx_ns = now_nanos
      self._set_phase("diag", now_nanos)
      return True
    self._set_phase("check", now_nanos)
    return True

  def hold(self, now_nanos: int, addr: int = DEFAULT_DIAG_ADDR) -> None:
    """The startup disable (hyundai_park_ign_disable) quieted the parking unit through the OBD port: keep it quiet
    (3E 80 every second, OBD port via pandad) until a Full Test, Stop, leaving P / moving, the unit waking up by
    itself, or HOLD_MAX_S. Then the usual end logic wakes it (10 01)."""
    if not self.available:
      return
    self.diag_addr, self.diag_bus, self.diag_obd = addr, 1, True
    self.diag_paths, self.bus_idx = [(1, True)], 0
    self.diag_log = ["quieted at startup (before READY), holding"]
    self.silenced, self.want_obd = True, True
    self.mode, self.reason, self.replies = "hold", "", []
    self.next_tx_ns = now_nanos
    self.hold_start_ns = now_nanos
    self.counting, self.car_frames = True, 0
    self._set_phase("holding", now_nanos)

  def _set_phase(self, phase: str, now_nanos: int) -> None:
    self.phase = phase
    self.phase_start_ns = now_nanos
    self.changed = True

  def _abort(self, reason: str, now_nanos: int) -> None:
    self.reason = reason
    self.end_phase = "aborted"
    if self.phase == "sending":
      self.wind_down_ns = now_nanos
      self._set_phase("winding_down", now_nanos)
    else:
      self._set_phase("aborted", now_nanos)

  def _t_send(self) -> float:
    if not self.send_start_ns or self.phase not in ("sending", "winding_down", "done", "aborted"):
      return 0.
    return (self.now_ns - self.send_start_ns) / 1e9

  # *** output, once per control cycle (100 Hz) ***
  def update(self, now_nanos: int) -> list[CanData]:
    if not self.available:
      return []
    self.now_ns = now_nanos
    self.frame += 1
    out: list[CanData] = []

    # 1 s rolling count of parking ECU frames, at 10 Hz
    if self.frame % 10 == 0:
      self._car_1s = (self._car_1s + [self._car_window])[-10:]
      self._car_window = 0
      self._bus1_1s = (self._bus1_1s + [self._bus1_window])[-10:]
      self._bus1_window = 0
    if not self.counting:
      self.car_frames = 0

    if self.phase in ("diag", "check", "sending", "winding_down"):
      blockers = self._blockers()
      if blockers and self.phase in ("diag", "check", "sending"):
        self._abort(", ".join(blockers), now_nanos)

    if self.phase == "holding":
      self._update_hold(now_nanos)

    if self.phase == "diag":
      out += self._update_diag(now_nanos)
    elif self.phase == "check":
      out += self._update_check(now_nanos)
    elif self.phase == "sending":
      out += self._update_sending(now_nanos)
    elif self.phase == "winding_down":
      out += self._update_wind_down(now_nanos)

    # keep the parking ECU quiet while we need it quiet (through the OBD port only once pandad says it is on)
    if self.silenced and self.phase in ("check", "sending", "winding_down", "holding") and now_nanos >= self.next_tx_ns:
      if self.diag_obd and not self.obd_on:
        self.next_tx_ns = now_nanos  # send the moment it is on
      else:
        out.append(uds_frame(self.diag_addr, self.diag_bus, UDS_TESTER_PRESENT))
        self.next_tx_ns = now_nanos + int(TESTER_PRESENT_S * 1e9)

    # done, checked or aborted with the parking ECU silenced: wake it now
    if self.silenced and self.phase in ("done", "checked", "aborted"):
      out.append(uds_frame(self.diag_addr, self.diag_bus, UDS_DEFAULT_SESSION))
      self.silenced = False
      self.diag_log.append("woke parking unit (10 01)")
      self.obd_release_ns = now_nanos + int(OBD_RELEASE_S * 1e9)
      self.changed = True

    # give bus 1 back to the harness once nothing more goes to the unit through the OBD port
    if self.want_obd and not self.silenced and now_nanos >= self.obd_release_ns and \
       (self.phase not in ("diag", "check", "sending", "winding_down", "holding")):
      self.want_obd = False
      self.changed = True
    return out

  def _next_path(self, now_nanos: int) -> bool:
    """Move to the next diag path. False when there is none left (the probe has ended)."""
    self.bus_idx += 1
    self.tries, self.reply = 0, None
    self.obd_since_ns, self.obd_confirmed_ns, self.obd_ready_ns = 0, 0, 0
    if self.bus_idx < len(self.diag_paths) and not self.diag_paths[self.bus_idx][1]:
      self.want_obd = False
    if self.bus_idx >= len(self.diag_paths):
      paths = " or ".join(path_name(p) for p in self.diag_paths)
      self.end_phase = "aborted"
      self.reason = f"parking unit did not answer at {self.diag_addr:#x} on {paths}, nothing sent"
      self._set_phase("aborted", now_nanos)
      return False
    self.next_tx_ns = now_nanos
    return True

  def _obd_ready(self, now_nanos: int) -> bool | None:
    """For an OBD path: True once bus 1 is on the OBD port and settled, None while waiting, False on timeout."""
    self.want_obd = True
    if not self.obd_since_ns:
      self.obd_since_ns = now_nanos
      self.changed = True
    if not self.obd_on:
      self.obd_confirmed_ns = 0
      if now_nanos - self.obd_since_ns > OBD_CONFIRM_S * 1e9:
        return False
      return None
    if not self.obd_confirmed_ns:
      self.obd_confirmed_ns = now_nanos
      self.diag_log.append(f"bus 1 on the OBD port after {(now_nanos - self.obd_since_ns) / 1e9:.1f}s")
    if now_nanos - self.obd_confirmed_ns < OBD_SETTLE_S * 1e9:
      return None
    if not self.obd_ready_ns:
      self.obd_ready_ns, self.bus1_since_ready = now_nanos, 0
    return True

  def _update_diag(self, now_nanos: int) -> list[CanData]:
    bus, obd = self.diag_paths[self.bus_idx]
    if obd and self.reply is None:
      ready = self._obd_ready(now_nanos)
      if ready is False:
        self.diag_log.append("pandad never put bus 1 on the OBD port (needs this branch's pandad)")
        if not self._next_path(now_nanos):
          return []
        return self._update_diag(now_nanos)
      if ready is None:
        return []
    if self.reply == "ok" and self.mode == "reset":
      self.diag_bus, self.diag_obd = bus, obd
      self.diag_log.append(f"{self.diag_addr:#x} on {path_name((bus, obd))} answered 10 03, sent 11 01")
      self.reset_sent_ns = now_nanos
      self.obd_release_ns = now_nanos + int(OBD_RELEASE_S * 1e9)
      self._set_phase("check", now_nanos)
      return [uds_frame(self.diag_addr, bus, UDS_ECU_RESET)]
    if self.reply == "ok":
      self.diag_bus, self.diag_obd = bus, obd
      self.silenced = True
      self.diag_log.append(f"{self.diag_addr:#x} on {path_name((bus, obd))} answered 10 03, sent 28 83 01")
      self.counting, self.car_frames = False, 0
      self.next_tx_ns = now_nanos + int(TESTER_PRESENT_S * 1e9)
      self._set_phase("check", now_nanos)
      return [uds_frame(self.diag_addr, bus, UDS_COMM_DISABLE)]
    if self.reply == "pending":
      self.reply = None
      self.next_tx_ns = now_nanos + int(DIAG_REPLY_TIMEOUT_S * 1e9)
      return []
    refused = self.reply is not None
    if refused:
      self.diag_log.append(f"{self.diag_addr:#x} on {path_name((bus, obd))}: {self.reply}")
      self.reply = None
    elif now_nanos < self.next_tx_ns:
      return []
    if refused or self.tries >= DIAG_TRIES_PER_BUS:
      if not refused:
        extra = ""
        if obd:
          span = (now_nanos - self.obd_ready_ns) / 1e9
          extra = f" (bus 1 car frames in {span:.1f}s on the OBD port: {self.bus1_since_ready}; 0 = switched, hundreds = still on the harness)"
        self.diag_log.append(f"{self.diag_addr:#x} on {path_name((bus, obd))}: no answer{extra}")
      if not self._next_path(now_nanos):
        return []
      return self._update_diag(now_nanos)
    self.tries += 1
    self.next_tx_ns = now_nanos + int(DIAG_REPLY_TIMEOUT_S * 1e9)
    return [uds_frame(self.diag_addr, bus, UDS_EXT_SESSION)]

  def _update_hold(self, now_nanos: int) -> None:
    t = (now_nanos - self.hold_start_ns) / 1e9
    blockers = [b for b in self._blockers() if b != "hands on wheel"]
    if blockers:
      self._abort(f"hold ended: {', '.join(blockers)}", now_nanos)
    elif self.car_frames >= CAR_FRAMES_ABORT:
      self._abort(f"hold ended: parking unit started sending again by itself after {t:.1f} s", now_nanos)
    elif t > HOLD_MAX_S:
      self._abort(f"hold ended after {HOLD_MAX_S / 60:.0f} min", now_nanos)

  def _update_check(self, now_nanos: int) -> list[CanData]:
    t = (now_nanos - self.phase_start_ns) / 1e9
    if self.mode == "reset":
      return self._update_reset_wait(now_nanos, t)
    if self.mode in ("reach", "angle"):
      if self.mdps_raw != self.reach_b5:
        self.end_phase = "aborted"
        self.reason = f"EPS parking mode moved by itself during the baseline ({self.reach_b5:#04x} -> {self.mdps_raw:#04x}), nothing sent"
        self._set_phase("aborted", now_nanos)
        return []
      if t < REACH_BASELINE_S:
        return []
      self.send_start_ns = now_nanos
      self.send_frame0 = self.frame
      self.real_new = {SPAS1_ADDR: False, SPAS2_ADDR: False}
      self.own_next_ns = {SPAS1_ADDR: now_nanos, SPAS2_ADDR: now_nanos}
      self._set_phase("sending", now_nanos)
      return self._update_sending(now_nanos)
    if t < CHECK_SETTLE_S:
      return []
    if not self.counting:
      self.counting, self.car_frames = True, 0
      return []
    if t < CHECK_SETTLE_S + CHECK_WINDOW_S:
      return []
    self.counting = False
    self.car_frames_check = self.car_frames
    self.car_frames = 0
    self.changed = True
    if self.car_frames_check > 0:
      self.end_phase = "aborted"
      how = "while held quiet since startup" if self.from_hold else "after 28 83 01"
      self.reason = f"parking unit still sent {self.car_frames_check} frames in 1 s {how}, nothing sent"
      self._set_phase("aborted", now_nanos)
      return []
    if self.mode == "check":
      self.end_phase = "checked"
      self._set_phase("checked", now_nanos)
      return []
    self.send_start_ns = now_nanos
    self.send_frame0 = self.frame
    self.counting = True  # from here, any parking ECU frame means it woke up
    self._set_phase("sending", now_nanos)
    return self._update_sending(now_nanos)

  def _update_reset_wait(self, now_nanos: int, t: float) -> list[CanData]:
    """After 11 01: wait for the unit's 0x165 to stop, then start sending at once."""
    if self.reset_reply.startswith("refused"):
      self.end_phase = "aborted"
      self.reach_verdict = f"RESET REFUSED: the parking unit answered 11 01 with {self.reset_reply[9:-1]}, nothing sent."
      self.reason = "reset refused"
      self._set_phase("aborted", now_nanos)
      return []
    gap = (now_nanos - self.real_last_ns[SPAS1_ADDR]) / 1e9
    if gap >= RESET_GAP_S and self.real_last_ns[SPAS1_ADDR] >= self.reset_sent_ns - int(0.05e9):
      self.quiet_t = round((now_nanos - self.reset_sent_ns) / 1e9 - gap, 2)
      self.diag_log.append(f"unit went quiet {self.quiet_t:.2f} s after 11 01")
      self.send_start_ns = now_nanos
      self.send_frame0 = self.frame
      self.real_new = {SPAS1_ADDR: False, SPAS2_ADDR: False}
      self.own_next_ns = {SPAS1_ADDR: now_nanos, SPAS2_ADDR: now_nanos}
      self._set_phase("sending", now_nanos)
      return self._update_sending(now_nanos)
    if t > RESET_WAIT_S:
      self.end_phase = "aborted"
      reply = self.reset_reply or "no answer"
      self.reach_verdict = (f"NO RESET: the parking unit kept sending for {RESET_WAIT_S:.0f} s after 11 01 (its answer: {reply}). " +
                            "Nothing sent.")
      self.reason = "unit did not reset"
      self._set_phase("aborted", now_nanos)
    return []

  def _update_sending(self, now_nanos: int) -> list[CanData]:
    t = (now_nanos - self.send_start_ns) / 1e9
    if self.mode == "reach":
      return self._update_reach(now_nanos, t)
    if self.mode in ("angle", "reset"):
      return self._update_angle(now_nanos, t)
    if self.car_frames >= CAR_FRAMES_ABORT:
      self._abort(f"parking unit started sending again ({self.car_frames} frames)", now_nanos)
      return self._update_wind_down(now_nanos)
    if self.mdps_state == 7 and self.handshake_ns:
      self._abort("EPS left parking mode (0x0EA state 7)", now_nanos)
      return self._update_wind_down(now_nanos)
    if t >= SCHEDULE_END_S:
      self.end_phase = "done"
      self._set_phase("done", now_nanos)
      self.counting = False
      return []

    step, state, offset = schedule_at(t)
    if state == 4 and not self.handshake_ns:
      self.handshake_ns = now_nanos
    if state >= 4:
      self.max_angle_move = max(self.max_angle_move, abs(self.cs_angle - self.a0))
    angle = max(-14.5, min(14.5, self.a0 + offset)) if state >= 4 else 0.
    if step != self.last.get("step"):
      self.changed = True
    self.last = {"t": round(t, 2), "step": step, "state": state, "req": round(angle, 1)}
    # 50 Hz, like the parking ECU
    if (self.frame - self.send_frame0) % 2:
      return []
    return self._spas(step, state, angle)

  def _reach_problem(self) -> str:
    if self.mdps_raw != self.reach_b5:
      return "eps"
    if self.bus0_busoff is not None and self.bus0_busoff_start is not None and self.bus0_busoff > self.bus0_busoff_start:
      return f"panda bus 0 went bus-off (count {self.bus0_busoff_start} -> {self.bus0_busoff})"
    if self.bus0_tec >= REACH_TEC_ABORT:
      return f"bus 0 transmit errors at {self.bus0_tec}"
    return ""

  def _update_reach(self, now_nanos: int, t: float) -> list[CanData]:
    problem = self._reach_problem()
    if problem == "eps":
      self.reach_verdict = (f"REACHED: EPS parking mode changed {self.reach_b5:#04x} -> {self.mdps_raw:#04x} at {t:.2f} s " +
                            f"({self.last.get('step', '?')}). Our bus-0 frames get to the steering.")
      self.end_phase, self.reason = "done", "EPS reacted, stopped at once"
      self.wind_down_ns = now_nanos
      self._set_phase("winding_down", now_nanos)
      return self._update_wind_down(now_nanos)
    if problem:
      self._abort(problem, now_nanos)
      return self._update_wind_down(now_nanos)
    if t >= REACH_END_S:
      self.end_phase = "done"
      self._set_phase("done", now_nanos)
      self._reach_finish()
      return []
    step, state = reach_at(t)
    if state == 4 and not self.handshake_ns:
      self.handshake_ns = now_nanos
    if state >= 4:
      self.max_angle_move = max(self.max_angle_move, abs(self.cs_angle - self.a0))
    angle = max(-14.5, min(14.5, self.a0)) if state >= 4 else 0.
    if step != self.last.get("step"):
      self.changed = True
    self.last = {"t": round(t, 2), "step": step, "state": state, "req": round(angle, 1)}
    return self._spas(step, state, angle, lead=True)

  def _angle_stop(self, verdict: str, now_nanos: int) -> list[CanData]:
    self.reach_verdict = verdict
    self._abort(verdict.split(":", maxsplit=1)[0].lower(), now_nanos)
    return self._update_wind_down(now_nanos)

  def _sched(self, t: float) -> tuple[str, int, float]:
    return reset_at(t) if self.mode == "reset" else angle_at(t)

  def _update_angle(self, now_nanos: int, t: float) -> list[CanData]:
    hs_end, end_s = (RESET_HANDSHAKE_S[1], RESET_SCHEDULE[-1][1]) if self.mode == "reset" else (ANGLE_HANDSHAKE_S[1], ANGLE_END_S)
    problem = self._reach_problem()
    if problem and problem != "eps":
      self._abort(problem, now_nanos)
      return self._update_wind_down(now_nanos)
    st, raw = self.mdps_state, "--" if self.mdps_raw is None else f"{self.mdps_raw:#04x}"
    step = self.last.get("step", "?")
    if self.handshake_ns:
      ths = (now_nanos - self.handshake_ns) / 1e9
      if st == 7:
        return self._angle_stop(f"EPS ABORTED: parking mode went to {raw} (7 = aborted) at {t:.2f} s ({step}).", now_nanos)
      if self.t5 is not None and st != 5 and self._sched(t)[1] == 5:
        return self._angle_stop(f"DROPPED: EPS went active (5) {self.t5:.2f} s after our handshake, then to {raw} at {t:.2f} s " +
                                f"({step}). Wheel moved +{self.angle_max:.1f} / {self.angle_min:.1f} deg before that. " +
                                self._diag_summary(), now_nanos)
      if self._sched(t)[1] == 4:
        self.hs_loops += 1
        self.hs_loops4 += st == 4
        self.hs_drops += self._hs_prev == 4 and st != 4
        self._hs_prev = st
      if self.t5 is None and t > hs_end + ANGLE_ACTIVE_WAIT_S:
        return self._angle_stop(f"NOT ACTIVE: EPS parking mode is {raw}, never reached 5 within {ANGLE_ACTIVE_WAIT_S} s of our " +
                                f"first state-5 frame (handshake started {ths:.2f} s ago). {self._diag_summary()}", now_nanos)
    if abs(self.cs_angle - self.a0) > ANGLE_MAX_MOVE:
      return self._angle_stop(f"STOPPED: wheel at {self.cs_angle:.1f} deg, more than {ANGLE_MAX_MOVE:.0f} deg from the start " +
                              f"({self.a0:.1f}), at {t:.2f} s ({step}).", now_nanos)
    if t >= end_s:
      self.end_phase = "done"
      self._set_phase("done", now_nanos)
      self._angle_finish()
      self._reset_note()
      return []
    step, state, offset = self._sched(t)
    if state == 4 and not self.handshake_ns:
      self.handshake_ns, self._hs_prev = now_nanos, self.mdps_state
    if state >= 4:
      move = self.cs_angle - self.a0
      self.max_angle_move = max(self.max_angle_move, abs(move))
      self.angle_max, self.angle_min = max(self.angle_max, move), min(self.angle_min, move)
    # as logged: SPAS1 carries the wheel angle in every state, not only when steering
    angle = max(-14.5, min(14.5, self.a0 + offset if state >= 4 else self.cs_angle))
    # as logged (3 of 3 runs): SPAS2 stays in its handshake form after SPAS1 says 5, and only switches to its active
    # form once the EPS itself shows 5. The first Angle Test switched both together and the EPS fell back to 3.
    s2_step = "handshake" if state == 5 and self.t5 is None else None
    if step != self.last.get("step"):
      self.changed = True
    self.last = {"t": round(t, 2), "step": step, "state": state, "req": round(angle, 1)}
    return self._spas(step, state, angle, lead=True, s2_step=s2_step, blinker=True)

  def _diag_summary(self) -> str:
    hs_len = "60 ms" if self.mode == "reset" else "1 s"
    if self.t4 is None:
      hs = f"Handshake: the EPS never showed 4 during our {hs_len} of 4."
    else:
      pct = round(100 * self.hs_loops4 / self.hs_loops) if self.hs_loops else 0
      hs = (f"Handshake: EPS showed 4 {self.t4:.2f} s in, was at 4 for {pct}% of our {hs_len} of 4 and fell back from 4 " +
            f"{self.hs_drops} time(s).")
    f5 = f"0x0F5 b24 at 05 in {self.f5['on']} of {self.f5['n']} frames while we asked 4/5."
    race = f5
    brake = ("Brake side: " + "; ".join(self.brake_changes) + ".") if self.brake_changes else \
            "Brake side (0x0F5 b24, 0x175 b17): no change (in the car's own runs both go 03 -> 05 with the EPS's 4)."
    return f"{hs} {race} {brake}"

  def _reset_note(self) -> None:
    """Reset test: add what the unit did to the verdict once sending has fully ended (it may come back in the wind down)."""
    if self.mode == "reset" and self.reach_verdict and "Reset: 11 01" not in self.reach_verdict:
      self.reach_verdict = f"{self.reach_verdict} {self._reset_summary()}"

  def _reset_summary(self) -> str:
    reply = self.reset_reply or "no answer"
    quiet = f"quiet {self.quiet_t:.2f} s after it" if self.quiet_t is not None else "never went quiet"
    back = f"its frames came back {self.back_t:.2f} s into our sending ({self.back_frame})" if self.back_t is not None else \
           "its frames never came back while we sent"
    return f"Reset: 11 01 {reply}, unit {quiet}, {back}."

  def _angle_finish(self) -> None:
    if self.reach_verdict:
      return
    got = f"+{self.angle_max:.1f} / {self.angle_min:.1f} deg from the start (asked +5 / -5)"
    t5 = f"active {self.t5:.2f} s after the handshake and stayed there" if self.t5 is not None else "active"
    if self.angle_max >= 4.0 and self.angle_min <= -4.0:
      self.reach_verdict = f"STEERED: EPS went {t5}, and the wheel followed our angle: {got}. No hardware needed so far."
    elif self.max_angle_move >= 1.0:
      self.reach_verdict = f"PARTLY: EPS went {t5}, but the wheel only moved {got}. {self._diag_summary()}"
    else:
      self.reach_verdict = f"HELD, NO MOVE: EPS went {t5}, but the wheel didn't follow: {got}. {self._diag_summary()}"

  def _reach_finish(self) -> None:
    if self.reach_verdict:
      return
    moved = "" if self.max_angle_move < 1.0 else f" Wheel moved {self.max_angle_move:.1f} deg (hands?)."
    car = f" The car's own 0x165 changed: {'; '.join(self.real_165_changes)}." if self.real_165_changes else ""
    self.reach_verdict = (f"NO REACTION: EPS parking mode stayed {self.reach_b5:#04x} through ready, two handshakes and " +
                          f"3 s active. From bus 0 our parking frames don't get to the steering, or it ignores them.{moved}{car}")

  def _update_wind_down(self, now_nanos: int) -> list[CanData]:
    t = (now_nanos - self.wind_down_ns) / 1e9
    self.counting = False
    if t >= WIND_DOWN_READY_S + WIND_DOWN_IDLE_S:
      self._set_phase(self.end_phase, now_nanos)
      if self.mode == "reach" and self.end_phase == "done":
        self._reach_finish()
      if self.mode in ("angle", "reset") and self.end_phase == "done":
        self._angle_finish()
      self._reset_note()
      return []
    step = "ready" if t < WIND_DOWN_READY_S else "idle"
    self.last = {**self.last, "step": f"wind down: {step}", "state": 3, "req": 0.}
    if self.mode in ("reach", "angle", "reset"):
      return self._spas(step, 3, 0., lead=True)
    if (self.frame - self.send_frame0) % 2:
      return []
    return self._spas(step, 3, 0.)

  def _spas(self, step: str, state: int, angle: float, lead: bool = False, s2_step: str | None = None,
            blinker: bool = False) -> list[CanData]:
    s1 = bytearray(24)
    s1[3] = SPAS1_IDLE_B3 if step == "idle" else SPAS1_ON_B3
    s1[11] = (state & 0x7) << 2
    s1[12:14] = int(round(angle * 10)).to_bytes(2, "little", signed=True)
    s1[14] = 0x02
    s2_step = s2_step or step
    if s2_step == "idle":
      s2 = bytearray(SPAS2_IDLE)
    elif s2_step == "ready":
      s2 = bytearray(SPAS2_READY)
    elif s2_step == "handshake":
      s2 = bytearray(SPAS2_HANDSHAKE)
    else:
      s2 = bytearray(SPAS2_ACTIVE)
    # never a gear request (panda blocks bits 0-4); the angle test sets the turn signal request like the real unit
    s2[16] = SPAS2_BLINKER if blinker and s2_step != "idle" else 0
    if not lead:
      return [self._finish(SPAS1_ADDR, s1), self._finish(SPAS2_ADDR, s2)]
    out = []
    for addr, dat in ((SPAS1_ADDR, s1), (SPAS2_ADDR, s2)):
      fresh = self.real_cnt[addr] is not None and self.now_ns - self.real_last_ns[addr] < REACH_LEAD_TIMEOUT_S * 1e9
      if fresh:
        if not self.real_new[addr]:
          continue
        # right after the car's frame, with its counter + 1
        self.real_new[addr] = False
        self.counters[addr] = (self.real_cnt[addr] + 1) % 256
        self.reach_sent["lead"] += 1
      else:
        if self.now_ns < self.own_next_ns[addr]:
          continue
        self.own_next_ns[addr] = self.now_ns + 20_000_000
        self.reach_sent["own"] += 1
      out.append(self._finish(addr, dat))
    return out

  def _finish(self, addr: int, dat: bytearray) -> CanData:
    dat[2] = self.counters[addr]
    self.counters[addr] = (self.counters[addr] + 1) % 256
    crc = hkg_can_fd_checksum(addr, None, dat)
    dat[0], dat[1] = crc & 0xFF, crc >> 8
    return CanData(addr, bytes(dat), self.bus)

  def status(self) -> dict:
    self.changed = False
    return {
      "phase": self.phase,
      "mode": self.mode,
      "reason": self.reason,
      **self.last,
      "diag_addr": f"{self.diag_addr:#x}",
      "diag_bus": self.diag_bus,
      "diag_obd": self.diag_obd,
      "obd_wanted": self.want_obd,
      "obd_on": self.obd_on,
      "diag_log": self.diag_log[-5:],
      "hold_s": round((self.now_ns - self.hold_start_ns) / 1e9, 0) if self.phase == "holding" else None,
      "replies": self.replies,
      "bus1_frames_1s": sum(self._bus1_1s),
      "silenced": self.silenced,
      "car_frames_1s": sum(self._car_1s),
      "car_frames_before": self.car_frames_before,
      "car_frames_check": self.car_frames_check,
      "start_angle": round(self.a0, 1),
      "angle": round(self.cs_angle, 1),
      "max_move": round(self.max_angle_move, 1),
      "torque": round(self.cs_torque, 0),
      "tx_spas1": self.tx_echoed[SPAS1_ADDR],
      "tx_spas2": self.tx_echoed[SPAS2_ADDR],
      "tx_uds": self.tx_echoed["uds"],
      "eps_state": self.mdps_state,
      "eps_max": self.mdps_max,
      "eps_t5": self.t5,
      "eps_changes": self.mdps_changes[-8:],
      "eps_b5": None if self.mdps_raw is None else f"{self.mdps_raw:#04x}",
      "reach_b5": None if self.reach_b5 is None else f"{self.reach_b5:#04x}",
      "verdict": self.reach_verdict,
      "lead_sent": self.reach_sent["lead"],
      "own_sent": self.reach_sent["own"],
      "car_165_changes": self.real_165_changes,
      "bus0_tec": self.bus0_tec,
      "bus0_tec_max": self.bus0_tec_max,
      "angle_max": round(self.angle_max, 1),
      "angle_min": round(self.angle_min, 1),
      "eps_t4": self.t4,
      "hs_at4_pct": round(100 * self.hs_loops4 / self.hs_loops) if self.hs_loops else None,
      "hs_drops": self.hs_drops,
      "brake_changes": self.brake_changes,
      "f5_on": self.f5["on"],
      "f5_n": self.f5["n"],
      "reset_reply": self.reset_reply,
      "quiet_t": self.quiet_t,
      "back_t": self.back_t,
      "back_frame": self.back_frame,
    }
