"""
horizonpilot TEST: Condition Hunt for the GV60 parking unit (0x7B1 -> 0x7B9). Parked, no steering frames.

Why: every 28 form, at startup and later, came back 7F 28 F3. Even the "enable" form 28 00 01 got F3. F3 is in the
manufacturer's own range of "conditions not correct", so the unit knows service 28 and some Hyundai condition is
not met. This hunts for that condition, reading and logging every reply:

  A. path: 3E 00 / 10 03 to 0x7B1 straight on bus 0 and bus 2. So far it only answered through the OBD port, which
     goes through the car's gateway (CCU); the gateway, not the unit, may be the one saying F3.
  B. identity and state in the default session: 22 F186 (active session), F187-F19E (part number, versions,
     supplier, VIN), F100, F1A0, and 19 02 FF (stored fault codes, read only).
  C. extended session (10 03): 22 F186, then 28 with every communication type: 03 01, 01 01, 03 02 (network
     management only), 01 02, 03 03, 01 03.
  D. session sweep: 10 04 and 10 40-10 7E from the default session (never 10 02, the programming session). For each
     session the unit accepts: 22 F186, 28 03 01, 28 01 01, then back to 10 01.
  E. read-only ping of 0x730 (3E 00, 22 F187) through the OBD port. Collin's LFA-steering GV60 should have no ADAS
     unit there (StarPilot Dom's GV60 code is for HDA2 cars); nothing is turned off.
  F. gateway control: 10 03, 28 00 01 (the no-op "normal communication" form), 10 01 to the rear corner radar
     0x7B7, which sits on E-CAN and answers on bus 0. Once through the OBD port (via the gateway), once straight on
     bus 0. Both take it: the gateway passes 28 and the F3 is the parking unit's own. OBD refused but bus 0 fine:
     the gateway blocks 28 coming from the OBD port.
  Any 28 that comes back positive: count 0x165 for 1 s, then 28 00 01.
  End: 10 01 to every unit touched, release the ELM327 mode.

Runs in the startup query's ELM327 mode with bus 1 on the OBD port (the mode where the unit answers), in its own
thread with its own CAN socket so card keeps running; card sends our frames. The ELM327 safety mode only lets
8-byte frames to 0x6xx/0x7xx out, so nothing else can be sent. Leaving P or moving stops it (restore first).

DID Read Scan (command "didscan", Dec 14): read only. Sends nothing but 22 (ReadDataByIdentifier, one DID per
request) and the ISO-TP flow control (30 00 00) a long answer needs, in the default session: no session change, no
2E / 31 / 27 / 28 / 11, nothing to restore. Same ELM327 mode, bus 1 on the OBD port. Order:
  1. EPS (0x7D4 -> 0x7DC, MDPS, where the ~409 LKA torque limit is enforced): 22 F100-F1FF (identification)
  2. parking unit (0x7B1): 22 F100-F1FF
  3. EPS: every other DID, 0000-FFFF (~25 min; Stop any time, what it found so far stays)
Every answer is classed: readable (62, data logged), exists but refused (7F 22 with 33 security, 22 conditions,
7E/7F session or F3), not there (7F 22 31), no reply. Every frame also lands in the rlog for offline decoding.
"""
import queue
import threading
import time

from opendbc.car import structs
from opendbc.car.can_definitions import CanData

GearShifter = structs.CarState.GearShifter

PARK_ADDR = 0x7B1
EPS_ADDR = 0x7D4     # MDPS, answers on 0x7DC through the OBD port only
ADAS_ADDR = 0x730
CORNER_ADDR = 0x7B7  # rear corner radar, on E-CAN (bus 0)
SPAS1_ADDR = 0x165
OBD_BUS = 1

ELM_TIMEOUT_S = 3.0
SETTLE_S = 0.3
REPLY_S = 0.2
DID_REPLY_S = 0.35
PENDING_EXTRA_S = 1.5
COUNT_S = 1.0
DEFAULT_SESSION = b"\x02\x10\x01"
MAX_SPEED = 0.05

DIDS = (0xF186, 0xF187, 0xF188, 0xF189, 0xF18A, 0xF18B, 0xF18C, 0xF190, 0xF191, 0xF192, 0xF193, 0xF194, 0xF195,
        0xF197, 0xF19E, 0xF1A0, 0xF100)
COMM_FORMS = ((0x03, 0x01), (0x01, 0x01), (0x03, 0x02), (0x01, 0x02), (0x03, 0x03), (0x01, 0x03))
SWEEP_SESSIONS = (0x04,) + tuple(range(0x40, 0x7F))

RUNNING = ("running",)

SCAN_REPLY_S = 0.25
SCAN_NOREPLY_ABORT = 25   # this many no-replies in a row: the unit stopped answering, stop
ID_DIDS = range(0xF100, 0xF200)
SCAN_PLAN = ((EPS_ADDR, "EPS", ID_DIDS), (PARK_ADDR, "parking unit", ID_DIDS),
             (EPS_ADDR, "EPS", [d for d in range(0x10000) if not 0xF100 <= d <= 0xF1FF]))
SCAN_KEEP = 300


def nrc_name(code: int) -> str:
  return {0x11: "service not supported", 0x12: "subfunction not supported", 0x13: "bad length", 0x22: "conditions not correct",
          0x24: "sequence error", 0x31: "out of range", 0x33: "security locked", 0x7E: "not in this session",
          0x7F: "service not in this session", 0xF3: "Hyundai condition (F3)"}.get(code, f"{code:#04x}")


class StopHunt(Exception):
  pass


class ConditionHunt:
  def __init__(self, available: bool, ecan: int = 0):
    self.available = available
    self.ecan = ecan
    self.phase = "idle"
    self.reason = ""
    self.want_elm = False
    self.elm_on = False
    self.changed = True
    self.cs_gear = None
    self.cs_v = 0.
    self._tx: queue.Queue = queue.Queue()
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None
    self._reset("")

  def _reset(self, mode: str) -> None:
    self.mode = mode
    self.lines: list[str] = []     # human-readable results, in order
    self.sessions_ok: list[str] = []
    self.positives: list[str] = []
    self.notes: list[str] = []
    self.verdict = ""
    self.t0 = 0.
    self.spas = 0
    self.touched: set[tuple[int, int]] = set()
    self.locked: list[str] = []
    self.scan: dict = {}

  # *** card side ***
  def update_state(self, CS) -> None:
    self.cs_gear, self.cs_v = CS.gearShifter, CS.vEgo

  def pop_sends(self) -> list[CanData]:
    out = []
    while True:
      try:
        out.append(self._tx.get_nowait())
      except queue.Empty:
        return out

  def command(self, cmd: str, sock_factory) -> bool:
    if not self.available:
      return False
    if cmd == "stop":
      self._stop.set()
      return True
    if self.phase == "running" or cmd not in ("hunt", "didscan"):
      return False
    if self.cs_gear != GearShifter.park or abs(self.cs_v) > MAX_SPEED:
      self.phase, self.reason = "refused", "car must be in P and stopped"
      self.changed = True
      return False
    self._reset(cmd)
    self._stop.clear()
    self.phase, self.reason = "running", ""
    self.changed = True
    self._thread = threading.Thread(target=self._run, args=(sock_factory,), daemon=True)
    self._thread.start()
    return True

  def status(self) -> dict:
    self.changed = False
    return {"phase": self.phase, "mode": self.mode, "reason": self.reason, "verdict": self.verdict,
            "sessions_ok": self.sessions_ok, "positives": self.positives, "lines": self.lines[-80:],
            "elm_on": self.elm_on, "t": round(time.monotonic() - self.t0, 1) if self.t0 else 0.,
            "locked": self.locked[-SCAN_KEEP:], "scan": self.scan}

  # *** thread ***
  def _line(self, s: str) -> None:
    self.lines.append(f"{time.monotonic() - self.t0:5.1f}s {s}")
    self.changed = True

  def _guard(self) -> None:
    if self._stop.is_set():
      raise StopHunt("stopped by you")
    if self.cs_gear != GearShifter.park or abs(self.cs_v) > MAX_SPEED:
      raise StopHunt("left P or moved")

  def _send(self, addr: int, bus: int, payload: bytes) -> None:
    self._tx.put(CanData(addr, payload.ljust(8, b"\x00"), bus))

  def _recv_frames(self):
    for frames in self.recv():
      yield from frames

  def _drain(self, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
      for addr, _, src in self._recv_frames():
        if addr == SPAS1_ADDR and src == self.ecan:
          self.spas += 1

  def _count_spas(self, seconds: float = COUNT_S) -> int:
    self.spas = 0
    self._drain(seconds)
    return self.spas

  def _ask(self, addr: int, bus: int, payload: bytes, wait: float = REPLY_S) -> bytes | None:
    """Send one single-frame request, return the reassembled reply body (first byte = service + 0x40 or 0x7F)."""
    self._guard()
    self.touched.add((addr, bus))
    self._send(addr, bus, payload)
    sid = payload[1]
    reply_addr = addr + 8
    end = time.monotonic() + wait
    buf, need = b"", 0
    while time.monotonic() < end:
      for a, dat, src in self._recv_frames():
        if a == SPAS1_ADDR and src == self.ecan:
          self.spas += 1
          continue
        if a != reply_addr or src != bus or len(dat) < 2:
          continue
        d = bytes(dat)
        pci = d[0] >> 4
        if pci == 0:  # single frame (classic, or CAN-FD escape 00 LL)
          ln = d[0] & 0xF
          body = d[2:2 + d[1]] if ln == 0 and len(d) > 8 else d[1:1 + ln]
          if not body:
            continue
          if body[0] == 0x7F and len(body) >= 3 and body[1] == sid:
            if body[2] == 0x78:
              end = max(end, time.monotonic() + PENDING_EXTRA_S)
              continue
            return body
          if body[0] == sid + 0x40:
            return body
        elif pci == 1:  # first frame: ask for the rest
          need = ((d[0] & 0xF) << 8) | d[1]
          buf = d[2:]
          self._send(addr, bus, b"\x30\x00\x00")
          end = max(end, time.monotonic() + 0.5)
        elif pci == 2 and need:
          buf += d[1:]
          if len(buf) >= need:
            return buf[:need]
    return None

  @staticmethod
  def _desc(body: bytes | None) -> str:
    if body is None:
      return "no reply"
    if body[0] == 0x7F and len(body) >= 3:
      return f"7F {body[1]:02X} {body[2]:02X} ({nrc_name(body[2])})"
    return "OK " + body.hex(" ")

  @staticmethod
  def _did_text(body: bytes) -> str:
    data = body[3:]
    txt = data.decode("ascii", "replace") if data and all(32 <= c < 127 for c in data.rstrip(b"\x00 ")) else ""
    return f"{data.hex(' ')}" + (f"  '{txt.strip()}'" if txt.strip() else "")

  def _try_comm(self, addr: int, label: str, forms=COMM_FORMS) -> None:
    for ctl, typ in forms:
      body = self._ask(addr, OBD_BUS, bytes([3, 0x28, ctl, typ]), wait=0.4)
      self._line(f"{label} 28 {ctl:02X} {typ:02X}: {self._desc(body)}")
      if body is not None and body[0] == 0x68:
        n = self._count_spas()
        self.positives.append(f"{label} 28 {ctl:02X} {typ:02X} -> 0x165 {n}/s")
        self._line(f"  POSITIVE. 0x165 in 1 s: {n}")
        self._line(f"  restore 28 00 {typ:02X}: {self._desc(self._ask(addr, OBD_BUS, bytes([3, 0x28, 0x00, typ]), wait=0.4))}")

  def _run(self, sock_factory) -> None:
    self.t0 = time.monotonic()
    self.recv = sock_factory()
    try:
      if self.mode == "didscan":
        self._scan()
      else:
        self._hunt()
    except StopHunt as e:
      self.reason = str(e)
      self._line(f"STOPPED: {e}")
    except Exception as e:  # keep card alive whatever happens here
      self.reason = f"error: {e}"
      self._line(f"ERROR: {e}")
    finally:
      try:
        self._restore()
      finally:
        self.want_elm = False
        end = time.monotonic() + ELM_TIMEOUT_S
        while self.elm_on and time.monotonic() < end:
          time.sleep(0.05)
        self.phase = "done" if not self.reason else "aborted"
        self.verdict = self.verdict or self._verdict()
        self.changed = True

  def _restore(self) -> None:
    if self.mode == "didscan":
      return  # only 22 was sent, in the default session: nothing to restore
    for addr, bus in sorted(self.touched):
      self._send(addr, bus, b"\x02\x10\x01")
    if self.touched:
      self._line("restore: 10 01 sent to " + ", ".join(f"{a:#x} bus {b}" for a, b in sorted(self.touched)))
      time.sleep(0.2)

  def _hunt(self) -> None:
    self.want_elm = True
    end = time.monotonic() + ELM_TIMEOUT_S
    while not self.elm_on:
      self._guard()
      if time.monotonic() > end:
        raise StopHunt("pandad never confirmed the ELM327 / OBD mode")
      time.sleep(0.05)
    self._line("ELM327 mode on, bus 1 on the OBD port")
    self._drain(SETTLE_S)
    self._line(f"0x165 from the parking unit in 1 s: {self._count_spas()}")

    # A. direct paths, bypassing the gateway
    for bus in (0, 2):
      tp = self._ask(PARK_ADDR, bus, b"\x02\x3e\x00")
      ext = self._ask(PARK_ADDR, bus, b"\x02\x10\x03")
      self._line(f"A. 0x7B1 direct on bus {bus}: 3E 00 {self._desc(tp)}; 10 03 {self._desc(ext)}")
      if ext is not None and ext[0] == 0x50:
        self.sessions_ok.append(f"10 03 direct bus {bus}")
        for ctl, typ in ((0x03, 0x01), (0x01, 0x01)):
          body = self._ask(PARK_ADDR, bus, bytes([3, 0x28, ctl, typ]), wait=0.4)
          self._line(f"   bus {bus} 28 {ctl:02X} {typ:02X}: {self._desc(body)}")
          if body is not None and body[0] == 0x68:
            n = self._count_spas()
            self.positives.append(f"direct bus {bus} 28 {ctl:02X} {typ:02X} -> 0x165 {n}/s")
            self._ask(PARK_ADDR, bus, bytes([3, 0x28, 0x00, typ]), wait=0.4)
        self._ask(PARK_ADDR, bus, b"\x02\x10\x01")

    # B. identity and state, default session, through the OBD port
    body = self._ask(PARK_ADDR, OBD_BUS, DEFAULT_SESSION)
    self._line(f"B. 10 01: {self._desc(body)}")
    for did in DIDS:
      body = self._ask(PARK_ADDR, OBD_BUS, bytes([3, 0x22, did >> 8, did & 0xFF]), wait=DID_REPLY_S)
      if body is not None and body[0] == 0x62:
        self._line(f"   {did:04X}: {self._did_text(body)}")
      elif body is not None:
        self._line(f"   {did:04X}: {self._desc(body)}")
    body = self._ask(PARK_ADDR, OBD_BUS, b"\x03\x19\x02\xff", wait=0.6)
    if body is not None and body[0] == 0x59:
      dtcs = [body[i:i + 4].hex() for i in range(3, len(body) - 3, 4)]
      self._line(f"   faults stored (19 02 FF): {len(dtcs)}  " + " ".join(dtcs[:12]))
    else:
      self._line(f"   19 02 FF: {self._desc(body)}")

    # C. extended session, every communication type
    ext = self._ask(PARK_ADDR, OBD_BUS, b"\x02\x10\x03")
    self._line(f"C. 10 03: {self._desc(ext)}")
    if ext is not None and ext[0] == 0x50:
      s = self._ask(PARK_ADDR, OBD_BUS, b"\x03\x22\xf1\x86", wait=DID_REPLY_S)
      self._line(f"   F186 active session: {self._desc(s) if s is None or s[0] != 0x62 else s[3:].hex(' ')}")
      self._try_comm(PARK_ADDR, "   10 03:")
    self._ask(PARK_ADDR, OBD_BUS, b"\x02\x10\x01")

    # D. session sweep (never 10 02)
    refused: dict[str, int] = {}
    for sess in SWEEP_SESSIONS:
      body = self._ask(PARK_ADDR, OBD_BUS, bytes([2, 0x10, sess]), wait=0.15)
      if body is not None and body[0] == 0x50:
        self.sessions_ok.append(f"10 {sess:02X}")
        self._line(f"D. 10 {sess:02X}: ACCEPTED {body.hex(' ')}, 0x165 in 1 s: {self._count_spas()}")
        s = self._ask(PARK_ADDR, OBD_BUS, b"\x03\x22\xf1\x86", wait=DID_REPLY_S)
        self._line(f"   F186: {self._desc(s) if s is None or s[0] != 0x62 else s[3:].hex(' ')}")
        self._try_comm(PARK_ADDR, f"   10 {sess:02X}:", forms=((0x03, 0x01), (0x01, 0x01)))
        self._ask(PARK_ADDR, OBD_BUS, b"\x02\x10\x01")
      else:
        k = self._desc(body)
        refused[k] = refused.get(k, 0) + 1
    self._line("D. sweep 10 04, 10 40-7E, refused: " + "; ".join(f"{k} x{v}" for k, v in refused.items()))

    # E. is there an ADAS unit at 0x730? read only, nothing switched
    tp = self._ask(ADAS_ADDR, OBD_BUS, b"\x02\x3e\x00")
    body = self._ask(ADAS_ADDR, OBD_BUS, b"\x03\x22\xf1\x87", wait=DID_REPLY_S)
    part = self._did_text(body) if body is not None and body[0] == 0x62 else self._desc(body)
    self._line(f"E. 0x730 ping (read only): 3E 00 {self._desc(tp)}; F187 {part}")

    # F. gateway control: does service 28 get through the OBD port at all? 28 00 01 is the "normal
    # communication" form, a no-op, sent to the rear corner radar (E-CAN) via the OBD port and straight on bus 0.
    took = {}
    for bus, where in ((OBD_BUS, "via OBD port"), (self.ecan, "on bus 0")):
      ext = self._ask(CORNER_ADDR, bus, b"\x02\x10\x03")
      line = f"F. gateway control, corner radar 0x7B7 {where}: 10 03 {self._desc(ext)}"
      if ext is not None and ext[0] == 0x50:
        body = self._ask(CORNER_ADDR, bus, b"\x03\x28\x00\x01", wait=0.4)
        line += f"; 28 00 01 {self._desc(body)}"
        if body is not None:
          took[bus] = body[0] == 0x68
      self._ask(CORNER_ADDR, bus, b"\x02\x10\x01")
      self._line(line)
    if took.get(OBD_BUS):
      self.notes.append("the gateway passes service 28 from the OBD port (corner radar took 28 00 01), so the F3 comes from the parking unit itself")
    elif took.get(OBD_BUS) is False and took.get(self.ecan):
      self.notes.append("corner radar refused 28 via the OBD port but took it on bus 0: the gateway blocks service 28 coming from the OBD port")
    elif took.get(OBD_BUS) is False:
      self.notes.append("corner radar refused 28 00 01 both ways, so the gateway test can't tell")

  def _elm_on(self) -> None:
    self.want_elm = True
    end = time.monotonic() + ELM_TIMEOUT_S
    while not self.elm_on:
      self._guard()
      if time.monotonic() > end:
        raise StopHunt("pandad never confirmed the ELM327 / OBD mode")
      time.sleep(0.05)
    self._line("ELM327 mode on, bus 1 on the OBD port")
    self._drain(SETTLE_S)

  def _scan(self) -> None:
    self._elm_on()
    total = sum(len(d) for _, _, d in SCAN_PLAN)
    sc = {"step": "", "did": "", "done": 0, "total": total, "readable": 0, "refused": 0, "absent": 0, "noreply": 0,
          "rate": 0.}
    self.scan = sc
    for step, (addr, label, dids) in enumerate(SCAN_PLAN, 1):
      sc["step"] = f"{step}/{len(SCAN_PLAN)} {label} {dids[0]:04X}-{dids[-1]:04X}"
      self._line(f"step {sc['step']} ({addr:#x}), {len(dids)} DIDs")
      before = (sc["readable"], sc["refused"], sc["absent"], sc["noreply"])
      t_step, quiet = time.monotonic(), 0
      for i, did in enumerate(dids):
        body = self._ask(addr, OBD_BUS, bytes([3, 0x22, did >> 8, did & 0xFF]), wait=SCAN_REPLY_S)
        if body is not None and body[0] == 0x7F and len(body) >= 3 and body[2] == 0x21:  # busy, ask once more
          time.sleep(0.05)
          body = self._ask(addr, OBD_BUS, bytes([3, 0x22, did >> 8, did & 0xFF]), wait=SCAN_REPLY_S)
        sc["done"] += 1
        sc["did"] = f"{did:04X}"
        if body is None:
          sc["noreply"] += 1
          quiet += 1
          if quiet >= SCAN_NOREPLY_ABORT:
            raise StopHunt(f"{label} stopped answering at {did:04X} ({quiet} requests in a row with no reply)")
          continue
        quiet = 0
        if body[0] == 0x62:
          sc["readable"] += 1
          data = body[3:]
          txt = data.rstrip(b"\x00 ").decode("ascii", "replace")
          shown = f"'{txt}'" if txt and all(32 <= c < 127 for c in data.rstrip(b"\x00 ")) else data[:40].hex(" ")
          if len(self.positives) < SCAN_KEEP:
            self.positives.append(f"{label} {did:04X} ({len(data)} B): {shown}")
          self._line(f"  {label} {did:04X} READ ({len(data)} B): {shown}")
        elif body[0] == 0x7F and len(body) >= 3 and body[2] == 0x31:
          sc["absent"] += 1
        else:
          sc["refused"] += 1
          if len(self.locked) < SCAN_KEEP:
            self.locked.append(f"{label} {did:04X}: {self._desc(body)}")
        if i % 50 == 49:
          sc["rate"] = round((i + 1) / max(time.monotonic() - t_step, 0.01), 1)
          self.changed = True
      after = (sc["readable"], sc["refused"], sc["absent"], sc["noreply"])
      d = [a - b for a, b in zip(after, before, strict=True)]
      self._line(f"step {step} done in {time.monotonic() - t_step:.0f} s: {d[0]} readable, {d[1]} refused, " +
                 f"{d[2]} not there, {d[3]} no reply")

  def _verdict(self) -> str:
    if self.mode == "didscan":
      sc = self.scan
      if not sc:
        return "Nothing scanned."
      return (f"{sc['readable']} readable, {sc['refused']} exist but refused, {sc['absent']} not there, " +
              f"{sc['noreply']} no reply, {sc['done']} of {sc['total']} DIDs asked.")
    notes = "".join(f" Note: {n}." for n in self.notes)
    if self.positives:
      return "FOUND: " + "; ".join(self.positives) + notes
    extra = [s for s in self.sessions_ok if s not in ("10 03",)]
    return "No 28 form accepted anywhere." + (f" Sessions that exist: {', '.join(extra)}." if extra else " No extra sessions.") + notes
