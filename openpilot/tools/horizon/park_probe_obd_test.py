import time
from panda import Panda
from opendbc.car.structs import CarParams

REQ, RSP = 0x7B1, 0x7B9
p = Panda()
p.set_safety_mode(CarParams.SafetyModel.elm327, 0)  # 0 = bus 1 goes to the OBD port, same as openpilot's startup query
p.can_clear(0xFFFF)
last_hb = 0.


def listen(sec):
  global last_hb
  end = time.monotonic() + sec
  replies, n165, n_bus1 = [], 0, 0
  while time.monotonic() < end:
    if time.monotonic() - last_hb > 0.5:
      p.send_heartbeat()  # without this the panda goes silent after ~5 s
      last_hb = time.monotonic()
    for m in p.can_recv():
      addr, dat, bus = m[0], bytes(m[-2]), m[-1]
      if addr == RSP and bus in (0, 1):
        replies.append(f"bus {bus}: {dat.hex()}")
      elif addr == 0x165 and bus == 0:
        n165 += 1
      elif bus == 1 and not 0x700 <= addr < 0x800:
        n_bus1 += 1
    time.sleep(0.005)
  return replies, n165, n_bus1


def send(dat, bus=1):
  p.can_send(REQ, bytes(dat).ljust(8, b"\x00"), bus)


r, n165, n1 = listen(1.0)
print(f"1. baseline 1 s: 0x165 on bus 0 = {n165} (expect about 50), car frames on bus 1 = {n1} (0 = bus 1 is on the OBD port)")
send(b"\x02\x3e\x00")
print("2. tester present 3E 00 on OBD:", listen(0.3)[0] or "no reply")
send(b"\x02\x10\x03")
r = listen(0.5)[0]
print("3. 10 03 on OBD:", r or "no reply")
if not any(x.split(": ")[1][2:6] == "5003" for x in r):
  send(b"\x02\x10\x03", bus=0)
  print("4. 10 03 on bus 0:", listen(0.5)[0] or "no reply")
  print("no 50 03 from the parking unit, stopping here")
else:
  send(b"\x03\x28\x83\x01")
  for i in range(3):
    r, n165, _ = listen(1.0)
    print(f"4.{i + 1} after 28 83 01, second {i + 1}: 0x165 on bus 0 = {n165} (expect 0)", r or "")
    send(b"\x02\x3e\x80")
  send(b"\x02\x10\x01")
  r, n165, _ = listen(2.0)
  print(f"5. after 10 01, 2 s: 0x165 on bus 0 = {n165} (expect about 100)", r or "")
p.set_safety_mode(CarParams.SafetyModel.noOutput, 0)
print("done, now run: sudo reboot")
