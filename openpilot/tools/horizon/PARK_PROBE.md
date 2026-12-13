# GV60 parking-assist steering probe (parked test)

Test branch only. Question: will the EPS follow a steering angle the comma sends on the parking-assist frames
(SPAS1 0x165, SPAS2 0x16A)? In route 00000238--b9a422cad3 the EPS tracked the parking ECU's angle within ~1 deg,
up to 117 Nm. The 0xCB lane-keeping angle command was tried first (routes 0000023c/0000023d): the EPS ignored it.

## How it works
The parking ECU sends 0x165 / 0x16A itself at 50 Hz on E-CAN (bus 0), the same bus the comma sends on. It has to
go quiet first, or the EPS sees two senders. Same trick as upstream opendbc's CANFD_ENABLE_BLINKERS:
UDS `10 03` (extended session), `28 83 01` (stop sending and receiving, no reply), then `3E 80` (tester present)
every second to keep it quiet. The GV60 parking ECU (0x7B1 -> 0x7B9) answers diagnostics only through the OBD port:
in route 0000021f's boot query it answered tester present and `22 F100` (with "not supported", so no firmware entry)
only while panda bus 1 was switched to the OBD port. So the probe first has pandad switch bus 1 to the OBD port
(param `HyundaiParkProbeObd`, pandad confirms in `HyundaiParkProbeObdOn`, panda control 0xdb, the safety mode stays),
keeps it there for tester present during the whole test, and switches back 0.5 s after waking the unit. Bus 0 is
tried next if the OBD port gets no answer. On the GV60 (LFA steering) openpilot reads and sends nothing on harness
bus 1, so nothing else notices. pandad only switches while onroad and not engaged.

- Panda (opendbc branch `claude/project-thread-310mym`, flag PARK_PROBE = 64, set on the GV60):
  - everything only at a standstill
  - 0x165 steering request (b11 state 4 or 5) only with driver torque within 150 and |angle| <= 15 deg
  - 0x16A b16 (gear request bits 0-3, turn signal request bits 5-7) must be 0, always
  - UDS only `10 03`, `10 01`, `28 83 01`, `3E 80`, only to 0x780-0x7BF, bus 0 or 1 (bus 1 = the OBD port while switched)
- card (`sunnypilot/selfdrive/car/hyundai_park_probe.py`), command param `HyundaiParkProbeCmd`:
  - `check`: quiet the parking ECU, count 0x165 / 0x16A from the car for 1 s, wake it (`10 01`). No steering frames.
  - `start`: the same, then if the car went quiet, 18 s of frames at 50 Hz copied from route 238:
    idle 2 s, parking ready 1 s, handshake (state 4, 3 frames), active (state 5): hold, +5 deg, hold, back,
    -5 deg, hold, back, hold (2.5 deg/s, from the wheel angle at start), ready 0.5 s, idle 0.5 s, then `10 01`.
  - only starts in P, stopped, hands off, wheel within 5 deg of center. Ends early on leaving P, any speed,
    driver torque over 120, EPS state 7 (left parking mode) or the parking ECU sending again.
- Settings > Vehicle: "Parking Steering Probe (parked test)", buttons Quiet Check Only / Full Test / Stop, live status.

Diag address setting (`HyundaiParkProbeDiag`, default `7B1`): `7B1` tries the OBD port then bus 0. Force one path
with `obd:7B1`, `0:7B1` or `1:7B1` (harness bus 1, which never answered).
Must be 0x780-0x7BF (panda limit). Set over SSH:
`echo -n "7B1" > /data/params/d/HyundaiParkProbeDiag`

## Run
1. Settings > Software: target branch `claude/project-thread-310mym`, let it download and build, reboot.
   The panda firmware changed, so it reflashes on start.
2. Car on (READY), in P, foot on the brake, wait for onroad. Wheel near center, hands off.
3. Settings > Vehicle, scroll to the probe row. Tap **Quiet Check Only** first.
   - "Checked" and "after quieting: 0" means the parking unit went quiet. Go to step 4.
   - "OBD port (bus 1): on" should show while it runs. "pandad never put bus 1 on the OBD port" means the device
     isn't running this branch's pandad yet (reboot after the update).
   - "did not answer" means the unit didn't reply on the OBD port or bus 0: send me the route.
   - "still sent N frames" means it answered but kept talking: stop here and send me the route.
4. Tap **Full Test**. Watch the wheel for ~20 s. It should turn about 5 deg left, back, 5 deg right, back.
5. Note the time. SSH status: `cat /data/params/d/HyundaiParkProbeStatus`.

During the test the parking sensors and parking assist are off, and the cluster may show a parking warning.
Everything comes back a few seconds after the test ends, and always after a car restart.

## Reading it
| You see | Meaning |
|---|---|
| Wheel turns +5 / -5, EPS parking mode reached 5 | The EPS takes angle from us on the parking path. Big find. |
| EPS mode 3 -> 4 -> 5, wheel still | The EPS accepted the handshake but wants something else (gear, speed, a 0x16A field) |
| EPS mode stays 3 | It ignored the handshake (in P, or a missing field) |
| EPS mode 7 | It accepted, then cancelled; the timing says why |
| Frames sent 0 | Panda blocked it or old firmware |

## Revert
Settings > Software: target branch back to `claude/confident-einstein-en596q`, reboot.

## If Quiet Check says "did not answer" on the OBD port
The screen now shows "Bus 1 car frames" and the raw replies from 0x7B9. In the "no answer" line, 0 car frames on
bus 1 while on the OBD port means the switch worked; hundreds (the radars, about 480/s) mean bus 1 never left the
harness. openpilot's own startup query showed that pattern: harness bus 1 went quiet while multiplexed.

`park_probe_obd_test.py` repeats the startup query's conditions with openpilot stopped (panda in ELM327 mode,
bus 1 on the OBD port): tester present, `10 03`, and if that answers, `28 83 01` with a 0x165 count, then `10 01`.
Car on, in P. On the comma:
`tmux kill-session -t comma; cd /data/openpilot; PYTHONPATH=/data/openpilot python3 tools/horizon/park_probe_obd_test.py; sudo reboot`

## Startup-style Check (button, no SSH)
Route 0000023f showed the OBD switch works (bus 1 car frames dropped to 0) but the unit stayed silent to `10 03`,
while the startup query on the same drive got answers to `3E 00` and `22 F100`. The button
**Settings > Vehicle > Startup-style Check** runs the SSH script's steps from inside openpilot: card asks pandad for
the startup query's own mode (ELM327 safety, bus 1 on the OBD port, relay open; `HyundaiParkProbeElm` /
`HyundaiParkProbeElmOn`), then 1 s baseline, `02 3E 00`, `02 10 03` (two tries), and if `50 03`: wait 50 ms, then one
at a time until one is accepted: `28 83 01` (upstream/StarPilot disable_ecu), `28 03 01`, `28 01 01`, `85 02`,
`28 03 01` again, `27 01` (seed read only, never a key), with `3E 80` each second. If one is accepted, 3 s of 0x165
counts. Always restores: `28 00 01`, `85 01` if `85 02` was sent, `10 01`, then a 2 s count.

Prior art (Dec 13): StarPilot and upstream flag the Ioniq 6 `CANFD_NO_RADAR_DISABLE` (its ADAS ECU answers 28 with
`7F 28 22`), so neither has a working Ioniq 6 disable. Their 0x7B1 disable (blinker cars) is `10 03` + `28 83 01` at
startup, then `3E 80` to 0x7B1 every 1 s. Collin's Jan 2026 patch (from WhoFP) says the disable must happen with the
car on but not READY; run the check in both states. If no `50 03`, one `10 03` on bus 0. Then pandad puts the car's
safety mode back. Results (steps, every 0x7B9 reply, verdict) go to `HyundaiParkStartupStatus` and the screen.
Car in P only; leaving P stops it (waking the unit first). No steering frames. openpilot may show a "controls
mismatch" or CAN alert while it runs. A car restart clears everything if anything looks off afterwards.
