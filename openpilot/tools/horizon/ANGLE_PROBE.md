# GV60 steering angle interface probe (parked test)

Test branch only. Question: does the GV60 EPS follow an angle request on 0xCB (LFA_ALT, official
ADAS_CMD_35_10ms) sent from the comma? 0x0EA reads MDPS_ADASAciPluginSta = 0 on every frame so far,
so the expected answer is no.

## What's in the build
- Panda (opendbc branch `claude/project-thread-310mym`): new safety flag ANGLE_PROBE (32), set on the GV60.
  0xCB allowed on E-CAN (bus 0) only with the flag. A frame asking for angle control (ADAS_ActvACISta or
  Lvl2Sta >= 2) only at a standstill, driver torque within 150, |angle| <= 15 deg.
- card (`sunnypilot/selfdrive/car/hyundai_angle_probe.py`): on `HyundaiAngleProbeCmd` = `start`, if in P,
  stopped, hands off and the wheel within 5 deg of center, sends one 0xCB frame per 10 ms for ~31 s:
  pass 1 (ADAS_ActvACISta 2): +5 deg, 0, -5 deg, 0; pass 2 (ActvACISta 2 + Lvl2Sta 2): +5 deg, 0.
  Offsets are from the wheel angle at start; torque reduction gain ramps 0 -> 1 -> 0 each pass.
  Aborts on leaving P, any speed, or driver torque over 120, then sends 0.5 s of inactive frames.
- Settings > Vehicle: "Steering Angle Probe (parked test)" with Start / Stop and live status
  (frames confirmed sent, wheel angle, biggest move, 0x0EA b5 / b15 / b18 and every change while running).

## Run
1. Settings > Software: switch the target branch to `claude/project-thread-310mym`, let it download and build, reboot.
   The panda firmware changed, so it reflashes on start.
2. Car on (READY), in P, wait for onroad. Wheel roughly centered, hands off.
3. Tap the screen, Settings > Vehicle, scroll to the probe row. It should say Ready. Tap Start.
4. Watch the wheel for ~31 s. Leave it alone. Stop or touching the wheel ends it early.
5. Bookmark the moment (or note the time). Everything is in the rlog: our frames show as bus 128 echoes,
   the EPS reply is 0x0EA on bus 0.

SSH alternative: `cd /data/openpilot && python -c "from openpilot.common.params import Params; Params().put('HyundaiAngleProbeCmd','start')"`,
status: `cat /data/params/d/HyundaiAngleProbeStatus`.

## Reading it
| You see | Meaning |
|---|---|
| Wheel moves ~5 deg each way | EPS accepts angle control from 0xCB. Big find. |
| Wheel still, 0x0EA b15 / b18 unchanged | EPS ignores 0xCB (expected: angle control not plugged in) |
| 0x0EA b15 high nibble or b18 changes, wheel still | EPS saw it and refused; the new value says why (fault / unavailable) |
| Frames sent stays 0 | Panda blocked it or old firmware |
| Cluster warning / EPS fault | Note it; clears on the next car restart |

0x0EA bytes: b15 = MDPS_ADASAciActvSta (low nibble), MDPS_ADASAciPluginSta (bits 4-5), MDPS_ADAS_AciFltSig (bits 6-7).
b18 = MDPS_ADASAciActvSta_Lv2 (low nibble), MDPS_ADAS_AciFltSig_Lv2 (bits 4-6). b5 low nibble = MDPS_PaModeSta.

## Revert
Settings > Software: target branch back to `claude/confident-einstein-en596q`, reboot (panda reflashes back).
