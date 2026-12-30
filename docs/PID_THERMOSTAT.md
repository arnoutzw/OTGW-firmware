# Embedded Weather-Compensated PID Thermostat (ESP8266 OTGW 1.x)

This fork of `OTGW-firmware` (`v1.7.11`) adds a lightweight, zero-allocation weather-compensated PID thermostat directly on the ESP8266, designed for setups where a wall thermostat (such as a **Remeha iSense**) stays connected as:

1. **Room temperature sensor** (OpenTherm MsgID 24, `Tr`)
2. **Manual / schedule setpoint input** (OpenTherm MsgID 16, `TrSet`)
3. **Hardware failsafe** (via PIC 6.x `CS>=8.0` expiry + explicit release)

## Why use this instead of `TT=` on a Remeha iSense?

On PIC `gateway 6.x`, changing a remote override on a Remeha iSense (`TStatISense = 1`) forces a clear-before-set cycle (`TrOverride = 0.00` → 42 s fallback to the iSense's internal setpoint → new override). By regulating the boiler/heat pump directly with `CS=` (MsgID 1) and `CH=` (MsgID 0):

- Target changes from Home Assistant take effect **immediately** (no 42 s fallback jump).
- Physical dial turns or schedule steps on the Remeha iSense (`TrSet` changes >= 0.05 °C) are **automatically adopted** as the new PID target (`PIDfollowisense = true`).
- Optional LCD mirroring (`PIDsynctoisense = true`, off by default) sends `TT=` to the iSense on every new target, and once after a restart, with a 95 s suppression window so the 42 s clear-before-set blip is ignored.

## Hardware Failsafe Design (PIC 6.x)

- **Heating:** sends `CH=1` and `CS=<flow_setpoint>` (clamped to `[PIDminflow, PIDmaxflow]`, refreshed every 25 s).
- **Idle / Mode Off:** sends `CH=0` and `CS=8.00` (refreshed every 25 s). Because `CS >= 8.0 °C`, PIC 6.x `CommandExpiry` stays armed — if the ESP8266 ever hangs, crashes, or loses power, the PIC automatically expires `CS=` after 60–120 s and restores both `MsgID 0` (`CH`) and `MsgID 1` (`TSet`) transparently back to the Remeha iSense.
- **Stale room temperature or PID disabled:** immediately sends `CH=1` and `CS=0`, handing full control back to the Remeha iSense.

## Control Loop

- **Weather-compensated base curve:** `baseFlow = curveOffset + curveSlope * max(0, target - Toutside)` (falls back to `10.0 °C` if `Toutside` is unavailable/stale > 30 min).
- **PID trim:** proportional (`Kp * error`), anti-windup integral (`Ki * integral(error)`, clamped `±10 °C`, frozen during DHW draws, output saturation and while the boiler does not follow the heat demand; while idle it drains towards zero as long as the room is at most 0.5 °C above target), and EMA-filtered derivative on measurement (`Kd`, default `0.0`).
- **Self-learning curve (`learn`, off by default):** in a settled run the integral is what the curve lacks, so it moves gradually (time constant 48 h of settled heating) into a learned correction on `curveSlope` and `curveOffset`. The flow setpoint does not change by that. The two settings themselves stay as they are.
  - It learns only after an hour of heating without a break or hot water, with the room within 0.3 °C of the target, known outside and boiler water temperatures (`MsgID 27`, `25`) and the setpoint between its limits.
  - Water more than 1 °C warmer than asked means the boiler is at its minimum; then the integral does not go down and nothing negative is learned. If the water did follow, overshoot after a run may take the integral to `-2 °C`, which is how a curve that is too high comes down.
  - The learned curve stays within a slope of 0.2 to 1.5 and an offset of 15 to 35 °C. It is saved at most every 6 hours, so a restart can lose the last few hours.
  - Setting `curve_slope` or `curve_offset`, or sending `forget_learned`, clears it. With `learn` off it is kept but not used.
- **Climb to a higher target (`climb`, off by default):** the curve gives the water that holds a temperature, not the water that reaches it soon. With `climb` on, a target raised by more than 0.05 °C adds `climb_boost` to the flow setpoint. A start-up further than `climb_taper` below the target does the same.
  - Over the last `climb_taper` degrees the boost goes down in proportion to the error, while the integral runs faster to take over what is still needed. The climb ends 0.025 °C below the target.
  - Heat pumps that regulate their compressor on the difference between requested and measured water wind up when the request is far ahead, and then keep running at full power after the water has passed it. During a climb the request therefore stays 0.4 times the wanted difference ahead of the water (`MsgID 25`), at least 1 °C, or 5 °C while the pump is at rest. It goes up without the limit of 1 °C per minute; going down keeps that limit.
  - During hot water, or without a recent water temperature, the request does not follow the water, because the sensor may then show the hot water circuit.
  - The curve learns nothing during a climb and for 12 hours after it.
  - With `climb` off the control law is unchanged.
- **Values for the thermostat (not stored):** what the heat pump does not give, Home Assistant can supply. While the PID is enabled the thermostat gets it as the answer (`SR=`); without a new figure for 10 minutes, or with the PID disabled, it gets the boiler's own answer again (`CR=`). Send them on a change and at least every 10 minutes. `GET` gives `-1` for one that is missing. An iSense remembers that the boiler does not support a `MsgID` and only asks again after a restart, so restart it once when the values are there.
  - `power`: compressor in % (`MsgID 17`); an iSense asks for it but was not seen to show it.
  - `tank_temp`: hot water tank in °C (`MsgID 29`), shown by an iSense as solar boiler temperature.
  - `ch_starts`, `ch_hours`: starts and hours for heating (`MsgID 116`, `120`).
  - `dhw_starts`, `dhw_hours`: the same for hot water (`MsgID 119`, `123`).
- **Continuous request (`continuous`, off by default):** no room hysteresis. In mode `heat` the request stays on and only its temperature follows the curve and the PID, down to `min_flow`; `deadband`, `min_on_s` and `min_off_s` do nothing. The heat pump decides itself when to stop and start.
- **Heat-pump compressor protection:** hysteresis deadband (`±0.15 °C` default), minimum on-time (`600 s` default), and minimum off-time (`300 s` default). Heating stops only after the room has been above the deadband for 5 minutes, the flow setpoint moves at most 1 °C per minute within a run, and a takeover while the boiler already heats keeps it running.

## Home Assistant MQTT Auto-Discovery

Announced automatically under the existing OTGW device:

- **`climate` — PID Thermostat:** `off` / `heat`, instant target control (`<pub>/pid/target` & `<sub >/pid/target`), current temperature from `<pub>/Tr`, action from `<pub>/pid/action`.
- **`switch` — PID Thermostat Enable:** opt-in master enable (`OFF` by default after flashing).
- **Diagnostic `sensor`s:** `PID State` (`disabled`, `off`, `idle`, `heating`, `failsafe`), `PID Flow Setpoint`, `PID Base Flow`, `PID P Term`, `PID I Term`.

Additional MQTT tuning subtopics under `<topTopic>/set/<nodeId>/pid/`:
`enable`, `mode`, `target`, `kp`, `ki`, `kd`, `curve_slope`, `curve_offset`, `continuous`, `learn`, `climb`, `climb_boost`, `climb_taper`, `min_flow`, `max_flow`, `deadband`, `follow_isense`, `sync_to_isense`, `power`, `tank_temp`, `ch_starts`, `ch_hours`, `dhw_starts`, `dhw_hours`.

## REST API (`/api/v2/pid`)

- `GET /api/v2/pid` — returns current configuration and live PID terms/state as JSON.
- `POST /api/v2/pid` — updates any subset of fields, persists to LittleFS `/settings.ini`, and runs an immediate control step, e.g.:

```bash
curl -X POST http://<otgw-ip>/api/v2/pid \
  -H 'Content-Type: application/json' \
  -d '{"enabled":true,"target":19.5,"curve_slope":0.7,"curve_offset":20.0,"min_flow":22.0,"max_flow":45.0}'
```

## Defaults (tuned for modulating heat pump, e.g. Weheat Sparrow P60)

| Setting | Default | Range |
|---|---|---|
| `PIDenabled` | `false` | `true` / `false` |
| `PIDmode` | `heat` | `heat` / `off` |
| `PIDtarget` | `19.0` °C | `12.0 .. 30.0` |
| `PIDfollowisense` | `true` | `true` / `false` |
| `PIDsynctoisense` | `false` | `true` / `false` |
| `PIDcurveslope` | `0.70` | `0.0 .. 5.0` |
| `PIDcurveoffset` | `20.0` °C | `10.0 .. 50.0` |
| `PIDcontinuous` | `false` | `true` / `false` |
| `PIDlearn` | `false` | `true` / `false` |
| `PIDclimb` | `false` | `true` / `false` |
| `PIDclimbboost` | `10.0` °C | `0.0 .. 30.0` |
| `PIDclimbtaper` | `0.5` °C | `0.1 .. 3.0` |
| `PIDlearnedslope` | `0.0` | written by the gateway |
| `PIDlearnedoffset` | `0.0` °C | written by the gateway |
| `PIDkp` | `10.0` | `0.0 .. 50.0` |
| `PIDki` | `0.0020` | `0.0 .. 0.1` |
| `PIDkd` | `0.0` | `0.0 .. 500.0` |
| `PIDminflow` | `22.0` °C | `15.0 .. 70.0` |
| `PIDmaxflow` | `45.0` °C | `20.0 .. 80.0` |
| `PIDdeadband` | `0.15` °C | `0.0 .. 2.0` |
| `PIDminonsec` | `600` s | `0 .. 3600` |
| `PIDminoffsec` | `300` s | `0 .. 3600` |
| `PIDsensortimeout` | `300` s | `60 .. 3600` |
