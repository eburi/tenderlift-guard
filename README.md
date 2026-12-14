# Tenderlift Guard

An ESPHome node on Snowdrop that listens, receive only, for the Quick RRC
tender-lift remote and asks Home Assistant to power the Quick receiver (a
Scheiber Bloc9 output) for a limited time. It also watches for a stuck or
self-transmitting remote.

**Stage: guard firmware built and flashed (Step 3), not yet commissioned.** No
remote is learned, the device is not yet added to Home Assistant, and the HA
automations of Step 4 do not exist. Until a remote is learned it never asks for
power.

## Hardware

Heltec WiFi LoRa 32 V3: ESP32-S3 (8 MB flash, no PSRAM), SX1262, CP2102 USB
bridge. MAC `ac:a7:04:3a:84:c0`. Identified on 2026-12-11 from esptool and the
boot log of the Meshtastic firmware it shipped with.

The SX1262 receives FSK/GFSK and LoRa only. It cannot receive OOK.

## Files

| File | Purpose |
|---|---|
| `tenderlift-guard.yaml` | ESPHome config; secrets come from the HA instance's `secrets.yaml` |
| `tenderlift_battery.h` | LiPo voltage → SOC curve and battery status; desk test `tests/test_battery.cpp` |
| `tenderlift_guard.h` | frame decoding and the request / arm / fault state machine; no ESPHome dependency |
| `tests/test_guard.cpp` | desk test of the state machine |
| `tenderlift-probe.yaml`, `tenderlift_probe.h` | the Step 2 signal probe (same device name; flashing it replaces the guard) |
| `tools/` | serial log reader and a helper that presses the device's buttons over its API |
| `docs/quick-rrc-signal.md` | what the remote transmits |

```sh
c++ -std=c++17 -Wall -I. tests/test_guard.cpp -o /tmp/test_guard && /tmp/test_guard
c++ -std=c++17 -Wall -I. tests/test_battery.cpp -o /tmp/test_battery && /tmp/test_battery
```

## How it behaves

- **IDLE → PENDING:** a press of a learned remote is a request. Nothing is powered.
- **PENDING → ARMED:** the arming sequence: three or more presses of UP,
  then three or more presses of DOWN, then at least 2 s of silence. A DOWN too
  early or an UP after the DOWNs starts the count again; more than 3 s between
  two presses abandons the request. Holding a button or pressing one button
  repeatedly never arms, and because arming needs the silence at the end, a
  remote that is stuck transmitting can reach FAULT but never ARMED. With
  confirmation mode Phone the sequence is ignored and only the phone confirms.
- **ARMED:** the guard asks HA to switch `switch.scheiber_tenderlift` on and
  off again when the arm window ends. Every press restarts the window. The
  first press only requests power; press again to move the lift.
- **Switched on by hand in HA:** followed as ARMED, with the same auto-off
  unless "Auto-off for manual activation" is off.
- **FAULT:** a learned remote transmitting without a release for longer than the
  stuck-TX threshold while the receiver is off (120 s while armed, so a normal
  lift run is not a fault), or more than 20 presses in 30 s. The receiver is
  switched off, HA gets an event and a persistent notification, and the fault
  stays latched, across reboots, until "Clear fault" or until it recovers.
- **Fault recovery:** once the learned remotes have sent nothing for "Fault
  auto-recovery" (5 min, 0 = never) the fault clears itself and the guard is
  IDLE again. Every frame of a learned remote, and a reboot, starts that time
  again, so a remote that is still transmitting stays in FAULT. The display
  shows the time left.
- **Lockout:** requests are ignored and reported; the fault guard keeps working.
- **Reboot:** comes up IDLE (or FAULT if latched) and switches the receiver off
  if it finds it on.
- **Events:** `esphome.tenderlift_guard` with `type` (`request`,
  `confirm_request`, `armed`, `disarmed`, `unconfirmed`, `request_ignored`,
  `fault`, `fault_cleared`, `learned`, `learn_failed`, `unknown_remote`) and
  `detail`.
- **Unlearned remote:** asks for nothing. While the guard is idle it shows
  `unknown remote <ID>` on the display and in "Last event" and fires an
  `unknown_remote` event, once per remote and again after 60 s of silence.

The fingerprint of a remote is bytes 1–4 of its frame (`00001234` in the
examples and tests; the real remote's ID is not published).

## Battery

The board's LiPo (JST connector, onboard charger) is measured every 60 s:
GPIO37 connects the 390k/100k divider, GPIO1 reads it. GPIO37's polarity
differs between V3 revisions, so both levels are sampled and the higher reading
is used; the log line `VBAT divider is enabled by GPIO37 HIGH|LOW` tells which
this board is.

- HA: `Battery` (%), `Battery voltage` (V, diagnostic), `Battery status`
  (absent, charging / on external power, discharging, low, critical).
- OLED: battery icon top right, percent under it, bolt on external power,
  blinking when low or critical, `--` without a battery.
- Critical (< 5 %): disarms the receiver and turns the display off. RX and the
  fault guard keep running.
- The SOC is voltage based: it reads high while charging. "Charging / on
  external power" is a heuristic (≥ 4.15 V); the V3 has no charge-status pin.
- Calibrate once with a multimeter: `vbat_factor` = 4.9 × measured / reported.
- A LiPo in a hot locker is a risk: keep it out of direct heat, use a cell with
  a protection PCB, and don't let it charge above ~45 °C.

## Commissioning

1. In HA, add the discovered ESPHome device "Tenderlift Guard".
2. In the ESPHome integration, open the device's options and enable **Allow
   the device to perform Home Assistant actions**. Without it the guard cannot
   switch the receiver, on or off.
3. Press "Learn remote" (or hold the PRG button 3 s), then press UP three
   times and DOWN three times within 30 s.
4. Repeat step 3 for each further remote, one remote per run. Up to three
   are stored; "Learned remotes" lists them and "Forget remotes" removes all.

## Build and flash

The source of truth is this directory. It is copied to `/config/esphome/` on
Snowdrop's Home Assistant and compiled by the ESPHome add-on there:

```sh
for f in tenderlift-guard.yaml tenderlift_guard.h tenderlift_battery.h; do
  ssh root@snowdrop.local "cat > /config/esphome/$f" < $f
done
ssh root@snowdrop.local 'docker exec app_5c53de3b_esphome esphome compile /config/esphome/tenderlift-guard.yaml'
```

The config uses `fonts/Roboto-Medium.ttf`, which already exists in
`/config/esphome/fonts/` on Snowdrop.

## Rules

1. Never transmit. No `sx126x.send_packet`, no `sx126x.set_mode_tx`.
2. Fail safe is receiver off.

## License

Apache License 2.0, see [LICENSE](LICENSE).
