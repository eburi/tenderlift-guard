# Quick RRC remote signal

Status: **measured 2026-12-11** with one remote (P02), board and remote on the same desk. See Results.

## Method

There is no SDR aboard, so the remote is characterised with the Heltec V3's own
SX1262 running the probe firmware (`tenderlift_probe.h`). The radio only
receives.

1. **Coarse sweep**, 868–870 MHz in 25 kHz steps, max-hold for 20 s while a
   button on the remote is held: gives the centre frequency.
2. **Fine sweep**, about ±100 kHz around the peak in 5 kHz steps: one hump
   means OOK or a narrow signal, two humps at ±deviation mean FSK.
3. **Envelope capture** at the centre: the RSSI envelope at about 50 µs per
   sample for 150 ms, then one sample per 20 ms for 8 s. Shows on/off keying,
   burst length and repeat interval.
4. If FSK: set the radio's packet mode from the measured bit rate and
   deviation and read packets.

Limits of this method: RSSI only, no IQ. Bit rate and deviation come out
approximate, and a remote that hops or sends bursts shorter than a sweep pass
(about 0.5 s for 81 bins) needs the button held.

## Driving the probe

```sh
# on the Mac, board on USB: read the probe's log lines
python3 tools/listen.py 30 probe

# press buttons / set numbers over the device API (runs in the ESPHome add-on)
ssh root@snowdrop.local 'docker exec app_5c53de3b_esphome python3 \
  /config/esphome/.tenderlift-press.py "Probe centre=869" "Probe span=2000" \
  "Probe step=25" "Probe duration=20" "Probe sweep"'
```

`tools/press.py` is the source of `/config/esphome/.tenderlift-press.py`.

## Results

### 2026-12-11, no remote transmitting (baseline)

Sweep 868.000–870.000 MHz, 25 kHz steps, 29.3 kHz receive bandwidth, 10 s,
19 passes, board on a desk aboard Snowdrop: flat, −97 to −101.5 dBm in every
bin, median −99.5 dBm. Nothing stood out of the noise.

### Remote, 2026-12-11

The UP/DOWN session logged 690 packets (the sequence 3 short UP, held UP,
3 short DOWN, held DOWN, done twice). The raw log is not published, because
the remote has no rolling code and its frames could be replayed.

| Property | Value | How it was found |
|---|---|---|
| Centre frequency | about 869.795 MHz (nominal is probably 869.800) | fine sweep, 5 kHz steps: occupied 869.745–869.845 MHz |
| Modulation | 2-FSK (constant envelope within a burst) | envelope capture; the FSK demodulator decodes it |
| Symbol rate | 50 kbit/s on air, Manchester coded, so 25 kbit/s of data | only 50 000 of ten tried rates produced packets |
| Deviation | not measured; the ~100 kHz occupied width suggests roughly ±25 kHz | sweep width only. The SX1262 does not need it to receive |
| Preamble | alternating bits (0xAA…) | the demodulator synchronises on `AAAA` |
| Sync word | `C1 94` | constant first two bytes after the preamble in every frame |
| Frame | 16 on-air bytes = 8 data bytes after Manchester decoding (`01`→0, `10`→1) | |
| Burst | about 3.6 ms, repeated every 20.4 ms while a button is held | envelope capture, 85 µs per sample |
| Rolling code | **none**: frames were identical across both repetitions | |

Frames, Manchester-decoded. Bytes 1–4 are replaced by the example value
`00 00 12 34` and the CRC is recomputed to match; the real remote's bytes are
not published:

| Event | Frame |
|---|---|
| UP held | `51 00 00 12 34 00 01 4F` |
| DOWN held | `51 00 00 12 34 00 02 46` |
| Button released (sent twice, same for both buttons) | `B6 00 00 12 34 80 00 83` |

| Byte | Meaning | Confidence |
|---|---|---|
| 0 | frame type: `51` button held, `B6` released | observed |
| 1–4 | `00 00 12 34`: remote ID or fixed header | constant here; which bytes are the ID needs a second remote |
| 5 | `00` while held, `80` on release | observed |
| 6 | button: `01` UP, `02` DOWN, `00` on release | UP/DOWN assumes the buttons were pressed in the order asked |
| 7 | CRC-8, polynomial 0x07, initial value 0x00, over bytes 0–6 | fits all three frames; no other polynomial/initial pair does |

A short press was 8 to 9 button frames then 2 release frames, about 0.2 s. The
shortest seen was 1 button frame and 2 release frames.

Open points:

- The packet RSSI read −79 to −89 dBm with the remote next to the board, while
  the raw envelope read −25 dBm. The packet figure included 4 bytes of noise
  after the frame in this capture; re-check with the length set to 16.
- Receive bandwidth was 234 kHz throughout. A narrower filter should give more
  range; to be chosen in the range test.
- Only UP and DOWN were captured. Any other button on the P02 is unknown.

## Decision

FSK, so the Heltec V3's SX1262 can receive it in packet mode: sync `C1 94`,
fixed length 16, Manchester decoding and the CRC-8 check in software.
