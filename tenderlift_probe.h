#pragma once
// Commissioning probe for Step 2: characterise the Quick RRC remote with the
// board's own SX1262, because there is no SDR. RECEIVE ONLY: nothing here
// enters TX, and the YAML never calls send_packet or set_mode_tx.
//
// The native sx126x component exposes no instantaneous RSSI, so the two raw
// commands it lacks (GetRssiInst 0x15, SetRfFrequency 0x86) are sent through
// the component's own public SPI device methods.
//
//   sweep    max-hold RSSI over a span while the remote's button is held:
//            finds the centre frequency; a fine sweep shows one hump (OOK) or
//            two humps at +-deviation (FSK).
//   capture  RSSI envelope at one frequency, triggered by signal: bit-level
//            on/off keying, burst length and repeat interval.

#include <algorithm>
#include <string>
#include <vector>

#include "driver/gpio.h"
#include "esphome/components/sx126x/sx126x.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace tlprobe {

using esphome::sx126x::SX126x;
using esphome::sx126x::SX126xBw;

static const char *const TAG = "probe";
static const gpio_num_t BUSY_PIN = GPIO_NUM_13;
static const uint32_t FSK_BW_HZ[21] = {4800,  5800,  7300,   9700,   11700,  14600,  19500,
                                       23400, 29300, 39000,  46900,  58600,  78200,  93800,
                                       117300, 156200, 187200, 234300, 312000, 373600, 467000};

enum class Mode { IDLE, SWEEP, CAPTURE_WAIT, CAPTURE_SLOW, DUMP };

struct State {
  Mode mode{Mode::IDLE};
  // what the radio listens on when the probe is idle
  uint32_t listen_hz{0};
  SX126xBw listen_bw{esphome::sx126x::SX126X_BW_58600};
  // sweep
  uint32_t start_hz{0}, step_hz{0}, until_ms{0};
  uint16_t bins{0}, idx{0}, passes{0};
  std::vector<uint8_t> hold;  // strongest reading per bin, raw (-dBm * 2)
  // capture
  uint32_t capture_hz{0}, fast_us{0};
  uint8_t threshold_raw{0};
  std::vector<uint8_t> fast, slow;
  size_t dump_pos{0};
  // result
  std::string status{"idle"}, result;
  bool result_ready{false};
};

inline State &st() {
  static State s;
  return s;
}

inline float dbm(uint8_t raw) { return raw / -2.0f; }

inline void wait_busy() {
  uint32_t t = esphome::micros();
  while (gpio_get_level(BUSY_PIN) && esphome::micros() - t < 20000) {
  }
}

inline void set_freq(SX126x &r, uint32_t hz) {
  uint32_t f = ((uint64_t) hz << 25) / 32000000ULL;
  r.enable();
  wait_busy();
  r.transfer_byte(0x86);
  r.transfer_byte(f >> 24);
  r.transfer_byte(f >> 16);
  r.transfer_byte(f >> 8);
  r.transfer_byte(f);
  r.disable();
}

inline uint8_t rssi_raw(SX126x &r) {
  r.enable();
  wait_busy();
  r.transfer_byte(0x15);
  r.transfer_byte(0x00);
  uint8_t v = r.transfer_byte(0x00);
  r.disable();
  return v;
}

inline SX126xBw bw_for(uint32_t hz) {
  for (int i = 0; i < 21; i++) {
    if (FSK_BW_HZ[i] >= hz)
      return (SX126xBw) i;
  }
  return esphome::sx126x::SX126X_BW_467000;
}

inline void retune(SX126x &r, uint32_t hz, SX126xBw bw) {
  r.set_frequency(hz);
  r.set_bandwidth(bw);
  r.configure();  // ends in continuous RX
}

inline void set_listen(uint32_t hz, SX126xBw bw) {
  st().listen_hz = hz;
  st().listen_bw = bw;
}

inline void finish(SX126x &r, const std::string &result) {
  State &s = st();
  retune(r, s.listen_hz, s.listen_bw);
  s.mode = Mode::IDLE;
  s.status = "idle";
  s.result = result;
  s.result_ready = true;
  ESP_LOGI(TAG, "RESULT %s", result.c_str());
}

inline void stop(SX126x &r) {
  if (st().mode != Mode::IDLE)
    finish(r, "stopped");
}

inline void start_sweep(SX126x &r, float centre_mhz, float span_khz, float step_khz, float seconds) {
  State &s = st();
  s.step_hz = (uint32_t) (step_khz * 1000.0f);
  s.bins = std::min<uint32_t>(400, (uint32_t) (span_khz / step_khz) + 1);
  s.start_hz = (uint32_t) (centre_mhz * 1e6f) - (s.bins / 2) * s.step_hz;
  s.hold.assign(s.bins, 0xFF);
  s.idx = 0;
  s.passes = 0;
  s.until_ms = esphome::millis() + (uint32_t) (seconds * 1000.0f);
  s.mode = Mode::SWEEP;
  s.status = "sweep: hold a button";
  SX126xBw bw = bw_for(s.step_hz);
  retune(r, (uint32_t) (centre_mhz * 1e6f), bw);
  ESP_LOGI(TAG, "SWEEP start=%u Hz step=%u Hz bins=%u rxbw=%u Hz", (unsigned) s.start_hz, (unsigned) s.step_hz,
           s.bins, (unsigned) FSK_BW_HZ[bw]);
}

inline void start_capture(SX126x &r, float freq_mhz, float bw_khz, float threshold_dbm, float seconds) {
  State &s = st();
  s.capture_hz = (uint32_t) (freq_mhz * 1e6f);
  s.threshold_raw = (uint8_t) (threshold_dbm * -2.0f);
  s.until_ms = esphome::millis() + (uint32_t) (seconds * 1000.0f);
  s.mode = Mode::CAPTURE_WAIT;
  s.status = "capture: press a button";
  SX126xBw bw = bw_for((uint32_t) (bw_khz * 1000.0f));
  retune(r, s.capture_hz, bw);
  ESP_LOGI(TAG, "CAPTURE freq=%u Hz rxbw=%u Hz threshold=%.0f dBm", (unsigned) s.capture_hz,
           (unsigned) FSK_BW_HZ[bw], threshold_dbm);
}

inline void sweep_tick(SX126x &r) {
  State &s = st();
  for (int n = 0; n < 4; n++) {
    r.set_mode_standby(esphome::sx126x::STDBY_XOSC);
    set_freq(r, s.start_hz + s.idx * s.step_hz);
    r.set_mode_rx();
    esphome::delayMicroseconds(1500);
    uint8_t best = 0xFF;
    for (int i = 0; i < 5; i++) {
      best = std::min(best, rssi_raw(r));
      esphome::delayMicroseconds(150);
    }
    s.hold[s.idx] = std::min(s.hold[s.idx], best);
    if (++s.idx >= s.bins) {
      s.idx = 0;
      s.passes++;
    }
  }
  if ((int32_t) (esphome::millis() - s.until_ms) < 0)
    return;

  // one log line per 8 bins: "SWEEPROW <first Hz> <dBm> ..."
  for (uint16_t i = 0; i < s.bins; i += 8) {
    char line[96];
    int len = snprintf(line, sizeof(line), "%u", (unsigned) (s.start_hz + i * s.step_hz));
    for (uint16_t j = i; j < s.bins && j < i + 8; j++)
      len += snprintf(line + len, sizeof(line) - len, " %.1f", dbm(s.hold[j]));
    ESP_LOGI(TAG, "SWEEPROW %s", line);
  }
  uint16_t peak = std::min_element(s.hold.begin(), s.hold.end()) - s.hold.begin();
  std::vector<uint8_t> sorted = s.hold;
  std::sort(sorted.begin(), sorted.end());
  char buf[128];
  snprintf(buf, sizeof(buf), "sweep peak %.3f MHz %.1f dBm, median %.1f dBm, %u passes, step %u kHz",
           (s.start_hz + peak * s.step_hz) / 1e6f, dbm(s.hold[peak]), dbm(sorted[sorted.size() / 2]), s.passes,
           (unsigned) (s.step_hz / 1000));
  finish(r, buf);
}

inline void capture_tick(SX126x &r) {
  State &s = st();
  if (s.mode == Mode::CAPTURE_WAIT) {
    if (rssi_raw(r) > s.threshold_raw) {
      if ((int32_t) (esphome::millis() - s.until_ms) >= 0)
        finish(r, "capture: no signal above threshold");
      return;
    }
    // fast envelope: blocks for roughly 150 ms
    s.fast.resize(3000);
    uint32_t t0 = esphome::micros();
    for (auto &v : s.fast) {
      v = rssi_raw(r);
      esphome::delayMicroseconds(20);
    }
    s.fast_us = (esphome::micros() - t0) / s.fast.size();
    s.slow.clear();
    s.mode = Mode::CAPTURE_SLOW;
    s.status = "capture: keep holding";
    return;
  }
  if (s.mode == Mode::CAPTURE_SLOW) {
    // one sample per tick (strongest of 4): burst length and repeat interval
    uint8_t best = 0xFF;
    for (int i = 0; i < 4; i++)
      best = std::min(best, rssi_raw(r));
    s.slow.push_back(best);
    if (s.slow.size() >= 400) {
      s.dump_pos = 0;
      s.mode = Mode::DUMP;
      s.status = "capture: dumping";
    }
    return;
  }
  // DUMP: hex of raw readings (dBm = -raw/2), a few lines per tick
  for (int n = 0; n < 3; n++) {
    bool fast = s.dump_pos < s.fast.size();
    const std::vector<uint8_t> &src = fast ? s.fast : s.slow;
    size_t pos = fast ? s.dump_pos : s.dump_pos - s.fast.size();
    if (pos >= src.size()) {
      uint8_t lo = *std::min_element(s.fast.begin(), s.fast.end());
      uint8_t hi = *std::max_element(s.fast.begin(), s.fast.end());
      char buf[128];
      snprintf(buf, sizeof(buf), "capture %.3f MHz: fast %u us/sample, envelope %.1f..%.1f dBm", s.capture_hz / 1e6f,
               (unsigned) s.fast_us, dbm(hi), dbm(lo));
      finish(r, buf);
      return;
    }
    char line[132];
    size_t count = std::min<size_t>(64, src.size() - pos);
    for (size_t i = 0; i < count; i++)
      snprintf(line + i * 2, 3, "%02X", src[pos + i]);
    ESP_LOGI(TAG, "%s %u %s", fast ? "FAST" : "SLOW", (unsigned) pos, line);
    s.dump_pos += count;
  }
}

// called every 20 ms; true when a new result is ready to publish
inline bool tick(SX126x &r) {
  State &s = st();
  if (s.mode == Mode::SWEEP)
    sweep_tick(r);
  else if (s.mode != Mode::IDLE)
    capture_tick(r);
  if (!s.result_ready)
    return false;
  s.result_ready = false;
  return true;
}

// Packet-mode sniffer: retune the FSK demodulator at run time so bit rate and
// sync word can be tried without reflashing. Receive only. (The SX126x uses
// the deviation setting for transmit only, so it is not a parameter here.)
inline void sniff(SX126x &r, float freq_mhz, float bitrate, float bw_khz, float length, const std::string &sync_hex) {
  std::vector<uint8_t> sync;
  for (size_t i = 0; i + 1 < sync_hex.size() && sync.size() < 8; i += 2)
    sync.push_back((uint8_t) strtoul(sync_hex.substr(i, 2).c_str(), nullptr, 16));
  SX126xBw bw = bw_for((uint32_t) (bw_khz * 1000.0f));
  uint32_t hz = (uint32_t) (freq_mhz * 1e6f);
  r.set_bitrate((uint32_t) bitrate);
  r.set_sync_value(sync);
  r.set_payload_length((uint8_t) length);
  set_listen(hz, bw);
  retune(r, hz, bw);
  ESP_LOGI(TAG, "SNIFF freq=%u Hz bitrate=%u rxbw=%u Hz len=%u sync=%s", (unsigned) hz, (unsigned) bitrate,
           (unsigned) FSK_BW_HZ[bw], (unsigned) length, sync_hex.c_str());
}

}  // namespace tlprobe
