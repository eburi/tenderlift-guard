#pragma once
// Tenderlift Guard: frame decoding and the request / arm / fault state machine.
//
// Plain C++ with no ESPHome dependency, so tests/test_guard.cpp runs it on a
// desk. The YAML feeds it frames, the HA switch state and a 100 ms tick, and
// carries out the actions it queues. It never asks for anything but the
// receiver's power switch and events; the radio is receive only.
//
// Frame (docs/quick-rrc-signal.md), 8 bytes after Manchester decoding:
//   [0] type: 0x51 button held, 0xB6 released
//   [1..4] remote ID / fixed header   <- the fingerprint
//   [5] flags  [6] button (1 UP, 2 DOWN)  [7] CRC-8 poly 0x07 init 0x00

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace tlg {

static const uint8_t TYPE_BUTTON = 0x51;
static const uint8_t TYPE_RELEASE = 0xB6;
static const int MAX_REMOTES = 3;

// A press ends on its release frame. If both release frames are lost it ends
// after this gap. Deliberately long (the repeat interval is 20 ms): a stalled
// main loop must not split one held press into a "double press".
static const uint32_t PRESS_GAP_MS = 400;
static const int SEQ_MIN = 3;  // presses of UP, then of DOWN, that make the arming sequence
static const uint8_t BUTTON_UP = 1, BUTTON_DOWN = 2;
static const uint32_t PHONE_TIMEOUT_MS = 60000;   // phone confirmation window
static const uint32_t LEARN_MS = 30000;
static const uint32_t ARMED_HOLD_MAX_MS = 120000;  // longest plausible lift run
static const uint32_t BURST_WINDOW_MS = 30000;     // more than BURST_MAX presses
static const int BURST_MAX = 20;                   //   in this window is a fault
static const uint32_t ON_GRACE_MS = 15000;         // time for HA to report "on"
static const uint32_t OFF_RETRY_MS = 5000;
static const uint32_t UNKNOWN_QUIET_MS = 60000;    // report an unlearned remote again after this silence

enum class State { IDLE, PENDING, ARMED, FAULT, LEARNING };
enum class Confirm { GESTURE, PHONE, BOTH };
enum class Sw { UNKNOWN, OFF, ON };
enum class Act { RECEIVER_ON, RECEIVER_OFF, EVENT, NOTIFY_FAULT, SAVE };

struct Action {
  Act act;
  std::string type, detail;
};

struct Config {
  uint32_t arm_window_ms{600000}, stuck_ms{8000};
  uint32_t gap_ms{3000};    // longest pause between two presses of the sequence
  uint32_t pause_ms{2000};  // quiet time after the sequence before it arms
  uint32_t fault_recover_ms{300000};  // a fault clears itself after this long without frames; 0 = never
  Confirm confirm{Confirm::GESTURE};
  bool lockout{false}, manual_auto_off{true};
};

inline uint8_t crc8(const uint8_t *data, int len) {
  uint8_t c = 0;
  for (int i = 0; i < len; i++) {
    c ^= data[i];
    for (int b = 0; b < 8; b++)
      c = (c & 0x80) ? (uint8_t) ((c << 1) ^ 0x07) : (uint8_t) (c << 1);
  }
  return c;
}

// 16 on-air bytes -> 8 data bytes (bit pair 01 = 0, 10 = 1). False when a
// pair is not Manchester or the CRC does not match.
inline bool decode(const uint8_t *air, uint8_t *out) {
  for (int i = 0; i < 8; i++) {
    uint16_t w = (uint16_t) ((air[2 * i] << 8) | air[2 * i + 1]);
    uint8_t v = 0;
    for (int b = 14; b >= 0; b -= 2) {
      uint8_t pair = (w >> b) & 3;
      if (pair != 1 && pair != 2)
        return false;
      v = (uint8_t) ((v << 1) | (pair == 2));
    }
    out[i] = v;
  }
  return crc8(out, 7) == out[7];
}

inline bool past(uint32_t now, uint32_t deadline) { return (int32_t) (now - deadline) >= 0; }

class Guard {
 public:
  Config cfg;
  uint32_t ids[MAX_REMOTES] = {0, 0, 0};  // 0 = empty slot
  State state{State::IDLE};
  Sw sw{Sw::UNKNOWN};
  uint32_t matched{0}, foreign{0};
  float last_rssi{0};
  std::string last_event{"started"};
  uint32_t last_activity{0};

  // --- inputs -------------------------------------------------------------

  // restore after boot: learned IDs are set in ids[] directly
  void restore_fault(bool latched) {
    if (latched)
      state = State::FAULT, last_event = "fault (latched before reboot)";
  }

  void on_frame(const uint8_t *f, float rssi, uint32_t now) {
    uint32_t id = ((uint32_t) f[1] << 24) | ((uint32_t) f[2] << 16) | ((uint32_t) f[3] << 8) | f[4];
    if (state == State::LEARNING) {
      learn_frame_(f[0], id, now);
      return;
    }
    if (!known_(id)) {
      foreign++;
      unknown_frame_(f[0], id, now);
      return;
    }
    matched++;
    last_rssi = rssi;
    last_activity = now;
    fault_quiet_since_ = now;
    fault_quiet_valid_ = true;
    if (f[0] == TYPE_BUTTON) {
      if (!press_active_)
        press_begin_(now, f[6]);
      press_last_ = now;
    } else if (f[0] == TYPE_RELEASE && press_active_) {
      press_end_(now);
    }
  }

  void on_switch(Sw s, uint32_t now) {
    sw = s;
    if (s == Sw::UNKNOWN)
      return;
    if (!boot_checked_) {
      // Fail safe: after a reboot the receiver must not stay powered.
      boot_checked_ = true;
      if (s == Sw::ON) {
        receiver_off_(now);
        event_("disarmed", "receiver was on after reboot");
      }
      return;
    }
    if (s == Sw::OFF) {
      off_pending_ = false;
      if (state == State::ARMED && on_seen_)
        to_idle_("disarmed", "switched off in HA", now);
    } else if (state == State::ARMED) {
      on_seen_ = true;
    }
  }

  void tick(uint32_t now) {
    if (press_active_ && now - press_last_ > PRESS_GAP_MS)
      press_end_(press_last_);
    if (press_active_ && state != State::FAULT) {
      uint32_t limit = state == State::ARMED ? ARMED_HOLD_MAX_MS : cfg.stuck_ms;
      if (now - press_start_ > limit)
        fault_("remote transmitting continuously for " + std::to_string(limit / 1000) + " s", now);
    }

    switch (state) {
      case State::IDLE:
        adopt_manual_(now);
        break;
      case State::PENDING:
        if (!press_active_) {
          bool phone = cfg.confirm != Confirm::GESTURE;
          bool gesture = cfg.confirm != Confirm::PHONE && !cfg.lockout;
          uint32_t deadline = pending_press_end_ + cfg.gap_ms;
          if (phone && !past(deadline, pending_start_ + PHONE_TIMEOUT_MS))
            deadline = pending_start_ + PHONE_TIMEOUT_MS;
          if (gesture && sequence_complete()) {
            // the remote has been quiet since the sequence: it is not stuck
            if (now - pending_press_end_ >= cfg.pause_ms)
              arm_("sequence", now);
          } else if (past(now, deadline)) {
            to_idle_("unconfirmed", "unconfirmed request", now);
          }
        }
        if (state == State::PENDING)
          adopt_manual_(now);
        break;
      case State::ARMED:
        if (!timed_ && cfg.manual_auto_off) {
          timed_ = true;
          armed_until_ = now + cfg.arm_window_ms;
        }
        if (timed_ && past(now, armed_until_)) {
          receiver_off_(now);
          to_idle_("disarmed", "arm window expired", now);
        } else if (!on_seen_ && sw == Sw::OFF && now - armed_at_ > ON_GRACE_MS) {
          to_idle_("disarmed", "receiver did not switch on", now);
        }
        break;
      case State::LEARNING:
        if (learn_press_active_ && now - learn_last_ > PRESS_GAP_MS)
          learn_press_active_ = false;
        if (past(now, learn_until_) || (learn_presses_ >= 6 && !learn_press_active_))
          learn_finish_(now);
        break;
      case State::FAULT:
        // Recovery: the learned remotes have been silent for the whole period,
        // so nothing is stuck. After a reboot the period starts again.
        if (!fault_quiet_valid_) {
          fault_quiet_valid_ = true;
          fault_quiet_since_ = now;
        }
        if (cfg.fault_recover_ms > 0 && !press_active_ && past(now, fault_quiet_since_ + cfg.fault_recover_ms))
          clear_fault(now, "fault cleared automatically: remote quiet for " +
                               std::to_string(cfg.fault_recover_ms / 60000) + " min");
        break;
    }

    // keep asking for "off" until HA reports it
    if (off_pending_ && sw != Sw::OFF && now - off_sent_ > OFF_RETRY_MS) {
      actions_.push_back({Act::RECEIVER_OFF, "", ""});
      off_sent_ = now;
    }
  }

  // --- commands from HA -----------------------------------------------------

  void learn_start(uint32_t now) {
    last_activity = now;
    if (state != State::IDLE) {
      last_event = std::string("cannot learn while ") + state_name();
      return;
    }
    state = State::LEARNING;
    learn_until_ = now + LEARN_MS;
    learn_id_ = 0;
    learn_frames_ = learn_presses_ = 0;
    learn_mixed_ = learn_press_active_ = false;
    last_event = "learning";
  }

  void forget(uint32_t now) {
    for (auto &id : ids)
      id = 0;
    actions_.push_back({Act::SAVE, "", ""});
    last_event = "remotes forgotten";
    last_activity = now;
  }

  void clear_fault(uint32_t now, const std::string &detail = "fault cleared") {
    if (state != State::FAULT)
      return;
    state = State::IDLE;
    actions_.push_back({Act::SAVE, "", ""});
    event_("fault_cleared", detail);
    last_activity = now;
  }

  void confirm(uint32_t now) {  // phone confirmation
    if (state == State::PENDING && cfg.confirm != Confirm::GESTURE && !cfg.lockout)
      arm_("confirmed by phone", now);
  }

  void disarm(uint32_t now, const char *why = "disarmed from HA") {
    if (state == State::ARMED || state == State::PENDING) {
      receiver_off_(now);
      to_idle_("disarmed", why, now);
    }
  }

  // --- outputs ----------------------------------------------------------------

  std::vector<Action> take_actions() {
    std::vector<Action> a;
    a.swap(actions_);
    return a;
  }

  bool fault_latched() const { return state == State::FAULT; }
  bool press_active() const { return press_active_; }
  int seq_up() const { return seq_up_; }
  int seq_down() const { return seq_down_; }
  bool sequence_complete() const { return seq_up_ >= SEQ_MIN && seq_down_ >= SEQ_MIN; }

  const char *state_name() const {
    switch (state) {
      case State::IDLE:
        return "IDLE";
      case State::PENDING:
        return "PENDING";
      case State::ARMED:
        return "ARMED";
      case State::FAULT:
        return "FAULT";
      default:
        return "LEARNING";
    }
  }

  // seconds left in the arm window; 0 when not armed or armed without a limit
  uint32_t remaining_s(uint32_t now) const {
    if (state != State::ARMED || !timed_ || past(now, armed_until_))
      return 0;
    return (armed_until_ - now + 999) / 1000;
  }

  // seconds until a fault clears itself if the remote stays quiet; 0 = it will not
  uint32_t fault_remaining_s(uint32_t now) const {
    if (state != State::FAULT || cfg.fault_recover_ms == 0 || !fault_quiet_valid_)
      return 0;
    uint32_t until = fault_quiet_since_ + cfg.fault_recover_ms;
    return past(now, until) ? 1 : (until - now + 999) / 1000;
  }

  uint32_t learn_remaining_s(uint32_t now) const {
    return state == State::LEARNING && !past(now, learn_until_) ? (learn_until_ - now) / 1000 : 0;
  }

  std::string fingerprints() const {
    std::string s;
    for (uint32_t id : ids) {
      if (id == 0)
        continue;
      char buf[12];
      snprintf(buf, sizeof(buf), "%08X", (unsigned) id);
      s += (s.empty() ? "" : ", ") + std::string(buf);
    }
    return s.empty() ? "none" : s;
  }

 protected:
  bool known_(uint32_t id) const {
    for (uint32_t k : ids) {
      if (k != 0 && k == id)
        return true;
    }
    return false;
  }

  void event_(const std::string &type, const std::string &detail) {
    last_event = detail;
    actions_.push_back({Act::EVENT, type, detail});
  }

  void receiver_off_(uint32_t now) {
    actions_.push_back({Act::RECEIVER_OFF, "", ""});
    off_pending_ = true;
    off_sent_ = now;
  }

  void to_idle_(const char *type, const char *detail, uint32_t now) {
    state = State::IDLE;
    last_activity = now;
    event_(type, detail);
  }

  void arm_(const std::string &reason, uint32_t now) {
    state = State::ARMED;
    timed_ = true;
    on_seen_ = false;
    armed_at_ = now;
    armed_until_ = now + cfg.arm_window_ms;
    last_activity = now;
    actions_.push_back({Act::RECEIVER_ON, "", ""});
    event_("armed", reason);
  }

  // The switch is on although the guard did not ask for it: someone switched
  // it in HA. Follow it; the auto-off applies unless the option is disabled.
  void adopt_manual_(uint32_t now) {
    if (sw != Sw::ON || off_pending_)
      return;
    state = State::ARMED;
    on_seen_ = true;
    armed_at_ = now;
    timed_ = cfg.manual_auto_off;
    armed_until_ = now + cfg.arm_window_ms;
    last_activity = now;
    event_("armed", "switched on in HA");
  }

  void fault_(const std::string &reason, uint32_t now) {
    if (state == State::FAULT)
      return;
    state = State::FAULT;
    last_activity = now;
    fault_quiet_since_ = now;
    fault_quiet_valid_ = true;
    receiver_off_(now);
    actions_.push_back({Act::SAVE, "", ""});
    event_("fault", reason);
    actions_.push_back({Act::NOTIFY_FAULT, "", reason});
  }

  // A remote that is not learned never requests anything. While idle, say so
  // (display, "Last event", an unknown_remote event), once per remote and
  // again after UNKNOWN_QUIET_MS without frames from it, so that pressing an
  // unlearned remote does not look like a dead guard.
  void unknown_frame_(uint8_t type, uint32_t id, uint32_t now) {
    bool fresh = id != unknown_id_ || !unknown_seen_ || now - unknown_last_ > UNKNOWN_QUIET_MS;
    if (type != TYPE_BUTTON || state != State::IDLE)
      return;
    unknown_id_ = id;
    unknown_seen_ = true;
    unknown_last_ = now;
    if (!fresh)
      return;
    char buf[32];
    snprintf(buf, sizeof(buf), "unknown remote %08X", (unsigned) id);
    last_activity = now;
    event_("unknown_remote", buf);
  }

  void press_begin_(uint32_t now, uint8_t button) {
    press_active_ = true;
    press_button_ = button;
    press_start_ = press_last_ = now;

    burst_[burst_pos_++ % (BURST_MAX + 1)] = now;
    burst_count_ = burst_count_ < BURST_MAX + 1 ? burst_count_ + 1 : burst_count_;
    if (burst_count_ == BURST_MAX + 1) {
      uint32_t oldest = burst_[burst_pos_ % (BURST_MAX + 1)];
      if (now - oldest < BURST_WINDOW_MS) {
        fault_("more than " + std::to_string(BURST_MAX) + " presses in " + std::to_string(BURST_WINDOW_MS / 1000) +
                   " s",
               now);
      }
    }
    if (state == State::FAULT)
      return;
    if (cfg.lockout) {
      event_("request_ignored", "request ignored: lockout");
      return;
    }
    if (state == State::IDLE) {
      state = State::PENDING;
      pending_start_ = pending_press_end_ = now;
      seq_up_ = seq_down_ = 0;
      event_("request", "request: waiting for confirmation");
      if (cfg.confirm != Confirm::GESTURE)
        actions_.push_back({Act::EVENT, "confirm_request", ""});
    } else if (state == State::ARMED && timed_) {
      armed_until_ = now + cfg.arm_window_ms;
    }
  }

  // The arming sequence: at least SEQ_MIN presses of UP, then at least SEQ_MIN
  // presses of DOWN, then quiet for pause_ms (checked in tick). Presses count
  // when they end. A DOWN too early, an UP after the DOWNs or any other button
  // starts the count again. Arming only after a quiet pause also means a remote
  // that is stuck transmitting can reach FAULT but never ARMED.
  void press_end_(uint32_t t) {
    press_active_ = false;
    if (state == State::ARMED && timed_ && !cfg.lockout) {
      armed_until_ = t + cfg.arm_window_ms;
    } else if (state == State::PENDING) {
      if (press_button_ == BUTTON_UP && seq_down_ == 0) {
        seq_up_++;
      } else if (press_button_ == BUTTON_DOWN && seq_up_ >= SEQ_MIN) {
        seq_down_++;
      } else {
        seq_up_ = press_button_ == BUTTON_UP ? 1 : 0;
        seq_down_ = 0;
      }
      pending_press_end_ = t;
    }
  }

  void learn_frame_(uint8_t type, uint32_t id, uint32_t now) {
    last_activity = now;
    if (type == TYPE_BUTTON) {
      if (learn_frames_ == 0)
        learn_id_ = id;
      else if (id != learn_id_)
        learn_mixed_ = true;
      learn_frames_++;
      if (!learn_press_active_) {
        learn_press_active_ = true;
        learn_presses_++;
      }
      learn_last_ = now;
    } else if (type == TYPE_RELEASE) {
      learn_press_active_ = false;
    }
  }

  void learn_finish_(uint32_t now) {
    state = State::IDLE;
    last_activity = now;
    const char *why = nullptr;
    int slot = -1;
    for (int i = MAX_REMOTES - 1; i >= 0; i--) {
      if (ids[i] == 0)
        slot = i;
    }
    if (learn_frames_ == 0)
      why = "no Quick frames received";
    else if (learn_mixed_)
      why = "frames from more than one remote";
    else if (learn_presses_ < 2)
      why = "only one press seen";
    else if (learn_frames_ < 4)
      why = "too few frames";
    else if (learn_id_ == 0)
      why = "remote ID is zero";
    else if (known_(learn_id_))
      why = "remote already learned";
    else if (slot < 0)
      why = "3 remotes stored, forget them first";
    if (why != nullptr) {
      event_("learn_failed", std::string("learning failed - ") + why);
      return;
    }
    ids[slot] = learn_id_;
    actions_.push_back({Act::SAVE, "", ""});
    char buf[32];
    snprintf(buf, sizeof(buf), "learned %08X", (unsigned) learn_id_);
    event_("learned", buf);
  }

  std::vector<Action> actions_;
  // press tracking
  bool press_active_{false};
  uint32_t press_start_{0}, press_last_{0};
  uint8_t press_button_{0};
  uint32_t burst_[BURST_MAX + 1] = {};
  uint32_t burst_pos_{0}, burst_count_{0};
  // pending
  uint32_t pending_start_{0}, pending_press_end_{0};
  int seq_up_{0}, seq_down_{0};
  // armed
  bool timed_{true}, on_seen_{false};
  uint32_t armed_at_{0}, armed_until_{0};
  // receiver switch
  bool boot_checked_{false}, off_pending_{false};
  uint32_t off_sent_{0};
  // fault recovery: time of the last frame of a learned remote
  uint32_t fault_quiet_since_{0};
  bool fault_quiet_valid_{false};
  // unlearned remote last reported
  uint32_t unknown_id_{0}, unknown_last_{0};
  bool unknown_seen_{false};
  // learning
  uint32_t learn_until_{0}, learn_id_{0}, learn_last_{0};
  int learn_frames_{0}, learn_presses_{0};
  bool learn_mixed_{false}, learn_press_active_{false};
};

inline Guard &guard() {
  static Guard g;
  return g;
}

}  // namespace tlg
