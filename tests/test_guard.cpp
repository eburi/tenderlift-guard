// Desk test of the guard state machine: c++ -std=c++17 -I. tests/test_guard.cpp -o /tmp/t && /tmp/t
#include "tenderlift_guard.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace tlg;

static const uint8_t UP[8] = {0x51, 0x00, 0x00, 0x12, 0x34, 0x00, 0x01, 0x4F};
static const uint8_t DOWN[8] = {0x51, 0x00, 0x00, 0x12, 0x34, 0x00, 0x02, 0x46};
static const uint8_t REL[8] = {0xB6, 0x00, 0x00, 0x12, 0x34, 0x80, 0x00, 0x83};
static const uint8_t OTHER[8] = {0x51, 0x00, 0x00, 0x99, 0x17, 0x00, 0x01, 0x00};  // another remote (CRC unused here)

struct Sim {
  Guard g;
  uint32_t now{4000000000u};  // near the 32-bit wrap on purpose
  int on{0}, off{0}, faults{0};
  std::vector<std::string> events;

  void drain() {
    for (auto &a : g.take_actions()) {
      if (a.act == Act::RECEIVER_ON) {
        on++;
        g.on_switch(Sw::ON, now);  // HA switches and reports back
      } else if (a.act == Act::RECEIVER_OFF) {
        off++;
        g.on_switch(Sw::OFF, now);
      } else if (a.act == Act::EVENT) {
        events.push_back(a.type);
      } else if (a.act == Act::NOTIFY_FAULT) {
        faults++;
      }
    }
  }
  void wait(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 100) {
      now += 100;
      g.tick(now);
      drain();
    }
  }
  // hold a button for ms, then release (two release frames like the remote)
  void press(const uint8_t *f, uint32_t ms, bool release = true) {
    for (uint32_t t = 0; t < ms; t += 20) {
      g.on_frame(f, -60, now);
      now += 20;
      if (t % 100 == 0) {
        g.tick(now);
        drain();
      }
    }
    if (release) {
      g.on_frame(REL, -60, now);
      g.on_frame(REL, -60, now + 20);
    }
    g.tick(now);
    drain();
  }
  bool saw(const char *type) {
    for (auto &e : events)
      if (e == type)
        return true;
    return false;
  }
  // n short presses of one button, 0.6 s apart
  void taps(const uint8_t *f, int n) {
    for (int i = 0; i < n; i++) { press(f, 200); wait(600); }
  }
  void sequence() { taps(UP, 3); taps(DOWN, 3); wait(2000); }
  static Sim learned() {
    Sim s;
    s.g.ids[0] = 0x00001234;
    s.g.on_switch(Sw::OFF, s.now);
    return s;
  }
};

#define CHECK(c) \
  do { \
    if (!(c)) { \
      printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); \
      return 1; \
    } \
  } while (0)

int main() {
  {  // decode: on-air bytes in the captured format, with an example remote ID
    const uint8_t air[16] = {0x66, 0x56, 0x55, 0x55, 0x55, 0x55, 0x56, 0x59, 0x5a, 0x65, 0x55, 0x55, 0x55, 0x56, 0x65, 0xaa};
    uint8_t f[8];
    CHECK(decode(air, f) && memcmp(f, UP, 8) == 0);
    uint8_t bad[16];
    memcpy(bad, air, 16);
    bad[15] = 0xa6;  // flips a data bit: CRC must fail
    CHECK(!decode(bad, f));
    bad[15] = 0xa7;  // not Manchester
    CHECK(!decode(bad, f));
  }
  {  // nothing learned: never requests power
    Sim s;
    s.g.on_switch(Sw::OFF, s.now);
    s.press(UP, 200); s.wait(500); s.press(UP, 200); s.wait(5000);
    CHECK(s.on == 0 && s.g.state == State::IDLE && s.g.foreign > 0);
  }
  {  // learning with one press is rejected
    Sim s;
    s.g.on_switch(Sw::OFF, s.now);
    s.g.learn_start(s.now);
    s.press(UP, 200); s.wait(31000);
    CHECK(s.g.state == State::IDLE && s.saw("learn_failed") && s.g.ids[0] == 0);
  }
  {  // learning succeeds; a second remote mixed in is rejected
    Sim s;
    s.g.on_switch(Sw::OFF, s.now);
    s.g.learn_start(s.now);
    for (int i = 0; i < 3; i++) { s.press(UP, 200); s.wait(600); }
    for (int i = 0; i < 3; i++) { s.press(DOWN, 200); s.wait(600); }
    CHECK(s.g.state == State::IDLE && s.saw("learned") && s.g.ids[0] == 0x00001234 && s.on == 0);
    CHECK(s.g.fingerprints() == "00001234");
    Sim m;
    m.g.on_switch(Sw::OFF, m.now);
    m.g.learn_start(m.now);
    m.press(UP, 200); m.wait(600); m.press(OTHER, 200); m.wait(31000);
    CHECK(m.saw("learn_failed") && m.g.ids[0] == 0);
  }
  {  // single press: PENDING, times out, receiver never powered
    Sim s = Sim::learned();
    s.press(UP, 200);
    CHECK(s.g.state == State::PENDING);
    s.wait(3500);
    CHECK(s.g.state == State::IDLE && s.on == 0 && s.saw("unconfirmed"));
  }
  {  // the sequence arms after its pause; a press extends; window expires
    Sim s = Sim::learned();
    s.taps(UP, 3); s.taps(DOWN, 3);
    CHECK(s.g.state == State::PENDING && s.on == 0);  // not before the pause
    s.wait(1500);
    CHECK(s.g.state == State::ARMED && s.on == 1);
    s.wait(300000);
    s.press(DOWN, 3000);
    CHECK(s.g.remaining_s(s.now) > 590);
    s.wait(599000);
    CHECK(s.g.state == State::ARMED);
    s.wait(2000);
    CHECK(s.g.state == State::IDLE && s.off == 1 && s.saw("disarmed"));
  }
  {  // more than three of each is fine
    Sim s = Sim::learned();
    s.taps(UP, 5); s.taps(DOWN, 4); s.wait(2000);
    CHECK(s.g.state == State::ARMED);
  }
  {  // things that must NOT arm
    Sim a = Sim::learned();  // any number of presses of one button
    a.taps(UP, 8); a.wait(5000);
    CHECK(a.on == 0 && a.g.state == State::IDLE);
    Sim b = Sim::learned();  // double press, long hold
    b.taps(UP, 2); b.press(UP, 3000); b.wait(5000);
    CHECK(b.on == 0);
    Sim c = Sim::learned();  // too few of either
    c.taps(UP, 2); c.taps(DOWN, 3); c.wait(5000);
    CHECK(c.on == 0);
    Sim d = Sim::learned();
    d.taps(UP, 3); d.taps(DOWN, 2); d.wait(5000);
    CHECK(d.on == 0);
    Sim e = Sim::learned();  // wrong order
    e.taps(DOWN, 3); e.taps(UP, 3); e.wait(5000);
    CHECK(e.on == 0);
    Sim f = Sim::learned();  // an UP after the DOWNs, inside the pause
    f.taps(UP, 3); f.taps(DOWN, 3); f.taps(UP, 1); f.wait(5000);
    CHECK(f.on == 0);
    Sim g = Sim::learned();  // a pause that is too long inside the sequence
    g.taps(UP, 3); g.wait(3500); g.taps(DOWN, 3); g.wait(5000);
    CHECK(g.on == 0);
    Sim h = Sim::learned();  // a mistake, then the full sequence, does arm
    h.taps(UP, 3); h.taps(DOWN, 1); h.taps(UP, 3); h.taps(DOWN, 3); h.wait(2000);
    CHECK(h.g.state == State::ARMED);
  }
  {  // one held press with a 300 ms reception hole is still one press
    Sim s = Sim::learned();
    s.press(UP, 500, false); s.now += 300; s.press(UP, 500);
    CHECK(s.g.state == State::PENDING && s.g.seq_up() == 1);
  }
  {  // stuck transmitter while idle: FAULT, never ARMED, latched
    Sim s = Sim::learned();
    s.press(UP, 9000, false);
    CHECK(s.g.state == State::FAULT && s.on == 0 && s.off >= 1 && s.faults == 1);
    s.sequence();
    CHECK(s.g.state == State::FAULT && s.on == 0);
    s.g.clear_fault(s.now);
    CHECK(s.g.state == State::IDLE);
  }
  {  // stuck transmitter while armed: a normal long lift run is fine, 2+ min is a fault
    Sim s = Sim::learned();
    s.sequence();
    s.press(UP, 60000);
    CHECK(s.g.state == State::ARMED);
    s.press(UP, 121000, false);
    CHECK(s.g.state == State::FAULT && s.off >= 1);
  }
  {  // flicker: many presses in a short time is a fault
    Sim s = Sim::learned();
    s.g.cfg.confirm = Confirm::PHONE;  // so the presses do not arm
    for (int i = 0; i < 25 && s.g.state != State::FAULT; i++) { s.press(UP, 100); s.wait(500); }
    CHECK(s.g.state == State::FAULT && s.on == 0);
  }
  {  // lockout: no arming, fault guard still works
    Sim s = Sim::learned();
    s.g.cfg.lockout = true;
    s.sequence();
    CHECK(s.g.state == State::IDLE && s.on == 0 && s.saw("request_ignored"));
    s.press(UP, 9000, false);
    CHECK(s.g.state == State::FAULT);
  }
  {  // phone confirmation
    Sim s = Sim::learned();
    s.g.cfg.confirm = Confirm::PHONE;
    s.sequence();
    CHECK(s.g.state == State::PENDING && s.on == 0 && s.saw("confirm_request"));
    s.g.confirm(s.now); s.drain();
    CHECK(s.g.state == State::ARMED && s.on == 1);
    Sim t = Sim::learned();
    t.g.cfg.confirm = Confirm::PHONE;
    t.press(UP, 200); t.wait(61000);
    CHECK(t.g.state == State::IDLE && t.on == 0);
    t.g.confirm(t.now); t.drain();
    CHECK(t.on == 0);
  }
  {  // manual switch-on in HA: followed, auto-off applies; manual off returns to IDLE
    Sim s = Sim::learned();
    s.g.on_switch(Sw::ON, s.now); s.wait(200);
    CHECK(s.g.state == State::ARMED && s.on == 0);
    s.g.on_switch(Sw::OFF, s.now); s.wait(200);
    CHECK(s.g.state == State::IDLE && s.off == 0);
    s.g.on_switch(Sw::ON, s.now); s.wait(601000);
    CHECK(s.g.state == State::IDLE && s.off == 1);
    s.g.cfg.manual_auto_off = false;
    s.g.on_switch(Sw::ON, s.now); s.wait(3600000);
    CHECK(s.g.state == State::ARMED && s.off == 1);
  }
  {  // reboot: comes up IDLE, receiver found on is switched off, fault stays latched
    Sim s;
    s.g.ids[0] = 0x00001234;
    s.g.on_switch(Sw::ON, s.now); s.drain(); s.wait(500);
    CHECK(s.g.state == State::IDLE && s.off == 1 && s.on == 0);
    Sim f;
    f.g.ids[0] = 0x00001234;
    f.g.restore_fault(true);
    f.g.on_switch(Sw::OFF, f.now);
    f.sequence();
    CHECK(f.g.state == State::FAULT && f.on == 0);
  }
  {  // HA never reports "on": give up, back to IDLE
    Sim s = Sim::learned();
    auto step = [&](const uint8_t *f) {  // like press(), but the actions are lost
      for (uint32_t t = 0; t < 200; t += 20) { s.g.on_frame(f, -60, s.now); s.now += 20; }
      s.g.on_frame(REL, -60, s.now);
      for (int i = 0; i < 6; i++) { s.now += 100; s.g.tick(s.now); }
    };
    for (int i = 0; i < 3; i++) step(UP);
    for (int i = 0; i < 3; i++) step(DOWN);
    for (int i = 0; i < 20; i++) { s.now += 100; s.g.tick(s.now); }
    CHECK(s.g.state == State::ARMED);
    s.g.take_actions();
    for (int i = 0; i < 200; i++) { s.now += 100; s.g.tick(s.now); s.g.take_actions(); }
    CHECK(s.g.state == State::IDLE);
  }
  {  // an unlearned remote is reported, once per burst of presses, and asks for nothing
    Sim s = Sim::learned();
    s.taps(OTHER, 6);
    int n = 0;
    for (auto &e : s.events) n += e == "unknown_remote";
    CHECK(n == 1 && s.on == 0 && s.g.state == State::IDLE && s.g.last_event == "unknown remote 00009917");
    s.wait(61000);
    s.press(OTHER, 200);
    n = 0;
    for (auto &e : s.events) n += e == "unknown_remote";
    CHECK(n == 2);
  }
  {  // a second remote is learned next to the first; both arm, forgetting removes both
    Sim s = Sim::learned();
    s.g.learn_start(s.now);
    s.taps(OTHER, 6); s.wait(1000);
    CHECK(s.saw("learned") && s.g.ids[0] == 0x00001234 && s.g.ids[1] == 0x00009917);
    CHECK(s.g.fingerprints() == "00001234, 00009917");
    s.g.learn_start(s.now);  // learning it again is refused
    s.taps(OTHER, 6); s.wait(1000);
    CHECK(s.saw("learn_failed") && s.g.ids[2] == 0);
    uint8_t up2[8], down2[8];
    memcpy(up2, OTHER, 8);
    memcpy(down2, OTHER, 8);
    down2[6] = BUTTON_DOWN;
    s.taps(up2, 3); s.taps(down2, 3); s.wait(2000);
    CHECK(s.g.state == State::ARMED && s.on == 1 && !s.saw("unknown_remote"));
    s.g.disarm(s.now);
    s.drain();
    s.sequence();  // the first remote still works
    CHECK(s.g.state == State::ARMED && s.on == 2);
    s.g.disarm(s.now);
    s.drain();
    s.g.forget(s.now);
    CHECK(s.g.fingerprints() == "none");
  }
  {  // a fault clears itself once the remote has been quiet for the recovery time
    Sim s = Sim::learned();
    s.press(UP, 9000, false);  // stuck transmitting
    CHECK(s.g.state == State::FAULT && s.faults == 1);
    s.wait(200000);
    CHECK(s.g.state == State::FAULT);
    s.press(UP, 200);  // any frame of the remote starts the quiet time again
    s.wait(200000);
    CHECK(s.g.state == State::FAULT && s.g.fault_remaining_s(s.now) > 0);
    s.wait(101000);
    CHECK(s.g.state == State::IDLE && s.saw("fault_cleared") && !s.g.fault_latched() && s.on == 0);
    s.sequence();  // and the guard works again
    CHECK(s.g.state == State::ARMED && s.on == 1);

    Sim t = Sim::learned();  // a remote that keeps transmitting never recovers
    t.press(UP, 400000, false);
    CHECK(t.g.state == State::FAULT);

    Sim u = Sim::learned();  // recovery disabled: latched until cleared by hand
    u.g.cfg.fault_recover_ms = 0;
    u.press(UP, 9000, false);
    u.wait(3600000);
    CHECK(u.g.state == State::FAULT && u.g.fault_remaining_s(u.now) == 0);
    u.g.clear_fault(u.now);
    CHECK(u.g.state == State::IDLE);

    Sim v = Sim::learned();  // latched across a reboot: the quiet time starts at boot
    v.g.restore_fault(true);
    v.wait(299000);
    CHECK(v.g.state == State::FAULT);
    v.wait(2000);
    CHECK(v.g.state == State::IDLE);
  }
  printf("all guard tests passed\n");
  return 0;
}
