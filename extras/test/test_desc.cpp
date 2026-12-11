// PC test of the UAC1 descriptor parser on hand-built configuration descriptors.
// g++ -O1 -Wall -std=c++17 -I../../src test_desc.cpp ../../src/uac_desc.c -o test_desc && ./test_desc
#include <cstdio>
#include <vector>
#include "uac_desc.h"

struct Cfg {
  std::vector<uint8_t> b;
  Cfg() { b = {9, 0x02, 0, 0, 3, 1, 0, 0x80, 50}; }
  void add(std::initializer_list<uint8_t> d) { b.insert(b.end(), d); }
  void iface(uint8_t num, uint8_t alt, uint8_t neps, uint8_t sub, uint8_t proto = 0) {
    add({9, 0x04, num, alt, neps, 0x01, sub, proto, 0});
  }
  void as_general() { add({7, 0x24, 0x01, 1, 1, 0x01, 0x00}); }
  void format(uint8_t ch, uint8_t sub, uint8_t bits, std::vector<uint32_t> rates) {
    b.push_back((uint8_t)(8 + 3 * rates.size()));
    add({0x24, 0x02, 0x01, ch, sub, bits, (uint8_t)rates.size()});
    for (uint32_t r : rates) add({(uint8_t)r, (uint8_t)(r >> 8), (uint8_t)(r >> 16)});
  }
  void format_range(uint8_t ch, uint8_t sub, uint8_t bits, uint32_t lo, uint32_t hi) {
    add({14, 0x24, 0x02, 0x01, ch, sub, bits, 0, (uint8_t)lo, (uint8_t)(lo >> 8), (uint8_t)(lo >> 16),
         (uint8_t)hi, (uint8_t)(hi >> 8), (uint8_t)(hi >> 16)});
  }
  void ep(uint8_t addr, uint16_t mps, uint8_t attr = 0x05) {
    add({9, 0x05, addr, attr, (uint8_t)mps, (uint8_t)(mps >> 8), 1, 0, 0});
  }
  void ep_general(uint8_t attr) { add({7, 0x25, 0x01, attr, 0, 0, 0}); }
  const uint8_t *data() {
    b[2] = (uint8_t)b.size();
    b[3] = (uint8_t)(b.size() >> 8);
    return b.data();
  }
};

static int fails = 0;
#define CHECK(c)                                              \
  do {                                                        \
    if (!(c)) { printf("  FAIL line %d: %s\n", __LINE__, #c); fails++; } \
  } while (0)

int main() {
  uac_stream_t s;

  {  // CM108-style: speaker out (iface 1) + mono mic in (iface 2)
    Cfg c;
    c.iface(0, 0, 0, 0x01);                      // AudioControl
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general();
    c.format(2, 2, 16, {48000, 44100}); c.ep(0x01, 200, 0x09); c.ep_general(1);
    c.iface(2, 0, 0, 0x02); c.iface(2, 1, 1, 0x02); c.as_general();
    c.format(1, 2, 16, {48000, 44100}); c.ep(0x82, 100, 0x05); c.ep_general(1);
    int r = uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s);
    printf("CM108-style mono mic: r=%d if %u alt %u ep %02x %u ch %u Hz fc %u\n", r, s.iface, s.alt, s.ep_addr,
           s.channels, (unsigned)s.rate, s.freq_control);
    CHECK(r == UAC_FIND_OK && s.iface == 2 && s.alt == 1 && s.ep_addr == 0x82 && s.channels == 1 &&
          s.rate == 48000 && s.freq_control == 1 && s.sync_type == 1);
  }
  {  // stereo interface with 16-bit, 24-bit and mono alts; want 44100
    Cfg c;
    c.iface(0, 0, 0, 0x01);
    c.iface(2, 0, 0, 0x02);
    c.iface(2, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {44100, 48000}); c.ep(0x86, 196);
    c.iface(2, 2, 1, 0x02); c.as_general(); c.format(2, 3, 24, {44100, 48000}); c.ep(0x86, 294);
    c.iface(2, 3, 1, 0x02); c.as_general(); c.format(1, 2, 16, {44100, 48000}); c.ep(0x86, 98);
    int r = uac_find_capture(c.data(), (uint16_t)c.b.size(), 44100, &s);
    printf("stereo 16/24-bit: r=%d alt %u %u-bit %u Hz\n", r, s.alt, s.bits, (unsigned)s.rate);
    CHECK(r == UAC_FIND_OK && s.alt == 2 && s.subframe == 3 && s.rate == 44100 && s.ep_mps == 294);
  }
  {  // continuous 8..96 kHz range
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format_range(2, 2, 16, 8000, 96000);
    c.ep(0x81, 392);
    int r = uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s);
    CHECK(r == UAC_FIND_OK && s.rate == 48000 && s.rate_count == 0);
  }
  {  // only 96 kHz: unusable at full speed rates we accept
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {96000}); c.ep(0x81, 392);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_NONE);
  }
  {  // only 32 kHz: taken, resampled later
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {32000}); c.ep(0x81, 128);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_OK && s.rate == 32000);
  }
  {  // packet too small for the rate
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {48000}); c.ep(0x81, 100);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_NONE);
  }
  {  // UAC2-only input
    Cfg c;
    c.iface(1, 0, 0, 0x02, 0x20); c.iface(1, 1, 1, 0x02, 0x20);
    c.add({16, 0x24, 0x01, 1, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0});
    c.add({6, 0x24, 0x02, 1, 2, 16});
    c.ep(0x81, 196);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_UAC2_ONLY);
  }
  {  // output only: nothing to capture
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {48000}); c.ep(0x01, 196, 0x09);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_NONE);
  }
  {  // non-PCM (e.g. format tag 0x1001) is skipped
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.add({7, 0x24, 0x01, 1, 1, 0x01, 0x10});
    c.format(2, 2, 16, {48000}); c.ep(0x81, 196);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_NONE);
  }
  {  // malformed / truncated input must not crash: every prefix of a valid descriptor
    Cfg c;
    c.iface(2, 0, 0, 0x02); c.iface(2, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {48000}); c.ep(0x82, 196);
    const uint8_t *d = c.data();
    for (uint16_t n = 0; n <= c.b.size(); n++) uac_find_capture(d, n, 48000, &s);
    std::vector<uint8_t> z(64, 0);
    CHECK(uac_find_capture(z.data(), 64, 48000, &s) == UAC_FIND_NONE);
  }
  {  // audio input + MIDI (MIDIStreaming, bulk OUT 0x02 / IN 0x83), like UM-ONE-style combo devices
    Cfg c;
    c.iface(0, 0, 0, 0x01);
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {48000}); c.ep(0x81, 196);
    c.iface(2, 0, 2, 0x03);                                  // MIDIStreaming
    c.add({7, 0x24, 0x01, 0x00, 0x01, 0x41, 0x00});          // MS header
    c.ep(0x02, 64, 0x02); c.add({5, 0x25, 0x01, 1, 1});
    c.ep(0x83, 512, 0x02); c.add({5, 0x25, 0x01, 1, 3});     // oversize mps clamped to 64
    c.iface(3, 0, 1, 0x03); c.ep(0x84, 64, 0x02);            // a second MIDI interface: ignored
    uac_midi_t m;
    int r = uac_find_midi(c.data(), (uint16_t)c.b.size(), &m);
    printf("MIDI: r=%d if %u in %02x/%u out %02x/%u\n", r, m.iface, m.ep_in, m.mps_in, m.ep_out, m.mps_out);
    CHECK(r == 1 && m.iface == 2 && m.ep_in == 0x83 && m.mps_in == 64 && m.ep_out == 0x02 && m.mps_out == 64);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_OK && s.ep_addr == 0x81);
  }
  {  // no MIDI interface; and every prefix of a MIDI config is safe
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general(); c.format(2, 2, 16, {48000}); c.ep(0x81, 196);
    uac_midi_t m;
    CHECK(uac_find_midi(c.data(), (uint16_t)c.b.size(), &m) == 0);
    Cfg d;
    d.iface(2, 0, 2, 0x03); d.ep(0x02, 64, 0x02); d.ep(0x83, 64, 0x03);
    const uint8_t *p = d.data();
    for (uint16_t n = 0; n <= d.b.size(); n++) uac_find_midi(p, n, &m);
    CHECK(uac_find_midi(p, (uint16_t)d.b.size(), &m) == 1 && m.ep_in == 0x83);
  }
  {  // playback: CM108-style adaptive OUT (iface 1) next to the mono mic (iface 2)
    Cfg c;
    c.iface(0, 0, 0, 0x01);
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 1, 0x02); c.as_general();
    c.format(2, 2, 16, {48000, 44100}); c.ep(0x01, 200, 0x09); c.ep_general(1);
    c.iface(2, 0, 0, 0x02); c.iface(2, 1, 1, 0x02); c.as_general();
    c.format(1, 2, 16, {48000, 44100}); c.ep(0x82, 100, 0x05); c.ep_general(1);
    int r = uac_find_playback(c.data(), (uint16_t)c.b.size(), 48000, &s);
    printf("playback adaptive: r=%d if %u alt %u ep %02x sync %u fb %02x\n", r, s.iface, s.alt, s.ep_addr,
           s.sync_type, s.fb_ep);
    CHECK(r == UAC_FIND_OK && s.iface == 1 && s.ep_addr == 0x01 && s.sync_type == 2 && s.fb_ep == 0 &&
          s.channels == 2 && s.rate == 48000 && s.freq_control == 1);
    uac_stream_t cap;
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &cap) == UAC_FIND_OK && cap.ep_addr == 0x82);
  }
  {  // playback: asynchronous OUT with an explicit feedback endpoint (bRefresh 3 = every 8 ms)
    Cfg c;
    c.iface(1, 0, 0, 0x02); c.iface(1, 1, 2, 0x02); c.as_general(); c.format(2, 3, 24, {44100, 48000});
    c.add({9, 0x05, 0x03, 0x05, 0x26, 0x01, 1, 0, 0x83});     // iso OUT async, 294 bytes, synch 0x83
    c.ep_general(1);
    c.add({9, 0x05, 0x83, 0x01, 0x03, 0x00, 1, 3, 0});        // feedback: iso IN, 3 bytes, refresh 3
    int r = uac_find_playback(c.data(), (uint16_t)c.b.size(), 48000, &s);
    printf("playback async: r=%d ep %02x sync %u fb %02x/%u refresh %u fc %u\n", r, s.ep_addr, s.sync_type,
           s.fb_ep, s.fb_mps, s.fb_refresh, s.freq_control);
    CHECK(r == UAC_FIND_OK && s.ep_addr == 0x03 && s.sync_type == 1 && s.fb_ep == 0x83 && s.fb_mps == 3 &&
          s.fb_refresh == 3 && s.subframe == 3 && s.freq_control == 1);
    CHECK(uac_find_capture(c.data(), (uint16_t)c.b.size(), 48000, &s) == UAC_FIND_NONE);  // fb is not a capture
  }
  {  // Feature Units: CM108-style, one for the speaker (mute+volume per ch) and one for the mic (mute, vol, AGC)
    Cfg c;
    c.iface(0, 0, 0, 0x01);
    c.add({10, 0x24, 0x06, 2, 1, 1, 0x01, 0x02, 0x02, 0});          // FU 2: master mute, L/R volume
    c.add({9, 0x24, 0x06, 5, 4, 1, 0x43, 0x00, 0});                  // FU 5: master mute+vol+AGC, 1 ch
    c.iface(1, 0, 0, 0x02);
    c.add({9, 0x24, 0x06, 9, 1, 1, 0x03, 0x03, 0});                  // not in AC: ignored
    uac_fu_t fu[4];
    int n = uac_find_feature_units(c.data(), (uint16_t)c.b.size(), fu, 4);
    printf("feature units: %d (id %u ch %u ctl %x/%x/%x, id %u ch %u ctl %x)\n", n, fu[0].unit_id, fu[0].channels,
           fu[0].controls[0], fu[0].controls[1], fu[0].controls[2], fu[1].unit_id, fu[1].channels, fu[1].controls[0]);
    CHECK(n == 2 && fu[0].unit_id == 2 && fu[0].channels == 2 && fu[0].controls[0] == 1 && fu[0].controls[2] == 2 &&
          fu[1].unit_id == 5 && fu[1].channels == 1 && fu[1].controls[0] == 0x43 && fu[1].ac_iface == 0);
    for (uint16_t k = 0; k <= c.b.size(); k++) uac_find_feature_units(c.data(), k, fu, 4);
  }
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
