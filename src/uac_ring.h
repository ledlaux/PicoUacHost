// SPDX-License-Identifier: MIT
// PicoUacHost - lock-free frame ring (USB side writes, audio side reads) and a drift-tracking
// resampler. No hardware access: also builds on a PC for tests.
//
// One writer (the USB interrupt) and one reader (the audio loop, any core). The writer owns `wi`,
// the reader owns `ri`; both are free-running frame counters, so `wi - ri` is the fill.
#pragma once
#include <stdint.h>
#include <string.h>

#if defined(ARDUINO_ARCH_RP2040) || defined(PICO_ON_DEVICE)
  #include "hardware/sync.h"
  #include "pico/platform.h"
  #define UAC_DMB() __dmb()
  #define UAC_RAM __not_in_flash("uac")         // also runs in the USB interrupt
#else
  #include <atomic>
  #define UAC_DMB() std::atomic_thread_fence(std::memory_order_seq_cst)
  #define UAC_RAM
#endif

namespace uac {

constexpr uint32_t RING_FRAMES = 2048;            // power of two; ~43 ms at 48 kHz
constexpr uint32_t RING_MASK = RING_FRAMES - 1;
constexpr uint32_t RING_GUARD = 8;                // frames kept free behind the reader

struct Ring {
  int32_t buf[RING_FRAMES * 2];                   // interleaved L, R; full-scale = int32 range
  volatile uint32_t wi = 0;                       // frames written   (writer only)
  volatile uint32_t ri = 0;                       // frames consumed  (reader only)
  volatile uint32_t gen = 0;                      // bumped when a new stream starts
  volatile uint32_t in_rate = 0;                  // nominal rate of the current stream, 0 = none
  volatile uint32_t overflows = 0;                // packets dropped: ring full (reader slow or absent)
  uint32_t peak = 0;                              // writer side: largest |sample| since reset (int32 scale)
  int32_t last_l = 0, last_r = 0;

  // Writer side: a new stream at `rate` Hz begins (or rate 0: the stream stopped).
  void start_stream(uint32_t rate) {
    last_l = last_r = 0;
    in_rate = rate;
    UAC_DMB();
    gen = gen + 1;
  }

  static inline int32_t sample(const uint8_t *f, uint32_t sub) {
    switch (sub) {
      case 2:  return (int32_t)(((uint32_t)f[0] << 16) | ((uint32_t)f[1] << 24));
      case 3:  return (int32_t)(((uint32_t)f[0] << 8) | ((uint32_t)f[1] << 16) | ((uint32_t)f[2] << 24));
      default: return (int32_t)((uint32_t)f[0] | ((uint32_t)f[1] << 8) | ((uint32_t)f[2] << 16) |
                                ((uint32_t)f[3] << 24));
    }
  }

  // Writer side: append one USB packet of `ch` channels, `sub` bytes per sample (little-endian
  // PCM). Mono is copied to both sides; channels past the second are ignored. Returns frames added.
  uint32_t push_packet(const uint8_t *p, uint32_t bytes, uint32_t ch, uint32_t sub) {
    const uint32_t stride = ch * sub;
    const uint32_t n = bytes / stride;
    if (n == 0) return 0;
    uint32_t w = wi;
    if ((w - ri) + n > RING_FRAMES - RING_GUARD) { overflows = overflows + 1; return 0; }
    int32_t l = last_l, r = last_r;
    for (uint32_t k = 0; k < n; k++, p += stride) {
      l = sample(p, sub);
      r = (ch > 1) ? sample(p + sub, sub) : l;
      const uint32_t al = (uint32_t)(l ^ (l >> 31)), ar = (uint32_t)(r ^ (r >> 31));
      if (al > peak) peak = al;
      if (ar > peak) peak = ar;
      int32_t *d = &buf[(w & RING_MASK) * 2];
      d[0] = l;
      d[1] = r;
      w++;
    }
    last_l = l;
    last_r = r;
    UAC_DMB();                                    // samples visible before the new count
    wi = w;
    return n;
  }

  uint32_t fill() const { return wi - ri; }
  uint32_t space() const {
    const uint32_t f = wi - ri;
    return f >= RING_FRAMES - RING_GUARD ? 0 : RING_FRAMES - RING_GUARD - f;
  }

  // Writer side (playback: the app writes): interleaved stereo frames. Returns frames taken.
  uint32_t push_frames(const float *lr, uint32_t n) {
    uint32_t sp = space();
    if (n > sp) n = sp;
    uint32_t w = wi;
    for (uint32_t k = 0; k < n; k++, w++) {
      int32_t *d = &buf[(w & RING_MASK) * 2];
      for (int c = 0; c < 2; c++) {
        float v = lr[2 * k + c];
        if (v > 0.99999994f) v = 0.99999994f;
        if (v < -1.0f) v = -1.0f;
        d[c] = (int32_t)(v * 2147483648.0f);
      }
    }
    UAC_DMB();
    wi = w;
    return n;
  }
  uint32_t push_frames16(const int16_t *lr, uint32_t n) {
    uint32_t sp = space();
    if (n > sp) n = sp;
    uint32_t w = wi;
    for (uint32_t k = 0; k < n; k++, w++) {
      int32_t *d = &buf[(w & RING_MASK) * 2];
      d[0] = (int32_t)((uint32_t)(uint16_t)lr[2 * k] << 16);
      d[1] = (int32_t)((uint32_t)(uint16_t)lr[2 * k + 1] << 16);
    }
    UAC_DMB();
    wi = w;
    return n;
  }

  // Writer side: stand in for a lost packet with `n` copies of the last frame, so the stream's
  // timing (and the resampler's rate estimate) stays intact.
  uint32_t push_hold(uint32_t n) {
    uint32_t w = wi;
    if ((w - ri) + n > RING_FRAMES - RING_GUARD) return 0;
    for (uint32_t k = 0; k < n; k++, w++) {
      int32_t *d = &buf[(w & RING_MASK) * 2];
      d[0] = last_l;
      d[1] = last_r;
    }
    UAC_DMB();
    wi = w;
    return n;
  }
};

// Reads the ring at the output's rate. The USB device runs on its own clock, so the read speed is
// steered by a PI loop on the ring's fill level: the fill settles at `target` frames, which also
// sets the latency. Cubic (Catmull-Rom) interpolation between input frames.
class Resampler {
public:
  void set_output_rate(float hz) { out_rate_ = hz; }
  // Steering on (default): the writer has its own clock, the read speed follows it. Off: the reader
  // reads at exactly in_rate/out_rate and the writer keeps the fill up (paced by the reader).
  void set_steering(bool on) { steer_ = on; }
  void set_target(uint32_t frames) {
    if (frames < 32) frames = 32;
    if (frames > RING_FRAMES / 2) frames = RING_FRAMES / 2;
    target_ = frames;
    primed_ = false;
  }

  // Fill `n` interleaved stereo frames (floats, -1..1). Silence while no stream is flowing.
  // Returns the number of frames that came from the stream (the rest are silence).
  UAC_RAM uint32_t read(Ring &r, float *out, uint32_t n) {
    const uint32_t w = r.wi;
    UAC_DMB();                                    // count read before the samples
    if (r.gen != gen_) { gen_ = r.gen; primed_ = false; integ_ = 0.0f; }   // new stream: forget the clock
    uint32_t ri = r.ri;
    const uint32_t in_rate = r.in_rate;

    if (!primed_) {
      if (in_rate == 0 || (w - ri) < target_ + 4) {
        memset(out, 0, n * 2 * sizeof(float));
        if ((w - ri) > target_ + 4) { UAC_DMB(); r.ri = w - target_; }   // drop stale frames
        return 0;
      }
      ri = w - target_;
      frac_ = 0.0f;
      fill_ = (float)target_;                     // integ_ kept: an underrun doesn't change the clocks
      base_ = (float)in_rate / out_rate_;
      primed_ = true;
    }

    // PI steering. Error in seconds of buffered audio; gains give a ~2 s, well-damped settle.
    const float dt = (float)n / out_rate_;
    const float fill_now = (float)(w - ri) - frac_;
    float a = dt / FILL_TAU;
    if (a > 1.0f) a = 1.0f;
    fill_ += a * (fill_now - fill_);
    const float e = (fill_ - (float)target_) / (float)in_rate;
    integ_ += KI * e * dt;
    if (integ_ > I_LIMIT) integ_ = I_LIMIT;
    if (integ_ < -I_LIMIT) integ_ = -I_LIMIT;
    float u = KP * e + integ_;
    if (!steer_) u = integ_ = 0.0f;
    if (u > U_LIMIT) u = U_LIMIT;
    if (u < -U_LIMIT) u = -U_LIMIT;
    const float step = base_ * (1.0f + u);
    corr_ = u;

    const float k = 1.0f / 2147483648.0f;
    uint32_t i = 0;
    for (; i < n; i++) {
      if ((int32_t)(w - ri) < 3) {                // need frames ri-1 .. ri+2
        underruns++;
        primed_ = false;
        break;
      }
      const int32_t *xm1 = &r.buf[((ri - 1) & RING_MASK) * 2];
      const int32_t *x0 = &r.buf[(ri & RING_MASK) * 2];
      const int32_t *x1 = &r.buf[((ri + 1) & RING_MASK) * 2];
      const int32_t *x2 = &r.buf[((ri + 2) & RING_MASK) * 2];
      const float t = frac_;
      for (int c = 0; c < 2; c++) {
        const float ym1 = (float)xm1[c] * k, y0 = (float)x0[c] * k;
        const float y1 = (float)x1[c] * k, y2 = (float)x2[c] * k;
        const float c1 = 0.5f * (y1 - ym1);
        const float c2 = ym1 - 2.5f * y0 + 2.0f * y1 - 0.5f * y2;
        const float c3 = 0.5f * (y2 - ym1) + 1.5f * (y0 - y1);
        out[2 * i + c] = ((c3 * t + c2) * t + c1) * t + y0;
      }
      frac_ += step;
      const uint32_t adv = (uint32_t)frac_;
      frac_ -= (float)adv;
      ri += adv;
    }
    if (i < n) memset(out + 2 * i, 0, (n - i) * 2 * sizeof(float));
    UAC_DMB();                                    // samples read before the writer may reuse them
    r.ri = ri;
    return i;
  }

  // Same, as 16-bit interleaved stereo.
  uint32_t read16(Ring &r, int16_t *out, uint32_t n) {
    float tmp[2 * 64];
    uint32_t got = 0;
    while (n) {
      const uint32_t m = n > 64 ? 64 : n;
      got += read(r, tmp, m);
      for (uint32_t j = 0; j < 2 * m; j++) {
        float v = tmp[j] * 32768.0f;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        out[j] = (int16_t)v;
      }
      out += 2 * m;
      n -= m;
    }
    return got;
  }

  bool streaming() const { return primed_; }
  float fill_frames() const { return fill_; }     // smoothed ring fill (input frames)
  float correction() const { return corr_; }      // current speed correction (0.0001 = 100 ppm)
  uint32_t target() const { return target_; }
  volatile uint32_t underruns = 0;

private:
  static constexpr float KP = 0.7f;               // per second of buffer error
  static constexpr float KI = 0.25f;              // per second of buffer error, per second
  static constexpr float FILL_TAU = 0.1f;         // fill smoothing (s)
  static constexpr float I_LIMIT = 0.01f;         // +-1% clock difference
  static constexpr float U_LIMIT = 0.02f;

  float out_rate_ = 48000.0f;
  uint32_t target_ = 192;
  uint32_t gen_ = 0xFFFFFFFFu;
  bool primed_ = false;
  bool steer_ = true;
  float frac_ = 0.0f, fill_ = 0.0f, integ_ = 0.0f, base_ = 1.0f, corr_ = 0.0f;
};

}  // namespace uac
