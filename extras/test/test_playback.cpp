// PC test of the playback path: the app writes into the ring, the "USB interrupt" takes n frames
// per 1 ms frame (n from the device's clock, as async feedback or nominal pacing would give) through
// the resampler.
//   App clock: the app writes 64-frame blocks on its own clock (I2S); steering follows the device.
//   USB clock: the app writes what is wanted (playWanted) at jittered times; steering off.
// g++ -O2 -std=c++17 -I../../src test_playback.cpp -o test_playback && ./test_playback
#include "uac_ring.h"
#include <cmath>
#include <cstdio>
#include <vector>

static uac::Ring ring;
static const uint32_t TARGET = 192;

static int run(bool app_clock, double app_rate, double dev_nominal, double ppm, double seconds) {
  ring = uac::Ring();
  uac::Resampler rs;
  rs.set_output_rate((float)dev_nominal);
  rs.set_target(TARGET);
  rs.set_steering(app_clock);
  ring.start_stream((uint32_t)app_rate);

  const double dev_rate = dev_nominal * (1.0 + ppm * 1e-6);   // device frames per host second
  const double f0 = 997.0;
  uint64_t app_n = 0;
  double dev_acc = 0, t_frame = 0, t_app = 0;
  uint32_t jitter = 12345;
  std::vector<float> out;
  float pkt[2 * 64];
  float blk[2 * 256];
  auto gen = [&](uint32_t n) {
    for (uint32_t k = 0; k < n; k++, app_n++) {
      float v = (float)(0.5 * sin(2 * M_PI * f0 * (double)app_n / app_rate));
      blk[2 * k] = v;
      blk[2 * k + 1] = -v;
    }
  };
  uint32_t short_writes = 0;
  double max_fill = 0;
  while (t_frame < seconds) {
    if (t_app <= t_frame) {                                   // app turn
      if (app_clock) {
        gen(64);
        if (ring.push_frames(blk, 64) < 64) short_writes++;
        t_app += 64 / app_rate;
      } else {
        int32_t want = (int32_t)(TARGET + 96) - (int32_t)ring.fill();
        if (want > 256) want = 256;
        if (want > 0) { gen((uint32_t)want); ring.push_frames(blk, (uint32_t)want); }
        jitter = jitter * 1103515245u + 12345u;
        t_app += 0.0003 + 0.0014 * ((jitter >> 16) & 0x7fff) / 32768.0;  // 0.3 .. 1.7 ms
      }
    } else {                                                  // USB frame
      dev_acc += dev_rate / 1000.0;
      uint32_t n = (uint32_t)dev_acc;
      dev_acc -= n;
      rs.read(ring, pkt, n);
      out.insert(out.end(), pkt, pkt + 2 * n);
      t_frame += 0.001;
      if (t_frame > seconds / 2) max_fill = std::max(max_fill, (double)std::fabs(rs.fill_frames() - (float)TARGET));
    }
  }
  // quality: short-window fits; output sample k plays at device time, f0 / dev_rate cycles each
  const size_t W = 2048, N = 20 * W;
  const size_t start = out.size() / 2 - N;
  // app clock: output follows host time (device rate as seen by the host); USB clock: the device
  // clock is the time base, so the tone sits at f0 relative to the device's nominal rate
  const double w0 = 2 * M_PI * f0 / (app_clock ? dev_rate : dev_nominal);
  double sig = 0, err = 0;
  for (size_t b = start; b + W <= start + N; b += W) {
    double sc = 0, ss = 0, cc = 0, ys = 0, yc = 0;
    for (size_t i = b; i < b + W; i++) {
      double s = sin(w0 * i), c = cos(w0 * i), y = out[2 * i];
      ss += s * s; cc += c * c; sc += s * c; ys += y * s; yc += y * c;
    }
    double det = ss * cc - sc * sc, A = (ys * cc - yc * sc) / det, B = (yc * ss - ys * sc) / det;
    for (size_t i = b; i < b + W; i++) {
      double f = A * sin(w0 * i) + B * cos(w0 * i), y = out[2 * i];
      sig += f * f; err += (y - f) * (y - f);
    }
  }
  double snr = 10 * log10(sig / (err + 1e-30));
  // beyond +-1000 ppm (real devices: a few hundred) one underrun while the loop first locks is allowed
  bool ok = rs.underruns <= (std::fabs(ppm) > 1000 ? 1u : 0u) && short_writes == 0 && snr > 70;
  if (app_clock) ok = ok && max_fill < 24;
  printf("%s %s app %6.0f dev %6.0f %+6.0f ppm: underruns %u, short writes %u, fill err %.1f, corr %+.0f ppm, "
         "SNR %.1f dB\n", ok ? "ok  " : "FAIL", app_clock ? "app-clock" : "usb-clock", app_rate, dev_nominal, ppm,
         (unsigned)rs.underruns, short_writes, max_fill, rs.correction() * 1e6, snr);
  return ok ? 0 : 1;
}

int main() {
  int fails = 0;
  const double ppms[] = {-1000, -100, 0, 250, 3000};
  for (double p : ppms) {
    fails += run(true, 48000, 48000, p, 30);
    fails += run(true, 48000, 44100, p, 30);
    fails += run(false, 48000, 48000, p, 30);
    fails += run(false, 44100, 48000, p, 30);
  }
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
