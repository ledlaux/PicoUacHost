// PC test: a simulated USB interface (1 ms packets, its own clock off by `ppm`) feeds the ring;
// the resampler reads 64-frame blocks at the output rate. Checks lock, fill and quality.
// g++ -O2 -std=c++17 -I../../src test_resampler.cpp -o test_resampler && ./test_resampler
#include "uac_ring.h"
#include <cmath>
#include <cstdio>
#include <vector>

static uac::Ring ring;

static int run(double in_rate, double out_rate, double ppm, int lose_every, double seconds, bool verbose) {
  ring = uac::Ring();
  uac::Resampler rs;
  rs.set_output_rate((float)out_rate);
  rs.set_target(192);
  ring.start_stream((uint32_t)in_rate);

  const double dev_rate = in_rate * (1.0 + ppm * 1e-6);  // device frames per host second
  const double f0 = 997.0;                                // tone, in the device's time
  double dev_acc = 0.0;                                   // fractional frames owed by the device
  uint64_t dev_n = 0;                                     // device frames generated
  const int block = 64;
  double next_read = 0.0, next_pkt = 0.0;
  std::vector<float> out;
  out.reserve((size_t)(seconds * out_rate * 2) + 256);
  float tmp[block * 2];
  int pkt_no = 0;
  uint32_t lost = 0;
  double max_err = 0;
  double t = 0;
  while (t < seconds) {
    if (next_pkt <= next_read) {
      t = next_pkt;
      dev_acc += dev_rate / 1000.0;
      int n = (int)dev_acc;
      dev_acc -= n;
      uint8_t pkt[200 * 4];
      for (int k = 0; k < n; k++, dev_n++) {
        int16_t s = (int16_t)lrint(16000.0 * sin(2 * M_PI * f0 * dev_n / in_rate));
        pkt[4 * k] = s & 0xff; pkt[4 * k + 1] = (s >> 8) & 0xff;
        pkt[4 * k + 2] = s & 0xff; pkt[4 * k + 3] = (s >> 8) & 0xff;
      }
      if (lose_every && (++pkt_no % lose_every) == 0) { ring.push_hold((uint32_t)n); lost++; }
      else ring.push_packet(pkt, (uint32_t)n * 4, 2, 2);
      next_pkt += 0.001;
    } else {
      t = next_read;
      rs.read(ring, tmp, block);
      out.insert(out.end(), tmp, tmp + block * 2);
      next_read += block / out_rate;
      if (t > seconds * 0.5) max_err = std::max(max_err, std::fabs(rs.fill_frames() - 192.0));
    }
  }

  // Quality: least-squares fits of the expected tone over short windows (2048 frames) in the last
  // second, so slow phase wander from the clock steering (a few ppm, inaudible) is not counted as
  // error. The tone, in host time, is f0 * (1 + ppm). Residual = interpolation error + noise.
  const size_t W = 2048;
  const size_t N = ((size_t)out_rate / W) * W;
  const size_t start = out.size() / 2 - N;
  const double f = f0 * (1.0 + ppm * 1e-6);
  double sig = 0, err = 0;
  for (size_t w0 = start; w0 + W <= start + N; w0 += W) {
    double sc = 0, ss = 0, cc = 0, ys = 0, yc = 0;
    for (size_t i = w0; i < w0 + W; i++) {
      double ph = 2 * M_PI * f * (double)i / out_rate;
      double s = sin(ph), c = cos(ph), y = out[2 * i];
      ss += s * s; cc += c * c; sc += s * c; ys += y * s; yc += y * c;
    }
    double det = ss * cc - sc * sc;
    double A = (ys * cc - yc * sc) / det, B = (yc * ss - ys * sc) / det;
    for (size_t i = w0; i < w0 + W; i++) {
      double ph = 2 * M_PI * f * (double)i / out_rate;
      double fit = A * sin(ph) + B * cos(ph), y = out[2 * i];
      sig += fit * fit; err += (y - fit) * (y - fit);
    }
  }
  double snr = 10 * log10(sig / (err + 1e-30));
  bool ok = rs.underruns == 0 && max_err < 24 && snr > 70 && ring.overflows == 0;
  if (lose_every) ok = rs.underruns == 0 && max_err < 48 && ring.overflows == 0;  // holds distort
  if (verbose || !ok)
    printf("%s in %6.0f out %6.0f %+6.0f ppm lose1/%-3d: underruns %u overflows %u | fill err %.1f fr | "
           "corr %+.0f ppm | SNR %.1f dB\n", ok ? "ok  " : "FAIL", in_rate, out_rate, ppm, lose_every,
           (unsigned)rs.underruns, (unsigned)ring.overflows, max_err, rs.correction() * 1e6, snr);
  return ok ? 0 : 1;
}

int main() {
  int fails = 0;
  const double rates[][2] = {{48000, 48000}, {44100, 48000}, {48000, 44100}, {44100, 44100}, {32000, 48000}};
  const double ppms[] = {-2000, -300, 0, 120, 1000, 5000};
  for (auto &r : rates)
    for (double p : ppms) fails += run(r[0], r[1], p, 0, 30, true);
  fails += run(48000, 48000, 200, 50, 30, true);   // lose 2% of packets
  fails += run(44100, 48000, -150, 7, 30, true);   // lose 14%
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
