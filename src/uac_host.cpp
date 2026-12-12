// SPDX-License-Identifier: MIT
// PicoUacHost - minimal full-speed USB host on the RP2040/RP2350 USB controller, just enough to
// set up one UAC1 audio interface and stream its isochronous IN endpoint.
//
// Written from the RP2040/RP2350 datasheets (USB chapter), USB 2.0 ch. 9 and UAC1. Register
// sequencing (AVAILABLE/START_TRANS written last after a short delay; the controller doing the bus
// reset itself on attach; VBUS_DETECT toggle to re-run it) follows notes in TinyUSB's
// hcd_rp2040.c (MIT, Ha Thach and contributors).
//
// Design:
//  - Control transfers (enumeration) are polled, blocking, from task(), with the USB IRQ off.
//  - Streaming is interrupt driven: on each SOF (1 kHz) the ISR arms one isochronous IN transaction
//    on EPX; the buffer-done interrupt copies the packet into the ring. A packet that does not
//    arrive is replaced by a hold of the last frame, so the stream keeps its timing.
//  - No hubs: the interface must be plugged straight into the Pico's port.

#include "PicoUacHost.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "hardware/irq.h"
#include "hardware/resets.h"
#include "hardware/structs/usb.h"
#include "hardware/structs/usb_dpram.h"
#include "hardware/sync.h"
#include "pico/time.h"

PicoUacHost UacHost;

namespace {

inline uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

uac::Ring g_ring;
uac::Resampler g_rs;

// ---------------------------------------------------------------- controller primitives

constexpr uint32_t TYPE_CONTROL = 0, TYPE_ISO = 1;
constexpr uint32_t SPEED_LS = 1, SPEED_FS = 2;

constexpr uint32_t ST_ERR = USB_SIE_STATUS_RX_TIMEOUT_BITS | USB_SIE_STATUS_DATA_SEQ_ERROR_BITS |
                            USB_SIE_STATUS_CRC_ERROR_BITS | USB_SIE_STATUS_BIT_STUFF_ERROR_BITS |
                            USB_SIE_STATUS_RX_OVERFLOW_BITS;
constexpr uint32_t ST_ALL = ST_ERR | USB_SIE_STATUS_STALL_REC_BITS | USB_SIE_STATUS_TRANS_COMPLETE_BITS |
                            USB_SIE_STATUS_NAK_REC_BITS | USB_SIE_STATUS_ACK_REC_BITS;
constexpr uint32_t INT_ERR = USB_INTS_ERROR_RX_TIMEOUT_BITS | USB_INTS_ERROR_DATA_SEQ_BITS |
                             USB_INTS_ERROR_CRC_BITS | USB_INTS_ERROR_BIT_STUFF_BITS |
                             USB_INTS_ERROR_RX_OVERFLOW_BITS;

uint32_t g_sie_base;   // SIE_CTRL bits kept on every write (pull-downs, SOF generation)

inline uint32_t port_speed() {
  return (usb_hw->sie_status & USB_SIE_STATUS_SPEED_BITS) >> USB_SIE_STATUS_SPEED_LSB;
}

inline void epx_type(uint32_t type) {
  usbh_dpram->epx_ctrl = EP_CTRL_ENABLE_BITS | EP_CTRL_INTERRUPT_PER_BUFFER |
                         (type << EP_CTRL_BUFFER_TYPE_LSB) | (uint32_t)offsetof(usb_host_dpram_t, epx_data);
}

// The controller samples AVAILABLE / START_TRANS on its own clock: write the rest first, wait, then set them.
inline void __not_in_flash_func(buf_arm)(uint32_t v) {
  usbh_dpram->epx_buf_ctrl = v;
  busy_wait_at_least_cycles(12);
  usbh_dpram->epx_buf_ctrl = v | USB_BUF_CTRL_AVAIL;
}

inline void __not_in_flash_func(sie_start)(uint32_t flags) {
  usb_hw->sie_ctrl = g_sie_base | flags;
  busy_wait_at_least_cycles(12);
  usb_hw->sie_ctrl = g_sie_base | flags | USB_SIE_CTRL_START_TRANS_BITS;
}

void __not_in_flash_func(sie_stop)() {
  usb_hw->sie_ctrl = g_sie_base | USB_SIE_CTRL_STOP_TRANS_BITS;
  for (int i = 0; i < 20000 && (usb_hw->sie_ctrl & USB_SIE_CTRL_STOP_TRANS_BITS); i++) {}
  usb_hw->sie_ctrl = g_sie_base;
  usbh_dpram->epx_buf_ctrl = 0;
  usb_hw->sie_status = ST_ALL;
  usb_hw->buf_status = 0xFFFFFFFFu;
}

// Plain busy-wait delay (no WFE / alarm machinery, which differs between SDK versions).
void delay_ms(uint32_t ms) {
  const uint32_t t0 = time_us_32();
  while (time_us_32() - t0 < ms * 1000u) {}
}

volatile uint8_t g_stage = 0;              // where enumeration is (for diagnostics)

// ---------------------------------------------------------------- control transfers (polled)

enum { R_STALL = -1, R_ERR = -2, R_TIMEOUT = -3, R_GONE = -4 };

uint8_t g_addr = 0;
uint16_t g_mps0 = 8;

int wait_trans(uint32_t timeout_us) {
  const uint32_t t0 = time_us_32();
  for (;;) {
    const uint32_t st = usb_hw->sie_status;
    if (!(st & USB_SIE_STATUS_SPEED_BITS)) { sie_stop(); return R_GONE; }
    if (st & USB_SIE_STATUS_STALL_REC_BITS) { sie_stop(); return R_STALL; }
    if (st & ST_ERR) { sie_stop(); return R_ERR; }
    if (st & USB_SIE_STATUS_TRANS_COMPLETE_BITS) { usb_hw->sie_status = ST_ALL; return 0; }
    if (time_us_32() - t0 > timeout_us) { sie_stop(); return R_TIMEOUT; }
  }
}

void prep(uint8_t ep) {
  usb_hw->dev_addr_ctrl = (uint32_t)g_addr | ((uint32_t)ep << USB_ADDR_ENDP_ENDPOINT_LSB);
  epx_type(TYPE_CONTROL);
  usb_hw->sie_status = ST_ALL;
  usb_hw->buf_status = 0xFFFFFFFFu;
}

int stage_setup(const uint8_t *pkt) {
  prep(0);
  for (int i = 0; i < 8; i++) usbh_dpram->setup_packet[i] = pkt[i];
  sie_start(USB_SIE_CTRL_SEND_SETUP_BITS);
  return wait_trans(100000);
}

// One IN data packet of up to `max` bytes; returns the length received or an error.
int stage_in(uint32_t pid, uint8_t *dst, uint16_t max) {
  prep(0);
  buf_arm((uint32_t)max | pid | USB_BUF_CTRL_LAST);
  sie_start(USB_SIE_CTRL_RECEIVE_DATA_BITS);
  int r = wait_trans(500000);
  if (r < 0) return r;
  uint32_t n = usbh_dpram->epx_buf_ctrl & USB_BUF_CTRL_LEN_MASK;
  usb_hw->buf_status = 0xFFFFFFFFu;
  if (n > max) n = max;
  if (dst) {                               // byte copy: dst may be unaligned, and a compiler's memcpy may
    volatile const uint8_t *b = usbh_dpram->epx_data;   // use multi-word loads that fault on that
    for (uint32_t i = 0; i < n; i++) dst[i] = b[i];
  }
  return (int)n;
}

int stage_out(uint32_t pid, const uint8_t *src, uint16_t len) {
  prep(0);
  { volatile uint8_t *b = usbh_dpram->epx_data;       // byte copy (see stage_in)
    for (uint32_t i = 0; i < len; i++) b[i] = src[i]; }
  buf_arm((uint32_t)len | pid | USB_BUF_CTRL_LAST | USB_BUF_CTRL_FULL);
  sie_start(USB_SIE_CTRL_SEND_DATA_BITS);
  return wait_trans(500000);
}

// A whole control transfer. Returns bytes transferred in the data stage, or an error.
// Retries transport errors; a STALL (request refused) or an unplug is returned at once.
int control(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex, uint16_t wLength,
            uint8_t *data) {
  const uint8_t setup[8] = {bmRequestType, bRequest, (uint8_t)wValue, (uint8_t)(wValue >> 8),
                            (uint8_t)wIndex, (uint8_t)(wIndex >> 8), (uint8_t)wLength, (uint8_t)(wLength >> 8)};
  int r = R_ERR;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (attempt) delay_ms(2);
    r = stage_setup(setup);
    if (r == R_GONE || r == R_STALL) return r;
    if (r < 0) continue;

    uint16_t done = 0;
    uint32_t pid = USB_BUF_CTRL_DATA1_PID;
    bool in = (bmRequestType & 0x80) != 0;
    while (done < wLength) {
      uint16_t chunk = wLength - done;
      if (chunk > g_mps0) chunk = g_mps0;
      if (in) {
        r = stage_in(pid, data + done, chunk);
        if (r < 0) break;
        done += (uint16_t)r;
        if (r < chunk) break;                                // short packet: end of data
      } else {
        r = stage_out(pid, data + done, chunk);
        if (r < 0) break;
        done += chunk;
      }
      pid ^= USB_BUF_CTRL_DATA1_PID;
    }
    if (r == R_GONE || r == R_STALL) return r;
    if (r < 0) continue;

    // status stage: opposite direction, zero length, DATA1
    r = in ? stage_out(USB_BUF_CTRL_DATA1_PID, nullptr, 0) : stage_in(USB_BUF_CTRL_DATA1_PID, nullptr, 0);
    if (r == R_GONE || r == R_STALL) return r;
    if (r < 0) continue;
    return done;
  }
  return r;
}

// ---------------------------------------------------------------- streaming (IRQ)
//
// Every 1 ms frame, EPX runs these in turn, each started when the one before finishes:
//   1. the capture packet (isochronous IN), if the device has an audio input
//   2. the playback packet (isochronous OUT), if it has an audio output (RP2350)
//   3. a poll of the playback feedback endpoint, every 2^bRefresh frames (async devices, RP2350)
//   4. one poll of the MIDI IN endpoint (bulk/interrupt; a NAK = nothing to send, ends the poll)
//   5. one MIDI OUT packet, if events are queued (a NAK = device busy, retried next frame)
// MIDI needs the RP2350's STOP_EPX_ON_NAK (without it a NAKed poll would keep EPX busy for the
// whole frame); playback resamples in the interrupt and needs the RP2350's FPU. The RP2040 does
// capture only.

#if defined(USB_NAK_POLL_STOP_EPX_ON_NAK_BITS)
  #define UAC_RP2350 1
#else
  #define UAC_RP2350 0
#endif
#define UAC_HAS_MIDI UAC_RP2350
#define UAC_HAS_PLAYBACK UAC_RP2350

constexpr uint32_t TYPE_BULK = 2;
enum Step : uint8_t { S_NONE, S_ISO_IN, S_ISO_OUT, S_FEEDBACK, S_MIDI_IN, S_MIDI_OUT, S_END };

volatile bool g_streaming = false;
volatile uint8_t g_step = S_NONE;          // what EPX is doing now
uint32_t g_frame = 0;                      // frames since streaming started

// capture
bool g_have_audio = false;
uint8_t g_iso_ep = 0;
uint16_t g_iso_mps = 0;
uint8_t g_ch = 2, g_sub = 2;
uint32_t g_rate = 48000;
uint32_t g_hold_acc = 0;
uint32_t g_n_sof = 0, g_n_pkts = 0, g_n_lost = 0, g_n_frames = 0;
volatile uint32_t g_pps = 0, g_lps = 0, g_fps = 0;
volatile uint32_t g_in_peak = 0;           // input peak over the last second (int32 scale)

// playback: the app writes g_pring; the interrupt reads it through g_prs at the device's pace
uac::Ring g_pring;
uac::Resampler g_prs;
[[maybe_unused]] bool g_have_play = false;
[[maybe_unused]] uint8_t g_play_ep = 0, g_pch = 2, g_psub = 2;
[[maybe_unused]] uint16_t g_play_mps = 0;
[[maybe_unused]] uint32_t g_prate = 48000;
[[maybe_unused]] uint32_t g_play_nom16 = 0;           // nominal frames per frame, 16.16
[[maybe_unused]] volatile uint32_t g_play_fb16 = 0;   // current frames per frame, 16.16 (feedback or nominal)
[[maybe_unused]] uint32_t g_play_acc16 = 0;
[[maybe_unused]] uint8_t g_fb_ep = 0, g_fb_mps = 0;
[[maybe_unused]] uint32_t g_fb_mask = 0;               // poll when (frame & mask) == 0
[[maybe_unused]] volatile uint32_t g_fb_count = 0;     // feedback values accepted
[[maybe_unused]] uint32_t g_play_len = 0;              // bytes in the OUT packet on the wire
[[maybe_unused]] uint32_t g_n_play = 0;
volatile uint32_t g_play_pps = 0;
[[maybe_unused]] alignas(4) uint8_t g_pbuf[1024];

// MIDI: 4-byte USB-MIDI event packets, single producer / single consumer rings
template <uint32_t N>
struct PacketRing {
  uint32_t buf[N];
  volatile uint32_t w = 0, r = 0;
  uint32_t count() const { return w - r; }
  bool push(uint32_t v) {
    if (w - r >= N) return false;
    buf[w % N] = v;
    __dmb();
    w = w + 1;
    return true;
  }
  bool pop(uint32_t &v) {
    if (w == r) return false;
    __dmb();
    v = buf[r % N];
    __dmb();
    r = r + 1;
    return true;
  }
};
PacketRing<256> g_midi_rx;                 // device -> app (ISR writes)
PacketRing<64> g_midi_tx;                  // app -> device (ISR reads)
uint8_t g_midi_in_ep = 0, g_midi_out_ep = 0;
[[maybe_unused]] uint16_t g_midi_in_mps = 0, g_midi_out_mps = 0;
[[maybe_unused]] uint32_t g_midi_in_pid = 0, g_midi_out_pid = 0;  // bulk data toggles
[[maybe_unused]] uint32_t g_midi_out_n = 0;                 // packets in the OUT transfer on the wire
volatile uint32_t g_midi_dropped = 0;

void __not_in_flash_func(lost_packet)() {
  g_n_lost++;
  g_hold_acc += g_rate;                    // frames a 1 ms packet would have carried
  const uint32_t n = g_hold_acc / 1000u;
  g_hold_acc -= n * 1000u;
  g_n_frames += g_ring.push_hold(n);
}

inline void __not_in_flash_func(target)(uint8_t ep) {
  usb_hw->dev_addr_ctrl = (uint32_t)g_addr | ((uint32_t)(ep & 0x0F) << USB_ADDR_ENDP_ENDPOINT_LSB);
}

#if UAC_HAS_PLAYBACK
// Build this frame's playback packet in g_pbuf: as many frames as the device takes this frame.
uint32_t __not_in_flash_func(build_play_packet)() {
  g_play_acc16 += g_play_fb16;
  uint32_t n = g_play_acc16 >> 16;
  g_play_acc16 &= 0xFFFFu;
  const uint32_t stride = (uint32_t)g_pch * g_psub;
  const uint32_t maxf = g_play_mps / stride;
  if (n > maxf) n = maxf;
  if (n > 64) n = 64;

  static float lr[2 * 64];                // static: keeps the USB interrupt's stack use small
  g_prs.read(g_pring, lr, n);
  uint8_t *p = g_pbuf;
  for (uint32_t k = 0; k < n; k++) {
    for (uint32_t c = 0; c < g_pch; c++) {
      float v = (g_pch == 1) ? 0.5f * (lr[2 * k] + lr[2 * k + 1]) : (c < 2 ? lr[2 * k + c] : 0.0f);
      if (v > 0.99999994f) v = 0.99999994f;
      if (v < -1.0f) v = -1.0f;
      const uint32_t x = (uint32_t)(int32_t)(v * 2147483648.0f);
      switch (g_psub) {
        case 2: p[0] = (uint8_t)(x >> 16); p[1] = (uint8_t)(x >> 24); break;
        case 3: p[0] = (uint8_t)(x >> 8); p[1] = (uint8_t)(x >> 16); p[2] = (uint8_t)(x >> 24); break;
        default: p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); p[2] = (uint8_t)(x >> 16); p[3] = (uint8_t)(x >> 24);
      }
      p += g_psub;
    }
  }
  return n * stride;
}

// A feedback value: 10.14 in 3 bytes (full speed); some devices send 16.16 in 4. Take whichever
// is within 10% of nominal; ignore anything else.
void __not_in_flash_func(take_feedback)(uint32_t len) {
  const volatile uint8_t *b = (const volatile uint8_t *)usbh_dpram->epx_data;
  const uint32_t lo = g_play_nom16 - g_play_nom16 / 10, hi = g_play_nom16 + g_play_nom16 / 10;
  uint32_t v = 0;
  if (len >= 3) {
    const uint32_t v3 = ((uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16)) << 2;
    if (v3 >= lo && v3 <= hi) v = v3;
  }
  if (!v && len >= 4) {
    const uint32_t v4 = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    if (v4 >= lo && v4 <= hi) v = v4;
  }
  if (v) { g_play_fb16 = v; g_fb_count = g_fb_count + 1; }
}
#endif

// Start the first step at or after `step` that has something to do, or leave EPX idle.
void __not_in_flash_func(run_from)(uint8_t step) {
  for (; step < S_END; step++) {
    if (step == S_ISO_IN && g_have_audio) {
      target(g_iso_ep);
      epx_type(TYPE_ISO);
      buf_arm((uint32_t)g_iso_mps | USB_BUF_CTRL_DATA0_PID | USB_BUF_CTRL_LAST);
      g_step = S_ISO_IN;
      sie_start(USB_SIE_CTRL_RECEIVE_DATA_BITS);
      return;
    }
#if UAC_HAS_PLAYBACK
    if (step == S_ISO_OUT && g_have_play) {
      const uint32_t len = build_play_packet();
      if (len == 0) continue;
      volatile uint32_t *dst = (volatile uint32_t *)usbh_dpram->epx_data;
      const uint32_t *src = (const uint32_t *)g_pbuf;
      for (uint32_t k = 0; k < (len + 3) / 4; k++) dst[k] = src[k];
      g_play_len = len;
      target(g_play_ep);
      epx_type(TYPE_ISO);
      buf_arm(len | USB_BUF_CTRL_DATA0_PID | USB_BUF_CTRL_LAST | USB_BUF_CTRL_FULL);
      g_step = S_ISO_OUT;
      sie_start(USB_SIE_CTRL_SEND_DATA_BITS);
      return;
    }
    if (step == S_FEEDBACK && g_fb_ep && (g_frame & g_fb_mask) == 0) {
      target(g_fb_ep);
      epx_type(TYPE_ISO);
      buf_arm((uint32_t)g_fb_mps | USB_BUF_CTRL_DATA0_PID | USB_BUF_CTRL_LAST);
      g_step = S_FEEDBACK;
      sie_start(USB_SIE_CTRL_RECEIVE_DATA_BITS);
      return;
    }
#endif
#if UAC_HAS_MIDI
    if (step == S_MIDI_IN && g_midi_in_ep) {
      target(g_midi_in_ep);
      epx_type(TYPE_BULK);
      buf_arm((uint32_t)g_midi_in_mps | g_midi_in_pid | USB_BUF_CTRL_LAST);
      g_step = S_MIDI_IN;
      sie_start(USB_SIE_CTRL_RECEIVE_DATA_BITS);
      return;
    }
    if (step == S_MIDI_OUT && g_midi_out_ep && g_midi_tx.count()) {
      uint32_t n = g_midi_tx.count();
      if (n > g_midi_out_mps / 4u) n = g_midi_out_mps / 4u;
      volatile uint32_t *dst = (volatile uint32_t *)usbh_dpram->epx_data;
      const uint32_t r = g_midi_tx.r;
      for (uint32_t k = 0; k < n; k++) dst[k] = g_midi_tx.buf[(r + k) % 64];   // taken off once sent
      g_midi_out_n = n;
      target(g_midi_out_ep);
      epx_type(TYPE_BULK);
      buf_arm(n * 4u | g_midi_out_pid | USB_BUF_CTRL_LAST | USB_BUF_CTRL_FULL);
      g_step = S_MIDI_OUT;
      sie_start(USB_SIE_CTRL_SEND_DATA_BITS);
      return;
    }
#endif
  }
  g_step = S_NONE;
}

void __not_in_flash_func(usb_irq)() {
  const uint32_t ints = usb_hw->ints;

  uint32_t err = 0;
  if (ints & INT_ERR) {                    // CRC, timeout, wrong DATA PID, ...
    err = usb_hw->sie_status & ST_ERR;
    usb_hw->sie_status = ST_ERR;
    if (!err) err = USB_SIE_STATUS_RX_TIMEOUT_BITS;
  }
  if (ints & USB_INTS_TRANS_COMPLETE_BITS) usb_hw->sie_status = USB_SIE_STATUS_TRANS_COMPLETE_BITS;

  bool nak = false;
#if UAC_HAS_MIDI
  if (ints & USB_INTS_EPX_STOPPED_ON_NAK_BITS) {
    hw_clear_bits(&usb_hw->nak_poll, USB_NAK_POLL_EPX_STOPPED_ON_NAK_BITS);
    nak = true;
  }
#endif

  bool done = false;
  uint32_t len = 0;
  if (ints & USB_INTS_BUFF_STATUS_BITS) {
    const uint32_t bs = usb_hw->buf_status;
    usb_hw->buf_status = bs;
    if (bs & 1u) {
      done = true;
      len = usbh_dpram->epx_buf_ctrl & USB_BUF_CTRL_LEN_MASK;
    }
  }

  const uint8_t step = g_step;
  if (step != S_NONE && (done || err || nak)) {
    const bool ok = done && !err;
    if (step == S_ISO_IN) {
      if (ok) {
        if (len) g_n_frames += g_ring.push_packet((const uint8_t *)usbh_dpram->epx_data, len, g_ch, g_sub);
        g_n_pkts++;
      } else {
        lost_packet();
      }
    }
#if UAC_HAS_PLAYBACK
    else if (step == S_ISO_OUT) {
      if (ok) g_n_play++;                  // isochronous: no handshake, sent is done
    } else if (step == S_FEEDBACK) {
      if (ok) take_feedback(len);
    }
#endif
#if UAC_HAS_MIDI
    else if (step == S_MIDI_IN) {
      if (ok) {                            // a wrong-PID repeat comes with an error: dropped, toggle kept
        const volatile uint32_t *src = (const volatile uint32_t *)usbh_dpram->epx_data;
        for (uint32_t k = 0; k < len / 4u; k++) {
          const uint32_t pkt = src[k];
          if ((pkt & 0x0F) == 0) continue;               // CIN 0: padding
          if (!g_midi_rx.push(pkt)) g_midi_dropped = g_midi_dropped + 1;
        }
        g_midi_in_pid ^= USB_BUF_CTRL_DATA1_PID;
      }
    } else if (step == S_MIDI_OUT) {
      if (ok) {                            // sent and acknowledged
        __dmb();
        g_midi_tx.r = g_midi_tx.r + g_midi_out_n;
        g_midi_out_pid ^= USB_BUF_CTRL_DATA1_PID;
      }
    }
#endif
    if (err || (nak && !done)) sie_stop(); // make sure nothing is left on the wire
    if (err && (step == S_MIDI_IN || step == S_MIDI_OUT)) {
      g_step = S_NONE;                     // MIDI trouble: try again next frame
    } else {
      run_from((uint8_t)(step + 1));
    }
  }

  if (ints & USB_INTS_HOST_SOF_BITS) {
    (void)usb_hw->sof_rd;                  // reading SOF_RD acknowledges HOST_SOF
    if (g_streaming) {
      if (g_step != S_NONE) {              // last frame's work never finished
        const uint8_t s = g_step;
        sie_stop();
        if (s == S_ISO_IN) lost_packet();
        g_step = S_NONE;
      }
      g_frame++;
      run_from(S_ISO_IN);
      if (++g_n_sof >= 1000) {
        g_pps = g_n_pkts;
        g_lps = g_n_lost;
        g_fps = g_n_frames;
        g_play_pps = g_n_play;
        g_in_peak = g_ring.peak;
        g_ring.peak = 0;
        g_n_sof = g_n_pkts = g_n_lost = g_n_frames = g_n_play = 0;
      }
    }
  }
}

// cap / play: channels == 0 means that direction is absent
void stream_start(const uac_stream_t &cap, const uac_stream_t &play, const uac_midi_t &m) {
  g_have_audio = cap.channels != 0;
  g_iso_ep = cap.ep_addr;
  g_iso_mps = cap.ep_mps;
  g_ch = cap.channels;
  g_sub = cap.subframe;
  g_rate = cap.rate;
  g_hold_acc = 0;
  g_frame = 0;
  g_n_sof = g_n_pkts = g_n_lost = g_n_frames = g_n_play = 0;
  g_pps = g_lps = g_fps = g_play_pps = 0;
  g_ring.start_stream(g_have_audio ? cap.rate : 0);

#if UAC_HAS_PLAYBACK
  g_have_play = play.channels != 0;
  g_play_ep = play.ep_addr;
  g_play_mps = play.ep_mps;
  g_pch = play.channels ? play.channels : 2;
  g_psub = play.subframe ? play.subframe : 2;
  g_prate = play.rate;
  g_play_nom16 = (uint32_t)(((uint64_t)play.rate << 16) / 1000u);
  g_play_fb16 = g_play_nom16;
  g_play_acc16 = 0;
  g_fb_ep = play.fb_ep;
  g_fb_mps = play.fb_mps;
  g_fb_mask = (1u << play.fb_refresh) - 1u;
  g_fb_count = 0;
  if (g_have_play) {
    g_prs.set_output_rate((float)play.rate);
    g_prs.set_target(g_prs.target());      // re-prime
  }
#else
  (void)play;
#endif

#if UAC_HAS_MIDI
  g_midi_in_ep = m.ep_in;
  g_midi_in_mps = m.mps_in & ~3u;
  g_midi_out_ep = m.ep_out;
  g_midi_out_mps = m.mps_out & ~3u;
  g_midi_in_pid = g_midi_out_pid = USB_BUF_CTRL_DATA0_PID;   // toggles start at DATA0 after SET_CONFIGURATION
  g_midi_rx.r = g_midi_rx.w;
  g_midi_tx.r = g_midi_tx.w;
  hw_set_bits(&usb_hw->nak_poll, USB_NAK_POLL_STOP_EPX_ON_NAK_BITS);
#else
  (void)m;
  g_midi_in_ep = g_midi_out_ep = 0;
#endif

  usb_hw->sie_status = ST_ALL;
  usb_hw->buf_status = 0xFFFFFFFFu;
  g_step = S_NONE;
  g_streaming = true;
  usb_hw->inte = USB_INTE_HOST_SOF_BITS | USB_INTE_BUFF_STATUS_BITS | USB_INTE_TRANS_COMPLETE_BITS |
                 USB_INTE_ERROR_RX_TIMEOUT_BITS | USB_INTE_ERROR_DATA_SEQ_BITS | USB_INTE_ERROR_CRC_BITS |
                 USB_INTE_ERROR_BIT_STUFF_BITS | USB_INTE_ERROR_RX_OVERFLOW_BITS
#if UAC_HAS_MIDI
                 | USB_INTE_EPX_STOPPED_ON_NAK_BITS
#endif
      ;
}

void stream_stop() {
  usb_hw->inte = 0;
  g_streaming = false;
  g_step = S_NONE;
  sie_stop();
#if UAC_HAS_MIDI
  hw_clear_bits(&usb_hw->nak_poll, USB_NAK_POLL_STOP_EPX_ON_NAK_BITS);   // control transfers retry NAKs
  hw_clear_bits(&usb_hw->nak_poll, USB_NAK_POLL_EPX_STOPPED_ON_NAK_BITS);
#endif
  g_midi_in_ep = g_midi_out_ep = 0;
  g_have_audio = false;
  g_have_play = false;
  g_fb_ep = 0;
  g_ring.start_stream(0);
  g_pps = g_lps = g_fps = g_play_pps = 0;
}

}  // namespace

// ---------------------------------------------------------------- public

bool PicoUacHost::begin(uint32_t preferredRate) {
  want_rate_ = preferredRate;
  g_rs.set_output_rate((float)preferredRate);
  g_pring.start_stream(preferredRate);       // playback: what the app writes, until setPlaybackRate()

  irq_set_enabled(USBCTRL_IRQ, false);
  reset_block(RESETS_RESET_USBCTRL_BITS);
  unreset_block_wait(RESETS_RESET_USBCTRL_BITS);
  volatile uint32_t *dp = (volatile uint32_t *)usbh_dpram;
  for (uint32_t i = 0; i < USB_DPRAM_MAX / 4; i++) dp[i] = 0;

  usb_hw->muxing = USB_USB_MUXING_TO_PHY_BITS | USB_USB_MUXING_SOFTCON_BITS;
  usb_hw->pwr = USB_USB_PWR_VBUS_DETECT_BITS | USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;
  usb_hw->main_ctrl = USB_MAIN_CTRL_CONTROLLER_EN_BITS | USB_MAIN_CTRL_HOST_NDEVICE_BITS;  // also lifts RP2350 PHY_ISO
  g_sie_base = USB_SIE_CTRL_PULLDOWN_EN_BITS | USB_SIE_CTRL_EP0_INT_1BUF_BITS;
  usb_hw->sie_ctrl = g_sie_base;
  usb_hw->inte = 0;

  irq_set_exclusive_handler(USBCTRL_IRQ, usb_irq);
  irq_set_priority(USBCTRL_IRQ, PICO_HIGHEST_IRQ_PRIORITY);
  irq_set_enabled(USBCTRL_IRQ, true);

  state_ = NO_DEVICE;
  attached_ = false;
  retries_ = 0;
  started_ = true;
  return true;
}

void PicoUacHost::teardown() {
  stream_stop();
  g_sie_base &= ~(uint32_t)USB_SIE_CTRL_SOF_EN_BITS;
  usb_hw->sie_ctrl = g_sie_base;
  g_addr = 0;
  g_mps0 = 8;
  attached_ = false;
  vid_ = pid_ = 0;
  memset(&stream_, 0, sizeof stream_);
  memset(&midi_, 0, sizeof midi_);
  memset(&play_, 0, sizeof play_);
}

void PicoUacHost::fail(State s, const char *why) {
  g_stage = 0;
  stream_stop();
  state_ = s;
  strncpy(reason_, why, sizeof reason_ - 1);
  reason_[sizeof reason_ - 1] = 0;
}

void PicoUacHost::task() {
  if (!started_) return;
  const uint32_t speed = port_speed();

  if (!attached_) {
    if (speed == 0) {
      if (state_ != FAILED) state_ = NO_DEVICE;
      return;
    }
    // The controller has already reset the bus (it does so by itself on attach): start SOFs so
    // the device does not suspend, then let it settle.
    attached_ = true;
    t_attach_ = now_ms();
    reason_[0] = 0;
    state_ = ENUMERATING;
    if (speed == SPEED_FS) {
      g_sie_base |= USB_SIE_CTRL_SOF_EN_BITS;
      usb_hw->sie_ctrl = g_sie_base;
    }
    return;
  }

  if (speed == 0) {                        // unplugged
    teardown();
    state_ = NO_DEVICE;
    retries_ = 0;
    reason_[0] = 0;
    return;
  }

  if (state_ != ENUMERATING) return;
  if (now_ms() - t_attach_ < 60) return;

  if (speed == SPEED_LS) { fail(NOT_SUPPORTED, "low-speed device"); return; }
  if (enumerate()) { retries_ = 0; return; }
  if (state_ == NOT_SUPPORTED) return;

  // Transport trouble: re-run the controller's attach sequence (bus reset) a couple of times.
  if (++retries_ <= 2) {
    teardown();
    usb_hw->pwr = USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;  // VBUS "gone" ...
    delay_ms(20);
    usb_hw->pwr = USB_USB_PWR_VBUS_DETECT_BITS | USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;  // ... and back
    for (int i = 0; i < 100 && port_speed() != 0; i++) delay_ms(1);  // let the old connection drop
    state_ = NO_DEVICE;
  } else {
    state_ = FAILED;                       // stays until unplugged
  }
}

bool PicoUacHost::enumerate() {
  static uint8_t cfg[1024];
  uint8_t d[18];
  g_addr = 0;
  g_mps0 = 8;

  g_stage = 1;
  int r = control(0x80, 0x06, 0x0100, 0, 8, d);           // GET_DESCRIPTOR(device), first 8 bytes
  if (r < 8) { fail(FAILED, "no device descriptor"); return false; }
  g_mps0 = (d[7] == 8 || d[7] == 16 || d[7] == 32 || d[7] == 64) ? d[7] : 8;

  g_stage = 2;
  r = control(0x00, 0x05, 1, 0, 0, nullptr);              // SET_ADDRESS(1)
  if (r < 0) { fail(FAILED, "SET_ADDRESS failed"); return false; }
  delay_ms(5);
  g_addr = 1;

  g_stage = 3;
  r = control(0x80, 0x06, 0x0100, 0, 18, d);              // GET_DESCRIPTOR(device)
  if (r < 18) { fail(FAILED, "device descriptor failed"); return false; }
  vid_ = (uint16_t)(d[8] | (d[9] << 8));
  pid_ = (uint16_t)(d[10] | (d[11] << 8));
  const uint8_t ncfg = d[17];

  g_stage = 4;
  // Pick a configuration: the first with UAC1 audio (input and/or output, plus its MIDI port if
  // any); else one with only MIDI (RP2350).
  bool found = false, uac2 = false, midi_only = false;
  uac_midi_t midi_only_m = {};
  memset(&midi_, 0, sizeof midi_);
  memset(&stream_, 0, sizeof stream_);
  memset(&play_, 0, sizeof play_);
  uint8_t cfg_value = 0;
  static uac_fu_t fus[8];
  int n_fu = 0;
  for (uint8_t c = 0; c < ncfg && c < 4 && !found; c++) {
    r = control(0x80, 0x06, (uint16_t)(0x0200 | c), 0, 9, cfg);   // GET_DESCRIPTOR(config) header
    if (r < 9) continue;
    uint16_t total = (uint16_t)(cfg[2] | (cfg[3] << 8));
    if (total > sizeof cfg) total = sizeof cfg;
    r = control(0x80, 0x06, (uint16_t)(0x0200 | c), 0, total, cfg);
    if (r < 9) continue;
    uac_midi_t m = {};
    uac_stream_t cs = {}, ps = {};
    const bool has_midi = UAC_HAS_MIDI && uac_find_midi(cfg, (uint16_t)r, &m);
    const int fc = uac_find_capture(cfg, (uint16_t)r, want_rate_, &cs);
    const int fp = UAC_HAS_PLAYBACK ? uac_find_playback(cfg, (uint16_t)r, want_rate_, &ps) : UAC_FIND_NONE;
    if (fc == UAC_FIND_OK || fp == UAC_FIND_OK) {
      found = true;
      cfg_value = cfg[5];
      n_fu = uac_find_feature_units(cfg, (uint16_t)r, fus, 8);
      if (fc == UAC_FIND_OK) stream_ = cs;
      if (fp == UAC_FIND_OK) play_ = ps;
      if (has_midi) midi_ = m;
    } else {
      if (fc == UAC_FIND_UAC2_ONLY || fp == UAC_FIND_UAC2_ONLY) uac2 = true;
      if (has_midi && !midi_only) { midi_only = true; midi_only_m = m; }
    }
  }
  if (!found && midi_only) { midi_ = midi_only_m; cfg_value = midi_.config_value; }
  if (!found && !midi_only) {
    fail(NOT_SUPPORTED, uac2 ? "USB Audio Class 2 only (UAC1 needed)" : "no usable audio or MIDI");
    return false;
  }

  g_stage = 5;
  r = control(0x00, 0x09, cfg_value, 0, 0, nullptr);       // SET_CONFIGURATION
  if (r < 0) { fail(FAILED, "SET_CONFIGURATION failed"); return false; }

  uac_stream_t *dirs[2] = {&stream_, &play_};
  for (uac_stream_t *st : dirs) {
    if (st->channels == 0) continue;
    r = control(0x01, 0x0B, st->alt, st->iface, 0, nullptr);        // SET_INTERFACE(iface, alt)
    if (r < 0) { fail(FAILED, "SET_INTERFACE failed"); return false; }

    // Sample rate: SET_CUR(SAMPLING_FREQ_CONTROL) to the endpoint, then read it back. Devices with
    // one fixed rate often refuse this (STALL), which is fine.
    if (st->rate_count != 1 || st->freq_control) {
      uint8_t f[3] = {(uint8_t)st->rate, (uint8_t)(st->rate >> 8), (uint8_t)(st->rate >> 16)};
      r = control(0x22, 0x01, 0x0100, st->ep_addr, 3, f);
      if (r == R_GONE) { fail(FAILED, "unplugged"); return false; }
      uint8_t g[3] = {0, 0, 0};
      if (control(0xA2, 0x81, 0x0100, st->ep_addr, 3, g) == 3) {   // GET_CUR
        uint32_t got = (uint32_t)g[0] | ((uint32_t)g[1] << 8) | ((uint32_t)g[2] << 16);
        if (got >= 8000 && got <= 48000) st->rate = got;
      }
    }
  }

  // A computer's driver unmutes the device, sets its volumes and turns AGC off; do the same, or a
  // cheap interface may sit at its power-on default (e.g. maximum gain with AGC: loud hiss).
  // Every Feature Unit, every channel: mute off, AGC off, volume 0 dB (within its range).
  g_stage = 6;
  fu_set_ = 0;
  for (int k = 0; k < n_fu; k++) {
    const uac_fu_t &fu = fus[k];
    if ((fu.path & UAC_FU_LOOP) && !(fu.path & (UAC_FU_RECORD | UAC_FU_PLAYBACK))) continue;   // monitor/loopback path: leave as the device has it
    const uint16_t idx = (uint16_t)((fu.unit_id << 8) | fu.ac_iface);
    for (int ch = 0; ch <= fu.channels; ch++) {
      const uint16_t ctl = fu.controls[ch];
      if (ctl & 0x01) {                                   // MUTE_CONTROL
        uint8_t v = 0;
        if (control(0x21, 0x01, (uint16_t)(0x0100 | ch), idx, 1, &v) == 1) fu_set_++;
      }
      if (ctl & 0x40) {                                   // AUTOMATIC_GAIN_CONTROL
        uint8_t v = 0;
        if (control(0x21, 0x01, (uint16_t)(0x0700 | ch), idx, 1, &v) == 1) fu_set_++;
      }
      if (ctl & 0x02) {                                   // VOLUME_CONTROL, 1/256 dB
        int16_t want = 0;
        uint8_t mn[2], mx[2];
        if (control(0xA1, 0x82, (uint16_t)(0x0200 | ch), idx, 2, mn) == 2 &&
            control(0xA1, 0x83, (uint16_t)(0x0200 | ch), idx, 2, mx) == 2) {
          const int16_t lo = (int16_t)(mn[0] | (mn[1] << 8)), hi = (int16_t)(mx[0] | (mx[1] << 8));
          if (lo <= hi) { if (want < lo) want = lo; if (want > hi) want = hi; }
        }
        uint8_t v[2] = {(uint8_t)want, (uint8_t)((uint16_t)want >> 8)};
        if (control(0x21, 0x01, (uint16_t)(0x0200 | ch), idx, 2, v) == 2) fu_set_++;
      }
      if (usb_hw->sie_status & USB_SIE_STATUS_SPEED_BITS) continue;
      fail(FAILED, "unplugged");
      return false;
    }
  }

  g_stage = 7;
  stream_start(stream_, play_, midi_);
  state_ = STREAMING;
  return true;
}

const char *PicoUacHost::stateName() const {
  switch (state_) {
    case NO_DEVICE: return "no device";
    case ENUMERATING: return "enumerating";
    case STREAMING: return "streaming";
    case NOT_SUPPORTED: return "not supported";
    default: return "failed";
  }
}

uint32_t PicoUacHost::packetsPerSecond() const { return g_pps; }
uint32_t PicoUacHost::lostPerSecond() const { return g_lps; }
uint32_t PicoUacHost::framesPerSecond() const { return g_fps; }

void PicoUacHost::setOutputRate(float hz) { g_rs.set_output_rate(hz); }
void PicoUacHost::setLatencyFrames(uint32_t frames) { g_rs.set_target(frames); }
uint32_t PicoUacHost::read(float *lr, uint32_t frames) { return g_rs.read(g_ring, lr, frames); }
uint32_t PicoUacHost::read16(int16_t *lr, uint32_t frames) { return g_rs.read16(g_ring, lr, frames); }
bool PicoUacHost::audioFlowing() const { return g_rs.streaming(); }
float PicoUacHost::bufferedFrames() const { return g_rs.fill_frames(); }
float PicoUacHost::clockCorrectionPpm() const { return g_rs.correction() * 1e6f; }
uint32_t PicoUacHost::underruns() const { return g_rs.underruns; }
uint32_t PicoUacHost::overflows() const { return g_ring.overflows; }

bool PicoUacHost::hasMidiIn() const { return state_ == STREAMING && midi_.ep_in != 0; }
bool PicoUacHost::hasMidiOut() const { return state_ == STREAMING && midi_.ep_out != 0; }
bool PicoUacHost::hasAudio() const { return state_ == STREAMING && stream_.channels != 0; }

bool PicoUacHost::midiRead(uint8_t packet[4]) {
  uint32_t v;
  if (!g_midi_rx.pop(v)) return false;
  packet[0] = (uint8_t)v;
  packet[1] = (uint8_t)(v >> 8);
  packet[2] = (uint8_t)(v >> 16);
  packet[3] = (uint8_t)(v >> 24);
  return true;
}

bool PicoUacHost::midiWrite(const uint8_t packet[4]) {
  if (!hasMidiOut()) return false;
  const uint32_t v = (uint32_t)packet[0] | ((uint32_t)packet[1] << 8) | ((uint32_t)packet[2] << 16) |
                     ((uint32_t)packet[3] << 24);
  return g_midi_tx.push(v);
}

bool PicoUacHost::midiSend(uint8_t status, uint8_t d1, uint8_t d2, uint8_t cable) {
  uint8_t cin;
  if (status >= 0x80 && status < 0xF0) cin = status >> 4;      // channel voice: CIN = message type
  else if (status == 0xF1 || status == 0xF3) cin = 0x2;         // 2-byte system common
  else if (status == 0xF2) cin = 0x3;                            // 3-byte system common
  else if (status == 0xF6) cin = 0x5;                            // 1-byte system common
  else if (status >= 0xF8) cin = 0xF;                            // real-time
  else return false;                                             // SysEx: use midiWrite()
  const uint8_t pkt[4] = {(uint8_t)((cable << 4) | cin), status, d1, d2};
  return midiWrite(pkt);
}

uint32_t PicoUacHost::midiDropped() const { return g_midi_dropped; }

// ---------------------------------------------------------------- playback (RP2350)

bool PicoUacHost::hasPlayback() const { return state_ == STREAMING && play_.channels != 0; }

void PicoUacHost::setPlaybackRate(float hz) { g_pring.start_stream((uint32_t)hz); }

void PicoUacHost::setPlaybackClock(PlaybackClock clk) {
  // set before audio flows: the interrupt reads this
  g_prs.set_steering(clk == APP_CLOCK);
}

void PicoUacHost::setPlaybackLatencyFrames(uint32_t frames) { g_prs.set_target(frames); }

uint32_t PicoUacHost::play(const float *lr, uint32_t frames) { return g_pring.push_frames(lr, frames); }
uint32_t PicoUacHost::play16(const int16_t *lr, uint32_t frames) { return g_pring.push_frames16(lr, frames); }

uint32_t PicoUacHost::playWanted() const {
  if (!hasPlayback()) return 0;
  const int32_t want = (int32_t)(g_prs.target() + 96u) - (int32_t)g_pring.fill();
  return want > 0 ? (uint32_t)want : 0;
}

uint32_t PicoUacHost::playbackUnderruns() const { return g_prs.underruns; }
uint32_t PicoUacHost::playbackPacketsPerSecond() const { return g_play_pps; }
float PicoUacHost::playbackFramesPerMs() const { return (float)g_play_fb16 / 65536.0f; }
bool PicoUacHost::playbackHasFeedback() const { return hasPlayback() && g_fb_count > 0; }
float PicoUacHost::playbackClockCorrectionPpm() const { return g_prs.correction() * 1e6f; }

float PicoUacHost::inputPeakDb() const {
  const uint32_t p = g_in_peak;
  if (p == 0) return -200.0f;
  return 20.0f * log10f((float)p / 2147483648.0f);
}

uint8_t PicoUacHost::enumStage() const { return g_stage; }
