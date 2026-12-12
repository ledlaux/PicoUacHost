// SPDX-License-Identifier: MIT
// PicoUacHost - USB Audio Class 1 descriptor parsing.
#include "uac_desc.h"
#include <string.h>

#define DESC_CONFIGURATION 0x02
#define DESC_INTERFACE     0x04
#define DESC_ENDPOINT      0x05
#define DESC_CS_INTERFACE  0x24
#define DESC_CS_ENDPOINT   0x25

#define CLASS_AUDIO        0x01
#define SUBCLASS_STREAMING 0x02
#define PROTOCOL_UAC2      0x20

#define AS_GENERAL         0x01
#define AS_FORMAT_TYPE     0x02
#define EP_GENERAL         0x01
#define FORMAT_PCM         0x0001
#define FORMAT_TYPE_I      0x01

#define RATE_MIN 8000u
#define RATE_MAX 48000u
#define MAX_RATES 16

typedef struct {
  int      active;          // inside a UAC1 AudioStreaming interface
  uac_stream_t s;
  int      pcm;             // AS_GENERAL said PCM
  int      have_format;
  int      have_ep;
  int      last_ep_main;     // the last endpoint seen was the stream's own (for EP_GENERAL)
  uint8_t  sam_freq_type;
  uint32_t rates[MAX_RATES];
  uint32_t rate_lo, rate_hi;
} cand_t;

static uint32_t rd24(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16); }

// The rate to use for a candidate, or 0 if none of its rates is usable.
static uint32_t pick_rate(const cand_t *c, uint32_t want) {
  if (c->sam_freq_type == 0) {                       // continuous range
    uint32_t lo = c->rate_lo, hi = c->rate_hi;
    if (want >= lo && want <= hi) return want;
    if (48000 >= lo && 48000 <= hi) return 48000;
    if (44100 >= lo && 44100 <= hi) return 44100;
    if (hi <= RATE_MAX && hi >= RATE_MIN) return hi;
    return 0;
  }
  uint32_t best = 0;
  for (int i = 0; i < c->sam_freq_type && i < MAX_RATES; i++) {
    uint32_t r = c->rates[i];
    if (r == want) return r;
    if (r < RATE_MIN || r > RATE_MAX) continue;
    if (r == 48000 || r == 44100) { if (best != 48000) best = r; continue; }
    if (best != 48000 && best != 44100 && r > best) best = r;
  }
  return best;
}

static int score(const uac_stream_t *s, uint32_t want) {
  int sc = (s->channels == 2) ? 8 : (s->channels > 2 ? 6 : 4);
  if (s->rate == want) sc += 4;
  if (s->bits > 16) sc += 1;
  return sc;
}

// Close the current candidate: if it is complete and usable, keep it when it beats *best.
static void finish(cand_t *c, uint32_t want, uac_stream_t *best, int *best_score) {
  if (!c->active || !c->pcm || !c->have_format || !c->have_ep) return;
  if (c->s.channels < 1 || c->s.channels > 8) return;
  if (c->s.subframe < 2 || c->s.subframe > 4) return;
  c->s.rate = pick_rate(c, want);
  if (c->s.rate == 0) return;
  // one 1 ms packet at this rate (rounded up) must fit the endpoint
  uint32_t need = ((c->s.rate + 999u) / 1000u) * c->s.channels * c->s.subframe;
  if (c->s.ep_mps < need || c->s.ep_mps > 1023) return;
  c->s.rate_count = c->sam_freq_type;
  if (c->s.sync_type != 1) c->s.fb_ep = c->s.fb_mps = c->s.fb_refresh = 0;   // feedback: async only
  if (c->s.fb_ep && (c->s.fb_mps < 3 || c->s.fb_mps > 4)) c->s.fb_ep = 0;
  if (c->s.fb_refresh > 9) c->s.fb_refresh = 9;
  int sc = score(&c->s, want);
  if (sc > *best_score) { *best_score = sc; *best = c->s; }
}

static int find_stream(const uint8_t *cfg, uint16_t len, uint32_t want_rate, int dir_in, uac_stream_t *out) {
  cand_t c;
  memset(&c, 0, sizeof c);
  uac_stream_t best;
  memset(&best, 0, sizeof best);
  int best_score = -1;
  int saw_uac2 = 0;
  uint8_t config_value = 1;
  int uac2_if = 0;                                    // inside a UAC2 streaming interface

  uint16_t i = 0;
  while (i + 2 <= len) {
    const uint8_t *d = cfg + i;
    uint8_t dl = d[0], dt = d[1];
    if (dl < 2 || i + dl > len) break;                // malformed: stop

    switch (dt) {
      case DESC_CONFIGURATION:
        if (dl >= 6) config_value = d[5];
        break;

      case DESC_INTERFACE:
        finish(&c, want_rate, &best, &best_score);
        memset(&c, 0, sizeof c);
        uac2_if = 0;
        if (dl >= 9 && d[5] == CLASS_AUDIO && d[6] == SUBCLASS_STREAMING) {
          if (d[7] == PROTOCOL_UAC2) {
            uac2_if = 1;
          } else if (d[7] == 0x00 && d[4] > 0) {     // UAC1, alt setting with endpoints
            c.active = 1;
            c.s.config_value = config_value;
            c.s.iface = d[2];
            c.s.alt = d[3];
          }
        }
        break;

      case DESC_CS_INTERFACE:
        if (!c.active || dl < 3) break;
        if (d[2] == AS_GENERAL && dl >= 7) {
          c.pcm = ((uint16_t)d[5] | ((uint16_t)d[6] << 8)) == FORMAT_PCM;
        } else if (d[2] == AS_FORMAT_TYPE && dl >= 8 && d[3] == FORMAT_TYPE_I) {
          c.s.channels = d[4];
          c.s.subframe = d[5];
          c.s.bits = d[6];
          c.sam_freq_type = d[7];
          if (c.sam_freq_type == 0) {
            if (dl >= 14) { c.rate_lo = rd24(d + 8); c.rate_hi = rd24(d + 11); c.have_format = 1; }
          } else {
            int n = c.sam_freq_type;
            if (dl < 8 + 3 * n) n = (dl - 8) / 3;
            if (n > MAX_RATES) n = MAX_RATES;
            for (int k = 0; k < n; k++) c.rates[k] = rd24(d + 8 + 3 * k);
            c.sam_freq_type = (uint8_t)n;
            c.have_format = n > 0;
          }
        }
        break;

      case DESC_ENDPOINT:
        if (dl >= 7 && (d[3] & 0x03) == 0x01) {                  // isochronous
          const int is_in = (d[2] & 0x80) != 0;
          const uint16_t mps = ((uint16_t)d[4] | ((uint16_t)d[5] << 8)) & 0x07FF;
          if (uac2_if) { if (is_in == dir_in) saw_uac2 = 1; break; }
          if (!c.active) break;
          c.last_ep_main = 0;
          if (is_in == dir_in && !c.have_ep) {
            c.s.ep_addr = d[2];
            c.s.ep_mps = mps;
            c.s.sync_type = (d[3] >> 2) & 0x03;
            c.have_ep = 1;
            c.last_ep_main = 1;
          } else if (!dir_in && is_in && !c.s.fb_ep) {           // feedback endpoint of a playback alt
            c.s.fb_ep = d[2];
            c.s.fb_mps = (uint8_t)(mps > 255 ? 255 : mps);
            c.s.fb_refresh = dl >= 8 ? d[7] : 0;
          }
        }
        break;

      case DESC_CS_ENDPOINT:
        if (c.active && c.last_ep_main && dl >= 4 && d[2] == EP_GENERAL) c.s.freq_control = d[3] & 0x01;
        break;

      default:
        break;
    }
    i += dl;
  }
  finish(&c, want_rate, &best, &best_score);

  if (best_score >= 0) { *out = best; return UAC_FIND_OK; }
  return saw_uac2 ? UAC_FIND_UAC2_ONLY : UAC_FIND_NONE;
}

int uac_find_capture(const uint8_t *cfg, uint16_t len, uint32_t want_rate, uac_stream_t *out) {
  return find_stream(cfg, len, want_rate, 1, out);
}

int uac_find_playback(const uint8_t *cfg, uint16_t len, uint32_t want_rate, uac_stream_t *out) {
  return find_stream(cfg, len, want_rate, 0, out);
}

#define SUBCLASS_MIDISTREAMING 0x03

int uac_find_midi(const uint8_t *cfg, uint16_t len, uac_midi_t *out) {
  uac_midi_t m;
  memset(&m, 0, sizeof m);
  uint8_t config_value = 1;
  int in_midi = 0, done = 0;
  uint16_t i = 0;
  while (i + 2 <= len && !done) {
    const uint8_t *d = cfg + i;
    uint8_t dl = d[0], dt = d[1];
    if (dl < 2 || i + dl > len) break;
    if (dt == DESC_CONFIGURATION && dl >= 6) {
      config_value = d[5];
    } else if (dt == DESC_INTERFACE && dl >= 9) {
      if (in_midi && (m.ep_in || m.ep_out)) done = 1;      // first MIDI interface only
      in_midi = (d[5] == CLASS_AUDIO && d[6] == SUBCLASS_MIDISTREAMING);
      if (in_midi && !done) { m.iface = d[2]; m.config_value = config_value; }
    } else if (dt == DESC_ENDPOINT && dl >= 7 && in_midi) {
      const uint8_t type = d[3] & 0x03;
      if (type == 0x02 || type == 0x03) {                     // bulk or interrupt
        uint16_t mps = ((uint16_t)d[4] | ((uint16_t)d[5] << 8)) & 0x03FF;
        if (mps > 64) mps = 64;                               // full speed bulk maximum
        if (mps >= 4) {
          if ((d[2] & 0x80) && !m.ep_in) { m.ep_in = d[2]; m.mps_in = mps; }
          else if (!(d[2] & 0x80) && !m.ep_out) { m.ep_out = d[2]; m.mps_out = mps; }
        }
      }
    }
    i += dl;
  }
  if (!m.ep_in && !m.ep_out) return 0;
  *out = m;
  return 1;
}

#define SUBCLASS_AUDIOCONTROL 0x01
#define AC_FEATURE_UNIT       0x06

// ---- audio-control topology (units and terminals), for classifying Feature Units
#define TOPO_MAX 40
#define TOPO_SRC 8
typedef struct {
  uint8_t id, kind;        // kind: descriptor subtype (2 IT, 3 OT, 4 mixer, 5 selector, 6 FU, 7/8 processing/ext)
  uint8_t usb;             // terminal that is the USB streaming end (type 0x01xx)
  uint8_t nsrc, src[TOPO_SRC];
} topo_t;

static const topo_t *topo_find(const topo_t *t, int n, uint8_t id) {
  for (int i = 0; i < n; i++) if (t[i].id == id) return &t[i];
  return NULL;
}

// Walk upstream from `id`: bit 0 = reaches a USB streaming input terminal, bit 1 = a physical one.
static int topo_up(const topo_t *t, int n, uint8_t id, int depth) {
  const topo_t *u = topo_find(t, n, id);
  if (!u || depth > 12) return 0;
  if (u->kind == 2) return u->usb ? 1 : 2;
  int r = 0;
  for (int k = 0; k < u->nsrc; k++) r |= topo_up(t, n, u->src[k], depth + 1);
  return r;
}

// Walk downstream from `id`: bit 0 = reaches a USB streaming output terminal, bit 1 = a physical one.
static int topo_down(const topo_t *t, int n, uint8_t id, int depth) {
  if (depth > 12) return 0;
  int r = 0;
  for (int i = 0; i < n; i++) {
    for (int k = 0; k < t[i].nsrc; k++) {
      if (t[i].src[k] != id) continue;
      if (t[i].kind == 3) r |= t[i].usb ? 1 : 2;
      else r |= topo_down(t, n, t[i].id, depth + 1);
    }
  }
  return r;
}

int uac_find_feature_units(const uint8_t *cfg, uint16_t len, uac_fu_t *out, int max) {
  topo_t topo[TOPO_MAX];
  int nt = 0, n = 0, in_ac = 0;
  uint8_t ac_iface = 0;
  uint16_t i = 0;
  while (i + 2 <= len) {
    const uint8_t *d = cfg + i;
    uint8_t dl = d[0], dt = d[1];
    if (dl < 2 || i + dl > len) break;
    if (dt == DESC_INTERFACE && dl >= 9) {
      in_ac = (d[5] == CLASS_AUDIO && d[6] == SUBCLASS_AUDIOCONTROL && d[7] == 0x00);
      ac_iface = d[2];
    } else if (in_ac && dt == DESC_CS_INTERFACE && dl >= 5 && nt < TOPO_MAX) {
      topo_t *t = &topo[nt];
      memset(t, 0, sizeof *t);
      t->kind = d[2];
      t->id = d[3];
      int ok = 1;
      switch (d[2]) {
        case 0x02:                                              // input terminal
          t->usb = (dl >= 6 && d[5] == 0x01);                   // wTerminalType 0x01xx
          break;
        case 0x03:                                              // output terminal
          t->usb = (dl >= 6 && d[5] == 0x01);
          if (dl >= 8) { t->nsrc = 1; t->src[0] = d[7]; }
          break;
        case 0x04: case 0x05: {                                 // mixer, selector
          int np = dl >= 5 ? d[4] : 0;
          for (int k = 0; k < np && k < TOPO_SRC && 5 + k < dl; k++) t->src[t->nsrc++] = d[5 + k];
          break;
        }
        case 0x06:                                              // feature unit
          if (dl >= 6) { t->nsrc = 1; t->src[0] = d[4]; }
          break;
        case 0x07: case 0x08: {                                 // processing, extension
          int np = dl >= 7 ? d[6] : 0;
          for (int k = 0; k < np && k < TOPO_SRC && 7 + k < dl; k++) t->src[t->nsrc++] = d[7 + k];
          break;
        }
        default: ok = 0;
      }
      if (ok) nt++;
    }
    i += dl;
  }

  in_ac = 0;
  i = 0;
  while (i + 2 <= len && n < max) {
    const uint8_t *d = cfg + i;
    uint8_t dl = d[0], dt = d[1];
    if (dl < 2 || i + dl > len) break;
    if (dt == DESC_INTERFACE && dl >= 9) {
      in_ac = (d[5] == CLASS_AUDIO && d[6] == SUBCLASS_AUDIOCONTROL && d[7] == 0x00);
      ac_iface = d[2];
    } else if (in_ac && dt == DESC_CS_INTERFACE && dl >= 7 && d[2] == AC_FEATURE_UNIT) {
      const uint8_t csize = d[5];
      if (csize >= 1 && dl >= 7 + csize) {
        uac_fu_t fu;
        memset(&fu, 0, sizeof fu);
        fu.ac_iface = ac_iface;
        fu.unit_id = d[3];
        int total = (dl - 7) / csize;                         // master + logical channels
        if (total > UAC_FU_MAX_CH + 1) total = UAC_FU_MAX_CH + 1;
        fu.channels = (uint8_t)(total - 1);
        for (int c = 0; c < total; c++) {
          const uint8_t *b = d + 6 + c * csize;
          fu.controls[c] = (uint16_t)(b[0] | (csize > 1 ? (b[1] << 8) : 0));
        }
        const int up = topo_up(topo, nt, d[4], 0), down = topo_down(topo, nt, d[3], 0);
        if ((up & 2) && (down & 1)) fu.path |= UAC_FU_RECORD;
        if ((up & 1) && (down & 2)) fu.path |= UAC_FU_PLAYBACK;
        if ((up & 1) && (down & 1) && !(up & 2)) fu.path |= UAC_FU_LOOP;
        out[n++] = fu;
      }
    }
    i += dl;
  }
  return n;
}
