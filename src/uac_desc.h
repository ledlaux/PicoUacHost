// SPDX-License-Identifier: MIT
// PicoUacHost - USB Audio Class 1 descriptor parsing (no hardware access, testable on a PC).
// Written from the USB Device Class Definition for Audio Devices, Release 1.0 (UAC1) and
// the Audio Data Formats 1.0 spec.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// What the host needs to stream one UAC1 capture (device -> host) alternate setting.
typedef struct {
  uint8_t  config_value;   // bConfigurationValue to select
  uint8_t  iface;          // AudioStreaming interface number
  uint8_t  alt;            // its alternate setting with the endpoint
  uint8_t  ep_addr;        // isochronous IN endpoint address (0x8n)
  uint16_t ep_mps;         // wMaxPacketSize (bytes)
  uint8_t  sync_type;      // 1 async, 2 adaptive, 3 sync (bmAttributes bits 3:2)
  uint8_t  channels;       // bNrChannels
  uint8_t  subframe;       // bytes per sample: 2, 3 or 4
  uint8_t  bits;           // bBitResolution
  uint32_t rate;           // sample rate chosen from what the alt setting offers
  uint8_t  rate_count;     // number of discrete rates offered (0 = continuous range)
  uint8_t  freq_control;   // endpoint has the Sampling Frequency control (EP_GENERAL bit 0)
  // playback only: explicit feedback endpoint of an asynchronous OUT stream (0 = none)
  uint8_t  fb_ep;          // isochronous IN address
  uint8_t  fb_mps;         // its packet size (3 bytes at full speed: 10.14 frames per frame)
  uint8_t  fb_refresh;     // poll every 2^fb_refresh frames
} uac_stream_t;

enum {
  UAC_FIND_NONE = 0,       // no audio input in this configuration
  UAC_FIND_OK = 1,         // *out filled
  UAC_FIND_UAC2_ONLY = 2,  // an Audio Class 2.0 input exists, but no UAC1 one
};

// Search a full configuration descriptor (cfg, len bytes) for the best UAC1 capture stream.
// want_rate: the rate to ask for when the alt setting allows it (e.g. 48000).
// Accepts PCM (format type I), 1-8 channels, 2/3/4-byte samples, 8-48 kHz.
// Prefers: stereo, then the wanted rate, then the higher bit depth.
int uac_find_capture(const uint8_t *cfg, uint16_t len, uint32_t want_rate, uac_stream_t *out);

// The same for a playback (host -> device, isochronous OUT) stream, with its feedback endpoint
// if it is asynchronous. Same return values.
int uac_find_playback(const uint8_t *cfg, uint16_t len, uint32_t want_rate, uac_stream_t *out);

// The device's USB MIDI (MIDIStreaming, audio class subclass 3) endpoints, if any.
typedef struct {
  uint8_t  config_value;
  uint8_t  iface;
  uint8_t  ep_in;          // bulk/interrupt IN address (0 = none)
  uint16_t mps_in;
  uint8_t  ep_out;         // bulk/interrupt OUT address (0 = none)
  uint16_t mps_out;
} uac_midi_t;

// Search a configuration descriptor for the first MIDIStreaming interface. Returns 1 if it has an
// IN or OUT endpoint (*out filled), 0 otherwise.
int uac_find_midi(const uint8_t *cfg, uint16_t len, uac_midi_t *out);

// A Feature Unit of the AudioControl interface (volume, mute, AGC, ... per channel).
#define UAC_FU_MAX_CH 8
typedef struct {
  uint8_t  ac_iface;       // AudioControl interface number
  uint8_t  unit_id;
  uint8_t  channels;       // logical channels (besides master, channel 0)
  uint16_t controls[UAC_FU_MAX_CH + 1];  // per channel: bit 0 mute, bit 1 volume, bit 6 AGC
  uint8_t  path;           // UAC_FU_* flags: where this unit sits (see uac_find_feature_units)
} uac_fu_t;

// Where a Feature Unit sits in the device's signal graph:
//   RECORD   physical input (mic, line)  ... -> unit -> ... -> USB out to the host
//   PLAYBACK USB in from the host        ... -> unit -> ... -> physical output (speaker, line out)
//   LOOP     USB in from the host        ... -> unit -> ... -> USB out to the host (monitor/loopback)
#define UAC_FU_RECORD   1
#define UAC_FU_PLAYBACK 2
#define UAC_FU_LOOP     4

// Feature Units in a configuration descriptor, with their place in the signal graph; returns how
// many were written (up to max).
int uac_find_feature_units(const uint8_t *cfg, uint16_t len, uac_fu_t *out, int max);

#ifdef __cplusplus
}
#endif
