// SPDX-License-Identifier: MIT
// PicoUacHost - audio input from a class-compliant USB audio interface (USB Audio Class 1.0)
// plugged into the native USB port of a Raspberry Pi Pico 2 (RP2350) or Pico (RP2040).
//
// The library drives the USB controller itself in host mode, so the board's USB stack must be off:
// Arduino IDE: Tools > USB Stack > "No USB". Debug output then goes to Serial1 (UART0, GP0/GP1).
//
// Use:
//   core 0:  UacHost.begin(48000);  then call UacHost.task() often from loop()
//   audio:   UacHost.setOutputRate(48000);  UacHost.read16(buf, frames)  (any core)
#pragma once
#if defined(ARDUINO)
  #include <Arduino.h>
  #if !defined(NO_USB)
    #error "PicoUacHost needs the USB port for itself: select Tools > USB Stack > No USB"
  #endif
#else
  // pico-sdk (CMake): don't link tinyusb_device or USB stdio, they own the same controller.
  #include "pico/stdlib.h"
  #if defined(LIB_PICO_STDIO_USB) && LIB_PICO_STDIO_USB
    #error "PicoUacHost needs the USB port for itself: pico_enable_stdio_usb(<target> 0), use UART stdio"
  #endif
  #if defined(LIB_TINYUSB_DEVICE) && LIB_TINYUSB_DEVICE
    #error "PicoUacHost needs the USB port for itself: don't link tinyusb_device"
  #endif
#endif
#include "uac_desc.h"
#include "uac_ring.h"

class PicoUacHost {
public:
  enum State : uint8_t {
    NO_DEVICE,       // nothing plugged in
    ENUMERATING,     // device found, being set up
    STREAMING,       // audio is arriving
    NOT_SUPPORTED,   // device is not a usable UAC1 input (see reason())
    FAILED,          // setup failed after retries (unplug and replug)
  };

  // Start host mode on the native USB port. preferredRate: the rate to ask the interface for
  // (use your output rate, e.g. 48000, so no rate conversion is needed). Call from the core that
  // will call task(); the USB interrupt runs on that core.
  bool begin(uint32_t preferredRate = 48000);

  // Detects plug/unplug and sets the device up. Call often from loop() on the begin() core.
  // Setting a device up blocks for up to a few hundred ms; streaming itself runs in the interrupt.
  void task();

  State state() const { return state_; }
  const char *stateName() const;
  uint8_t enumStage() const;                       // diagnostics: step enumeration is at (0 = idle)
  const char *reason() const { return reason_; }   // why NOT_SUPPORTED / FAILED
  uint16_t vid() const { return vid_; }
  uint16_t pid() const { return pid_; }
  const uac_stream_t &stream() const { return stream_; }  // format in use while STREAMING

  // Once a second while streaming:
  uint32_t packetsPerSecond() const;   // 1000 when every 1 ms packet arrives
  uint32_t lostPerSecond() const;      // packets missed or corrupted
  uint32_t framesPerSecond() const;    // the interface's sample rate, measured on our clock
  float inputPeakDb() const;           // loudest input sample over the last second, dBFS
  int controlsSet() const { return fu_set_; }  // mute/volume/AGC controls set at connect

  // ---- audio side (call from your audio loop, any core) ----
  void setOutputRate(float hz);              // the rate you read at (your I2S rate)
  void setLatencyFrames(uint32_t frames);    // buffer fill to hold (default 192 = 4 ms at 48 kHz)
  // Interleaved stereo. Always fills `frames` frames (silence while no audio is flowing).
  // Returns how many of them came from the interface.
  uint32_t read(float *lr, uint32_t frames);
  uint32_t read16(int16_t *lr, uint32_t frames);
  bool audioFlowing() const;                 // the reader is locked onto a stream
  float bufferedFrames() const;              // smoothed fill (input frames)
  float clockCorrectionPpm() const;          // how far the interface's clock is from ours
  uint32_t underruns() const;                // reader ran dry (re-primes, short gap)
  uint32_t overflows() const;                // packets dropped because the ring was full

  // ---- USB audio OUTPUT to the same device (RP2350 only) ----
  // Two ways to pace what you write:
  //  APP_CLOCK (default): your audio has its own clock (e.g. an I2S loop); write each block you make.
  //    The library follows the device's clock with the same drift-tracking resampler as the input.
  //  USB_CLOCK: nothing else clocks your audio; write playWanted() frames whenever it is > 0
  //    (e.g. every loop). No steering: same rate in and out is bit-exact.
  enum PlaybackClock : uint8_t { APP_CLOCK, USB_CLOCK };
  void setPlaybackClock(PlaybackClock clk);  // call in setup, before audio flows
  void setPlaybackRate(float hz);            // the rate you write at (default: begin()'s rate)
  void setPlaybackLatencyFrames(uint32_t frames);   // default 192
  bool hasPlayback() const;                  // streaming to an audio output
  const uac_stream_t &playbackStream() const { return play_; }
  // Interleaved stereo (mono devices get (L+R)/2). Returns frames taken (fewer when the buffer is full).
  uint32_t play(const float *lr, uint32_t frames);
  uint32_t play16(const int16_t *lr, uint32_t frames);
  uint32_t playWanted() const;               // USB_CLOCK: frames to write now
  uint32_t playbackUnderruns() const;
  uint32_t playbackPacketsPerSecond() const; // 1000 when every frame carries a packet
  float playbackFramesPerMs() const;         // what the device takes per frame (feedback or nominal)
  bool playbackHasFeedback() const;          // an async device is reporting its rate
  float playbackClockCorrectionPpm() const;  // APP_CLOCK: device clock vs. yours

  // ---- USB MIDI on the same device (RP2350 only; call from one core, e.g. loop()) ----
  // Packets are USB-MIDI event packets: [cable << 4 | CIN, MIDI byte 1, byte 2, byte 3].
  // For channel messages byte 1 is the status (0x90 = note on, ch 1), bytes 2-3 the data.
  bool hasAudio() const;                     // streaming from an audio input
  bool hasMidiIn() const;                    // the device has a MIDI IN endpoint (its MIDI IN jack)
  bool hasMidiOut() const;                   // the device has a MIDI OUT endpoint (its MIDI OUT jack)
  bool midiRead(uint8_t packet[4]);          // next packet from the device; false if none
  bool midiWrite(const uint8_t packet[4]);   // queue a packet to the device; false if full/no port
  bool midiSend(uint8_t status, uint8_t d1 = 0, uint8_t d2 = 0, uint8_t cable = 0);  // not SysEx
  uint32_t midiDropped() const;              // incoming packets lost (midiRead not called often enough)

private:
  void teardown();
  bool enumerate();
  void fail(State s, const char *why);

  State state_ = NO_DEVICE;
  uint8_t retries_ = 0;
  bool started_ = false;
  uint32_t want_rate_ = 48000;
  uint32_t t_attach_ = 0;
  bool attached_ = false;
  uint16_t vid_ = 0, pid_ = 0;
  uac_stream_t stream_ = {};
  uac_midi_t midi_ = {};
  uac_stream_t play_ = {};
  int fu_set_ = 0;
  char reason_[48] = "";
};

extern PicoUacHost UacHost;
