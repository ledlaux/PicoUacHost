# PicoUacHost

Audio **input and output** with a class-compliant USB audio interface (USB Audio Class 1.0) plugged into the
native USB port of a Raspberry Pi Pico 2 (RP2350) or Pico (RP2040), for the arduino-pico core.

- Register-level full-speed USB host (no TinyUSB: its RP2040/RP2350 host driver has no isochronous support).
- Finds a UAC1 capture stream: PCM, 1–8 channels (first two used, mono doubled), 16/24/32-bit, 8–48 kHz.
- Streams the isochronous IN endpoint from the USB interrupt (one packet per 1 ms frame) into a ring buffer.
- Reads at your I2S rate through a cubic resampler steered by a PI loop on the buffer fill, so the
  interface's clock drift (and 44.1 ↔ 48 kHz) is absorbed. Lost packets are bridged.
- **Audio output to the same device (Pico 2 / RP2350):** play into the interface's outputs.
  Adaptive and synchronous devices are paced at their nominal rate; asynchronous ones through their
  feedback endpoint. Your audio can be clocked by your own I2S loop (`APP_CLOCK`, drift-tracked) or
  by the USB port (`USB_CLOCK`, write `playWanted()` frames; bit-exact at equal rates). USB DACs
  with no input work too.
- **USB MIDI on the same device (Pico 2 / RP2350):** if the interface has MIDI jacks, its MIDI IN
  and OUT work alongside the audio (also MIDI-only devices). Each 1 ms frame: the audio packet,
  then one MIDI IN poll, then one MIDI OUT packet if anything is queued. A busy device (NAK)
  costs nothing thanks to the RP2350's stop-on-NAK; the RP2040 streams audio only.
- Original code (MIT), written from the UAC1 spec and the RP2040/RP2350 datasheets. No GPL code.

## Setup

1. Copy the `PicoUacHost` folder into your Arduino `libraries` folder.
2. **Tools > USB Stack > No USB** (required, the library owns the USB port). `Serial` over USB is gone:
   use `Serial1` (GP0 TX / GP1 RX) with a USB-serial adapter for logs.
3. Upload by holding BOOTSEL while plugging the Pico into the computer.
4. Power the interface: feed 5 V into the Pico's **VBUS pin (pin 40)**; connect the interface with
   a micro-USB OTG adapter. No hubs.

## pico-sdk (CMake)

The same sources build with the pico-sdk (tested with SDK 2.3.1, Pico 2 and Pico). The rule is the
same as "No USB": don't link `tinyusb_device` and keep USB stdio off; the header stops the build if you do.

```cmake
add_subdirectory(path/to/PicoUacHost pico_uac_host)
target_link_libraries(your_target pico_uac_host)
pico_enable_stdio_usb(your_target 0)
pico_enable_stdio_uart(your_target 1)
```

Example in `examples/pico-sdk/UsbAudioPassthrough` (own PIO I2S + ping-pong DMA on core 1):

```sh
cd examples/pico-sdk/UsbAudioPassthrough
cmake -B build -DPICO_SDK_PATH=/path/to/pico-sdk -DPICO_BOARD=pico2   # or pico
cmake --build build        # build/usb_audio_passthrough.uf2
```

## API

```cpp
UacHost.begin(48000);          // core 0, once
UacHost.task();                // core 0, every loop()
UacHost.setOutputRate(48000);  // audio side
UacHost.read16(buf, frames);   // or read(float*, frames): interleaved stereo, silence when nothing flows
```
Status: `state()`, `stateName()`, `reason()`, `vid()/pid()`, `stream()`, `packetsPerSecond()`,
`lostPerSecond()`, `framesPerSecond()`, `bufferedFrames()`, `clockCorrectionPpm()`, `underruns()`.

Output (RP2350):

```cpp
UacHost.setPlaybackClock(PicoUacHost::APP_CLOCK);  // your I2S loop clocks it (default)
UacHost.setPlaybackRate(48000);                    // the rate you write at
UacHost.play16(buf, frames);                       // or play(float*, frames), interleaved stereo

// no I2S at all? let the USB port pace you:
UacHost.setPlaybackClock(PicoUacHost::USB_CLOCK);
uint32_t n = UacHost.playWanted();  if (n) { render(buf, n); UacHost.play16(buf, n); }
```
`hasPlayback()`, `playbackStream()`, `playbackUnderruns()`, `playbackPacketsPerSecond()`,
`playbackFramesPerMs()`, `playbackHasFeedback()`, `playbackClockCorrectionPpm()`.

MIDI for RP2350 (not tested):

```cpp
uint8_t p[4];                                // USB-MIDI packet: [cable<<4 | CIN, status, d1, d2]
while (UacHost.midiRead(p)) { /* p[1] = 0x90 note on ch 1, p[2] note, p[3] velocity */ }
UacHost.midiSend(0x90, 60, 100);             // note on, channel 1, to the interface's MIDI OUT jack
UacHost.midiWrite(p);                        // raw packet (SysEx: CIN 4..7)
```
`hasAudio()`, `hasMidiIn()`, `hasMidiOut()`, `midiDropped()`.

Example: `examples/UsbAudioPassthrough` sends the interface's input to a PCM5102 (BCK GP10, LRCK GP11, DIN GP9)
and, with `USB_OUT`, a test tone (2, default) or the input itself (1) to the interface's output.

## Limits

- UAC1 only. UAC2-only interfaces are reported as not supported.
- Full-speed devices directly on the port. No hubs, no low-speed devices.
- USB audio output and USB MIDI (not tested) need the RP2350 (the RP2040 does input only). Only the first MIDI interface of the device is used.
- Downsampling 48 → 44.1 kHz uses the cubic interpolator without a dedicated low-pass, so content
  above 20 kHz can alias slightly. Ask the interface for your output rate to avoid conversion.

## Tests (PC)

```sh
cd extras/test
g++ -O2 -std=c++17 -I../../src test_resampler.cpp -o test_resampler && ./test_resampler
g++ -O2 -std=c++17 -I../../src test_playback.cpp -o test_playback && ./test_playback
g++ -O1 -std=c++17 -I../../src test_desc.cpp ../../src/uac_desc.c -o test_desc && ./test_desc
```
