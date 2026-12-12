// UsbAudioPassthrough - a USB audio interface's input, played out of a PCM5102 I2S DAC.
//
// Board: Raspberry Pi Pico 2 (also Pico). Tools > USB Stack > "No USB" (required).
// Upload: hold BOOTSEL while plugging the Pico into the computer (the port is a host in this sketch).
//
// Wiring
//   USB audio interface -> Pico's micro-USB port through an OTG adapter.
//   5 V for the interface: feed 5 V into the Pico's VBUS pin (pin 40) from a 5 V supply; it
//   powers the Pico too. Don't also connect the Pico to a computer while doing this.
//   PCM5102: BCK = GP10, LRCK = GP11, DIN = GP9, SCK to GND.
//   Optional debug: USB-serial adapter on GP0 (TX) / GP1 (RX), 115200 baud.
//
// LED: off = no device, blinking = setting up / not supported, on = streaming.
// MIDI (Pico 2): if the interface has MIDI jacks, messages on its MIDI IN are printed on Serial1.
// USB output (Pico 2): see USB_OUT below; the I2S loop clocks it (APP_CLOCK).

#include <I2S.h>
#include <PicoUacHost.h>

static const uint32_t RATE = 48000;      // output rate; also asked of the interface
static const uint32_t BLOCK = 64;        // frames per read
static const bool MIDI_THRU = false;     // true: send the interface's MIDI IN back out of its MIDI OUT
// What to send to the interface's own output (Pico 2): 0 nothing, 1 its input (monitor; mind
// feedback with a mic near speakers), 2 a quiet 440 Hz test tone
static const int USB_OUT = 2;

I2S i2s(OUTPUT);

// ---------------- core 0: USB host + status ----------------
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial1.begin(115200);
  Serial1.printf("\nUsbAudioPassthrough build %s %s, USB_OUT = %d (0 off, 1 monitor input, 2 test tone)\n", __DATE__, __TIME__, USB_OUT);
  UacHost.begin(RATE);
}

void loop() {
  UacHost.task();

  static uint32_t lastPrint = 0, lastBlink = 0;
  static PicoUacHost::State lastState = PicoUacHost::NO_DEVICE;
  const uint32_t now = millis();

  PicoUacHost::State st = UacHost.state();
  if (st == PicoUacHost::STREAMING) digitalWrite(LED_BUILTIN, HIGH);
  else if (st == PicoUacHost::NO_DEVICE) digitalWrite(LED_BUILTIN, LOW);
  else if (now - lastBlink > 150) { lastBlink = now; digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); }

  if (st != lastState) {
    lastState = st;
    Serial1.printf("[usb] %s", UacHost.stateName());
    if (UacHost.vid()) Serial1.printf("  %04x:%04x", UacHost.vid(), UacHost.pid());
    if (UacHost.state() == PicoUacHost::STREAMING) Serial1.printf("  (%d mixer controls set)", UacHost.controlsSet());
    if (UacHost.hasAudio()) {
      const uac_stream_t &s = UacHost.stream();
      Serial1.printf("  %lu Hz, %u ch, %u-bit, if %u alt %u, ep 0x%02x (%u bytes)", (unsigned long)s.rate,
                     s.channels, s.bits, s.iface, s.alt, s.ep_addr, s.ep_mps);
    }
    if (UacHost.hasPlayback()) {
      const uac_stream_t &o = UacHost.playbackStream();
      Serial1.printf("  | out %lu Hz, %u ch, %u-bit, ep 0x%02x%s", (unsigned long)o.rate, o.channels, o.bits,
                     o.ep_addr, o.fb_ep ? " (async, feedback)" : (o.sync_type == 2 ? " (adaptive)" : ""));
    }
    if (UacHost.hasMidiIn() || UacHost.hasMidiOut())
      Serial1.printf("  MIDI%s%s", UacHost.hasMidiIn() ? " in" : "", UacHost.hasMidiOut() ? " out" : "");
    if (UacHost.reason()[0]) Serial1.printf("  (%s)", UacHost.reason());
    Serial1.println();
  }

  if (st == PicoUacHost::ENUMERATING) {   // still setting up: say where, so a stall is visible
    static uint32_t tStage;
    if (now - tStage >= 1000) { tStage = now; Serial1.printf("[usb] enumerating, step %u\n", UacHost.enumStage()); }
  }

  uint8_t pkt[4];
  while (UacHost.midiRead(pkt)) {          // USB-MIDI packet: [cable/CIN, status, data1, data2]
    Serial1.printf("[midi] cable %u  %02x %02x %02x\n", pkt[0] >> 4, pkt[1], pkt[2], pkt[3]);
    if (MIDI_THRU) UacHost.midiWrite(pkt);
  }

  const bool tick = (UacHost.hasAudio() || UacHost.hasPlayback()) && now - lastPrint >= 2000;
  if (tick) lastPrint = now;
  if (tick && UacHost.hasPlayback())
    Serial1.printf("[out] %lu pkt/s, %.3f frames/ms%s, clock %+.0f ppm, underruns %lu\n",
                   (unsigned long)UacHost.playbackPacketsPerSecond(), UacHost.playbackFramesPerMs(),
                   UacHost.playbackHasFeedback() ? " (feedback)" : "", UacHost.playbackClockCorrectionPpm(),
                   (unsigned long)UacHost.playbackUnderruns());
  if (tick && UacHost.hasAudio()) {
    Serial1.printf("[usb] in peak %.1f dBFS | %lu pkt/s, %lu lost/s, %lu frames/s | buffer %.0f fr, clock %+.0f ppm, "
                   "underruns %lu, overflows %lu\n",
                   UacHost.inputPeakDb(), (unsigned long)UacHost.packetsPerSecond(), (unsigned long)UacHost.lostPerSecond(),
                   (unsigned long)UacHost.framesPerSecond(), UacHost.bufferedFrames(),
                   UacHost.clockCorrectionPpm(), (unsigned long)UacHost.underruns(),
                   (unsigned long)UacHost.overflows());
  }
}

// ---------------- core 1: audio out ----------------
void setup1() {
  UacHost.setOutputRate(RATE);
  UacHost.setLatencyFrames(192);         // 4 ms at 48 kHz; raise if you hear underruns
  UacHost.setPlaybackClock(PicoUacHost::APP_CLOCK);   // this I2S loop clocks what we send
  UacHost.setPlaybackRate(RATE);
  i2s.setBCLK(10);                       // LRCK = GP11
  i2s.setDATA(9);
  i2s.setBitsPerSample(16);
  i2s.setBuffers(4, BLOCK);
  i2s.begin(RATE);
}

void loop1() {
  static int16_t buf[BLOCK * 2];
  UacHost.read16(buf, BLOCK);
  if (USB_OUT == 1) {
    UacHost.play16(buf, BLOCK);
  } else if (USB_OUT == 2) {
    static int16_t tone[BLOCK * 2];
    static float ph = 0;
    for (uint32_t i = 0; i < BLOCK; i++) {
      int16_t v = (int16_t)(4000.0f * sinf(ph));
      tone[2 * i] = tone[2 * i + 1] = v;
      ph += 2.0f * (float)M_PI * 440.0f / RATE;
      if (ph > 2.0f * (float)M_PI) ph -= 2.0f * (float)M_PI;
    }
    UacHost.play16(tone, BLOCK);
  }
  for (uint32_t i = 0; i < BLOCK; i++) i2s.write16(buf[2 * i], buf[2 * i + 1]);  // blocks: paces the loop
}
