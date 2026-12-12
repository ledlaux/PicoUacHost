// UsbAudioPassthrough (pico-sdk) - a USB audio interface's input, played out of a PCM5102.
//
// Wiring (same as the Arduino example):
//   USB audio interface -> Pico's micro-USB port through an OTG adapter, 5 V into VBUS (pin 40).
//   PCM5102: BCK = GP10, LRCK = GP11, DIN = GP9, SCK to GND.
//   Logs: UART0 GP0 (TX) / GP1 (RX), 115200 baud.
// MIDI (Pico 2): if the interface has MIDI jacks, messages on its MIDI IN are printed.
// Flash: hold BOOTSEL, plug into the computer, copy build/usb_audio_passthrough.uf2.
//
// Needs pico-extras (pico_audio_i2s) next to or inside the pico-sdk folder, or PICO_EXTRAS_PATH set.
//
// Core 0: USB host (task loop + USB interrupt).  Core 1: audio, through pico-extras' I2S driver;
// each free buffer is filled from the resampler.

#include <math.h>
#include <stdio.h>
#include "PicoUacHost.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "pico/audio_i2s.h"                // pico-extras
#include "pico/multicore.h"
#include "pico/stdlib.h"

static const uint32_t RATE = 48000;
static const uint32_t BLOCK = 64;          // frames per audio buffer (1.33 ms)
static const bool MIDI_THRU = false;       // true: send the interface's MIDI IN back out of its MIDI OUT
// What to send to the interface's own output (Pico 2): 0 nothing, 1 its input (monitor; mind
// feedback with a mic near speakers), 2 a quiet 440 Hz test tone
static const int USB_OUT = 1;
static const uint8_t DIN_PIN = 9, BCLK_PIN = 10;  // LRCK = BCLK + 1 = GP11

#ifdef UAC_LOCK_STUBS
#include <sys/lock.h>
// Only for toolchains whose newlib wants the application to provide malloc locks (link error
// "undefined reference to __retarget_lock_acquire_recursive"). Enable with
// cmake -DUAC_LOCK_STUBS=ON. Don't enable it otherwise: it would shadow the real locks.
extern "C" {
struct __lock __lock___malloc_recursive_mutex;
void __retarget_lock_acquire_recursive(struct __lock *) {}
void __retarget_lock_release_recursive(struct __lock *) {}
}
#endif

// Fault reporter: if core 0 crashes, core 1 (still running) prints where.
static volatile uint32_t g_fault, g_f_pc, g_f_lr, g_f_sp, g_f_cfsr, g_f_hfsr, g_f_bfar;
extern "C" void uac_fault_c(uint32_t *sp) {
  g_f_pc = sp[6];
  g_f_lr = sp[5];
  g_f_sp = (uint32_t)sp;
  g_f_cfsr = *(volatile uint32_t *)0xE000ED28u;
  g_f_hfsr = *(volatile uint32_t *)0xE000ED2Cu;
  g_f_bfar = *(volatile uint32_t *)0xE000ED38u;
  g_fault = 1;
  for (;;) {}
}
extern "C" __attribute__((naked)) void isr_hardfault(void) {
  __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b uac_fault_c\n");
}

static volatile uint32_t g_blocks;
static volatile uint32_t g_loops;          // core 0 main-loop iterations (for the core 1 watchdog print)         // audio blocks produced (core 1 heartbeat)

static void fill(int16_t *lr) {
  UacHost.read16(lr, BLOCK);
  if (USB_OUT == 1) {
    UacHost.play16(lr, BLOCK);             // clocked by the I2S loop (APP_CLOCK)
  } else if (USB_OUT == 2) {
    static int16_t tone[BLOCK * 2];
    static float ph = 0;
    for (uint32_t k = 0; k < BLOCK; k++) {
      int16_t v = (int16_t)(4000.0f * sinf(ph));
      tone[2 * k] = tone[2 * k + 1] = v;
      ph += 2.0f * (float)M_PI * 440.0f / RATE;
      if (ph > 2.0f * (float)M_PI) ph -= 2.0f * (float)M_PI;
    }
    UacHost.play16(tone, BLOCK);
  }
}


static void core1_main() {
  printf("[core1] started\n");
  UacHost.setOutputRate((float)RATE);
  UacHost.setLatencyFrames(192);           // 4 ms at 48 kHz; raise if you hear underruns
  UacHost.setPlaybackClock(PicoUacHost::APP_CLOCK);   // this I2S loop clocks what we send
  UacHost.setPlaybackRate((float)RATE);

  // pico-extras I2S, set up here so its DMA interrupt runs on core 1
  static audio_format_t fmt = {RATE, AUDIO_BUFFER_FORMAT_PCM_S16, 2};
  static audio_buffer_format_t pfmt = {&fmt, 4};      // 4 bytes per stereo frame
  audio_buffer_pool_t *pool = audio_new_producer_pool(&pfmt, 3, BLOCK);
  const int dma = dma_claim_unused_channel(true);     // audio_i2s_setup claims them itself
  dma_channel_unclaim(dma);
  const int sm = pio_claim_unused_sm(pio0, true);
  pio_sm_unclaim(pio0, sm);
  const audio_i2s_config_t cfg = {DIN_PIN, BCLK_PIN, (uint8_t)dma, (uint8_t)sm};
  if (!audio_i2s_setup(&fmt, &cfg)) {
    printf("[i2s] setup failed\n");
    for (;;) tight_loop_contents();
  }
  printf("[core1] i2s set up (dma %d, sm %d)\n", dma, sm);
  audio_i2s_connect(pool);
  audio_i2s_set_enabled(true);
  printf("[core1] i2s enabled, running\n");

  for (;;) {
    audio_buffer_t *b = take_audio_buffer(pool, true);   // blocks: paces this loop at RATE
    fill((int16_t *)b->buffer->bytes);
    b->sample_count = BLOCK;
    give_audio_buffer(pool, b);
    g_blocks++;
    if (g_fault) {
      static uint32_t t_f;
      if (to_ms_since_boot(get_absolute_time()) - t_f >= 1000) {
        t_f = to_ms_since_boot(get_absolute_time());
        printf("[fault] core 0 crashed: pc 0x%08lx lr 0x%08lx sp 0x%08lx cfsr 0x%08lx hfsr 0x%08lx bfar 0x%08lx\n",
               (unsigned long)g_f_pc, (unsigned long)g_f_lr, (unsigned long)g_f_sp, (unsigned long)g_f_cfsr,
               (unsigned long)g_f_hfsr, (unsigned long)g_f_bfar);
      }
    }
    static uint32_t t_dbg, loops_prev;     // core 1 reports on core 0, which may be stuck in task()
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - t_dbg >= 1000 && UacHost.state() != PicoUacHost::STREAMING) {
      t_dbg = now;
      printf("[dbg] state %s, step %u, core0 loops/s %lu\n", UacHost.stateName(), UacHost.enumStage(),
             (unsigned long)(g_loops - loops_prev));
      loops_prev = g_loops;
    }
  }
}

int main() {
  stdio_init_all();                        // UART only (see CMakeLists.txt)
#ifdef PICO_DEFAULT_LED_PIN
  gpio_init(PICO_DEFAULT_LED_PIN);
  gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
  printf("\nUsbAudioPassthrough (pico-sdk), sdk %s\n", PICO_SDK_VERSION_STRING);
  printf("build %s %s, USB_OUT = %d (0 off, 1 monitor input, 2 test tone)\n", __DATE__, __TIME__, USB_OUT);

  UacHost.begin(RATE);                     // USB interrupt runs on this core
  multicore_launch_core1(core1_main);

  PicoUacHost::State last = PicoUacHost::NO_DEVICE;
  uint32_t last_print = 0, last_blink = 0;
  bool led = false;
  for (;;) {
    UacHost.task();
    g_loops++;
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    const PicoUacHost::State st = UacHost.state();

#ifdef PICO_DEFAULT_LED_PIN
    if (st == PicoUacHost::STREAMING) led = true;
    else if (st == PicoUacHost::NO_DEVICE) led = false;
    else if (now - last_blink > 150) { last_blink = now; led = !led; }
    gpio_put(PICO_DEFAULT_LED_PIN, led);
#endif

    if (st != last) {
      last = st;
      printf("[usb] %s", UacHost.stateName());
      if (UacHost.vid()) printf("  %04x:%04x", UacHost.vid(), UacHost.pid());
      if (UacHost.state() == PicoUacHost::STREAMING) printf("  (%d mixer controls set)", UacHost.controlsSet());
      if (UacHost.hasAudio()) {
        const uac_stream_t &s = UacHost.stream();
        printf("  %lu Hz, %u ch, %u-bit, if %u alt %u, ep 0x%02x (%u bytes)", (unsigned long)s.rate, s.channels,
               s.bits, s.iface, s.alt, s.ep_addr, s.ep_mps);
      }
      if (UacHost.hasPlayback()) {
        const uac_stream_t &o = UacHost.playbackStream();
        printf("  | out %lu Hz, %u ch, %u-bit, ep 0x%02x%s", (unsigned long)o.rate, o.channels, o.bits, o.ep_addr,
               o.fb_ep ? " (async, feedback)" : (o.sync_type == 2 ? " (adaptive)" : ""));
      }
      if (UacHost.hasMidiIn() || UacHost.hasMidiOut())
        printf("  MIDI%s%s", UacHost.hasMidiIn() ? " in" : "", UacHost.hasMidiOut() ? " out" : "");
      if (UacHost.reason()[0]) printf("  (%s)", UacHost.reason());
      printf("\n");
    }

    if (st == PicoUacHost::ENUMERATING) {   // still setting up: say where, so a stall is visible
      static uint32_t t_stage;
      if (now - t_stage >= 1000) { t_stage = now; printf("[usb] enumerating, step %u\n", UacHost.enumStage()); }
    }

    uint8_t pkt[4];
    while (UacHost.midiRead(pkt)) {        // USB-MIDI packet: [cable/CIN, status, data1, data2]
      printf("[midi] cable %u  %02x %02x %02x\n", pkt[0] >> 4, pkt[1], pkt[2], pkt[3]);
      if (MIDI_THRU) UacHost.midiWrite(pkt);
    }

    const bool tick = (UacHost.hasAudio() || UacHost.hasPlayback()) && now - last_print >= 2000;
    if (tick) last_print = now;
    if (tick) {
      static uint32_t last_blocks;
      const uint32_t b = g_blocks;
      printf("[i2s] %lu blocks/s (expect %lu)\n", (unsigned long)((b - last_blocks) / 2), (unsigned long)(RATE / BLOCK));
      last_blocks = b;
    }
    if (tick && UacHost.hasPlayback())
      printf("[out] %lu pkt/s, %.3f frames/ms%s, clock %+.0f ppm, underruns %lu\n",
             (unsigned long)UacHost.playbackPacketsPerSecond(), UacHost.playbackFramesPerMs(),
             UacHost.playbackHasFeedback() ? " (feedback)" : "", UacHost.playbackClockCorrectionPpm(),
             (unsigned long)UacHost.playbackUnderruns());
    if (tick && UacHost.hasAudio()) {
      printf("[usb] in peak %.1f dBFS | %lu pkt/s, %lu lost/s, %lu frames/s | buffer %.0f fr, clock %+.0f ppm, underruns %lu, "
             "overflows %lu\n",
             UacHost.inputPeakDb(), (unsigned long)UacHost.packetsPerSecond(), (unsigned long)UacHost.lostPerSecond(),
             (unsigned long)UacHost.framesPerSecond(), UacHost.bufferedFrames(), UacHost.clockCorrectionPpm(),
             (unsigned long)UacHost.underruns(), (unsigned long)UacHost.overflows());
    }
  }
}
