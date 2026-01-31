#include <Arduino.h>
#include <TFT_eSPI.h>
#include "driver/i2s.h"
#include <math.h>

// ----------------------
// CYD Display
// ----------------------
TFT_eSPI tft = TFT_eSPI();

// ----------------------
// I2S Pins for CYD I2S Mod
// ----------------------
static const int I2S_BCLK = 4;   // Often RGB LED red pin on CYD boards
static const int I2S_LRCK = 22;  // CN1/P3
static const int I2S_DOUT = 27;  // CN1

// ----------------------
// I2S Configuration
// ----------------------
static const i2s_port_t I2S_PORT = I2S_NUM_0;
static const int SAMPLE_RATE = 44100;
static const int BITS_PER_SAMPLE = 16;

// Keep volume conservative to avoid clipping and speaker stress
static const float DEFAULT_AMPLITUDE = 0.18f; // 0.0 to 1.0

void setupI2S() {
  i2s_config_t i2s_config = {};
  i2s_config.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  i2s_config.sample_rate = SAMPLE_RATE;
  i2s_config.bits_per_sample = (i2s_bits_per_sample_t)BITS_PER_SAMPLE;
  i2s_config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT; // stereo frames
  i2s_config.communication_format = I2S_COMM_FORMAT_I2S;  // standard I2S
  i2s_config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  i2s_config.dma_buf_count = 8;
  i2s_config.dma_buf_len = 256;
  i2s_config.use_apll = false;
  i2s_config.tx_desc_auto_clear = true;
  i2s_config.fixed_mclk = 0;

  i2s_pin_config_t pin_config = {};
  pin_config.bck_io_num = I2S_BCLK;
  pin_config.ws_io_num = I2S_LRCK;
  pin_config.data_out_num = I2S_DOUT;
  pin_config.data_in_num = I2S_PIN_NO_CHANGE;

  // Install and start I2S driver
  i2s_driver_install(I2S_PORT, &i2s_config, 0, nullptr);
  i2s_set_pin(I2S_PORT, &pin_config);

  // Clear DMA buffer
  i2s_zero_dma_buffer(I2S_PORT);
}

// Generate and play a sine tone for durationMs.
// Writes stereo samples (L and R identical) for MAX98357A compatibility.
void playTone(float freqHz, int durationMs, float amplitude = DEFAULT_AMPLITUDE) {
  const int framesPerChunk = 256; // stereo frames
  int16_t buffer[framesPerChunk * 2]; // L,R interleaved

  const float twoPi = 6.28318530718f;
  float phase = 0.0f;
  const float phaseInc = twoPi * freqHz / (float)SAMPLE_RATE;

  const int totalFrames = (int)((durationMs / 1000.0f) * SAMPLE_RATE);
  int framesGenerated = 0;

  while (framesGenerated < totalFrames) {
    int framesThisChunk = min(framesPerChunk, totalFrames - framesGenerated);

    for (int i = 0; i < framesThisChunk; i++) {
      float sampleF = sinf(phase) * amplitude;
      int16_t sample = (int16_t)(sampleF * 32767.0f);

      // Stereo: L and R same
      buffer[i * 2 + 0] = sample;
      buffer[i * 2 + 1] = sample;

      phase += phaseInc;
      if (phase >= twoPi) phase -= twoPi;
    }

    size_t bytesWritten = 0;
    i2s_write(I2S_PORT,
              buffer,
              framesThisChunk * 2 * sizeof(int16_t),
              &bytesWritten,
              portMAX_DELAY);

    framesGenerated += framesThisChunk;
  }
}

// Simple frequency sweep to help validate clarity and wiring
void playSweep() {
  // 200 Hz -> 2000 Hz in steps
  for (int f = 200; f <= 2000; f += 200) {
    playTone((float)f, 300);
    delay(50);
  }
}

void setup() {
  Serial.begin(115200);

  // Display init
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(3);
  tft.setCursor(40, 100);
  tft.print("Audio Test");

  // I2S init
  setupI2S();

  delay(300);

  // Short startup tone
  playTone(440.0f, 500);
  delay(100);
  playTone(880.0f, 300);
  delay(200);
}

void loop() {
  // Repeat a simple test pattern:
  // 1) 1 kHz tone
  // 2) brief silence
  // 3) sweep
  playTone(1000.0f, 1000);
  delay(300);

  playSweep();
  delay(800);
}
