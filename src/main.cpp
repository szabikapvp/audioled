// Sound visualizer: a short bar of LEDs moves right as the sound gets louder,
// and its colour follows the loudest frequency: LOW_RGB for deep sounds, HIGH_RGB for high ones.
// The level and frequency are also printed to the serial monitor.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <ESP_I2S.h>
#include <math.h>
#include <esp_dsp.h>
#include <driver/gpio.h>

// 1 = print a diagnosis of the mic signal on both channels instead of running the meter
#define MIC_DIAGNOSTIC 0

// LED strip (data goes through the 74HCT125)
#define LED_PIN     16
#define NUM_LEDS    60
#define BRIGHTNESS  210

// INMP441 microphone
#define MIC_SCK     4    // clock from the ESP32
#define MIC_WS      5    // left/right turn
#define MIC_SD      6    // sound data from the mic

#define SAMPLE_RATE 16000
#define BLOCK       512  // samples per reading (32 ms of sound, 31 Hz per FFT bin)

// Meter tuning
const float GATE_DB  = 4.0f;   // ignore sound this close to the room's background noise
const float RANGE_DB = 30.0f;  // dB above the gate that moves the bar to the right end

// Visualizer look
const int      DOT_WIDTH   = 5;         // LEDs lit at once
const uint8_t  LOW_RGB[3]  = {255, 255, 255};  // colour for MIN_FREQ (red, green, blue: 0..255 each)
const uint8_t  HIGH_RGB[3] = {255, 255, 255};  // colour for MAX_FREQ
const float    MIN_FREQ    = 80.0f;     // Hz (and below) shown as LOW_HUE
const float    MAX_FREQ    = 1200.0f;   // Hz (and above) shown as HIGH_HUE
// Smoothing: 0..1 per reading (32 ms), lower = calmer but slower to react
const float    SPECTRUM_SMOOTH = 0.5f; // how fast the averaged spectrum follows the sound
const float    COLOR_SMOOTH    = 0.5f;  // how fast the colour follows a new pitch
const float    VOL_ATTACK      = 0.4f;  // how fast the bar moves right when it gets louder
const float    VOL_RELEASE     = 0.1f; // how fast it falls back when it gets quieter

// INMP441 datasheet: 24-bit samples, -26 dBFS at 94 dB SPL
const float FULL_SCALE    = 8388608.0f;
const float MIC_SENS_DBFS = -26.0f;
const float REF_SPL       = 94.0f;

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
I2SClass i2s;
int32_t samples[BLOCK];

float noiseFloor = 60.0f;  // learned background level, in dB
float level = 0;           // volume 0..1 (smoothed)
float pitch = 0;           // frequency 0..1 between MIN_FREQ and MAX_FREQ (smoothed)
float fft[BLOCK * 2] __attribute__((aligned(16)));  // complex pairs: re, im
float window[BLOCK] __attribute__((aligned(16)));
float spectrum[BLOCK / 2];  // power per FFT bin, averaged over recent readings
uint32_t lastPrint = 0;
uint32_t lastWarn = 0;

// Loudest frequency between MIN_FREQ and MAX_FREQ in this block, in Hz
float dominantFrequency(int n, float mean) {
    for (int i = 0; i < BLOCK; i++) {
        fft[2 * i]     = i < n ? ((samples[i] >> 8) - mean) * window[i] : 0;
        fft[2 * i + 1] = 0;
    }
    dsps_fft2r_fc32(fft, BLOCK);
    dsps_bit_rev_fc32(fft, BLOCK);

    // Average over time so the peak doesn't flip between harmonics every reading
    for (int k = 0; k < BLOCK / 2; k++) {
        float p = fft[2 * k] * fft[2 * k] + fft[2 * k + 1] * fft[2 * k + 1];
        spectrum[k] += (p - spectrum[k]) * SPECTRUM_SMOOTH;
    }
    auto power = [](int k) { return spectrum[k]; };
    const float binHz = (float)SAMPLE_RATE / BLOCK;
    int lo = max(1, (int)(MIN_FREQ / binHz));
    int hi = min(BLOCK / 2 - 2, (int)(MAX_FREQ / binHz) + 1);
    int best = lo;
    for (int k = lo + 1; k <= hi; k++) {
        if (power(k) > power(best)) best = k;
    }

    // Fit a parabola through the peak and its neighbours for a finer answer than one bin
    float a = power(best - 1), b = power(best), c = power(best + 1);
    float d = a - 2 * b + c;
    float shift = d != 0 ? constrain(0.5f * (a - c) / d, -0.5f, 0.5f) : 0;
    return (best + shift) * binHz;
}

void setup() {
    Serial.begin(115200);
    delay(1500);

    strip.begin();
    strip.setBrightness(BRIGHTNESS);
    strip.clear();
    strip.show();

    // Quick green sweep so you can see the strip itself works
    for (int i = 0; i < NUM_LEDS; i++) {
        strip.setPixelColor(i, strip.Color(0, 255, 0));
        strip.show();
        delay(15);
    }
    strip.clear();
    strip.show();

    i2s.setPins(MIC_SCK, MIC_WS, -1, MIC_SD);
#if MIC_DIAGNOSTIC
    bool ok = i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
#else
    bool ok = i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT,
                        I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT);
#endif
    // Datasheet recommends a pull-down on SD: when the mic isn't talking, the line reads 0
    gpio_pulldown_en((gpio_num_t)MIC_SD);
    ok = ok && dsps_fft2r_init_fc32(NULL, BLOCK) == ESP_OK;
    dsps_wind_hann_f32(window, BLOCK);
    if (!ok) {
        Serial.println("ERROR: could not start I2S for the microphone, or the FFT.");
        while (true) {  // blink the first LED red
            strip.setPixelColor(0, strip.Color(255, 0, 0));
            strip.show();
            delay(300);
            strip.clear();
            strip.show();
            delay(300);
        }
    }

    // The mic needs a moment after power-up; throw away the first readings
    uint32_t t = millis();
    while (millis() - t < 300) {
        i2s.readBytes((char *)samples, sizeof(samples));
    }

    Serial.println("--- Mic test started: talk, clap or play music near the mic ---");
}

#if MIC_DIAGNOSTIC
// Stats for one channel: loudness, how "smooth" it is, and how often the line sat at 0 or -1
void describeChannel(const char *name, int offset, int n) {
    double sum = 0;
    int count = 0, zeros = 0, ones = 0;
    for (int i = offset; i < n; i += 2) {
        sum += samples[i] >> 8;
        count++;
        if (samples[i] == 0) zeros++;
        if (samples[i] == -1) ones++;
    }
    double mean = sum / count, sq = 0, cross = 0, prev = 0;
    bool first = true;
    for (int i = offset; i < n; i += 2) {
        double v = (samples[i] >> 8) - mean;
        sq += v * v;
        if (!first) cross += v * prev;
        prev = v;
        first = false;
    }
    float rms = sqrt(sq / count);
    float db = REF_SPL + 20.0f * log10f(fmaxf(rms, 1.0f) / FULL_SCALE) - MIC_SENS_DBFS;
    float smooth = sq > 0 ? cross / sq : 0;  // ~0.5-1.0 for real sound, ~0 for random noise
    Serial.printf("%s: %5.1f dB  smooth %5.2f  zero %3d%%  -1 %3d%%  first 0x%08lx | ",
                  name, db, smooth, zeros * 100 / count, ones * 100 / count,
                  (unsigned long)samples[offset]);
}

void loop() {
    size_t got = i2s.readBytes((char *)samples, sizeof(samples));
    int n = got / sizeof(int32_t);
    if (n < 4) return;
    if (millis() - lastPrint > 500) {
        lastPrint = millis();
        describeChannel("LEFT", 0, n);
        describeChannel("RIGHT", 1, n);
        Serial.println();
    }
}
#else
void loop() {
    size_t got = i2s.readBytes((char *)samples, sizeof(samples));
    int n = got / sizeof(int32_t);
    if (n == 0) return;

    // The mic's 24-bit value sits in the top of each 32-bit sample
    double sum = 0;
    bool allSame = true;
    for (int i = 0; i < n; i++) {
        sum += samples[i] >> 8;
        if (samples[i] != samples[0]) allSame = false;
    }
    double mean = sum / n;  // remove any constant offset

    double sq = 0;
    for (int i = 0; i < n; i++) {
        double v = (samples[i] >> 8) - mean;
        sq += v * v;
    }
    float rms = sqrt(sq / n);
    float db = REF_SPL + 20.0f * log10f(fmaxf(rms, 1.0f) / FULL_SCALE) - MIC_SENS_DBFS;

    // Learn the room's background noise: drop fast, rise very slowly
    if (db < noiseFloor) noiseFloor += (db - noiseFloor) * 0.2f;
    else                 noiseFloor += 0.003f;
    // The INMP441 can't hear below about 33 dB, so a lower "room" level means bad data
    noiseFloor = fmaxf(noiseFloor, 30.0f);

    // Volume -> position: 0 at the gate, 1 at RANGE_DB above it
    float target = constrain((db - noiseFloor - GATE_DB) / RANGE_DB, 0.0f, 1.0f);
    level += (target - level) * (target > level ? VOL_ATTACK : VOL_RELEASE);

    // Frequency -> colour, on a log scale so each octave gets the same share of the hues.
    // Only follow real sound, so room noise doesn't change the colour.
    float freq = 0;
    if (target > 0) {
        freq = dominantFrequency(n, mean);
        float t = logf(freq / MIN_FREQ) / logf(MAX_FREQ / MIN_FREQ);
        pitch += (constrain(t, 0.0f, 1.0f) - pitch) * COLOR_SMOOTH;
    }
    uint8_t rgb[3];
    for (int c = 0; c < 3; c++) rgb[c] = LOW_RGB[c] + (HIGH_RGB[c] - LOW_RGB[c]) * pitch;
    uint32_t color = strip.gamma32(strip.Color(rgb[0], rgb[1], rgb[2]));

    // Keep the whole bar on the strip at both ends; switch it off once the sound has died away
    int first = constrain((int)lroundf(level * (NUM_LEDS - 1)) - DOT_WIDTH / 2, 0, NUM_LEDS - DOT_WIDTH);
    strip.clear();
    if (level > 0.01f) {
        for (int i = first; i < first + DOT_WIDTH; i++) strip.setPixelColor(i, color);
    }

    if (allSame) {
        // Same number every time = the mic isn't sending anything
        strip.setPixelColor(0, strip.Color(255, 0, 0));
        if (millis() - lastWarn > 2000) {
            lastWarn = millis();
            Serial.printf("No sound data from the mic (every sample = %ld). "
                          "Check: SD -> pin 6, SCK -> pin 4, WS -> pin 5, "
                          "VDD -> 3V3, GND and L/R -> ground.\n", (long)samples[0]);
        }
    }
    strip.show();

    if (!allSame && millis() - lastPrint > 100) {
        lastPrint = millis();
        Serial.printf("%5.1f dB   room %5.1f dB   %5.0f Hz   LED %2d   volume %3d%%\n",
                      db, noiseFloor, freq, first + DOT_WIDTH / 2, (int)(level * 100));
    }
}
#endif
