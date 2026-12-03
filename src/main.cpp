// Microphone test: the LED strip works as a sound-level meter.
// Louder sound = more LEDs, green -> yellow -> red, with a white peak dot
// that falls slowly. The level is also printed to the serial monitor.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <ESP_I2S.h>
#include <math.h>
#include <driver/gpio.h>

// 1 = print a diagnosis of the mic signal on both channels instead of running the meter
#define MIC_DIAGNOSTIC 0

// LED strip (data goes through the 74HCT125)
#define LED_PIN     16
#define NUM_LEDS    30
#define BRIGHTNESS  40

// INMP441 microphone
#define MIC_SCK     4    // clock from the ESP32
#define MIC_WS      5    // left/right turn
#define MIC_SD      6    // sound data from the mic

#define SAMPLE_RATE 16000
#define BLOCK       256  // samples per reading (16 ms of sound)

// Meter tuning
const float GATE_DB  = 4.0f;   // ignore sound this close to the room's background noise
const float RANGE_DB = 40.0f;  // dB above the gate that fills the whole strip

// INMP441 datasheet: 24-bit samples, -26 dBFS at 94 dB SPL
const float FULL_SCALE    = 8388608.0f;
const float MIC_SENS_DBFS = -26.0f;
const float REF_SPL       = 94.0f;

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
I2SClass i2s;
int32_t samples[BLOCK];

float noiseFloor = 60.0f;  // learned background level, in dB
float shown = 0;           // LEDs lit (smoothed)
float peak = 0;            // position of the falling peak dot
uint32_t lastPrint = 0;
uint32_t lastWarn = 0;

uint32_t meterColor(int i) {
    // Hue 21845 = green, 0 = red on the NeoPixel colour wheel
    uint16_t hue = 21845 - (uint32_t)21845 * i / (NUM_LEDS - 1);
    return strip.gamma32(strip.ColorHSV(hue));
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
    if (!ok) {
        Serial.println("ERROR: could not start I2S for the microphone.");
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

    float target = (db - noiseFloor - GATE_DB) / RANGE_DB * NUM_LEDS;
    target = constrain(target, 0.0f, (float)NUM_LEDS);

    // Jump up instantly, fall back gently
    if (target > shown) shown = target;
    else                shown = fmaxf(shown - 0.4f, 0.0f);
    if (shown > peak)   peak = shown;
    else                peak = fmaxf(peak - 0.08f, 0.0f);

    int lit = (int)shown;
    int peakLed = (int)peak;
    strip.clear();
    for (int i = 0; i < lit; i++) strip.setPixelColor(i, meterColor(i));
    if (peak >= 1.0f && peakLed >= lit && peakLed < NUM_LEDS) {
        strip.setPixelColor(peakLed, strip.Color(255, 255, 255));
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
        char bar[NUM_LEDS + 1];
        for (int i = 0; i < NUM_LEDS; i++) bar[i] = i < lit ? '#' : ' ';
        bar[NUM_LEDS] = '\0';
        Serial.printf("%5.1f dB   room %5.1f dB   |%s|\n", db, noiseFloor, bar);
    }
}
#endif
