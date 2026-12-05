// Reads a piano / MIDI keyboard plugged into the ESP32-S3's native USB port (the one
// marked USB or OTG, not UART). The ESP32 acts as the USB host, the role a PC normally has.
#pragma once
#include <stdint.h>

struct MidiMessage {
    uint8_t status;  // kind of message + channel, e.g. 0x90 = note on, 0x80 = note off, 0xB0 = controller
    uint8_t data1;   // note number (60 = middle C) or controller number (64 = sustain pedal)
    uint8_t data2;   // velocity (how hard the key was hit, 1..127) or controller value
};

bool midiBegin();                 // start the USB host; call once in setup()
void midiTask();                  // call on every pass of loop()
bool midiConnected();             // true while a MIDI device is plugged in and ready
bool midiRead(MidiMessage &msg);  // next message from the piano; false if none are waiting
void midiDeviceId(uint16_t &vendor, uint16_t &product);  // USB ID of the connected device
