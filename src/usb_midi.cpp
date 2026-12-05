// USB MIDI host using the TinyUSB host stack built into the Arduino ESP32 core.
// TinyUSB runs in its own background task and calls the tuh_midi_* functions below
// when a MIDI device appears, disappears or sends something. Those run on that task,
// so they only hand messages over through a queue; loop() does the printing and drawing.

#include "usb_midi.h"
#include <Arduino.h>
#include <USBHost.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

static QueueHandle_t messages = nullptr;
static volatile bool connected = false;
static volatile uint16_t vendorId = 0, productId = 0;

struct StartRequest {
    TaskHandle_t caller;
    bool ok;
};

static void startHostOnCore0(void *arg) {
    StartRequest *req = (StartRequest *)arg;
    req->ok = USBHost.begin();
    xTaskNotifyGive(req->caller);
    vTaskDelete(nullptr);
}

bool midiBegin() {
    messages = xQueueCreate(128, sizeof(MidiMessage));
    if (messages == nullptr) return false;

    // The USB interrupt runs on the core that starts the host. The LED strip's interrupt
    // (which feeds it colour data every ~30 us) runs on core 1 with loop(), and a USB
    // interrupt in the way makes it late -> garbled data -> random flashes of colour.
    // So start the host on core 0, keeping the two apart.
    StartRequest req = {xTaskGetCurrentTaskHandle(), false};
    if (xTaskCreatePinnedToCore(startHostOnCore0, "usbStart", 4096, &req, 5, nullptr, 0) != pdPASS) {
        return false;
    }
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    return req.ok;
}

void midiTask() {
    USBHost.task();
}

bool midiConnected() {
    return connected;
}

bool midiRead(MidiMessage &msg) {
    return messages != nullptr && xQueueReceive(messages, &msg, 0) == pdTRUE;
}

void midiDeviceId(uint16_t &vendor, uint16_t &product) {
    vendor = vendorId;
    product = productId;
}

// ---- Called by TinyUSB (on its background task) ----

extern "C" void tuh_midi_mount_cb(uint8_t idx, const tuh_midi_mount_cb_t *info) {
    uint16_t vid = 0, pid = 0;
    tuh_vid_pid_get(info->daddr, &vid, &pid);
    vendorId = vid;
    productId = pid;
    xQueueReset(messages);
    connected = true;
}

extern "C" void tuh_midi_umount_cb(uint8_t idx) {
    connected = false;
}

extern "C" void tuh_midi_rx_cb(uint8_t idx, uint32_t xferred_bytes) {
    // USB MIDI sends 4-byte packets: [cable + packet kind] [status] [data1] [data2]
    uint8_t packet[4];
    while (tuh_midi_packet_read(idx, packet)) {
        uint8_t kind = packet[0] & 0x0F;
        // 0x8..0xE are note / controller / pitch bend messages. The rest (system messages,
        // and the "still here" pulse many pianos send every 300 ms) aren't needed.
        if (kind < 0x8 || kind > 0xE) continue;
        MidiMessage msg = {packet[1], packet[2], packet[3]};
        xQueueSend(messages, &msg, 0);  // if loop() falls far behind, drop rather than block USB
    }
}
