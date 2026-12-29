#include "usb_telemetry.h"
#include "config.h"
#include "usb_lift.h"
#include "field_wire.h"
static_assert(sizeof(UsbSample)==FieldWire::PAYLOAD && offsetof(UsbSample,sample_id)==160 &&
              offsetof(UsbSample,history)==432,"V4.4 field offsets changed");

#if USB_EXPERIMENT
UsbSample capture{};
float appliedDuty=0;
uint8_t observedLimits=0;
static QueueHandle_t samples;
static StaticQueue_t queueState;
static uint8_t storage[16 * sizeof(UsbSample)];
// Single writer per counter. Inspect with debugger, never print into binary stream.
struct UsbStats {
    volatile uint32_t generated, queued, dropped, sent, txErrors, maxPending;
};
UsbStats usbStats{};

uint32_t currentDrops(){return usbStats.dropped+usbStats.txErrors;}
void enqueueUsb(const UsbSample &sample) {
    ++usbStats.generated;
    if (!samples || xQueueSend(samples, &sample, 0) != pdPASS) {
        ++usbStats.dropped;
        return;
    }
    ++usbStats.queued;
    const auto pending = uxQueueMessagesWaiting(samples);
    if (pending > usbStats.maxPending) usbStats.maxPending = pending;
}

static void usbTelemetryTask(void *) {
    UsbSample sample;
    for (;;) {
        if (xQueueReceive(samples, &sample, portMAX_DELAY) != pdPASS) continue;
        writeLiftStatus();
        static FieldWire::Encoder encoder;
        const size_t length=encoder.encode(&sample);
        if (Serial.availableForWrite()<int(length) || Serial.write(encoder.bytes,length)!=length){
            ++usbStats.txErrors;
            encoder.invalidate(); // never depend on a frame the UART did not accept
        }else{
            ++usbStats.sent;
        }
    }
}

void startUsbTelemetry() {
    samples = xQueueCreateStatic(16, sizeof(UsbSample), storage, &queueState);
    if (samples && xTaskCreatePinnedToCore(usbTelemetryTask, "USB TX", 6144, nullptr,
                                          tskIDLE_PRIORITY, nullptr, 1) != pdPASS)
        samples = nullptr;
}
#endif
