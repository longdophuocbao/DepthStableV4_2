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

// AD 54, seven cumulative uint32 values, CRC16. Best effort after sample TX.
static portMUX_TYPE timingMux=portMUX_INITIALIZER_UNLOCKED;
static uint32_t timing[4]={};
static bool timingReady=false;
void publishTiming(uint32_t late,uint32_t jitter,uint32_t execution,uint32_t timeouts){
    portENTER_CRITICAL(&timingMux);
    timing[0]=late;timing[1]=jitter;timing[2]=execution;timing[3]=timeouts;
    timingReady=true;
    portEXIT_CRITICAL(&timingMux);
}
static void writeTiming(){
    uint8_t b[32]={0xad,0x54};
    if(Serial.availableForWrite()<int(sizeof(b)+FieldWire::MAX_FRAME))return;
    portENTER_CRITICAL(&timingMux);
    const bool ready=timingReady;
    if(ready){memcpy(b+2,timing,sizeof(timing));timingReady=false;}
    portEXIT_CRITICAL(&timingMux);
    if(!ready)return;
    const uint32_t counts[]={usbStats.maxPending,usbStats.dropped,usbStats.txErrors};
    memcpy(b+18,counts,sizeof(counts));
    FieldWire::put16(b+30,FieldWire::fieldCRC(b,30));
    Serial.write(b,sizeof(b));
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
            writeTiming();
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
