#include "usb_lift.h"
#if USB_EXPERIMENT
#include "controller.h"
#include "lift_protocol.h"
#include "usb_telemetry.h"
#include <esp_system.h>

namespace {
using namespace Lift;
Machine control;
uint8_t rx[SIZE];
unsigned used=0;
uint32_t byteTime=0;
bool initialized=false;
uint8_t limits(){
    return (digitalRead(LIMIT_SWITCH_FWD_PIN)==HIGH ? 1 : 0) |
           (digitalRead(LIMIT_SWITCH_REV_PIN)==HIGH ? 2 : 0);
}
bool receive(){
    if(millis()-byteTime>80)used=0;
    for(int n=0;n<56 && Serial.available();++n){
        const int value=Serial.read();
        if(value<0)break;
        byteTime=millis();
        if(!used && value!=0xad)continue;
        if(used==1 && value!=0x43){used=value==0xad?1:0;continue;}
        rx[used++]=value;
        if(used==SIZE){
            used=0;
            if(rx[11]==1 && rx[3]==0 && rx[10]==0 && crc(rx)==(rx[12]|rx[13]<<8))return true;
        }
    }
    return false;
}
}

bool panelAllowed(){return control.panel(millis());}

bool serviceLift(bool sensorOk){
    const bool packet=receive();
    const uint32_t now=millis();
    const uint8_t pins=limits();
    static bool owned=false, lockFault=false;
    if(!g_mutex || xSemaphoreTake(g_mutex,0)!=pdTRUE){
        if(owned){driveActuator(0);lockFault=true;}
        return !owned;
    }
    if(!initialized){control.session=esp_random();initialized=true;}
    const bool wasOwned=control.state!=PANEL;
    if(lockFault && control.moving())control.enter(HALTED,now,LINK);
    lockFault=false;
    control.check(now,pins,sensorOk);
    if(packet){
        uint32_t key;
        memcpy(&key,rx+4,sizeof(key));
        control.command(rx[2],key,rx[8]|rx[9]<<8,now,pins,sensorOk);
    }
    owned=control.state!=PANEL;
    capture.control_source=owned;
    capture.control_state=control.state;
    capture.stop_reason=control.reason;
    const bool stop=(owned||wasOwned)&&!control.moving();
    if(owned||wasOwned){
        g_run_state=control.moving();
        g_mode=control.state==HOME?2:control.state==AUTO_DEPTH?0:1;
        if(control.state==AUTO_DEPTH)g_depth_target=control.target;
    }
    xSemaphoreGive(g_mutex);
    if(stop)driveActuator(0);
    return true;
}

// Only the telemetry writer touches TX. The 155-byte sample stays intact.
void writeLiftStatus(){
    static uint32_t last=0;
    const uint32_t now=millis();
    if(now-last<50 || Serial.availableForWrite()<int(SIZE))return;
    if(!g_mutex || xSemaphoreTake(g_mutex,0)!=pdTRUE)return;
    uint8_t b[SIZE]={0xad,0x53,uint8_t(control.state),
        uint8_t(limits()|(control.recent(now)?4:0))};
    memcpy(b+4,&control.session,4);
    const uint16_t mm=uint16_t(g_depth_target+0.5f);
    memcpy(b+8,&mm,2);
    b[10]=uint8_t(control.reason);
    b[11]=1;
    xSemaphoreGive(g_mutex);
    const auto sum=crc(b);
    b[12]=sum&255;b[13]=sum>>8;
    Serial.write(b,SIZE);
    last=now;
}
#endif
