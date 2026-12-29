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
            if(rx[11]==2 && rx[3]==0 && rx[10]==0 && crc(rx)==(rx[12]|rx[13]<<8))return true;
        }
    }
    return false;
}
}

bool takeSoilWrite(float &height){
    if(!g_mutex || xSemaphoreTake(g_mutex,0)!=pdTRUE)return false;
    const bool requested=control.writePending;
    if(requested)height=control.target/10.f;
    xSemaphoreGive(g_mutex);
    return requested;
}
void finishSoilWrite(float height,bool ok){
    if(xSemaphoreTake(g_mutex,portMAX_DELAY)!=pdTRUE)return;
    if(ok)g_height_soil_mm=height;
    control.writePending=false;
    if(!ok)control.enter(HALTED,millis(),STORE_ERROR);
    else if(control.state==SAVING)control.enter(IDLE,millis());
    xSemaphoreGive(g_mutex);
}

bool serviceLift(bool sensorOk){
    const bool packet=receive();
    const uint32_t now=millis();
    const uint8_t pins=limits();
    static bool wasMoving=false, lockFault=false;
    if(!g_mutex || xSemaphoreTake(g_mutex,0)!=pdTRUE){
        if(wasMoving){driveActuator(0);lockFault=true;}
        return false;
    }
    if(!initialized){control.session=esp_random();initialized=true;}
    if(lockFault && control.moving())control.enter(HALTED,now,LINK);
    lockFault=false;
    control.check(now,pins,sensorOk);
    if(packet){
        uint32_t key;
        memcpy(&key,rx+4,sizeof(key));
        control.command(rx[2],key,int16_t(rx[8]|rx[9]<<8),now,pins,sensorOk);
    }
    capture.control_source=1;
    capture.control_state=control.state;
    capture.stop_reason=control.reason;
    wasMoving=g_run_state=control.moving();
    g_mode=control.state==HOME?2:control.state==AUTO_DEPTH?0:control.state==DIRECT_PWM?3:1;
    if(control.state==AUTO_DEPTH)g_depth_target=control.target;
    if(control.state==MANUAL_ANGLE)g_alpha_manual=control.target/10.f;
    g_u_direct=control.state==DIRECT_PWM?control.target:0;
    xSemaphoreGive(g_mutex);
    if(!wasMoving)driveActuator(0);
    return true;
}

// Only the telemetry writer touches TX. The 694-byte sample stays intact.
void writeLiftStatus(){
    static uint32_t last=0;
    const uint32_t now=millis();
    if(now-last<50 || Serial.availableForWrite()<int(SIZE))return;
    if(!g_mutex || xSemaphoreTake(g_mutex,0)!=pdTRUE)return;
    uint8_t b[SIZE]={0xad,0x53,uint8_t(control.state),
        limits()};
    memcpy(b+4,&control.session,4);
    const int16_t arg=control.moving()?control.target:int16_t(g_height_soil_mm*10.f+0.5f);
    memcpy(b+8,&arg,2);
    b[10]=uint8_t(control.reason);
    b[11]=2;
    xSemaphoreGive(g_mutex);
    const auto sum=crc(b);
    b[12]=sum&255;b[13]=sum>>8;
    Serial.write(b,SIZE);
    last=now;
}
#endif
