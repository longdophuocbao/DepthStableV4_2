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

// Machine and controller inputs belong to Core 0. The spinlock only covers
// fixed-size mailbox copies, never serial I/O, flash, or controller work.
namespace {
portMUX_TYPE mailboxMux=portMUX_INITIALIZER_UNLOCKED;
uint8_t statusCopy[SIZE]={};
struct SoilJob { float height; bool ready,done,success; };
SoilJob soil{};
bool submitted=false;
}
bool takeSoilWrite(float &height){
    portENTER_CRITICAL(&mailboxMux);
    const bool ready=soil.ready;
    if(ready){height=soil.height;soil.ready=false;}
    portEXIT_CRITICAL(&mailboxMux);
    return ready;
}
void finishSoilWrite(float height,bool ok){
    portENTER_CRITICAL(&mailboxMux);
    soil.height=height;soil.success=ok;soil.done=true;
    portEXIT_CRITICAL(&mailboxMux);
}

bool serviceLift(bool sensorOk){
    const bool packet=receive();
    const uint32_t now=millis();
    const uint8_t pins=limits();
    if(!initialized){control.session=esp_random();initialized=true;}
    if(submitted){
        portENTER_CRITICAL(&mailboxMux);
        const SoilJob result=soil;
        soil.done=false;
        portEXIT_CRITICAL(&mailboxMux);
        if(result.done){
            submitted=control.writePending=false;
            if(result.success)g_height_soil_mm=result.height;
            if(!result.success)control.enter(HALTED,now,STORE_ERROR);
            else if(control.state==SAVING)control.enter(IDLE,now);
        }
    }
    control.check(now,pins,sensorOk);
    if(packet){
        uint32_t key;
        memcpy(&key,rx+4,sizeof(key));
        control.command(rx[2],key,int16_t(rx[8]|rx[9]<<8),now,pins,sensorOk);
    }
    capture.control_source=1;
    capture.control_state=control.state;
    capture.stop_reason=control.reason;
    g_run_state=control.moving();
    g_mode=control.state==HOME?2:control.state==AUTO_DEPTH?0:control.state==DIRECT_PWM?3:1;
    if(control.state==AUTO_DEPTH)g_depth_target=control.target;
    if(control.state==MANUAL_ANGLE)g_alpha_manual=control.target/10.f;
    g_u_direct=control.state==DIRECT_PWM?control.target:0;
    if(!g_run_state)driveActuator(0);
    uint8_t b[SIZE]={0xad,0x53,uint8_t(control.state),pins};
    memcpy(b+4,&control.session,4);
    const int16_t arg=control.moving()?control.target:int16_t(g_height_soil_mm*10.f+0.5f);
    memcpy(b+8,&arg,2);
    b[10]=uint8_t(control.reason);
    b[11]=2;
    portENTER_CRITICAL(&mailboxMux);
    memcpy(statusCopy,b,SIZE);
    if(control.writePending && !submitted){
        soil.height=control.target/10.f;
        soil.ready=submitted=true;
    }
    portEXIT_CRITICAL(&mailboxMux);
    return true;
}

void writeLiftStatus(){
    static uint32_t last=0;
    const uint32_t now=millis();
    if(now-last<50 || Serial.availableForWrite()<int(SIZE))return;
    uint8_t b[SIZE];
    portENTER_CRITICAL(&mailboxMux);
    memcpy(b,statusCopy,SIZE);
    portEXIT_CRITICAL(&mailboxMux);
    if(!b[0])return;
    const auto sum=crc(b);
    b[12]=sum&255;b[13]=sum>>8;
    Serial.write(b,SIZE);
    last=now;
}
#endif
