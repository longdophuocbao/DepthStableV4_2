#pragma once
#include <stdint.h>

// Both directions: sync, type, op/state, flags, session (LE32), argument (LE16),
// reason, version, CRC16-CCITT (LE). All state transitions rotate the session.
#if __cplusplus >= 201402L
#define LIFT_EVAL constexpr
#else
#define LIFT_EVAL
#endif
namespace Lift {
constexpr unsigned SIZE = 14;
enum State : uint8_t { IDLE=1, AUTO_DEPTH, HOME, AT_TOP, HALTED, MANUAL_ANGLE, DIRECT_PWM, SAVING };
enum Op : uint8_t { PING, RESET_STOP, SET_MM, RAISE, STOP, RESERVED, KEEP, SET_ANGLE, SET_PWM, SET_SOIL, RELEASE_PWM=10 };
enum Reason : uint8_t { OK, USER, LINK, TIMEOUT, STORE_ERROR, SWITCHES, SENSOR };
inline LIFT_EVAL uint16_t crc(const uint8_t* b) {
    uint16_t c=0xffff;
    for(unsigned i=0;i<SIZE-2;i++){
        c ^= uint16_t(b[i])<<8;
        for(int k=0;k<8;k++) c=(c&0x8000)?(c<<1)^0x1021:c<<1;
    }
    return c;
}
struct Machine {
    State state=IDLE;
    Reason reason=OK;
    uint32_t session=0, beat=0, started=0;
    int16_t target=0;
    bool writePending=false;
    LIFT_EVAL bool moving() const {
        return state==AUTO_DEPTH || state==HOME || state==MANUAL_ANGLE || state==DIRECT_PWM;
    }
    LIFT_EVAL void enter(State next,uint32_t now,Reason why=OK){
        state=next;reason=why;started=beat=now;++session;
    }
    LIFT_EVAL void check(uint32_t now,uint8_t pins,bool sensorOk){
        if(!moving())return;
        if(pins==3)enter(HALTED,now,SWITCHES);
        else if(!sensorOk)enter(HALTED,now,SENSOR);
        else if(now-beat>=500)enter(HALTED,now,LINK);
        else if(state==HOME && (pins&1))enter(AT_TOP,now);
        else if(state==HOME && now-started>=15000)enter(HALTED,now,TIMEOUT);
        else if(state==DIRECT_PWM && ((target>0 && (pins&1)) || (target<0 && (pins&2))))
            enter(HALTED,now,USER);
    }
    LIFT_EVAL void command(uint8_t op,uint32_t key,int16_t arg,uint32_t now,uint8_t pins,bool sensorOk){
        check(now,pins,sensorOk);
        if(op==STOP){enter(HALTED,now,USER);return;}
        if(key!=session || writePending)return;
        if(op==KEEP && moving()){beat=now;return;}
        if(pins==3 || !sensorOk)return;
        if(op==RELEASE_PWM && state==DIRECT_PWM && arg==0){
            target=0;enter(IDLE,now);return;
        }
        if(op==RESET_STOP && state==HALTED){enter(IDLE,now);return;}
        if(state==HALTED || state==SAVING || state==HOME || state==DIRECT_PWM)return;
        if(op==SET_SOIL && !moving() && arg>=0 && arg<=500){
            target=arg;writePending=true;enter(SAVING,now);
        }else if(op==SET_MM && arg>=5 && arg<=150){
            target=arg;enter(AUTO_DEPTH,now);
        }else if(op==RAISE){
            enter((pins&1)?AT_TOP:HOME,now);
        }else if(op==SET_ANGLE && arg>=0 && arg<=350){
            target=arg;enter(MANUAL_ANGLE,now);
        }else if(op==SET_PWM && !moving() && arg!=0 && arg>=-100 && arg<=100){
            if((arg>0 && (pins&1)) || (arg<0 && (pins&2)))return;
            target=arg;enter(DIRECT_PWM,now);
        }
    }
};
}
#undef LIFT_EVAL
