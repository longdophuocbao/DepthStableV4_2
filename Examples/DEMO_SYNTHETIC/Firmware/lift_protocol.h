#pragma once
#include <stdint.h>

// Both directions: sync, type, op/state, flags, session (LE32), mm (LE16),
// reason, version, CRC16-CCITT (LE). All state transitions rotate the session.
#if __cplusplus >= 201402L
#define LIFT_EVAL constexpr
#else
#define LIFT_EVAL
#endif
namespace Lift {
constexpr unsigned SIZE = 14;
enum State : uint8_t { PANEL, IDLE, AUTO_DEPTH, HOME, AT_TOP, HALTED };
enum Op : uint8_t { PING, CLAIM, SET_MM, RAISE, STOP, RELEASE, KEEP };
enum Reason : uint8_t { OK, USER, LINK, TIMEOUT, CONFLICT, SWITCHES, SENSOR };
inline LIFT_EVAL uint16_t crc(const uint8_t* b) {
    uint16_t c=0xffff;
    for(unsigned i=0;i<SIZE-2;i++){
        c ^= uint16_t(b[i])<<8;
        for(int k=0;k<8;k++) c=(c&0x8000)?(c<<1)^0x1021:c<<1;
    }
    return c;
}
struct Machine {
    State state=PANEL;
    Reason reason=OK;
    uint32_t session=0, beat=0, started=0, panelTime=0;
    bool seen=false, conflict=false;
    uint16_t target=0;
    LIFT_EVAL bool moving() const {return state==AUTO_DEPTH || state==HOME;}
    LIFT_EVAL bool recent(uint32_t now) const {return seen && now-panelTime<1000;}
    LIFT_EVAL void enter(State next, uint32_t now, Reason why=OK){
        state=next; reason=why; started=beat=now;
        ++session;
    }
    LIFT_EVAL bool panel(uint32_t now){
        panelTime=now; seen=true;
        if(state==PANEL)return true;
        if(moving())conflict=true;
        return false;
    }
    LIFT_EVAL void check(uint32_t now, uint8_t pins, bool sensorOk){
        if(moving()){
            if(conflict||recent(now))enter(HALTED,now,CONFLICT);
            else if(pins==3)enter(HALTED,now,SWITCHES);
            else if(!sensorOk)enter(HALTED,now,SENSOR);
            else if(now-beat>=500)enter(HALTED,now,LINK);
            else if(state==HOME && (pins&1))enter(AT_TOP,now);
            else if(state==HOME && now-started>=15000)enter(HALTED,now,TIMEOUT);
        }
        conflict=false;
    }
    LIFT_EVAL void command(uint8_t op,uint32_t key,uint16_t mm,uint32_t now,uint8_t pins,bool sensorOk){
        check(now,pins,sensorOk);
        if(op==STOP && state!=PANEL){enter(HALTED,now,USER);return;}
        if(key!=session)return;
        if(op==RELEASE && !moving() && state!=PANEL){enter(PANEL,now);return;}
        if(op==KEEP && moving()){beat=now;return;}
        if(recent(now)||pins==3||!sensorOk)return;
        if(op==CLAIM && !moving()){enter(IDLE,now);return;}
        if(state!=IDLE && state!=AT_TOP && state!=AUTO_DEPTH)return;
        if(op==SET_MM && mm>=5 && mm<=150){
            target=mm;enter(AUTO_DEPTH,now);
        }else if(op==RAISE)enter((pins&1)?AT_TOP:HOME,now);
    }
};
}

#undef LIFT_EVAL
