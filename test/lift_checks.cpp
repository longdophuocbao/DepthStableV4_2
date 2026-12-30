#include "../src/lift_protocol.h"
using namespace Lift;
constexpr bool testLift(){
    Machine m{};
    if(m.state!=IDLE || m.moving())return false;
    m.command(RESERVED,0,0,90,0,true);
    m.command(SET_MM,42,80,100,0,true);
    if(m.state!=IDLE||m.session!=0)return false;
    m.command(SET_ANGLE,0,351,120,0,true);
    m.command(SET_PWM,0,-101,130,0,true);
    m.command(SET_PWM,0,100,140,1,true);
    m.command(SET_SOIL,0,501,150,0,true);
    if(m.moving()||m.writePending)return false;
    m.command(SET_ANGLE,0,135,170,0,true);
    if(m.state!=MANUAL_ANGLE||m.target!=135)return false;
    m.command(SET_SOIL,m.session,110,180,0,true);
    if(m.state!=MANUAL_ANGLE||m.writePending)return false;
    m.command(STOP,0,0,190,0,true);
    m.command(RESET_STOP,m.session,0,200,0,true);
    m.command(SET_PWM,m.session,-100,210,0,true);
    if(m.state!=DIRECT_PWM||m.target!=-100)return false;
    m.check(220,2,true);
    if(m.moving())return false;
    m.command(RESET_STOP,m.session,0,230,0,true);
    m.command(SET_SOIL,m.session,408,240,0,true);
    if(!m.writePending||m.state!=SAVING||m.moving())return false;
    m.command(SET_MM,m.session,55,250,0,true);
    if(m.moving())return false;
    m=Machine{};
    m.session=1;
    m.command(SET_MM,1,151,1020,0,true);
    m.command(SET_MM,1,4,1020,0,true);
    m.command(SET_MM,0,80,1020,0,true);
    if(m.state!=IDLE)return false;
    m.command(SET_MM,1,100,1030,0,true);
    if(m.state!=AUTO_DEPTH || m.target!=100)return false;
    m.command(KEEP,2,0,1300,0,true);
    m.check(1799,0,true);
    if(!m.moving())return false;
    m.check(1800,0,true);
    if(m.state!=HALTED || m.reason!=LINK)return false;
    m.command(KEEP,2,0,1801,0,true);
    if(m.moving())return false;
    m.command(RESET_STOP,m.session,0,2000,0,true);
    m.command(RAISE,m.session,0,2010,0,true);
    if(m.state!=HOME)return false;
    m.check(2100,1,true);
    m.check(2120,0,true);
    if(m.state!=AT_TOP || m.moving())return false;
    m.command(RAISE,m.session,0,2200,0,true);
    for(int i=1;i<=150;i++)m.command(KEEP,m.session,0,2200+i*100,0,true);
    if(m.state!=HALTED || m.reason!=TIMEOUT)return false;
    m.command(RESET_STOP,m.session,0,18000,0,true);
    m.command(SET_MM,m.session,5,18010,0,true);
    if(!m.moving())return false;
    m.command(STOP,0,0,18020,0,true);
    if(m.state!=HALTED)return false;
    m.command(RESET_STOP,m.session,0,20000,0,true);
    m.command(RAISE,m.session,0,20010,0,true);
    m.check(20020,3,true);
    if(m.reason!=SWITCHES||m.moving())return false;
    m.command(RESET_STOP,m.session,0,20040,0,true);
    m.command(RAISE,m.session,0,20050,0,true);
    m.check(20060,0,false);
    if(m.reason!=SENSOR||m.moving())return false;
    m.command(RESET_STOP,m.session,0,20070,0,true);
    m.command(SET_MM,m.session,150,20080,0,true);
    m.command(STOP,0,0,20090,0,true);
    if(m.reason!=USER||m.moving())return false;
    m.command(SET_MM,m.session,20,20100,0,true);
    return m.state==HALTED;
}
static_assert(testLift(),"USB lift interlocks");

constexpr bool testRelease(){
    Machine m{};
    m.command(SET_PWM,0,101,0,0,true);
    if(m.moving())return false;
    for(int i=0;i<4;i++){
        m.command(SET_PWM,m.session,i%2?-100:100,10*i,0,true);
        m.command(RELEASE_PWM,m.session-1,0,10*i+1,0,true);
        if(m.state!=DIRECT_PWM)return false;
        m.command(RELEASE_PWM,m.session,0,10*i+2,0,true);
        if(m.state!=IDLE||m.target!=0||m.reason!=OK)return false;
    }
    for(int i=0;i<5;i++){
        m.command(SET_PWM,m.session,100,1000*i+100,0,true);
        if(i==0)m.command(STOP,0,0,101,0,true);
        m.command(RELEASE_PWM,m.session,0,1000*i+(i==1?600:102),i==2?3:i==3?1:0,i!=4);
        if(m.state!=HALTED||m.reason!=(i==1?LINK:i==2?SWITCHES:i==4?SENSOR:USER))return false;
        m.command(RESET_STOP,m.session,0,1000*i+700,0,true);
    }
    m.command(SET_MM,m.session,150,6000,0,true);
    m.command(RELEASE_PWM,m.session,0,6001,0,true);
    return m.state==AUTO_DEPTH&&m.target==150;
}
static_assert(testRelease(),"Release only current direct PWM without clearing faults");
