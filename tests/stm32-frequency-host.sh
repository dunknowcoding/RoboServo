#!/usr/bin/env bash
set -euo pipefail
repo="${1:-.}"
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
cat >"$d/Arduino.h" <<'CPP'
#pragma once
#include <cstddef>
#include <cstdint>
constexpr int INPUT=0;
using PinName=unsigned;
inline bool digitalPinHasPWM(int p) { return p >= 6 && p <= 11; }
inline PinName digitalPinToPinName(int p) { return static_cast<unsigned>(p); }
inline unsigned pinModeCalls[16]{};
inline void pinMode(int p,int) { ++pinModeCalls[p]; }
CPP
cat >"$d/HardwareTimer.h" <<'CPP'
#pragma once
#include "Arduino.h"
enum TimerCompareFormat_t : unsigned {};
enum { HERTZ_FORMAT, TIMER_OUTPUT_COMPARE_PWM1 };
constexpr unsigned TIMER_CHANNELS=4, TIMER_NUM=2;
struct TIM_TypeDef{ unsigned freq=0, duty[5]{}, writes=0; bool active[5]{}; };
inline TIM_TypeDef timers[2];
inline int PinMap_TIM;
inline void* pinmap_peripheral(PinName p,int) { return &timers[p>=8 ? 0 : 1]; }
inline unsigned pinmap_function(PinName p,int) { return p==11 ? 3 : p%2+1; }
#define STM_PIN_CHANNEL(x) (x)
inline unsigned get_timer_index(TIM_TypeDef* t){return static_cast<unsigned>(t-timers);}
inline void* HardwareTimer_Handle[TIMER_NUM]{};
class HardwareTimer{
    TIM_TypeDef* t;
public:
    explicit HardwareTimer(TIM_TypeDef* v):t(v){HardwareTimer_Handle[get_timer_index(t)]=this;}
    ~HardwareTimer(){HardwareTimer_Handle[get_timer_index(t)]=nullptr;}
    void setOverflow(uint32_t f,int){t->freq=f; ++t->writes;}
    void setMode(uint32_t,int,PinName){++t->writes;}
    void setCaptureCompare(uint32_t ch,uint32_t d,TimerCompareFormat_t){t->duty[ch]=d; ++t->writes;}
    void resumeChannel(uint32_t ch){t->active[ch]=true; ++t->writes;}
    void pauseChannel(uint32_t ch){t->active[ch]=false; ++t->writes;}
    void pause(){++t->writes;}
    void refresh(){++t->writes;}
};
CPP
cat >"$d/test.cpp" <<'CPP'
#include "RoboServo.h"
#include "RoboMotor.h"
#include "HardwareTimer.h"
#include <cassert>

int main() {
    // Moving a live output must not drop its original signal on rejection.
    // Pin 10 aliases TIM1_CH1 on another pad. Pin 11 is a spare TIM1_CH3.
    {
        RoboServo a,b;
        RoboMotor m;
        const auto slot = a.attach(8,500,2500,270);
        assert(slot != ROBOSERVO_INVALID_SERVO);
        assert(b.attach(9) != ROBOSERVO_INVALID_SERVO);
        const auto motorSlot = m.attach(6,20000);
        assert(motorSlot != ROBOMOTOR_INVALID);
        a.writeMicroseconds(1320);
        b.writeMicroseconds(1720);
        m.writeRaw(423);
        const auto duty = timers[0].duty[1], peer = timers[0].duty[2];
        const auto w0 = timers[0].writes, w1 = timers[1].writes;
        assert(a.attach(7) == ROBOSERVO_INVALID_SERVO); // incompatible TIM3 period
        assert(a.attached() && a.getPin()==8 && a.getChannel()==slot);
        assert(a.attach(9) == ROBOSERVO_INVALID_SERVO);
        assert(a.attach(-1) == ROBOSERVO_INVALID_SERVO);
        assert(a.attach(11,600,2400,SERVO_TYPE_180,60)==ROBOSERVO_INVALID_SERVO);
        assert(b.attach(10)==ROBOSERVO_INVALID_SERVO); // occupied TIM1_CH1
        assert(m.attach(11,21000,12)==ROBOMOTOR_INVALID);
        assert(m.attached() && m.getPin()==6 && m.readRaw()==423 && m.getFrequency()==20000);
        assert(m.getResolution()==ROBOMOTOR_PWM_RESOLUTION);
        assert(a.getMaxAngle()==270 && a.getMinPulse()==500 && a.readMicroseconds()==1320);
        assert(b.getPin()==9 && b.readMicroseconds()==1720);
        assert(timers[0].writes==w0 && timers[1].writes==w1);
        assert(timers[0].duty[1]==duty && timers[0].duty[2]==peer);
        assert(timers[1].active[1] && timers[1].duty[1]==423);
        assert(RoboServo::getAttachedCount()==2 && RoboMotor::getAttachedCount()==1);
        assert(a.attach(11)==slot); // same timer, another free channel
        assert(!timers[0].active[1] && timers[0].active[3]);
        assert(timers[0].active[2] && timers[0].duty[2]==peer);
        assert(!RoboPwmBackend::isPinInUse(8) && RoboPwmBackend::isPinInUse(11));
        a.release();
        assert(a.attach(7)==ROBOSERVO_INVALID_SERVO && timers[0].duty[3]==0);
        assert(m.attach(7,21000)==motorSlot);
        assert(!timers[1].active[1] && timers[1].active[2] && timers[1].freq==21000);
        assert(m.readRaw()==0);
        m.detach();
        assert(!HardwareTimer_Handle[1]);
        {
            HardwareTimer foreign(&timers[1]);
            assert(a.attach(6)==ROBOSERVO_INVALID_SERVO && a.getPin()==11);
            assert(HardwareTimer_Handle[1]==&foreign && timers[0].active[3]);
        }
        assert(a.attach(6)==slot);
        assert(timers[1].active[1] && !timers[0].active[3]);
        assert(timers[0].active[2] && timers[0].duty[2]==peer);
        b.detach();
        assert(!HardwareTimer_Handle[0]);
        assert(b.attach(8)!=ROBOSERVO_INVALID_SERVO);
    }
    assert(!HardwareTimer_Handle[0] && !HardwareTimer_Handle[1]);
    assert(RoboServo::getAttachedCount()==0 && RoboMotor::getAttachedCount()==0);
    for (auto& n : pinModeCalls) n=0;
    // F446RE port-A model: PA8/TIM1_CH1, PA9/TIM1_CH2,
    // PA6/TIM3_CH1 and PA7/TIM3_CH2.
    RoboServo a,b;
    RoboMotor m,n;
    assert(a.attach(8,500,2500,270)!=ROBOSERVO_INVALID_SERVO);
    assert(b.attach(9)!=ROBOSERVO_INVALID_SERVO);
    assert(m.attach(6,20000)!=ROBOMOTOR_INVALID);
    assert(n.attach(7,20000)!=ROBOMOTOR_INVALID);
    a.writeMicroseconds(1500);
    b.writeMicroseconds(1000);
    m.writeRaw(517);
    n.writeRaw(270);
    const auto ch=a.getChannel();
    const auto oldDuty=timers[0].duty[1];
    const auto peerDuty=timers[0].duty[2];
    const auto writes0=timers[0].writes, writes1=timers[1].writes;
    // Reattaching the same pin must respect the shared timer as well.
    assert(m.attach(6,21000)==ROBOMOTOR_INVALID);
    assert(m.attach(6,20000,12)==ROBOMOTOR_INVALID);
    assert(m.getResolution()==ROBOMOTOR_PWM_RESOLUTION);
    assert(a.attach(8,600,2300,SERVO_TYPE_180,60)==ROBOSERVO_INVALID_SERVO);
    assert(a.getMinPulse()==500 && a.getMaxPulse()==2500);
    a.setFrequency(60);
    m.setFrequency(21000);
    assert(a.attached() && a.getFrequency()==50 && a.getChannel()==ch);
    assert(a.getMaxAngle()==270 && a.readMicroseconds()==1500);
    assert(b.attached() && b.getFrequency()==50 && b.readMicroseconds()==1000);
    assert(m.attached() && m.getFrequency()==20000 && m.readRaw()==517);
    assert(timers[0].active[1] && timers[0].active[2] && timers[0].freq==50);
    assert(timers[0].duty[1]==oldDuty && timers[0].duty[2]==peerDuty);
    assert(timers[1].active[1] && timers[1].active[2] && timers[1].freq==20000);
    assert(timers[1].duty[1]==517 && timers[1].duty[2]==270);
    assert(timers[0].writes==writes0 && timers[1].writes==writes1);
    assert(pinModeCalls[8]==0 && pinModeCalls[6]==0);

    b.detach();
    a.setFrequency(60);
    assert(a.attached() && a.getFrequency()==60 && a.getChannel()==ch);
    assert(a.getMaxAngle()==270 && a.readMicroseconds()==1500);
    assert(timers[0].active[1] && timers[0].freq==60);
    assert(timers[0].duty[1]==RoboPwmBackend::microsecondsToTicks(1500,60,ROBOSERVO_PWM_RESOLUTION));
    assert(timers[1].writes==writes1);
    assert(pinModeCalls[8]==0);
    assert(b.attach(9,500,2500,SERVO_TYPE_180,50)==ROBOSERVO_INVALID_SERVO);
    assert(b.attach(9,500,2500,SERVO_TYPE_180,60)!=ROBOSERVO_INVALID_SERVO);

    n.detach();
    const auto after0=timers[0].writes;
    m.setFrequency(21000);
    assert(m.attached() && m.getFrequency()==21000 && m.readRaw()==517);
    assert(timers[1].active[1] && timers[1].freq==21000 && timers[1].duty[1]==517);
    assert(timers[0].writes==after0);
    assert(pinModeCalls[6]==0);
    assert(m.attach(6,22000)!=ROBOMOTOR_INVALID);
    assert(m.getFrequency()==22000 && timers[1].freq==22000 && timers[1].duty[1]==517);
    b.detach();
    a.release();
    assert(timers[0].duty[1]==0);
    assert(a.attach(8,500,2500,SERVO_TYPE_180,70)==ch);
    assert(timers[0].freq==70 && a.getFrequency()==70 && timers[0].duty[1]==0);
    a.setFrequency(80);
    assert(timers[0].freq==80 && timers[0].duty[1]==0);
    a.writeMicroseconds(1200);
    assert(timers[0].duty[1]==RoboPwmBackend::microsecondsToTicks(1200,80,ROBOSERVO_PWM_RESOLUTION));
    a.setFrequency(50);
    assert(timers[0].duty[1]==RoboPwmBackend::microsecondsToTicks(1200,50,ROBOSERVO_PWM_RESOLUTION));
}
CPP
"${CXX:-c++}" -std=c++17 -Wall -Wextra -DARDUINO_ARCH_STM32 -I"$d" -I"$repo/src" \
    "$d/test.cpp" "$repo/src/RoboServo.cpp" "$repo/src/RoboMotor.cpp" "$repo/src/RoboPwmBackend.cpp" -o "$d/test"
"$d/test"
echo "STM32 shared-timer frequency rejection/retune host test passed"

