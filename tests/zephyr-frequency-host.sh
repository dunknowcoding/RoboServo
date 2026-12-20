#!/usr/bin/env bash
set -euo pipefail
repo="${1:-.}"
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
mkdir -p "$d/zephyr/drivers"
touch "$d/zephyr/kernel.h" "$d/zephyrPinctrl.h"
cat >"$d/Arduino.h" <<'CPP'
#pragma once
#include <cstddef>
#include <cstdint>
constexpr int LOW=0, HIGH=1, OUTPUT=1;
inline int level[16], transitions;
inline void pinMode(int,int) {}
inline void digitalWrite(int pin,int v) { level[pin]=v; ++transitions; }
struct device {};
inline device tim3, tim4;
CPP
cat >"$d/zephyr/devicetree.h" <<'CPP'
#define DT_NODE_HAS_STATUS(n,s) COUNTER
#define DT_NODE_HAS_PROP(n,p) 1
#define DT_FOREACH_PROP_ELEM(n,p,f) f(n,p,0) f(n,p,1) f(n,p,2)
#define DIGITAL_PIN_GPIOS_FIND_PIN(port,pin) pin
#define DT_PHA_BY_IDX(n,p,i,cell) pins[i]
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
CPP
cat >"$d/zephyr/drivers/counter.h" <<'CPP'
#define DEVICE_DT_GET(n) (&tim3)
struct counter_top_cfg {
    unsigned ticks;
    void (*callback)(const device*,void*);
    void* user_data;
    unsigned flags;
};
inline counter_top_cfg top;
inline bool device_is_ready(const device*) { return true; }
inline int counter_start(const device*) { return 0; }
inline unsigned counter_us_to_ticks(const device*,unsigned us) { return us; }
inline int counter_set_top_value(const device*,const counter_top_cfg* cfg) {
    top=*cfg;
    return 0;
}
CPP
cat >"$d/zephyr/drivers/pwm.h" <<'CPP'
struct pwm_dt_spec { const device* dev; unsigned channel; };
// Subset of ArduinoCore-zephyr 1.1.0 VENTUNO Q zephyr,user PWM tables.
constexpr int pins[]={3,5,9};
inline const pwm_dt_spec specs[]={{&tim3,4},{&tim3,2},{&tim4,2}};
#define PWM_DT_SPEC_GET_BY_IDX(n,i) specs[i]
namespace zephyr { namespace arduino {
inline int state_pin_index_from_spec_index(const pwm_dt_spec*,int i) { return i; }
inline int init_dev_apply_channel_pinctrl(const device*,int) { return 0; }
}}
struct Output { unsigned period, pulse, calls; };
inline Output outputs[16];
inline bool failWrite;
inline bool pwm_is_ready_dt(const pwm_dt_spec*) { return true; }
inline int pwm_set_dt(const pwm_dt_spec* s,unsigned period,unsigned pulse) {
    for (unsigned i=0;i<3;i++) {
        if (s->dev!=specs[i].dev || s->channel!=specs[i].channel) continue;
        auto& out=outputs[pins[i]];
        ++out.calls;
        if (failWrite) return -1;
        out.period=period;
        out.pulse=pulse;
        return 0;
    }
    return -1;
}
CPP
cat >"$d/test.cpp" <<'CPP'
#include "RoboServo.h"
#include <cassert>
#include <cstdio>
struct { void begin(int) {} void println(const char*) {} } Serial;
void delay(int ms) { assert(ms!=1000); } // Fail instead of hanging in the attach-error loop.
#if !COUNTER
#define ARDUINO_VENTUNO_Q
#endif
#include "BasicServo.ino"
#if COUNTER
#include <zephyr/drivers/counter.h>
int main() {
    RoboServo a;
    assert(a.attach(13)!=ROBOSERVO_INVALID_SERVO);
    a.writeMicroseconds(1300);
    top.callback(&tim3,nullptr);
    assert(top.ticks==4 && level[13]==HIGH);
    const int before=transitions;
    a.setFrequency(60);
    assert(a.attached() && a.getFrequency()==50 && a.readMicroseconds()==1300);
    assert(before==transitions);
    for (int i=1;i<=500;i++) top.callback(&tim3,nullptr);
    assert(level[13]==LOW);
    a.detach();
    setup();
    assert(myServo.attached() && myServo.getPin()==13);
    myServo.detach();
    puts("UNO Q fixed counter passed");
}
#else
#include <zephyr/drivers/pwm.h>
unsigned pulse(int us,unsigned hz) {
    unsigned duty=us*1023u/(1000000/hz);
    return uint64_t(1000000000/hz)*duty/1023;
}
int main() {
    RoboServo a,b,c;
    assert(a.attach(13)==ROBOSERVO_INVALID_SERVO);
    auto x=a.attach(3), y=b.attach(5);
    assert(x!=ROBOSERVO_INVALID_SERVO && y!=ROBOSERVO_INVALID_SERVO);
    a.writeMicroseconds(1300);
    b.writeMicroseconds(1700);
    auto first=outputs[3], peer=outputs[5];
    auto unchanged=[&] {
        assert(a.attached() && a.getChannel()==x && a.getPin()==3);
        assert(b.attached() && b.getChannel()==y && b.getPin()==5);
        assert(a.getFrequency()==50 && b.getFrequency()==50);
        assert(a.readMicroseconds()==1300 && b.readMicroseconds()==1700);
        assert(outputs[3].period==20000000 && outputs[3].pulse==pulse(1300,50));
        assert(outputs[5].period==20000000 && outputs[5].pulse==pulse(1700,50));
        assert(outputs[3].calls==first.calls && outputs[5].calls==peer.calls);
    };
    unchanged();
    a.setFrequency(60);
    std::fprintf(stderr,"D3 attached=%d Hz=%d us=%d PWM ns=%u, D5 ns=%u\n",
        a.attached(),a.getFrequency(),a.readMicroseconds(),outputs[3].pulse,outputs[5].pulse);
    unchanged();
    const int oldMin=a.getMinPulse();
    assert(a.attach(3,700,2200,SERVO_TYPE_270,60)==ROBOSERVO_INVALID_SERVO);
    assert(a.getMinPulse()==oldMin);
    unchanged();
    assert(c.attach(9)!=ROBOSERVO_INVALID_SERVO);
    c.writeMicroseconds(1600);
    c.setFrequency(60);
    assert(c.attached() && c.getFrequency()==60 && c.readMicroseconds()==1600);
    assert(outputs[9].period==1000000000/60 && outputs[9].pulse==pulse(1600,60));
    failWrite=true;
    c.setFrequency(70);
    failWrite=false;
    assert(c.attached() && c.getFrequency()==60 && c.readMicroseconds()==1600);
    c.writeMicroseconds(1550);
    assert(outputs[9].period==1000000000/60 && outputs[9].pulse==pulse(1550,60));
    c.release();
    c.setFrequency(50);
    assert(c.getFrequency()==50 && outputs[9].pulse==0);
    unchanged();
    b.detach();
    a.setFrequency(60);
    assert(a.getFrequency()==60 && outputs[3].pulse==pulse(1300,60));
    assert(b.attach(5)==ROBOSERVO_INVALID_SERVO);
    b.setFrequency(60);
    assert(b.attach(5)!=ROBOSERVO_INVALID_SERVO);
    a.detach();
    b.detach();
    setup();
    assert(myServo.attached() && myServo.getPin()==5 && outputs[5].period==20000000);
    myServo.detach();
    puts("VENTUNO Q shared PWM passed");
}
#endif
CPP
for counter in 0 1; do
    g++ -std=c++17 -Wall -Wextra -DARDUINO_ARCH_ZEPHYR -DCONFIG_PWM -DCOUNTER="$counter" \
        -I"$d" -I"$repo/examples/BasicServo" -I"$repo/src" "$d/test.cpp" "$repo/src/"{RoboServo,RoboPwmBackend,RoboZephyrBackend}.cpp -o "$d/test"
    "$d/test"
done
