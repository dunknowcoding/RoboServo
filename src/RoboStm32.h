#pragma once

// Internal STM32duino backend. A timer has one period shared by its channels.
// Never reconfigure a timer owned by another library or the Arduino core.
#include <HardwareTimer.h>
#include <new>
#include "RoboMotor.h"

namespace {
struct StmOutput {
    HardwareTimer* timer;
    TIM_TypeDef* instance;
    int pin;
    uint32_t frequency;
    uint32_t channel;
    TimerCompareFormat_t format;
};
StmOutput outputs[ROBOSERVO_MAX_SERVOS + ROBOMOTOR_MAX_MOTORS] = {};

StmOutput* stmOutput(int pin) {
    for (auto& out : outputs)
        if (out.timer && out.pin == pin) return &out;
    return nullptr;
}

void stmDetach(int pin, HardwareTimer* keep = nullptr);

bool stmAttach(int pin, int frequency, uint8_t resolution, StmOutput* previous = nullptr) {
    if (pin < 0 || !digitalPinHasPWM(pin) || frequency <= 0 ||
        resolution == 0 || resolution > 16) return false;
    const PinName pad = digitalPinToPinName(pin);
    auto* tim = reinterpret_cast<TIM_TypeDef*>(pinmap_peripheral(pad, PinMap_TIM));
    const uint32_t channel = STM_PIN_CHANNEL(pinmap_function(pad, PinMap_TIM));
    if (!tim || channel < 1 || channel > TIMER_CHANNELS) return false;

    StmOutput* freeSlot = nullptr;
    HardwareTimer* timer = nullptr;
    for (auto& out : outputs) {
        if (!out.timer) {
            freeSlot = &out;
            continue;
        }
        if (&out == previous) continue;
        // Also reject a second alternate-function alias for the same pad.
        if ((digitalPinToPinName(out.pin) & 0xffU) == (pad & 0xffU)) return false;
        if (out.instance != tim) continue;
        if (out.channel == channel || out.frequency != uint32_t(frequency)) return false;
        timer = out.timer;
    }
    if (previous) {
        freeSlot = previous;
        if (previous->instance == tim) timer = previous->timer;
    }
    if (!freeSlot) return false;
    if (!timer) {
        const uint32_t index = get_timer_index(tim);
        if (index >= TIMER_NUM || HardwareTimer_Handle[index]) return false;
        timer = new (std::nothrow) HardwareTimer(tim);
        if (!timer) return false;
        timer->setOverflow(frequency, HERTZ_FORMAT);
    }
    // All fallible checks and allocation precede the handover. Reuse the
    // old timer when moving between its channels, even for the last owner.
    if (previous) {
        const bool retune = previous->timer == timer && previous->frequency != uint32_t(frequency);
        stmDetach(previous->pin, timer);
        if (retune) {
            timer->setOverflow(frequency, HERTZ_FORMAT);
            timer->refresh();
        }
    }
    const auto format = static_cast<TimerCompareFormat_t>(resolution);
    timer->setMode(channel, TIMER_OUTPUT_COMPARE_PWM1, pad);
    timer->setCaptureCompare(channel, 0, format);
    timer->resumeChannel(channel);
    *freeSlot = {timer, tim, pin, uint32_t(frequency), channel, format};
    return true;
}

bool stmRetune(int pin, int frequency, uint32_t duty) {
    auto* out = stmOutput(pin);
    if (!out || frequency <= 0) return false;
    if (out->frequency == uint32_t(frequency)) return true;
    // A shared period cannot be changed without affecting the other output.
    // Check before touching the timer or the caller's reported frequency.
    for (const auto& other : outputs)
        if (&other != out && other.timer == out->timer) return false;

    out->timer->setOverflow(frequency, HERTZ_FORMAT);
    out->timer->setCaptureCompare(out->channel, duty, out->format);
    out->timer->refresh();
    out->frequency = uint32_t(frequency);
    return true;
}

void stmDetach(int pin, HardwareTimer* keep) {
    auto* out = stmOutput(pin);
    if (!out) return;
    auto* timer = out->timer;
    timer->pauseChannel(out->channel);
    pinMode(pin, INPUT);
    *out = {};
    if (timer == keep) return;
    for (const auto& other : outputs) if (other.timer == timer) return;
    timer->pause();
    delete timer;
}
} // namespace
