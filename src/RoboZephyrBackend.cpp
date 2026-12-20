#include "RoboPlatform.h"

#if defined(ROBOSERVO_PLATFORM_ZEPHYR)

#include <zephyr/devicetree.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/kernel.h>

#include "RoboServo.h"
#include "RoboZephyrBackend.h"

#if DT_NODE_HAS_STATUS(DT_NODELABEL(counter_servo), okay)
    #define ROBOSERVO_ZEPHYR_HAS_COUNTER 1
    #define ROBOSERVO_ZEPHYR_COUNTER DT_NODELABEL(counter_servo)
#else
    #define ROBOSERVO_ZEPHYR_HAS_COUNTER 0
#endif

#if !ROBOSERVO_ZEPHYR_HAS_COUNTER && defined(CONFIG_PWM) && \
    DT_NODE_HAS_PROP(DT_PATH(zephyr_user), pwm_pin_gpios) && __has_include(<zephyrPinctrl.h>)
#include <zephyr/drivers/pwm.h>
#include <zephyrPinctrl.h>
#define ROBO_DT_PWM 1
#define ROBO_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
#define ROBO_PIN(n, p, i) DIGITAL_PIN_GPIOS_FIND_PIN( \
    DT_REG_ADDR(DT_PHANDLE_BY_IDX(n, p, i)), DT_PHA_BY_IDX(n, p, i, pin)),
namespace {
const pwm_dt_spec pwmOutputs[] = {DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, ROBO_SPEC)};
const int pwmPins[] = {DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwm_pin_gpios, ROBO_PIN)};
static_assert(ARRAY_SIZE(pwmOutputs) == ARRAY_SIZE(pwmPins), "Invalid PWM mapping");
struct HwSlot {
    const pwm_dt_spec* spec;
    uint32_t period;
};
HwSlot hwSlots[ROBOSERVO_MAX_SERVOS] = {};
int pwmIndex(int pin) {
    for (size_t i = 0; i < ARRAY_SIZE(pwmPins); ++i)
        if (pwmPins[i] == pin) return int(i);
    return -1;
}
}
#else
#define ROBO_DT_PWM 0
#endif

#if ROBOSERVO_ZEPHYR_HAS_COUNTER

namespace {

constexpr uint32_t kTickUs = 4;
constexpr uint32_t kFrameTicks = 20000 / kTickUs;

struct ZephyrServoSlot {
    uint8_t pin;
    uint32_t positionTicks;
    bool active;
};

static ZephyrServoSlot _slots[ROBOSERVO_MAX_SERVOS];
static volatile uint32_t _timerTick = 0;
static bool _counterReady = false;

static void counterTopHandler(const struct device* counterDev, void* userData) {
    (void)counterDev;
    (void)userData;

    for (uint8_t i = 0; i < ROBOSERVO_MAX_SERVOS; i++) {
        if (!_slots[i].active) continue;
        digitalWrite(_slots[i].pin, (_timerTick >= _slots[i].positionTicks) ? LOW : HIGH);
    }

    if (_timerTick + 1 >= kFrameTicks) {
        _timerTick = 0;
    } else {
        _timerTick++;
    }
}

static bool ensureCounterStarted() {
    if (_counterReady) return true;

    const struct device* counterDev = DEVICE_DT_GET(ROBOSERVO_ZEPHYR_COUNTER);
    if (!device_is_ready(counterDev)) return false;

    if (counter_start(counterDev) != 0) return false;

    counter_top_cfg topCfg = {};
    topCfg.ticks = counter_us_to_ticks(counterDev, kTickUs);
    topCfg.callback = counterTopHandler;
    topCfg.user_data = nullptr;
    topCfg.flags = 0;

    if (counter_set_top_value(counterDev, &topCfg) != 0) return false;

    _counterReady = true;
    return true;
}

static uint32_t dutyToPulseUs(uint32_t duty, int frequency, uint8_t resolution) {
    const uint32_t maxDuty = (1UL << resolution) - 1UL;
    const uint32_t periodUs = (frequency > 0) ? (1000000UL / (uint32_t)frequency) : 20000UL;
    if (maxDuty == 0) return 1500UL;
    return (duty * periodUs) / maxDuty;
}

} // namespace

#endif // ROBOSERVO_ZEPHYR_HAS_COUNTER

namespace RoboZephyrBackend {

bool isSupported() {
#if ROBOSERVO_ZEPHYR_HAS_COUNTER || ROBO_DT_PWM
    return true;
#else
    return false;
#endif
}

bool isValidPin(int pin) {
    #if ROBO_DT_PWM
    return pwmIndex(pin) >= 0;
    #elif defined(PINS_COUNT)
    return pin >= 0 && pin < PINS_COUNT;
    #elif defined(NUM_DIGITAL_PINS)
    return pin >= 0 && pin < NUM_DIGITAL_PINS;
    #else
    return pin >= 0 && pin < 64;
    #endif
}

bool attachChannel(uint8_t slot, int pin, int frequency, RoboPwmDomain domain) {
#if ROBO_DT_PWM
    if (domain != ROBOPWM_DOMAIN_SERVO || slot >= ROBOSERVO_MAX_SERVOS ||
        frequency < ROBOSERVO_MIN_FREQUENCY || frequency > ROBOSERVO_MAX_FREQUENCY) return false;
    const int i = pwmIndex(pin);
    if (i < 0) return false;
    const auto& spec = pwmOutputs[i];
    const uint32_t period = 1000000000U / uint32_t(frequency);
    for (const auto& hw : hwSlots) {
        if (hw.spec && hw.spec->dev == spec.dev &&
            (hw.spec->channel == spec.channel || hw.period != period)) return false;
    }
    using namespace zephyr::arduino;
    if (init_dev_apply_channel_pinctrl(spec.dev,
        state_pin_index_from_spec_index(pwmOutputs, i)) < 0 ||
        !pwm_is_ready_dt(&spec) || pwm_set_dt(&spec, period, 0) != 0) return false;
    hwSlots[slot] = {&spec, period};
    return true;
#elif !ROBOSERVO_ZEPHYR_HAS_COUNTER
    (void)slot;
    (void)pin;
    (void)frequency;
    (void)domain;
    return false;
#else
    if (domain != ROBOPWM_DOMAIN_SERVO) return false;
    if (slot >= ROBOSERVO_MAX_SERVOS || !isValidPin(pin)) return false;
    if (frequency != 50) return false;  // counter_servo uses a shared 20 ms frame
    if (!ensureCounterStarted()) return false;

    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);

    _slots[slot].pin = (uint8_t)pin;
    _slots[slot].positionTicks = 1500UL / kTickUs;
    _slots[slot].active = true;
    return true;
#endif
}

bool retuneChannel(uint8_t slot, int frequency, uint32_t duty) {
#if ROBO_DT_PWM
    if (slot >= ROBOSERVO_MAX_SERVOS || !hwSlots[slot].spec ||
        frequency < ROBOSERVO_MIN_FREQUENCY || frequency > ROBOSERVO_MAX_FREQUENCY) return false;
    auto& hw = hwSlots[slot];
    const uint32_t period = 1000000000U / uint32_t(frequency);
    // Check the shared timer before touching either channel. Do not detach.
    for (const auto& peer : hwSlots) {
        if (&peer != &hw && peer.spec && peer.spec->dev == hw.spec->dev &&
            peer.period != period) return false;
    }
    const uint32_t ns = uint64_t(period) * duty / ((1UL << ROBOSERVO_PWM_RESOLUTION) - 1);
    if (pwm_set_dt(hw.spec, period, ns) != 0) return false;
    hw.period = period;
    return true;
#else
    // The counter backend has a fixed 20 ms frame.
    (void)slot;
    (void)frequency;
    (void)duty;
    return false;
#endif
}

void detachChannel(uint8_t slot) {
#if ROBO_DT_PWM
    if (slot >= ROBOSERVO_MAX_SERVOS || !hwSlots[slot].spec) return;
    pwm_set_dt(hwSlots[slot].spec, hwSlots[slot].period, 0);
    hwSlots[slot] = {};
#elif ROBOSERVO_ZEPHYR_HAS_COUNTER
    if (slot >= ROBOSERVO_MAX_SERVOS) return;
    if (_slots[slot].active) {
        digitalWrite(_slots[slot].pin, LOW);
        _slots[slot].active = false;
    }
#else
    (void)slot;
#endif
}

void writeDuty(uint8_t slot, uint32_t duty, int frequency, uint8_t resolution) {
#if ROBO_DT_PWM
    (void)frequency;
    if (slot >= ROBOSERVO_MAX_SERVOS || !hwSlots[slot].spec) return;
    const auto& hw = hwSlots[slot];
    const uint32_t ns = uint64_t(hw.period) * duty / ((1UL << resolution) - 1);
    pwm_set_dt(hw.spec, hw.period, ns);
#elif !ROBOSERVO_ZEPHYR_HAS_COUNTER
    (void)slot;
    (void)duty;
    (void)frequency;
    (void)resolution;
#else
    if (slot >= ROBOSERVO_MAX_SERVOS || !_slots[slot].active) return;
    const uint32_t pulseUs = dutyToPulseUs(duty, frequency, resolution);
    _slots[slot].positionTicks = pulseUs / kTickUs;
#endif
}

}

#endif // ROBOSERVO_PLATFORM_ZEPHYR
