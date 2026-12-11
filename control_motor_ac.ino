/**
 * @file main.cpp
 * @brief Single-Phase AC Motor Phase-Angle Controller (110V AC @ 60 Hz) on ESP32 DevKit V1.
 *
 * Implements snubberless TRIAC-emulation switching using dual anti-series IRF740 MOSFETs
 * driven via double galvanic isolation (817BX optocouplers):
 *  - Zero-crossing detection on GPIO 27 (RISING edge, external 10k pull-up).
 *  - Isolated gate drive on GPIO 18: forced LOW at zero crossing, triggered after phase
 *    delay (alpha), and held HIGH until GATE_OFF_US (8000 us) before the next zero crossing
 *    to guarantee zero-current commutation without an RC snubber.
 *  - 12-bit potentiometer speed reference on GPIO 34 with EMA filtering and < 3% deadzone.
 *  - 50 ms AC mains watchdog failsafe.
 *  - Serial telemetry logging every 1000 ms (headless operation, no display required).
 */

#include <Arduino.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

#include "config.h"

static_assert(PIN_GATE_OUT < 32, "PIN_GATE_OUT must be < 32 for fast GPIO.out_w1ts/w1tc access");

// ============================================================================
// Types & State Machines
// ============================================================================
enum TimerPhaseState : uint8_t {
    TIMER_IDLE = 0,
    TIMER_WAIT_FIRE,
    TIMER_WAIT_OFF
};

enum SystemState : uint8_t {
    SYS_INIT = 0,
    SYS_STOPPED,
    SYS_RUNNING,
    SYS_FAULT_NO_AC
};

struct SharedIsrControl {
    volatile TimerPhaseState timerState;
    volatile bool            acPresent;
    volatile bool            motorEnabled;
    volatile uint32_t        targetDelayUs;
    volatile uint32_t        activeDelayUs;
    volatile int64_t         lastZcUs;
    volatile uint32_t        measuredHalfCycleUs;
    volatile uint32_t        zcCount;
    volatile uint8_t         validZcStreak;
};

struct TelemetrySnapshot {
    SystemState sysState;
    bool        acPresent;
    bool        motorEnabled;
    float       speedPct;
    uint32_t    delayUs;
    float       angleDeg;
    float       mainsFreqHz;
    uint32_t    zcCount;
};

// ============================================================================
// Global Objects & Synchronization
// ============================================================================
static hw_timer_t*      g_phaseTimer = nullptr;
static portMUX_TYPE     g_timerMux   = portMUX_INITIALIZER_UNLOCKED;

static SharedIsrControl g_isr = {
    TIMER_IDLE, // timerState
    false,      // acPresent
    false,      // motorEnabled
    MAX_PHASE_DELAY_US, // targetDelayUs
    MAX_PHASE_DELAY_US, // activeDelayUs
    0,          // lastZcUs
    0,          // measuredHalfCycleUs
    0,          // zcCount
    0           // validZcStreak
};

static SystemState g_sysState          = SYS_INIT;
static float       g_adcEmaRaw         = 0.0f;
static bool        g_adcInitialized    = false;
static float       g_currentSpeedPct   = 0.0f;
static bool        g_deadzoneActive    = true;

static uint32_t    g_lastAdcMs         = 0;
static uint32_t    g_lastLogMs         = 0;

// ============================================================================
// IRAM-Safe Low-Level GPIO & Hardware Timer Helpers
// ============================================================================
static inline void IRAM_ATTR gateHighFast() {
    REG_WRITE(GPIO_OUT_W1TS_REG, (1UL << PIN_GATE_OUT));
}

static inline void IRAM_ATTR gateLowFast() {
    REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << PIN_GATE_OUT));
}

static inline void IRAM_ATTR phaseTimerStopISR() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    timerStop(g_phaseTimer);
#else
    timerAlarmDisable(g_phaseTimer);
#endif
}

static inline void IRAM_ATTR phaseTimerArmFromZeroISR(uint32_t delayUs) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    timerStop(g_phaseTimer);
    timerWrite(g_phaseTimer, 0ULL);
    timerAlarm(g_phaseTimer, delayUs, false, 0);
    timerStart(g_phaseTimer);
#else
    timerAlarmDisable(g_phaseTimer);
    timerWrite(g_phaseTimer, 0ULL);
    timerAlarmWrite(g_phaseTimer, delayUs, false);
    timerAlarmEnable(g_phaseTimer);
#endif
}

static inline void IRAM_ATTR phaseTimerArmAbsoluteISR(uint32_t targetTickUs) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    timerAlarm(g_phaseTimer, targetTickUs, false, 0);
#else
    timerAlarmWrite(g_phaseTimer, targetTickUs, false);
    timerAlarmEnable(g_phaseTimer);
#endif
}

// ============================================================================
// Interrupt Service Routines (IRAM_ATTR)
// ============================================================================
void IRAM_ATTR onPhaseTimerISR() {
    portENTER_CRITICAL_ISR(&g_timerMux);

    if (g_isr.timerState == TIMER_WAIT_FIRE) {
        const uint64_t elapsedUs = timerRead(g_phaseTimer);

        if (g_isr.acPresent &&
            g_isr.motorEnabled &&
            (elapsedUs + MIN_CONDUCTION_US <= GATE_OFF_US)) {
            gateHighFast();
            g_isr.timerState = TIMER_WAIT_OFF;
            // Schedule turn-off at absolute GATE_OFF_US without resetting timer
            phaseTimerArmAbsoluteISR(GATE_OFF_US);
        } else {
            gateLowFast();
            phaseTimerStopISR();
            g_isr.timerState = TIMER_IDLE;
        }
    } else if (g_isr.timerState == TIMER_WAIT_OFF) {
        // Turn off MOSFET gate right before next zero crossing (zero-current commutation)
        gateLowFast();
        phaseTimerStopISR();
        g_isr.timerState = TIMER_IDLE;
    } else {
        gateLowFast();
        phaseTimerStopISR();
    }

    portEXIT_CRITICAL_ISR(&g_timerMux);
}

void IRAM_ATTR onZeroCrossISR() {
    // Mandatory safety step: guarantee gate is LOW at the zero crossing
    gateLowFast();

    const int64_t nowUs = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&g_timerMux);

    // Reject threshold noise / bounce from the 817BX optocoupler
    if (g_isr.lastZcUs != 0 &&
        static_cast<uint64_t>(nowUs - g_isr.lastZcUs) < ZC_BLANKING_US) {
        portEXIT_CRITICAL_ISR(&g_timerMux);
        return;
    }

    // Measure half-cycle duration and validate 60 Hz grid health
    if (g_isr.lastZcUs != 0) {
        const uint32_t halfPeriodUs = static_cast<uint32_t>(nowUs - g_isr.lastZcUs);
        g_isr.measuredHalfCycleUs = halfPeriodUs;

        if (halfPeriodUs >= AC_VALID_MIN_HALF_US && halfPeriodUs <= AC_VALID_MAX_HALF_US) {
            if (g_isr.validZcStreak < 255U) {
                g_isr.validZcStreak++;
            }
            if (g_isr.validZcStreak >= AC_RECOVERY_ZC_COUNT) {
                g_isr.acPresent = true;
            }
        } else {
            g_isr.validZcStreak = 0U;
        }
    }

    g_isr.lastZcUs = nowUs;
    g_isr.zcCount++;

    // Clear any leftover timer state from the previous half-cycle
    phaseTimerStopISR();
    g_isr.timerState = TIMER_IDLE;

    // Schedule phase-angle firing if AC is healthy and motor is enabled
    const uint32_t delayUs = g_isr.targetDelayUs;
    const bool canFire = g_isr.acPresent &&
                         g_isr.motorEnabled &&
                         (delayUs >= MIN_PHASE_DELAY_US) &&
                         (delayUs <= MAX_PHASE_DELAY_US) &&
                         ((GATE_OFF_US - delayUs) >= MIN_CONDUCTION_US);

    if (canFire) {
        g_isr.activeDelayUs = delayUs;
        g_isr.timerState    = TIMER_WAIT_FIRE;
        phaseTimerArmFromZeroISR(delayUs);
    }

    portEXIT_CRITICAL_ISR(&g_timerMux);
}

// ============================================================================
// Hardware Initialization Helpers
// ============================================================================
static void initPhaseHardware() {
    pinMode(PIN_GATE_OUT, OUTPUT);
    gateLowFast();

    pinMode(PIN_ZC_IN, INPUT); // External 10k pull-up to 3.3V

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    g_phaseTimer = timerBegin(PHASE_TIMER_FREQ_HZ);
    timerAttachInterrupt(g_phaseTimer, &onPhaseTimerISR);
    timerStop(g_phaseTimer);
#else
    g_phaseTimer = timerBegin(PHASE_TIMER_ID, PHASE_TIMER_DIVIDER, true);
    timerAttachInterrupt(g_phaseTimer, &onPhaseTimerISR, true);
    timerAlarmDisable(g_phaseTimer);
#endif

    attachInterrupt(digitalPinToInterrupt(PIN_ZC_IN), onZeroCrossISR, RISING);
}

static void initAdc() {
    analogReadResolution(ADC_RESOLUTION_BITS);
    analogSetPinAttenuation(PIN_POT_ADC, ADC_11db);

    const uint16_t initialRaw = analogRead(PIN_POT_ADC);
    g_adcEmaRaw      = static_cast<float>(initialRaw);
    g_adcInitialized = true;
}

// ============================================================================
// Control & Safety Tasks (Non-Blocking)
// ============================================================================
static void updateAcWatchdog() {
    const int64_t nowUs = esp_timer_get_time();
    bool acHealthy      = false;

    portENTER_CRITICAL(&g_timerMux);
    const int64_t lastZc = g_isr.lastZcUs;
    const bool timedOut  = (lastZc == 0)
                               ? (static_cast<uint64_t>(nowUs) > AC_WATCHDOG_US)
                               : (static_cast<uint64_t>(nowUs - lastZc) > AC_WATCHDOG_US);

    if (timedOut) {
        gateLowFast();
        phaseTimerStopISR();
        g_isr.timerState          = TIMER_IDLE;
        g_isr.acPresent           = false;
        g_isr.validZcStreak       = 0U;
        g_isr.measuredHalfCycleUs = 0U;
    }
    acHealthy = g_isr.acPresent;
    portEXIT_CRITICAL(&g_timerMux);

    if (!acHealthy) {
        g_sysState = SYS_FAULT_NO_AC;
    } else if (g_deadzoneActive) {
        g_sysState = SYS_STOPPED;
    } else {
        g_sysState = SYS_RUNNING;
    }
}

static void updateSpeedControl(uint32_t nowMs) {
    if (nowMs - g_lastAdcMs < ADC_SAMPLE_MS) {
        return;
    }
    g_lastAdcMs = nowMs;

    const uint16_t raw = analogRead(PIN_POT_ADC);
    if (!g_adcInitialized) {
        g_adcEmaRaw      = static_cast<float>(raw);
        g_adcInitialized = true;
    } else {
        g_adcEmaRaw = (ADC_EMA_ALPHA * static_cast<float>(raw)) +
                      ((1.0f - ADC_EMA_ALPHA) * g_adcEmaRaw);
    }

    float pct = (g_adcEmaRaw / static_cast<float>(ADC_MAX_RAW)) * 100.0f;
    if (pct < 0.0f) {
        pct = 0.0f;
    } else if (pct > 100.0f) {
        pct = 100.0f;
    }

    // Deadzone with hysteresis (< 3.0% forces motor completely OFF)
    if (g_deadzoneActive) {
        if (pct >= SPEED_DEADZONE_ON_PCT) {
            g_deadzoneActive = false;
        }
    } else {
        if (pct < SPEED_DEADZONE_OFF_PCT) {
            g_deadzoneActive = true;
        }
    }

    uint32_t newDelayUs = MAX_PHASE_DELAY_US;
    bool     enableFire = false;

    if (!g_deadzoneActive) {
        float norm = (pct - SPEED_DEADZONE_OFF_PCT) / (100.0f - SPEED_DEADZONE_OFF_PCT);
        if (norm < 0.0f) {
            norm = 0.0f;
        } else if (norm > 1.0f) {
            norm = 1.0f;
        }

        const float span = static_cast<float>(MAX_PHASE_DELAY_US - MIN_PHASE_DELAY_US);
        newDelayUs = static_cast<uint32_t>(static_cast<float>(MAX_PHASE_DELAY_US) - (norm * span));
        enableFire = true;
        g_currentSpeedPct = pct;
    } else {
        g_currentSpeedPct = 0.0f;
    }

    portENTER_CRITICAL(&g_timerMux);
    g_isr.targetDelayUs = newDelayUs;
    g_isr.motorEnabled  = enableFire;
    if (!enableFire) {
        // Ensure immediate safe shutoff if user drops potentiometer into deadzone
        if (g_isr.timerState == TIMER_WAIT_FIRE) {
            phaseTimerStopISR();
            g_isr.timerState = TIMER_IDLE;
        }
    }
    portEXIT_CRITICAL(&g_timerMux);
}

static TelemetrySnapshot captureTelemetrySnapshot() {
    TelemetrySnapshot snap{};
    uint32_t halfCycleUs = 0;

    portENTER_CRITICAL(&g_timerMux);
    snap.acPresent    = g_isr.acPresent;
    snap.motorEnabled = g_isr.motorEnabled;
    snap.delayUs      = g_isr.targetDelayUs;
    halfCycleUs       = g_isr.measuredHalfCycleUs;
    snap.zcCount      = g_isr.zcCount;
    portEXIT_CRITICAL(&g_timerMux);

    snap.sysState = g_sysState;
    snap.speedPct = g_currentSpeedPct;

    if (snap.acPresent && snap.motorEnabled) {
        snap.angleDeg = (static_cast<float>(snap.delayUs) / static_cast<float>(AC_HALF_CYCLE_US)) * 180.0f;
    } else {
        snap.angleDeg = 180.0f;
    }

    if (snap.acPresent && halfCycleUs >= AC_VALID_MIN_HALF_US && halfCycleUs <= AC_VALID_MAX_HALF_US) {
        snap.mainsFreqHz = 500000.0f / static_cast<float>(halfCycleUs);
    } else {
        snap.mainsFreqHz = 0.0f;
    }

    return snap;
}

static void logSerialTelemetry(uint32_t nowMs) {
    if (nowMs - g_lastLogMs < TELEMETRY_LOG_MS) {
        return;
    }
    g_lastLogMs = nowMs;

    const TelemetrySnapshot snap = captureTelemetrySnapshot();
    const char* stateStr = (snap.sysState == SYS_RUNNING) ? "RUN" :
                           (snap.sysState == SYS_STOPPED) ? "STOP" : "FAULT_NO_AC";

    Serial.printf("[AC-CTRL] State=%s | Speed=%.1f%% | Delay=%lu us | Angle=%.1f deg | Mains=%.2f Hz | ZC=%lu\n",
                  stateStr,
                  snap.speedPct,
                  static_cast<unsigned long>(snap.delayUs),
                  snap.angleDeg,
                  snap.mainsFreqHz,
                  static_cast<unsigned long>(snap.zcCount));
}

// ============================================================================
// Arduino Entry Points
// ============================================================================
void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    Serial.println(F("\n[BOOT] ESP32 Single-Phase AC Motor Phase-Angle Controller"));

    initAdc();
    initPhaseHardware();

    g_sysState = SYS_FAULT_NO_AC; // Wait for AC_RECOVERY_ZC_COUNT valid zero-crossings
}

void loop() {
    const uint32_t nowMs = millis();

    updateAcWatchdog();
    updateSpeedControl(nowMs);
    logSerialTelemetry(nowMs);
}
