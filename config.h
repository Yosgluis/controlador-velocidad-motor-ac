#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// Hardware Pinout (ESP32 DevKit V1)
// ============================================================================
// Zero-Crossing Detector (817BX #1 + 10k external pull-up to 3.3V, RISING edge)
constexpr uint8_t PIN_ZC_IN      = 27;

// Isolated Gate Driver Output (295R -> 817BX #2 -> 12V iso -> Dual IRF740)
// NOTE: Must be GPIO < 32 to use fast single-cycle GPIO.out_w1ts / out_w1tc registers.
constexpr uint8_t PIN_GATE_OUT   = 18;

// Speed Control Potentiometer (10k pot, 0V - 3.3V on ADC1_CH6)
constexpr uint8_t PIN_POT_ADC    = 34;

// I2C OLED SSD1306 (128x64, Address 0x3C)
constexpr uint8_t PIN_I2C_SDA    = 21;
constexpr uint8_t PIN_I2C_SCL    = 22;

// ============================================================================
// AC Mains & Phase-Angle Timing Constants (110V AC @ 60 Hz)
// ============================================================================
constexpr float    AC_NOMINAL_FREQ_HZ   = 60.0f;
constexpr uint32_t AC_HALF_CYCLE_US     = 8333U;  // 1 / (2 * 60 Hz) = 8333.33 us

// Mandatory Turn-Off BEFORE next zero crossing (snubberless TRIAC emulation):
// Ensures dual IRF740 MOSFETs turn off as AC current approaches 0A.
constexpr uint32_t GATE_OFF_US          = 8000U;

// Phase delay bounds (alpha) in microseconds relative to ZC RISING edge:
// MIN_PHASE_DELAY_US (~7.6 deg) avoids firing during optocoupler ZC transition.
// MAX_PHASE_DELAY_US (~163.1 deg) guarantees >= 450 us conduction before GATE_OFF_US.
constexpr uint32_t MIN_PHASE_DELAY_US   = 350U;
constexpr uint32_t MAX_PHASE_DELAY_US   = 7550U;

// Minimum safe conduction window before GATE_OFF_US; shorter pulses are skipped.
constexpr uint32_t MIN_CONDUCTION_US    = 250U;

// Software blanking window inside ZC ISR to reject optocoupler threshold chatter.
constexpr uint32_t ZC_BLANKING_US       = 6500U;

// Valid half-cycle bounds for grid health verification (~47.6 Hz to ~71.4 Hz).
constexpr uint32_t AC_VALID_MIN_HALF_US = 7000U;
constexpr uint32_t AC_VALID_MAX_HALF_US = 10500U;

// ============================================================================
// Hardware Timer Configuration (1 us Resolution)
// ============================================================================
constexpr uint8_t  PHASE_TIMER_ID       = 0;
constexpr uint16_t PHASE_TIMER_DIVIDER  = 80U;       // 80 MHz APB / 80 = 1 MHz (Arduino-ESP32 v2.x)
constexpr uint32_t PHASE_TIMER_FREQ_HZ  = 1000000UL; // 1 MHz = 1 us per tick (Arduino-ESP32 v3.x)

// ============================================================================
// ADC Sampling, EMA Filter & Deadzone Calibration
// ============================================================================
constexpr uint16_t ADC_RESOLUTION_BITS  = 12U;
constexpr uint16_t ADC_MAX_RAW          = 4095U;
constexpr uint32_t ADC_SAMPLE_MS        = 10UL;      // 100 Hz ADC polling rate

// Exponential Moving Average (EMA) smoothing factor: 0.0 < alpha <= 1.0
// Lower values produce smoother response; higher values reduce lag.
constexpr float    ADC_EMA_ALPHA        = 0.15f;

// Lower deadzone (< 3.0% shuts motor completely OFF) with 0.5% hysteresis.
constexpr float    SPEED_DEADZONE_OFF_PCT = 3.0f;
constexpr float    SPEED_DEADZONE_ON_PCT  = 3.5f;

// ============================================================================
// AC Mains Watchdog & Safety Recovery
// ============================================================================
// If no valid zero-crossing pulse arrives within 50 ms, force GATE LOW immediately.
constexpr uint64_t AC_WATCHDOG_US       = 50000ULL;

// Number of consecutive valid zero-crossings required to clear FAULT_NO_AC.
constexpr uint8_t  AC_RECOVERY_ZC_COUNT = 3U;

// ============================================================================
// OLED SSD1306 Display Configuration (Non-Blocking)
// ============================================================================
constexpr uint8_t  OLED_WIDTH           = 128U;
constexpr uint8_t  OLED_HEIGHT          = 64U;
constexpr uint8_t  OLED_I2C_ADDR        = 0x3C;
constexpr uint32_t I2C_CLOCK_HZ         = 400000UL;  // Fast-mode I2C (400 kHz)
constexpr uint32_t OLED_UPDATE_MS       = 180UL;     // Within 150-200 ms non-blocking target

// ============================================================================
// Serial Telemetry (Optional Diagnostic Output)
// ============================================================================
constexpr uint32_t SERIAL_BAUD_RATE     = 115200UL;
constexpr uint32_t TELEMETRY_LOG_MS     = 1000UL;

#endif // CONFIG_H
