#include <Arduino.h>
#include <SPI.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#include "bno055_uart.h"
#include "board_v3.h"
#include "dps368.h"

namespace {

SPIClass fspi(FSPI);
Dps368Spi baro;
Bno055Uart imu;

bool imu_ready = false;
bool stream_enabled = true;
uint8_t current_mode = Bno055Uart::OPR_MODE_IMU;
uint8_t cached_calib = 0;
uint32_t stream_err_0x07 = 0;
uint32_t stream_frame_idx = 0;
uint32_t next_stream_us = 0;

int16_t readI16(const uint8_t *p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

const char *resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON: return "POWERON";
        case ESP_RST_SW: return "SW";
        case ESP_RST_PANIC: return "PANIC";
        case ESP_RST_INT_WDT: return "INT_WDT";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT: return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        default: return "OTHER";
    }
}

const char *modeLabel(uint8_t opr_mode) {
    return (opr_mode == Bno055Uart::OPR_MODE_NDOF) ? "NDOF" : "IMU";
}

void lockSafeOutputs() {
    for (uint8_t pin : board_v3::MOTOR_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    pinMode(board_v3::PIN_SD_CS, OUTPUT);
    digitalWrite(board_v3::PIN_SD_CS, HIGH);

    pinMode(board_v3::PIN_BARO_CS, OUTPUT);
    digitalWrite(board_v3::PIN_BARO_CS, HIGH);

    pinMode(board_v3::PIN_IMU_RESET, OUTPUT);
    digitalWrite(board_v3::PIN_IMU_RESET, HIGH);

    pinMode(board_v3::PIN_BUZZER, OUTPUT);
    digitalWrite(board_v3::PIN_BUZZER, LOW);

    for (uint8_t pin : board_v3::LED_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

void runQuickLedSweep() {
    for (size_t i = 0; i < 7; ++i) {
        digitalWrite(board_v3::LED_PINS[i], HIGH);
        delay(30);
        digitalWrite(board_v3::LED_PINS[i], LOW);
    }
    digitalWrite(board_v3::PIN_LED_HEARTBEAT, HIGH);
}

void runAdcCheck() {
    analogReadResolution(12);
    analogSetPinAttenuation(board_v3::PIN_BATT_ADC, ADC_11db);
    analogSetPinAttenuation(board_v3::PIN_CURR_ADC, ADC_11db);

    uint32_t batt_mv_sum = 0;
    uint32_t curr_mv_sum = 0;
    constexpr int kSamples = 32;
    for (int i = 0; i < kSamples; ++i) {
        batt_mv_sum += analogReadMilliVolts(board_v3::PIN_BATT_ADC);
        curr_mv_sum += analogReadMilliVolts(board_v3::PIN_CURR_ADC);
        delay(2);
    }
    const float v_adc = static_cast<float>(batt_mv_sum) / (kSamples * 1000.0f);
    const float v_batt = v_adc * board_v3::BATT_DIVIDER_RATIO;
    const float v_curr = static_cast<float>(curr_mv_sum) / (kSamples * 1000.0f);
    Serial.printf("[ADC1] GPIO5 V_ADC=%.3f V -> V_BATT=%.2f V | GPIO6 INA195=%.3f V\n",
                  v_adc, v_batt, v_curr);
}

void initBaro() {
    const bool ok = baro.begin(
        fspi, board_v3::PIN_SPI_SCK, board_v3::PIN_SPI_MISO, board_v3::PIN_SPI_MOSI, board_v3::PIN_BARO_CS);
    if (!ok) {
        Serial.printf("[DPS368] init=FAIL PROD_ID=0x%02X\n", baro.prodId());
        return;
    }
    float t = 0.0f, p = 0.0f;
    baro.readSample(t, p);
    Serial.printf("[DPS368] init=PASS PROD_ID=0x%02X T=%.2f C P=%.2f hPa\n",
                  baro.prodId(), t, p);
}

bool initImu(uint8_t target_mode) {
    imu_ready = false;
    imu.begin(Serial1, board_v3::PIN_IMU_RX, board_v3::PIN_IMU_TX, board_v3::PIN_IMU_RESET,
              board_v3::IMU_UART_BAUD);

    if (millis() < 750) {
        delay(750 - millis());
    }

    uint8_t pre_id = 0, pre_raw = 0;
    Bno055Uart::Status pre_st = Bno055Uart::Status::ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        pre_st = imu.readRegs(Bno055Uart::REG_CHIP_ID, &pre_id, 1, &pre_raw);
        if (pre_st == Bno055Uart::Status::OK && pre_id == Bno055Uart::EXPECTED_CHIP_ID) {
            break;
        }
        delay(100);
    }

    uint8_t post_id = pre_id, post_raw = pre_raw;
    Bno055Uart::Status post_st = pre_st;
    bool did_reset = false;
    if (pre_st != Bno055Uart::Status::OK || pre_id != Bno055Uart::EXPECTED_CHIP_ID) {
        did_reset = true;
        for (int rst_try = 1; rst_try <= 3; ++rst_try) {
            imu.hardReset(50, 850, false);
            for (int attempt = 1; attempt <= 3; ++attempt) {
                post_st = imu.readRegs(Bno055Uart::REG_CHIP_ID, &post_id, 1, &post_raw);
                if (post_st == Bno055Uart::Status::OK && post_id == Bno055Uart::EXPECTED_CHIP_ID) {
                    break;
                }
                delay(150);
            }
            if (post_st == Bno055Uart::Status::OK && post_id == Bno055Uart::EXPECTED_CHIP_ID) {
                break;
            }
        }
        if (post_st != Bno055Uart::Status::OK || post_id != Bno055Uart::EXPECTED_CHIP_ID) {
            imu.hardReset(50, 850, true);
            post_st = imu.readRegs(Bno055Uart::REG_CHIP_ID, &post_id, 1, &post_raw);
        }
    }

    if (post_st != Bno055Uart::Status::OK || post_id != Bno055Uart::EXPECTED_CHIP_ID) {
        Serial.printf("[BNO055] init=FAIL pre_st=%u post_st=%u id=0x%02X\n",
                      static_cast<unsigned>(pre_st), static_cast<unsigned>(post_st), post_id);
        return false;
    }

    const Bno055Uart::Status cfg_st = imu.configureMode(target_mode);
    if (cfg_st != Bno055Uart::Status::OK) {
        Serial.printf("[BNO055] configureMode(0x%02X) FAIL st=%u\n",
                      target_mode, static_cast<unsigned>(cfg_st));
        return false;
    }

    current_mode = target_mode;
    stream_err_0x07 = 0;
    stream_frame_idx = 0;
    imu.readRegs(Bno055Uart::REG_CALIB_STAT, &cached_calib, 1);
    next_stream_us = micros();
    imu_ready = true;

    Serial.printf("[BNO055] init=PASS id=0x%02X pre_st=%u reset=%s mode=%s\n",
                  post_id, static_cast<unsigned>(pre_st), did_reset ? "YES" : "SKIP", modeLabel(current_mode));
    return true;
}

void benchmarkBurst(const char *label, uint8_t start_reg, uint8_t len, uint32_t count) {
    uint32_t ok_cnt = 0;
    uint32_t err_0x07 = 0;
    uint32_t other_err = 0;
    uint32_t timeouts = 0;
    uint32_t dups = 0;
    uint32_t dt_min = UINT32_MAX;
    uint32_t dt_max = 0;
    uint64_t dt_sum = 0;

    uint8_t prev[38] = {};
    uint8_t buf[38] = {};
    bool have_prev = false;
    uint32_t last_ok_us = 0;

    uint32_t next_tick_us = micros();
    for (uint32_t i = 0; i < count; ++i) {
        next_tick_us += 10000UL;  // 100 Hz
        uint8_t raw_st = 0;
        Bno055Uart::Status st = imu.readRegs(start_reg, buf, len, &raw_st);
        if (st == Bno055Uart::Status::ERR_BUS_OVERRUN) {
            ++err_0x07;
            delay(1);
            st = imu.readRegs(start_reg, buf, len, &raw_st);
        }

        if (st == Bno055Uart::Status::OK) {
            const uint32_t now_us = micros();
            if (have_prev) {
                const uint32_t dt = now_us - last_ok_us;
                dt_min = min(dt_min, dt);
                dt_max = max(dt_max, dt);
                dt_sum += dt;
                if (memcmp(buf, prev, len) == 0) {
                    ++dups;
                }
            }
            memcpy(prev, buf, len);
            have_prev = true;
            last_ok_us = now_us;
            ++ok_cnt;
        } else if (st == Bno055Uart::Status::ERR_TIMEOUT) {
            ++timeouts;
        } else {
            ++other_err;
        }

        const int32_t wait_us = static_cast<int32_t>(next_tick_us - micros());
        if (wait_us > 1500) {
            delay(wait_us / 1000);
        }
        while (static_cast<int32_t>(next_tick_us - micros()) > 0) {
        }
    }

    const float dt_avg_ms = (ok_cnt > 1) ? (static_cast<float>(dt_sum) / (ok_cnt - 1) / 1000.0f) : 0.0f;
    Serial.printf(
        "[BENCH][%s] reg=0x%02X len=%uB n=%lu ok=%lu err_0x07=%lu other=%lu timeouts=%lu dups=%lu dt_ms=%.2f/%.2f/%.2f\n",
        label, start_reg, len,
        static_cast<unsigned long>(count),
        static_cast<unsigned long>(ok_cnt),
        static_cast<unsigned long>(err_0x07),
        static_cast<unsigned long>(other_err),
        static_cast<unsigned long>(timeouts),
        static_cast<unsigned long>(dups),
        dt_min == UINT32_MAX ? 0.0f : dt_min / 1000.0f,
        dt_avg_ms,
        dt_max / 1000.0f);
}

void runBenchmark() {
    Serial.println("=== BENCH_START ===");
    runAdcCheck();
    initBaro();
    if (!imu_ready) {
        if (!initImu(Bno055Uart::OPR_MODE_IMU)) {
            Serial.println("=== BENCH_COMPLETE ===");
            return;
        }
    }
    const uint8_t saved_mode = current_mode;
    if (imu.configureMode(Bno055Uart::OPR_MODE_IMU) == Bno055Uart::Status::OK) {
        benchmarkBurst("IMU_100HZ_38B", Bno055Uart::REG_ACC_DATA_X_LSB, 38, 500);
        benchmarkBurst("IMU_100HZ_20B", Bno055Uart::REG_GYR_DATA_X_LSB, 20, 500);
    } else {
        Serial.println("[BENCH] Failed to configure IMU mode");
    }
    if (saved_mode != Bno055Uart::OPR_MODE_IMU) {
        imu.configureMode(saved_mode);
    }
    current_mode = saved_mode;
    next_stream_us = micros();
    Serial.println("=== BENCH_COMPLETE ===");
}

void runBootSequence() {
    Serial.printf("\n[BOOT] reset_reason=%s uptime_ms=%lu\n",
                  resetReasonName(esp_reset_reason()), static_cast<unsigned long>(millis()));
    runQuickLedSweep();
    initBaro();
    initImu(Bno055Uart::OPR_MODE_IMU);
}

void emitLiveSample() {
    uint8_t buf[20] = {};
    uint8_t raw_st = 0;
    Bno055Uart::Status st = imu.readRegs(Bno055Uart::REG_GYR_DATA_X_LSB, buf, sizeof(buf), &raw_st);
    if (st == Bno055Uart::Status::ERR_BUS_OVERRUN) {
        ++stream_err_0x07;
        delay(1);
        st = imu.readRegs(Bno055Uart::REG_GYR_DATA_X_LSB, buf, sizeof(buf), &raw_st);
    }
    if (st != Bno055Uart::Status::OK) {
        return;
    }

    ++stream_frame_idx;
    if ((stream_frame_idx % 25) == 0) {
        imu.readRegs(Bno055Uart::REG_CALIB_STAT, &cached_calib, 1);
    }

    const float gx = readI16(buf + 0) / 16.0f;
    const float gy = readI16(buf + 2) / 16.0f;
    const float gz = readI16(buf + 4) / 16.0f;
    const float qw = readI16(buf + 12) / 16384.0f;
    const float qx = readI16(buf + 14) / 16384.0f;
    const float qy = readI16(buf + 16) / 16384.0f;
    const float qz = readI16(buf + 18) / 16384.0f;

    Serial.printf("IMU,%lu,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%s,%02X,%lu\n",
                  static_cast<unsigned long>(millis()),
                  qw, qx, qy, qz,
                  gx, gy, gz,
                  modeLabel(current_mode),
                  cached_calib,
                  static_cast<unsigned long>(stream_err_0x07));
}

void runGpio0RcProbe() {
    const uint32_t strap_reg = *reinterpret_cast<volatile uint32_t *>(0x60004038UL);
    const uint32_t in_reg = *reinterpret_cast<volatile uint32_t *>(0x6000403CUL);
    Serial.printf("[GPIO0_PROBE] GPIO_STRAP_REG=0x%08lX GPIO_IN_REG=0x%08lX\n",
                  static_cast<unsigned long>(strap_reg),
                  static_cast<unsigned long>(in_reg));

    // 1. Check whether any external pull-up exists on GPIO0 (internal pull-up disabled).
    pinMode(0, OUTPUT);
    digitalWrite(0, LOW);
    delay(30);
    int64_t t0 = esp_timer_get_time();
    pinMode(0, INPUT);
    bool rose_no_pullup = false;
    int64_t dt_no_pullup = 0;
    while ((esp_timer_get_time() - t0) < 50000LL) {
        if (digitalRead(0) == HIGH) {
            rose_no_pullup = true;
            dt_no_pullup = esp_timer_get_time() - t0;
            break;
        }
    }
    Serial.printf("[GPIO0_PROBE] no_internal_pullup: rose=%s dt_us=%lld\n",
                  rose_no_pullup ? "YES" : "NO",
                  static_cast<long long>(rose_no_pullup ? dt_no_pullup : 50000LL));

    // 2. Measure 10 RC rise times under internal pull-up (matches cold-boot state).
    int64_t dt_min = INT64_MAX;
    int64_t dt_max = 0;
    int64_t dt_sum = 0;
    int ok_trials = 0;
    for (int i = 1; i <= 10; ++i) {
        pinMode(0, OUTPUT);
        digitalWrite(0, LOW);
        delay(30);

        t0 = esp_timer_get_time();
        pinMode(0, INPUT_PULLUP);
        int64_t dt_us = -1;
        while ((esp_timer_get_time() - t0) < 50000LL) {
            if (digitalRead(0) == HIGH) {
                dt_us = esp_timer_get_time() - t0;
                break;
            }
        }
        delay(30);

        if (dt_us >= 0) {
            ++ok_trials;
            if (dt_us < dt_min) dt_min = dt_us;
            if (dt_us > dt_max) dt_max = dt_us;
            dt_sum += dt_us;
        }
        Serial.printf("[GPIO0_PROBE] trial %d: dt_us=%lld (%.2f ms)\n",
                      i,
                      static_cast<long long>(dt_us),
                      dt_us >= 0 ? static_cast<double>(dt_us) / 1000.0 : -1.0);
    }

    pinMode(0, INPUT_PULLUP);
    if (ok_trials > 0) {
        const double avg_us = static_cast<double>(dt_sum) / ok_trials;
        Serial.printf("[GPIO0_PROBE] summary(%d/10): min=%.2f ms avg=%.2f ms max=%.2f ms\n",
                      ok_trials,
                      static_cast<double>(dt_min) / 1000.0,
                      avg_us / 1000.0,
                      static_cast<double>(dt_max) / 1000.0);
    } else {
        Serial.println("[GPIO0_PROBE] summary(0/10): GPIO0 never rose HIGH within 50 ms");
    }
    Serial.println("=== GPIO0_PROBE_COMPLETE ===");
    next_stream_us = micros();
}

void handleSerialCommand(int ch) {
    if (ch == 'i' || ch == 'I') {
        if (imu_ready && imu.configureMode(Bno055Uart::OPR_MODE_IMU) == Bno055Uart::Status::OK) {
            current_mode = Bno055Uart::OPR_MODE_IMU;
            imu.readRegs(Bno055Uart::REG_CALIB_STAT, &cached_calib, 1);
            next_stream_us = micros();
            Serial.println("[CMD] mode=IMU");
        } else {
            Serial.println("[CMD] mode=IMU FAILED");
        }
    } else if (ch == 'n' || ch == 'N') {
        if (imu_ready && imu.configureMode(Bno055Uart::OPR_MODE_NDOF) == Bno055Uart::Status::OK) {
            current_mode = Bno055Uart::OPR_MODE_NDOF;
            imu.readRegs(Bno055Uart::REG_CALIB_STAT, &cached_calib, 1);
            next_stream_us = micros();
            Serial.println("[CMD] mode=NDOF");
        } else {
            Serial.println("[CMD] mode=NDOF FAILED");
        }
    } else if (ch == 's' || ch == 'S') {
        stream_enabled = !stream_enabled;
        next_stream_us = micros();
        Serial.printf("[CMD] stream=%s\n", stream_enabled ? "ON" : "PAUSED");
    } else if (ch == 't' || ch == 'T') {
        runBenchmark();
    } else if (ch == 'g' || ch == 'G') {
        runGpio0RcProbe();
    } else if (ch == 'r' || ch == 'R') {
        runBootSequence();
    }
}

}  // namespace

void setup() {
    lockSafeOutputs();
    Serial.begin(115200);

    const uint32_t t0 = millis();
    while (!Serial && (millis() - t0 < 1500)) {
        delay(10);
    }
    delay(100);

    runBootSequence();
}

void loop() {
    static uint32_t last_blink = 0;
    static bool led_on = true;
    if (millis() - last_blink >= 500) {
        last_blink = millis();
        led_on = !led_on;
        digitalWrite(board_v3::PIN_LED_HEARTBEAT, led_on ? HIGH : LOW);
    }

    while (Serial.available() > 0) {
        handleSerialCommand(Serial.read());
    }

    if (imu_ready && stream_enabled) {
        const uint32_t now_us = micros();
        if (static_cast<int32_t>(now_us - next_stream_us) >= 0) {
            next_stream_us += 20000UL;  // 50 Hz
            if (static_cast<int32_t>(now_us - next_stream_us) > 40000L) {
                next_stream_us = now_us + 20000UL;
            }
            emitLiveSample();
        }
    }
    delay(1);
}
