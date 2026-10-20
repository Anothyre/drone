#include "Arduino.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tasks/imu_task.h"
#include "shared.h"
#include <cstring>

static bool readByteTimeout(uint8_t *out)
{
    const TickType_t start = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(BNO055_UART_TIMEOUT_MS);

    while ((xTaskGetTickCount() - start) < timeout) {
        if (Serial2.available() > 0) {
            *out = static_cast<uint8_t>(Serial2.read());
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return false;
}

static uint8_t flushBnoRx(uint8_t *discarded, uint8_t capacity)
{
    uint8_t count = 0;
    while (Serial2.available() > 0) {
        const int value = Serial2.read();
        if (count < capacity) {
            discarded[count] = static_cast<uint8_t>(value);
        }
        if (count < UINT8_MAX) {
            ++count;
        }
    }
    return count;
}

static void logBnoReadRequest(uint8_t reg, uint8_t len)
{
    Serial.printf("[IMU][TX] AA 01 %02X %02X\n", reg, len);
}

static bool bno_write(uint8_t reg, const uint8_t *data, uint8_t len)
{
    if (len > 128 || (len > 0 && data == nullptr)) {
        return false;
    }

    uint8_t frame[4 + 128];
    frame[0] = BNO055_UART_START_BYTE;
    frame[1] = BNO055_UART_WRITE_CMD;
    frame[2] = reg;
    frame[3] = len;
    if (len > 0) {
        memcpy(&frame[4], data, len);
    }

    uint8_t discarded[8] = {};
    const uint8_t discardedCount = flushBnoRx(discarded, sizeof(discarded));
    if (discardedCount > 0) {
        Serial.printf("[IMU][RX] discarded %u stale byte(s):", discardedCount);
        for (uint8_t i = 0; i < discardedCount && i < sizeof(discarded); ++i) {
            Serial.printf(" %02X", discarded[i]);
        }
        Serial.println();
    }
    Serial2.write(frame, 4 + len);
    Serial2.flush();
    vTaskDelay(pdMS_TO_TICKS(2 * (4 + len)));

    uint8_t header = 0;
    if (!readByteTimeout(&header)) {
        Serial.println("bno_write: no response header");
        return false;
    }

    uint8_t status = 0;
    if ((header != BNO055_UART_RESP_READ && header != BNO055_UART_RESP_WRITE) ||
        !readByteTimeout(&status)) {
        Serial.printf("bno_write: invalid or incomplete response header=0x%02X\n", header);
        return false;
    }

    if (header == BNO055_UART_RESP_WRITE && status == BNO055_UART_WRITE_SUCCESS) {
        return true;
    }

    Serial.printf("bno_write: write failed header=0x%02X status=0x%02X\n", header, status);
    return false;
}

static bool bno_read(uint8_t reg, uint8_t *data, uint8_t len, bool trace = false)
{
    if (len == 0 || data == nullptr) {
        return false;
    }

    const uint8_t frame[4] = {
        BNO055_UART_START_BYTE,
        BNO055_UART_READ_CMD,
        reg,
        len
    };

    uint8_t discarded[8] = {};
    const uint8_t discardedCount = flushBnoRx(discarded, sizeof(discarded));
    if (discardedCount > 0) {
        Serial.printf("[IMU][RX] discarded %u stale byte(s) before reg 0x%02X:",
                      discardedCount, reg);
        for (uint8_t i = 0; i < discardedCount && i < sizeof(discarded); ++i) {
            Serial.printf(" %02X", discarded[i]);
        }
        Serial.println();
    }
    if (trace) {
        Serial.printf("[IMU][TX] AA 01 %02X %02X\n", reg, len);
    }
    Serial2.write(frame, sizeof(frame));
    Serial2.flush();
    vTaskDelay(pdMS_TO_TICKS(8));

    uint8_t header = 0;
    if (!readByteTimeout(&header)) {
        if (!trace) {
            logBnoReadRequest(reg, len);
        }
        Serial.printf("[IMU][RX] timeout waiting for response to reg 0x%02X len %u\n", reg, len);
        return false;
    }

    if (header == BNO055_UART_RESP_WRITE) {
        uint8_t status = 0;
        if (readByteTimeout(&status)) {
            if (!trace) {
                logBnoReadRequest(reg, len);
            }
            Serial.printf("[IMU][RX] EE %02X error response for reg 0x%02X len %u\n",
                          status, reg, len);
        } else {
            if (!trace) {
                logBnoReadRequest(reg, len);
            }
            Serial.printf("[IMU][RX] EE response without status byte for reg 0x%02X\n", reg);
        }
        return false;
    }

    if (header != BNO055_UART_RESP_READ) {
        if (!trace) {
            logBnoReadRequest(reg, len);
        }
        Serial.printf("[IMU][RX] unexpected header %02X for reg 0x%02X len %u\n",
                      header, reg, len);
        return false;
    }

    uint8_t responseLen = 0;
    if (!readByteTimeout(&responseLen)) {
        if (!trace) {
            logBnoReadRequest(reg, len);
        }
        Serial.printf("[IMU][RX] timeout waiting for length after BB for reg 0x%02X\n", reg);
        return false;
    }

    if (trace) {
        Serial.printf("[IMU][RX] BB %02X", responseLen);
    }
    if (responseLen != len) {
        if (!trace) {
            logBnoReadRequest(reg, len);
        }
        Serial.printf("\n[IMU][RX] length mismatch for reg 0x%02X expected=%u actual=%u\n",
                      reg, len, responseLen);
        for (uint16_t i = 0; i < responseLen; ++i) {
            uint8_t discard = 0;
            if (!readByteTimeout(&discard)) {
                break;
            }
            if (trace) {
                Serial.printf(" %02X", discard);
            }
        }
        if (trace) {
            Serial.println();
        }
        return false;
    }

    for (uint8_t i = 0; i < len; ++i) {
        if (!readByteTimeout(&data[i])) {
            if (!trace) {
                logBnoReadRequest(reg, len);
            }
            Serial.printf("\n[IMU][RX] timeout at data byte %u of %u for reg 0x%02X\n",
                          i, len, reg);
            return false;
        }
        if (trace) {
            Serial.printf(" %02X", data[i]);
        }
    }
    if (trace) {
        Serial.println();
    }
    return true;
}

static void logDiagnosticProbe(uint8_t reg, const char *name)
{
    uint8_t value = 0;
    if (bno_read(reg, &value, 1, true)) {
        Serial.printf("[IMU][PROBE] %s[0x%02X]=0x%02X\n", name, reg, value);
    } else {
        Serial.printf("[IMU][PROBE] %s[0x%02X]=READ_FAILED\n", name, reg);
    }
}

static void logRxIdleLevel()
{
    pinMode(BNO055_RX_PIN, INPUT_PULLUP);
    uint8_t highSamples = 0;
    for (uint8_t i = 0; i < 20; ++i) {
        if (digitalRead(BNO055_RX_PIN) == HIGH) {
            ++highSamples;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    Serial.printf("[IMU][PIN] RX GPIO%u idle level HIGH %u/20 samples before UART start\n",
                  BNO055_RX_PIN, highSamples);
}

void TaskIMU(void *pvParameters)
{
    (void)pvParameters;

    pinMode(BNO055_RESET_PIN, OUTPUT);
    digitalWrite(BNO055_RESET_PIN, HIGH);
    logRxIdleLevel();
    Serial2.begin(BNO055_BAUD, SERIAL_8N1, BNO055_RX_PIN, BNO055_TX_PIN);

    TickType_t lastWakeTime = xTaskGetTickCount();

    enum
    {
        STATE_INIT,
        STATE_RUN,
        STATE_DIAGNOSTIC,
        STATE_QUIET
    } state = STATE_INIT;
    uint32_t startedAtMs = millis();
    uint32_t successfulReads = 0;
    uint32_t nextHealthLogMs = startedAtMs + 1000;
    uint32_t nextDiagnosticMs = 0;
    uint8_t healthLogCount = 0;
    bool alternatePinMapTested = false;

    for (;;)
    {
        switch (state)
        {
        case STATE_INIT:
        {
            uint8_t id = 0;
            for (int attempt = 1; attempt <= 3; ++attempt)
            {
                Serial.printf("IMU init attempt %d\n", attempt);

                digitalWrite(BNO055_RESET_PIN, LOW);
                vTaskDelay(pdMS_TO_TICKS(BNO055_RESET_LOW_MS));
                digitalWrite(BNO055_RESET_PIN, HIGH);
                vTaskDelay(pdMS_TO_TICKS(BNO055_DELAY_RESET_MS));

                if (!bno_read(BNO055_REG_CHIP_ID, &id, 1)) {
                    Serial.println("Failed to read IMU chip ID.");
                } else if (id != BNO055_CHIP_ID_VALUE) {
                    Serial.printf("Unexpected IMU chip ID: 0x%02X\n", id);
                    id = 0;
                }

                if (id == BNO055_CHIP_ID_VALUE) {
                    break;
                }

                if (attempt < 3) {
                    Serial.println("Retrying IMU init...");
                    vTaskDelay(pdMS_TO_TICKS(200));
                }
            }

            if (id != BNO055_CHIP_ID_VALUE) {
                Serial.println("IMU initialization failed after multiple attempts.");
                nextDiagnosticMs = millis() + 250;
                state = STATE_DIAGNOSTIC;
                break;
            }

            uint8_t mode = BNO055_MODE_CONFIG;
            if (!bno_write(BNO055_REG_OPR_MODE, &mode, 1)) {
                Serial.println("Failed to set IMU to config mode.");
                nextDiagnosticMs = millis() + 250;
                state = STATE_DIAGNOSTIC;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(BNO055_DELAY_CONFIG_MS));

            uint8_t units = BNO055_UNIT_SEL_DEFAULT;
            if (!bno_write(BNO055_REG_UNIT_SEL, &units, 1)) {
                Serial.println("Failed to set IMU units.");
                nextDiagnosticMs = millis() + 250;
                state = STATE_DIAGNOSTIC;
                break;
            }

            mode = BNO055_MODE_NDOF;
            if (!bno_write(BNO055_REG_OPR_MODE, &mode, 1)) {
                Serial.println("Failed to set IMU to NDOF mode.");
                nextDiagnosticMs = millis() + 250;
                state = STATE_DIAGNOSTIC;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(BNO055_DELAY_MODE_SWITCH_MS));

            Serial.println("Initialized IMU successfully.");
            startedAtMs = millis();
            successfulReads = 0;
            nextHealthLogMs = startedAtMs + 1000;
            healthLogCount = 0;
            state = STATE_RUN;
            break;
        }

        case STATE_RUN:
        {
            uint8_t raw[8];
            if (!bno_read(BNO055_REG_QUAT_LSB, raw, sizeof(raw))) {
                Serial.printf("[IMU][FAIL] quaternion read failed after %lu ms; %lu successful reads. "
                              "Entering non-resetting diagnostics.\n",
                              static_cast<unsigned long>(millis() - startedAtMs),
                              static_cast<unsigned long>(successfulReads));
                nextDiagnosticMs = millis() + 250;
                state = STATE_DIAGNOSTIC;
                break;
            }

            const int16_t w = static_cast<int16_t>((raw[1] << 8) | raw[0]);
            const int16_t x = static_cast<int16_t>((raw[3] << 8) | raw[2]);
            const int16_t y = static_cast<int16_t>((raw[5] << 8) | raw[4]);
            const int16_t z = static_cast<int16_t>((raw[7] << 8) | raw[6]);

            IMUSample_t sample;
            sample.w = static_cast<float>(w) * BNO055_QUAT_SCALE;
            sample.x = static_cast<float>(x) * BNO055_QUAT_SCALE;
            sample.y = static_cast<float>(y) * BNO055_QUAT_SCALE;
            sample.z = static_cast<float>(z) * BNO055_QUAT_SCALE;
            sample.timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
            xQueueOverwrite(imuQueue, &sample);
            ++successfulReads;
            if (healthLogCount < BNO055_MAX_HEALTH_LOGS &&
                static_cast<int32_t>(millis() - nextHealthLogMs) >= 0) {
                Serial.printf("[IMU][HEALTH] uptime=%lu ms reads=%lu quat=(%.4f,%.4f,%.4f,%.4f)\n",
                              static_cast<unsigned long>(millis() - startedAtMs),
                              static_cast<unsigned long>(successfulReads),
                              sample.w, sample.x, sample.y, sample.z);
                ++healthLogCount;
                nextHealthLogMs = millis() + 1000;
            }
            break;
        }

        case STATE_DIAGNOSTIC:
            if (static_cast<int32_t>(millis() - nextDiagnosticMs) >= 0) {
                if (!alternatePinMapTested) {
                    Serial.printf("[IMU][PINTEST] current RX=%u TX=%u gave no CHIP_ID; testing RX=%u TX=%u\n",
                                  BNO055_RX_PIN, BNO055_TX_PIN,
                                  BNO055_TX_PIN, BNO055_RX_PIN);
                    Serial2.end();
                    Serial2.begin(BNO055_BAUD, SERIAL_8N1, BNO055_TX_PIN, BNO055_RX_PIN);
                    vTaskDelay(pdMS_TO_TICKS(20));

                    uint8_t alternateId = 0;
                    const bool alternateResponded =
                        bno_read(BNO055_REG_CHIP_ID, &alternateId, 1, true);
                    if (alternateResponded && alternateId == BNO055_CHIP_ID_VALUE) {
                        Serial.printf("[IMU][PINTEST] PASS: CHIP_ID=0x%02X with RX=%u TX=%u; keeping this map\n",
                                      alternateId, BNO055_TX_PIN, BNO055_RX_PIN);
                    } else {
                        Serial.printf("[IMU][PINTEST] no valid CHIP_ID with swapped map (read=%s id=0x%02X); restoring RX=%u TX=%u\n",
                                      alternateResponded ? "yes" : "no",
                                      alternateId,
                                      BNO055_RX_PIN, BNO055_TX_PIN);
                        Serial2.end();
                        Serial2.begin(BNO055_BAUD, SERIAL_8N1, BNO055_RX_PIN, BNO055_TX_PIN);
                        vTaskDelay(pdMS_TO_TICKS(20));
                    }
                    alternatePinMapTested = true;
                }

                Serial.printf("[IMU][PROBE] t=%lu ms; no reset/reinit will be attempted\n",
                              static_cast<unsigned long>(millis() - startedAtMs));
                logDiagnosticProbe(BNO055_REG_CHIP_ID, "CHIP_ID");
                logDiagnosticProbe(BNO055_REG_SYS_STATUS, "SYS_STATUS");
                logDiagnosticProbe(BNO055_REG_SYS_ERR, "SYS_ERR");
                logDiagnosticProbe(BNO055_REG_OPR_MODE, "OPR_MODE");

                uint8_t raw[8] = {};
                if (bno_read(BNO055_REG_QUAT_LSB, raw, sizeof(raw), true)) {
                    Serial.println("[IMU][PROBE] QUATERNION_READ=OK");
                } else {
                    Serial.println("[IMU][PROBE] QUATERNION_READ=FAILED");
                }
                Serial.println("[IMU][DIAG] snapshot complete; serial diagnostics now quiet");
                state = STATE_QUIET;
            }
            break;

        case STATE_QUIET:
            vTaskDelay(pdMS_TO_TICKS(1000));
            break;
        }

        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }
}
