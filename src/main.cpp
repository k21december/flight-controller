#include <Arduino.h>
#include <SPI.h>

#include "fc/flight.hpp"
#include "fc/gps.hpp"
#include "fc/icm42688.hpp"

// ESP32-S3 flight firmware. The estimator and PID are the same classes the
// desktop simulation runs. Loop periods below are scheduler targets. This
// file does not measure them; nothing here is a hardware timing result.

static fc::FlightState g_flight;
static fc::GpsParser g_gps;
static bool g_armed = false;
static uint32_t g_next_imu_us = 0;
static uint32_t g_next_ctl_us = 0;
static uint32_t g_last_imu_us = 0;
static uint32_t g_last_gps_ms = 0;
static uint32_t g_last_print_ms = 0;
static bool g_imu_ok = false;

static void chipSelect(bool active) {
    digitalWrite(fc::BoardPins::imu_cs, active ? LOW : HIGH);
}

static uint8_t spiReadReg(uint8_t reg) {
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    chipSelect(true);
    SPI.transfer(fc::icmSpiReadAddr(reg));
    uint8_t value = SPI.transfer(0);
    chipSelect(false);
    SPI.endTransaction();
    return value;
}

static void spiWriteReg(uint8_t reg, uint8_t value) {
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    chipSelect(true);
    SPI.transfer(reg & 0x7F);
    SPI.transfer(value);
    chipSelect(false);
    SPI.endTransaction();
}

static bool readImu(fc::IcmSample& sample) {
    uint8_t rx[15];
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    chipSelect(true);
    rx[0] = SPI.transfer(fc::icmSpiReadAddr(fc::kIcmTempData1));
    for (int i = 1; i < 15; ++i) {
        rx[i] = SPI.transfer(0);
    }
    chipSelect(false);
    SPI.endTransaction();
    return fc::icmDecodeBurst(rx, 15, sample);
}

static void attachPwm() {
    for (int i = 0; i < 4; ++i) {
        int pin = fc::BoardPins::motor[i];
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcAttach(pin, fc::kPwmHz, 12);
#else
        ledcSetup(i, fc::kPwmHz, 12);
        ledcAttachPin(pin, i);
#endif
    }
}

static void writeMotors(const float command[4]) {
    const float period_us = 1000000.f / static_cast<float>(fc::kPwmHz);
    for (int i = 0; i < 4; ++i) {
        float pulse = fc::kEscMinUs + command[i] * static_cast<float>(fc::kEscMaxUs - fc::kEscMinUs);
        uint32_t duty = static_cast<uint32_t>(pulse / period_us * 4095.f);
        if (duty > 4095) {
            duty = 4095;
        }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWrite(fc::BoardPins::motor[i], duty);
#else
        ledcWrite(i, duty);
#endif
    }
}

static void disarmMotors() {
    float zero[4] = {0.f, 0.f, 0.f, 0.f};
    writeMotors(zero);
}

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, fc::BoardPins::gps_rx, fc::BoardPins::gps_tx);
    pinMode(fc::BoardPins::led, OUTPUT);
    pinMode(fc::BoardPins::imu_cs, OUTPUT);
    chipSelect(false);
    SPI.begin(fc::BoardPins::imu_sck, fc::BoardPins::imu_miso, fc::BoardPins::imu_mosi, fc::BoardPins::imu_cs);
    attachPwm();
    disarmMotors();

    const fc::IcmInitStep* steps = 0;
    int count = fc::icmInitSequence(&steps);
    for (int i = 0; i < count; ++i) {
        spiWriteReg(steps[i].reg, steps[i].value);
        if (steps[i].delay_ms > 0) {
            delay(steps[i].delay_ms);
        }
    }
    uint8_t who = spiReadReg(fc::kIcmWhoAmIReg);
    g_imu_ok = who == fc::kIcmWhoAmIValue;
    Serial.printf("ICM-42688-P WHO_AM_I=0x%02X (%s)\n", who, g_imu_ok ? "ok" : "unexpected");
    Serial.println("Disarmed. Send 'a' to arm motors, 'd' to disarm. Hold is the GPS home fix.");
    g_last_imu_us = micros();
    g_next_imu_us = g_last_imu_us + fc::kImuPeriodUs;
    g_next_ctl_us = g_last_imu_us + fc::kControlPeriodUs;
}

void loop() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == 'a' || c == 'A') {
            g_armed = true;
            g_flight.pilot.reset();
            Serial.println("armed");
        } else if (c == 'd' || c == 'D') {
            g_armed = false;
            disarmMotors();
            Serial.println("disarmed");
        }
    }
    while (Serial1.available() > 0) {
        g_gps.feed(static_cast<uint8_t>(Serial1.read()));
    }

    uint32_t now = micros();
    fc::FlightInput input;
    bool have_input = false;

    if (static_cast<int32_t>(now - g_next_imu_us) >= 0) {
        if (static_cast<int32_t>(now - g_next_imu_us) > static_cast<int32_t>(fc::kImuPeriodUs)) {
            g_next_imu_us = now;
        }
        g_next_imu_us += fc::kImuPeriodUs;
        fc::IcmSample sample;
        if (g_imu_ok && readImu(sample)) {
            input.imu_fresh = true;
            input.accel_frd = sample.accel_frd;
            input.gyro_frd = sample.gyro_frd;
            input.imu_dt = static_cast<float>(now - g_last_imu_us) * 1e-6f;
            if (input.imu_dt <= 0.f || input.imu_dt > 0.05f) {
                input.imu_dt = static_cast<float>(fc::kImuPeriodUs) * 1e-6f;
            }
            g_last_imu_us = now;
            have_input = true;
        }
    }

    fc::GpsFix fix;
    if (g_gps.takeFix(fix)) {
        input.gps = &fix;
        if (fix.valid) {
            g_last_gps_ms = millis();
        }
        have_input = true;
    }

    bool control_due = static_cast<int32_t>(now - g_next_ctl_us) >= 0;
    if (control_due) {
        if (static_cast<int32_t>(now - g_next_ctl_us) > static_cast<int32_t>(fc::kControlPeriodUs)) {
            g_next_ctl_us = now;
        }
        g_next_ctl_us += fc::kControlPeriodUs;
        input.run_control = true;
        input.control_dt = static_cast<float>(fc::kControlPeriodUs) * 1e-6f;
        // Hold the first GPS fix. The estimator's frame origin is that fix,
        // so the zero position is "stay where the lock was taken".
        input.setpoint.position_ned = fc::Vec3(0.f, 0.f, 0.f);
        input.setpoint.velocity_ned = fc::Vec3(0.f, 0.f, 0.f);
        input.setpoint.yaw_rad = 0.f;
        have_input = true;
    }

    if (!have_input) {
        return;
    }

    fc::FlightOutput output = fc::flightStep(g_flight, input);
    if (output.controlled) {
        if (g_armed) {
            writeMotors(output.command.motor);
        } else {
            disarmMotors();
        }
    }

    uint32_t ms = millis();
    bool gps_fresh = g_last_gps_ms != 0 && (ms - g_last_gps_ms) < 500;
    digitalWrite(fc::BoardPins::led, gps_fresh ? HIGH : ((ms / 200) % 2 == 0 ? HIGH : LOW));
    if (ms - g_last_print_ms >= 500 && g_flight.kalman.initialized()) {
        g_last_print_ms = ms;
        Serial.printf("ned %.2f %.2f %.2f  rpy %.1f %.1f %.1f  %s\n", output.position_ned.x,
                      output.position_ned.y, output.position_ned.z, output.roll * 180.f / fc::kPi,
                      output.pitch * 180.f / fc::kPi, output.yaw * 180.f / fc::kPi,
                      g_armed ? "armed" : "disarmed");
    }
}
