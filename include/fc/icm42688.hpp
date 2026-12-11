#pragma once

#include <cstdint>

#include "fc/types.hpp"

namespace fc {

// ICM-42688-P register map from DS-000347 (TDK InvenSense), bank 0.
// The driver decodes a SPI burst and maps the chip frame into body FRD.
// Mounting assumption, to be checked against datasheet Figure 16 before
// assembly: with the package pin-1 mark at the upper left of that figure,
// the board is oriented so chip +X is vehicle forward, chip +Y is vehicle
// left, and chip +Z is up. FRD is then a 180 degree rotation about X.
constexpr uint8_t kIcmWhoAmIReg = 0x75;
constexpr uint8_t kIcmWhoAmIValue = 0x47;
constexpr uint8_t kIcmTempData1 = 0x1D;
constexpr uint8_t kIcmPwrMgmt0 = 0x4E;
constexpr uint8_t kIcmGyroConfig0 = 0x4F;
constexpr uint8_t kIcmAccelConfig0 = 0x50;
constexpr uint8_t kIcmIntConfig = 0x14;
constexpr uint8_t kIcmIntSource0 = 0x65;
constexpr uint8_t kIcmIntfConfig0 = 0x4C;
constexpr uint8_t kIcmDeviceConfig = 0x11;

constexpr float kIcmAccelLsbPerG = 4096.f;    // ±8 g
constexpr float kIcmGyroLsbPerDps = 16.4f;    // ±2000 dps
constexpr float kIcmTempLsbPerC = 132.48f;
constexpr float kIcmTempOffsetC = 25.f;

struct IcmInitStep {
    uint8_t reg;
    uint8_t value;
    uint16_t delay_ms;
};

struct IcmSample {
    float temp_c;
    Vec3 accel_frd;  // specific force, m/s^2
    Vec3 gyro_frd;   // rad/s
};

inline uint8_t icmSpiReadAddr(uint8_t reg) { return static_cast<uint8_t>(reg | 0x80); }

// Bring-up writes. The caller inserts the delays. SPI mode 3, MSB first.
// Sequence: reset, drop I2C, set ±2000 dps / ±8 g at 1 kHz, push-pull
// active-high data-ready on INT1, then low-noise accel and gyro.
int icmInitSequence(const IcmInitStep** steps);

// rx[0] is the address byte shifted out during the SPI read. Fourteen data
// bytes follow, starting at TEMP_DATA1: temp, accel xyz, gyro xyz, big-endian.
bool icmDecodeBurst(const uint8_t* rx, int length, IcmSample& sample);

}  // namespace fc
