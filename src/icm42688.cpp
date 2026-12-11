#include "fc/icm42688.hpp"

namespace fc {

namespace {
int16_t be16(const uint8_t* p) {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]));
}

const IcmInitStep kInit[] = {
    {kIcmDeviceConfig, 0x01, 2},   // soft reset
    {kIcmIntfConfig0, 0x33, 0},    // keep big-endian, disable I2C
    {kIcmGyroConfig0, 0x06, 0},    // ±2000 dps, 1 kHz
    {kIcmAccelConfig0, 0x26, 0},   // ±8 g, 1 kHz
    {kIcmIntConfig, 0x03, 0},      // INT1 push-pull, active high, pulsed
    {kIcmIntSource0, 0x08, 0},     // data-ready on INT1
    {kIcmPwrMgmt0, 0x0F, 50},      // gyro LN (bits 3:2) and accel LN (bits 1:0)
};
}  // namespace

int icmInitSequence(const IcmInitStep** steps) {
    *steps = kInit;
    return static_cast<int>(sizeof(kInit) / sizeof(kInit[0]));
}

bool icmDecodeBurst(const uint8_t* rx, int length, IcmSample& sample) {
    // Address byte plus 14 data bytes.
    if (rx == 0 || length < 15) {
        return false;
    }
    const uint8_t* d = rx + 1;
    int16_t temp = be16(d);
    int16_t ax = be16(d + 2);
    int16_t ay = be16(d + 4);
    int16_t az = be16(d + 6);
    int16_t gx = be16(d + 8);
    int16_t gy = be16(d + 10);
    int16_t gz = be16(d + 12);

    sample.temp_c = static_cast<float>(temp) / kIcmTempLsbPerC + kIcmTempOffsetC;
    const float g = kGravity;
    const float dps_to_rad = kPi / 180.f;
    float ax_c = static_cast<float>(ax) / kIcmAccelLsbPerG * g;
    float ay_c = static_cast<float>(ay) / kIcmAccelLsbPerG * g;
    float az_c = static_cast<float>(az) / kIcmAccelLsbPerG * g;
    float gx_c = static_cast<float>(gx) / kIcmGyroLsbPerDps * dps_to_rad;
    float gy_c = static_cast<float>(gy) / kIcmGyroLsbPerDps * dps_to_rad;
    float gz_c = static_cast<float>(gz) / kIcmGyroLsbPerDps * dps_to_rad;

    // Chip (X forward, Y left, Z up) -> body FRD (X forward, Y right, Z down).
    sample.accel_frd = Vec3(ax_c, -ay_c, -az_c);
    sample.gyro_frd = Vec3(gx_c, -gy_c, -gz_c);
    return true;
}

}  // namespace fc
