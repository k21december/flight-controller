#include <cmath>
#include <cstdio>
#include <cstring>

#include "fc/attitude.hpp"
#include "fc/geodesy.hpp"
#include "fc/gps.hpp"
#include "fc/icm42688.hpp"
#include "fc/kalman.hpp"
#include "fc/mixer.hpp"
#include "fc/pid.hpp"

namespace {

int g_failed = 0;

void expect(bool cond, const char* message) {
    if (!cond) {
        std::fprintf(stderr, "FAIL %s\n", message);
        ++g_failed;
    }
}

void expectNear(float got, float want, float eps, const char* message) {
    if (!(std::fabs(got - want) <= eps)) {
        std::fprintf(stderr, "FAIL %s got %.6g want %.6g\n", message, got, want);
        ++g_failed;
    }
}

void testMath() {
    fc::Quat q = fc::quatFromEuler(0.f, 0.f, fc::kPi / 2.f);
    fc::Vec3 east = q.rotate(fc::Vec3(1.f, 0.f, 0.f));
    expectNear(east.x, 0.f, 1e-4f, "yaw 90 body x north");
    expectNear(east.y, 1.f, 1e-4f, "yaw 90 body x east");
    expectNear(east.z, 0.f, 1e-4f, "yaw 90 body x down");

    float roll = 0.f, pitch = 0.f, yaw = 0.f;
    fc::Quat q2 = fc::quatFromEuler(0.2f, -0.3f, 0.4f);
    fc::eulerFromQuat(q2, roll, pitch, yaw);
    expectNear(roll, 0.2f, 1e-4f, "euler roll roundtrip");
    expectNear(pitch, -0.3f, 1e-4f, "euler pitch roundtrip");
    expectNear(yaw, 0.4f, 1e-4f, "euler yaw roundtrip");

    fc::Quat qy;
    qy.integrateRate(fc::Vec3(0.f, 0.f, 0.2f), 1.f);
    fc::eulerFromQuat(qy, roll, pitch, yaw);
    expectNear(yaw, 0.2f, 1e-3f, "yaw rate integration");
    expectNear(roll, 0.f, 1e-3f, "yaw rate leaves roll");
}

void testPid() {
    fc::PidGains p(2.f, 0.f, 0.f, 10.f, 10.f, 0.02f);
    fc::Pid pid(p);
    expectNear(pid.step(1.5f, 0.01f), 3.f, 1e-4f, "proportional");

    fc::PidGains i(0.f, 1.f, 0.f, 10.f, 10.f, 0.02f);
    fc::Pid ipid(i);
    float y = 0.f;
    for (int n = 0; n < 10; ++n) {
        y = ipid.step(1.f, 0.1f);
    }
    expectNear(y, 1.f, 1e-3f, "integral of constant error");

    fc::PidGains sat(10.f, 5.f, 0.f, 100.f, 0.5f, 0.02f);
    fc::Pid spid(sat);
    float last = 0.f;
    for (int n = 0; n < 50; ++n) {
        last = spid.step(1.f, 0.05f);
    }
    expectNear(last, 0.5f, 1e-4f, "output saturates");
    expect(spid.integrator() < 0.2f, "anti-windup holds the integrator");

    fc::PidGains d(0.f, 0.f, 1.f, 1.f, 100.f, 0.f);
    fc::Pid dpid(d);
    dpid.step(0.f, 0.1f);
    float spike = dpid.step(1.f, 0.1f);
    expect(spike > 5.f, "derivative responds to a rising error");
}

void testAttitude() {
    fc::Vec3 level(0.f, 0.f, -fc::kGravity);
    fc::AttitudeEstimator att;
    att.alignFromAccel(level);
    float roll = 1.f, pitch = 1.f, yaw = 1.f;
    att.euler(roll, pitch, yaw);
    expectNear(roll, 0.f, 1e-3f, "level align roll");
    expectNear(pitch, 0.f, 1e-3f, "level align pitch");

    fc::Quat truth = fc::quatFromEuler(0.f, 0.25f, 0.f);
    fc::Vec3 f = truth.rotateInverse(fc::Vec3(0.f, 0.f, -fc::kGravity));
    fc::AttitudeConfig cfg;
    fc::AttitudeEstimator est;
    est.alignFromAccel(level);
    for (int n = 0; n < 2000; ++n) {
        est.update(fc::Vec3(), f, 0.005f, cfg);
    }
    est.euler(roll, pitch, yaw);
    expect(pitch > 0.1f && pitch < 0.4f, "accel correction raises a nose-up pitch estimate");

    fc::Quat des = fc::desiredAttitude(fc::Vec3(2.f, 0.f, 0.f), 0.f, fc::kGravity);
    float r = 0.f, p = 0.f, y = 0.f;
    fc::eulerFromQuat(des, r, p, y);
    expect(p < -0.05f, "north accel commands nose-down pitch");
    expectNear(r, 0.f, 0.02f, "north accel leaves roll near zero");

    fc::Quat des_e = fc::desiredAttitude(fc::Vec3(0.f, 2.f, 0.f), 0.f, fc::kGravity);
    fc::eulerFromQuat(des_e, r, p, y);
    expect(r > 0.05f, "east accel commands positive roll");

    fc::Quat ident;
    fc::Quat rolled = fc::quatFromEuler(0.15f, 0.f, 0.f);
    fc::Vec3 err = fc::attitudeError(ident, rolled);
    expect(err.x > 0.1f, "positive roll error");
    expectNear(err.y, 0.f, 0.02f, "roll error stays off pitch");
}

void testKalman() {
    fc::KalmanConfig cfg;
    cfg.gate = 100.f;
    fc::PositionKalman kf;
    kf.initialize(fc::Vec3(), cfg);
    kf.setState(fc::Vec3(), fc::Vec3(1.f, 0.f, 0.f));
    kf.setCovarianceDiag(0.f, 0.f);
    fc::KalmanConfig quiet = cfg;
    quiet.q_accel = 0.f;
    kf.predict(fc::Vec3(0.f, 0.f, -fc::kGravity), 0.5f, quiet);
    expectNear(kf.position().x, 0.5f, 1e-4f, "constant velocity predict");
    expectNear(kf.velocity().x, 1.f, 1e-4f, "velocity unchanged with zero accel");

    kf.setState(fc::Vec3(), fc::Vec3(1.f, 0.f, 0.f));
    kf.predict(fc::Vec3(2.f, 0.f, -fc::kGravity), 0.5f, quiet);
    expectNear(kf.velocity().x, 2.f, 1e-3f, "accel updates velocity");
    expectNear(kf.position().x, 0.75f, 1e-3f, "trapezoid position update");

    kf.setState(fc::Vec3(), fc::Vec3());
    kf.setCovarianceDiag(4.f, 1.f);
    fc::KalmanConfig analytic = cfg;
    analytic.r_horiz = 1.f;
    analytic.r_vert = 1.f;
    analytic.gate = 1000.f;
    expect(kf.updateGps(fc::Vec3(1.f, 0.f, 0.f), analytic), "analytic update accepted");
    expectNear(kf.position().x, 0.8f, 1e-3f, "kalman gain 0.8");
    expectNear(kf.position().y, 0.f, 1e-4f, "other axes stay put");
    expectNear(kf.covariance(0, 0), 0.8f, 1e-3f, "joseph position variance");
    expect(kf.symmetric(1e-5f), "covariance stays symmetric");

    fc::PositionKalman coast;
    coast.initialize(fc::Vec3(), cfg);
    coast.setCovarianceDiag(0.01f, 0.01f);
    float trace0 = coast.trace();
    fc::KalmanConfig noisy = cfg;
    noisy.q_accel = 0.5f;
    for (int n = 0; n < 50; ++n) {
        coast.predict(fc::Vec3(0.f, 0.f, -fc::kGravity), 0.01f, noisy);
    }
    expect(coast.trace() > trace0 + 0.01f, "covariance grows while coasting");
    expectNear(coast.position().x, 0.f, 1e-3f, "coast holds position with zero velocity");

    fc::PositionKalman gate;
    gate.initialize(fc::Vec3(), cfg);
    gate.setState(fc::Vec3(), fc::Vec3());
    gate.setCovarianceDiag(cfg.r_horiz, 1.f);
    fc::Vec3 before = gate.position();
    float trace_before = gate.trace();
    expect(!gate.updateGps(fc::Vec3(100.f, 0.f, 0.f), cfg), "outlier is rejected");
    expectNear(gate.position().x, before.x, 1e-5f, "rejected fix does not move the state");
    expectNear(gate.trace(), trace_before, 1e-4f, "rejected fix does not change covariance");
    expect(gate.rejected() == 1, "rejection counter");
}

void testMixer() {
    fc::VehicleConfig vehicle;
    float hover = vehicle.mass_kg * vehicle.gravity;
    float cmd[4];
    fc::mixMotors(hover, 0.f, 0.f, 0.f, vehicle, cmd);
    for (int i = 0; i < 4; ++i) {
        expectNear(cmd[i], hover / (4.f * vehicle.thrust_max_n), 1e-4f, "hover mix is equal");
    }
    fc::mixMotors(hover, 0.2f, 0.f, 0.f, vehicle, cmd);
    expect(cmd[2] > cmd[0] && cmd[3] > cmd[1], "positive roll torque loads the left motors");
    float thrust[4];
    for (int i = 0; i < 4; ++i) {
        thrust[i] = cmd[i] * vehicle.thrust_max_n;
    }
    float up = 0.f, tx = 0.f, ty = 0.f, tz = 0.f;
    fc::wrenchFromThrust(thrust, vehicle, up, tx, ty, tz);
    expect(tx > 0.15f, "left-heavy mix produces positive roll torque");

    fc::mixMotors(hover, 0.f, 0.2f, 0.f, vehicle, cmd);
    expect(cmd[0] > cmd[1] && cmd[3] > cmd[2], "positive pitch torque loads the front motors");
}

void feedString(fc::GpsParser& parser, const char* text) {
    for (const char* p = text; *p != '\0'; ++p) {
        parser.feed(static_cast<uint8_t>(*p));
    }
}

void testGps() {
    const char* gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    fc::GpsParser parser;
    feedString(parser, gga);
    fc::GpsFix fix;
    expect(parser.takeFix(fix), "GGA produces a fix");
    expect(fix.valid, "GGA quality 1 is valid");
    expectNear(static_cast<float>(fix.lat_deg), 48.f + 7.038f / 60.f, 1e-5f, "GGA latitude");
    expectNear(static_cast<float>(fix.lon_deg), 11.f + 31.f / 60.f, 1e-5f, "GGA longitude");
    expectNear(fix.alt_m, 545.4f, 1e-3f, "GGA altitude");
    expect(fix.satellites == 8, "GGA satellite count");

    feedString(parser, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00\r\n");
    expect(!parser.takeFix(fix), "bad NMEA checksum is dropped");

    feedString(parser, "$GNGGA,123519,4807.038,N,01131.000,E,0,03,1.2,10.0,M,46.9,M,,*59\r\n");
    // Checksum may not be *59. Build a real invalid-quality sentence instead.
    const char* body = "GNGGA,123519.00,4220.3880,N,07105.3520,W,0,04,1.2,20.0,M,0.0,M,,";
    uint8_t cs = fc::GpsParser::nmeaChecksum(body, static_cast<int>(std::strlen(body)));
    char sentence[160];
    std::snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, cs);
    feedString(parser, sentence);
    expect(parser.takeFix(fix), "quality 0 sentence still parses");
    expect(!fix.valid, "quality 0 is not a valid fix");
    expect(fix.lon_deg < 0.0, "west longitude is negative");

    const char* rmc = "GNRMC,123519.00,A,4220.3880,N,07105.3520,W,1.2,90.0,081226,,,";
    cs = fc::GpsParser::nmeaChecksum(rmc, static_cast<int>(std::strlen(rmc)));
    std::snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", rmc, cs);
    expect(cs == 0x2B, "known RMC checksum");
    feedString(parser, sentence);
    expect(parser.takeFix(fix), "RMC parses");
    expect(fix.valid, "RMC status A");
    expect(fix.has_course, "RMC course");
    expectNear(fix.course_deg, 90.f, 1e-3f, "RMC course value");
    expectNear(static_cast<float>(fix.lat_deg), 42.f + 20.388f / 60.f, 1e-4f, "RMC latitude");

    // UBX NAV-PVT with a hand-filled 92-byte payload and a matching checksum.
    uint8_t payload[92];
    std::memset(payload, 0, sizeof(payload));
    payload[20] = 3;  // 3D fix
    payload[21] = 0x01;
    payload[23] = 11;
    int32_t lon = static_cast<int32_t>(-710892000);  // -71.0892 deg
    int32_t lat = static_cast<int32_t>(423398000);
    int32_t alt_mm = 25000;
    std::memcpy(payload + 24, &lon, 4);
    std::memcpy(payload + 28, &lat, 4);
    std::memcpy(payload + 36, &alt_mm, 4);
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    uint8_t header[4] = {0x01, 0x07, 92, 0};
    for (int i = 0; i < 4; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + header[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    for (int i = 0; i < 92; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + payload[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    parser.feed(0xB5);
    parser.feed(0x62);
    for (int i = 0; i < 4; ++i) {
        parser.feed(header[i]);
    }
    for (int i = 0; i < 92; ++i) {
        parser.feed(payload[i]);
    }
    parser.feed(ck_a);
    parser.feed(ck_b);
    expect(parser.takeFix(fix), "UBX NAV-PVT parses");
    expect(fix.valid && fix.from_ubx, "UBX fix flags");
    expectNear(static_cast<float>(fix.lat_deg), 42.3398f, 1e-5f, "UBX latitude");
    expectNear(static_cast<float>(fix.lon_deg), -71.0892f, 1e-4f, "UBX longitude");
    expectNear(fix.alt_m, 25.f, 1e-3f, "UBX altitude");

    parser.feed(0xB5);
    parser.feed(0x62);
    parser.feed(0x01);
    parser.feed(0x07);
    parser.feed(0x00);
    parser.feed(0x00);
    parser.feed(0x08);
    parser.feed(0x19);  // length 0, checksum of class/id/len
    expect(!parser.takeFix(fix), "short NAV-PVT is ignored");

    parser.feed(0xB5);
    parser.feed(0x62);
    for (int i = 0; i < 4; ++i) {
        parser.feed(header[i]);
    }
    for (int i = 0; i < 92; ++i) {
        parser.feed(payload[i]);
    }
    parser.feed(static_cast<uint8_t>(ck_a + 1));
    parser.feed(ck_b);
    expect(!parser.takeFix(fix), "bad UBX checksum is ignored");
}

void testGeodesy() {
    fc::Lla origin(42.3398, -71.0892, 20.f);
    double dlat = 0.001 * (3.14159265358979323846 / 180.0) * 6378137.0;
    fc::Lla north = origin;
    north.lat_deg += 0.001;
    fc::Ned ned = fc::llaToNed(north, origin);
    expectNear(ned.n, static_cast<float>(dlat), 0.05f, "north offset");
    expectNear(ned.e, 0.f, 0.05f, "north offset has no east");
    fc::Lla back = fc::nedToLla(ned, origin);
    expect(std::fabs(back.lat_deg - north.lat_deg) < 1e-8, "lat roundtrip");

    fc::Ned up(0.f, 0.f, -12.f);
    fc::Lla high = fc::nedToLla(up, origin);
    expectNear(high.alt_m, 32.f, 1e-3f, "up is negative down");
    fc::Ned down = fc::llaToNed(high, origin);
    expectNear(down.d, -12.f, 1e-3f, "altitude to down");
}

void testImu() {
    const fc::IcmInitStep* steps = 0;
    int n = fc::icmInitSequence(&steps);
    expect(n >= 5, "init sequence has the bring-up writes");
    bool saw_power = false;
    bool saw_accel = false;
    bool saw_who = fc::kIcmWhoAmIValue == 0x47;
    for (int i = 0; i < n; ++i) {
        if (steps[i].reg == fc::kIcmPwrMgmt0 && steps[i].value == 0x0F) {
            saw_power = true;
        }
        if (steps[i].reg == fc::kIcmAccelConfig0 && steps[i].value == 0x26) {
            saw_accel = true;
        }
    }
    expect(saw_power, "low-noise power mode");
    expect(saw_accel, "accel ±8 g at 1 kHz");
    expect(saw_who, "WHO_AM_I value");
    expect(fc::icmSpiReadAddr(0x1D) == 0x9D, "SPI read bit");

    uint8_t rx[15];
    std::memset(rx, 0, sizeof(rx));
    // +1 g on chip Z, +1 dps on chip X. Big-endian.
    int16_t az = 4096;
    rx[1 + 6] = static_cast<uint8_t>((az >> 8) & 0xFF);
    rx[1 + 7] = static_cast<uint8_t>(az & 0xFF);
    // 164 LSB / 16.4 LSB per dps = 10 dps on chip X, which maps straight into FRD X.
    int16_t gyro = 164;
    rx[1 + 8] = static_cast<uint8_t>((gyro >> 8) & 0xFF);
    rx[1 + 9] = static_cast<uint8_t>(gyro & 0xFF);
    fc::IcmSample sample;
    expect(fc::icmDecodeBurst(rx, 15, sample), "burst decodes");
    expectNear(sample.accel_frd.z, -fc::kGravity, 1e-3f, "chip +Z up becomes FRD down");
    expectNear(sample.accel_frd.x, 0.f, 1e-4f, "chip x accel");
    expectNear(sample.gyro_frd.x, 10.f * fc::kPi / 180.f, 1e-3f, "164 LSB is 10 dps");
    expectNear(sample.temp_c, 25.f, 1e-3f, "zero raw temperature is 25 C");
    expect(!fc::icmDecodeBurst(rx, 4, sample), "short burst rejected");
}

}  // namespace

int main() {
    testMath();
    testPid();
    testAttitude();
    testKalman();
    testMixer();
    testGps();
    testGeodesy();
    testImu();
    if (g_failed != 0) {
        std::fprintf(stderr, "%d test(s) failed\n", g_failed);
        return 1;
    }
    std::printf("all unit tests passed\n");
    return 0;
}
