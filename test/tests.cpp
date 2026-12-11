#include <cmath>
#include <cstdio>
#include <cstring>

#include "fc/controller.hpp"
#include "fc/ekf.hpp"
#include "fc/geodesy.hpp"
#include "fc/gps.hpp"
#include "fc/icm42688.hpp"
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

void testAttitudeHelpers() {
    float r = 0.f, p = 0.f, y = 0.f;
    fc::Quat des = fc::desiredAttitude(fc::Vec3(2.f, 0.f, 0.f), 0.f, fc::kGravity);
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

    fc::Quat tilt = fc::tiltFromAccel(fc::quatFromEuler(0.1f, -0.2f, 0.f).rotateInverse(fc::Vec3(0.f, 0.f, -fc::kGravity)));
    fc::eulerFromQuat(tilt, r, p, y);
    expectNear(r, 0.1f, 1e-4f, "tilt alignment roll");
    expectNear(p, -0.2f, 1e-4f, "tilt alignment pitch");
}

struct TestRng {
    uint32_t state;
    explicit TestRng(uint32_t seed) : state(seed) {}
    float uniform() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state >> 8) * (1.f / 16777216.f);
    }
    float gaussian() {
        float u1 = uniform();
        if (u1 < 1e-6f) {
            u1 = 1e-6f;
        }
        return std::sqrt(-2.f * std::log(u1)) * std::cos(2.f * fc::kPi * uniform());
    }
    fc::Vec3 gaussian3(float sigma) { return fc::Vec3(gaussian(), gaussian(), gaussian()) * sigma; }
};

// Error between two nominal states as a 15-vector: b (-) a, attitude as 2*vec(a^-1 b).
void nominalDiff(const fc::EkfNominal& a, const fc::EkfNominal& b, float out[fc::kEkfN]) {
    const fc::Vec3 d[5] = {b.p - a.p, b.v - a.v, fc::Vec3(), b.accel_bias - a.accel_bias, b.gyro_bias - a.gyro_bias};
    for (int k = 0; k < 5; ++k) {
        for (int i = 0; i < 3; ++i) {
            out[3 * k + i] = d[k][i];
        }
    }
    fc::Quat e = a.q.conjugate() * b.q;
    float s = e.w < 0.f ? -2.f : 2.f;
    out[fc::kIdxTheta] = s * e.x;
    out[fc::kIdxTheta + 1] = s * e.y;
    out[fc::kIdxTheta + 2] = s * e.z;
}

// 1. Analytic F against a central difference of the nominal propagation.
void testEkfJacobian() {
    fc::EkfNominal x;
    x.p = fc::Vec3(1.f, -2.f, 0.5f);
    x.v = fc::Vec3(2.f, -1.f, 0.3f);
    x.q = fc::quatFromEuler(0.3f, -0.2f, 1.1f);
    x.accel_bias = fc::Vec3(0.2f, -0.1f, 0.15f);
    x.gyro_bias = fc::Vec3(0.02f, -0.03f, 0.01f);
    const fc::Vec3 accel(1.5f, -0.8f, -9.f);
    const fc::Vec3 gyro(0.6f, -0.4f, 0.9f);
    const float dt = 0.01f;

    static fc::Mat<fc::kEkfN, fc::kEkfN> F;
    fc::ekfTransition(x, accel, gyro, dt, F);
    fc::EkfNominal ref = x;
    fc::ekfPropagateNominal(ref, accel, gyro, dt);

    const float eps = 1e-2f;
    float max_diff = 0.f;
    for (int j = 0; j < fc::kEkfN; ++j) {
        float dx[fc::kEkfN] = {};
        fc::EkfNominal plus = x;
        fc::EkfNominal minus = x;
        dx[j] = eps;
        fc::ekfInject(plus, dx);
        dx[j] = -eps;
        fc::ekfInject(minus, dx);
        fc::ekfPropagateNominal(plus, accel, gyro, dt);
        fc::ekfPropagateNominal(minus, accel, gyro, dt);
        float ep[fc::kEkfN];
        float em[fc::kEkfN];
        nominalDiff(ref, plus, ep);
        nominalDiff(ref, minus, em);
        for (int i = 0; i < fc::kEkfN; ++i) {
            float numeric = (ep[i] - em[i]) / (2.f * eps);
            max_diff = std::fmax(max_diff, std::fabs(numeric - F(i, j)));
        }
    }
    // F = I + A*dt is first order. The dropped 0.5*dt^2 terms (e.g. 0.5*dt^2*|R[a]x| on dp/dtheta)
    // are about 5e-4 here; a sign or block error would be about dt*|a| = 0.09.
    expect(max_diff < 2e-3f, "EKF analytic F matches finite difference within 2e-3");
    if (max_diff >= 2e-3f) {
        std::fprintf(stderr, "  jacobian max diff %.6g\n", max_diff);
    }
}

fc::EkfConfig testConfig() {
    fc::EkfConfig cfg;
    cfg.accel_noise = 0.05f * std::sqrt(0.005f);  // 0.05 m/s^2 per sample at 200 Hz
    cfg.gyro_noise = 0.002f * std::sqrt(0.005f);
    return cfg;
}

// 2. Static vehicle, constant accel bias, GPS at a fixed point.
void testEkfBiasConvergence() {
    fc::EkfConfig cfg = testConfig();
    // At rest, horizontal accel bias and roll/pitch error give the same specific-force
    // error, so GPS alone cannot split them. The test starts from a known level attitude
    // (tight sigma0_att, as after a level calibration) so the drift has to be bias.
    cfg.sigma0_att = 0.001f;
    static fc::ErrorStateEkf ekf;
    ekf.config() = cfg;
    ekf.initialize(fc::Vec3(), fc::Quat());
    const fc::Vec3 bias(0.08f, -0.06f, 0.05f);
    TestRng rng(12345u);
    float max_pos_err = 0.f;
    const float dt = 0.005f;
    for (int k = 1; k <= 12000; ++k) {
        fc::Vec3 accel = fc::Vec3(0.f, 0.f, -fc::kGravity) + bias + rng.gaussian3(0.05f);
        fc::Vec3 gyro = rng.gaussian3(0.002f);
        ekf.predict(accel, gyro, dt);
        if (k % 40 == 0) {
            // Constant fix at the true point (R still says 1.2 m / 2.5 m). With noisy fixes
            // the 0.5 m bound would measure GPS noise, not bias-induced drift.
            ekf.updatePosition(fc::Vec3(), 1.2f, 2.5f);
        }
        max_pos_err = std::fmax(max_pos_err, norm(ekf.state().p));
    }
    fc::Vec3 b = ekf.state().accel_bias;
    std::printf("static bias est (%.4f, %.4f, %.4f) truth (%.2f, %.2f, %.2f), max |p| %.3f m\n", b.x, b.y, b.z,
                bias.x, bias.y, bias.z, max_pos_err);
    expectNear(b.x, bias.x, 0.2f * std::fabs(bias.x), "accel bias x within 20%");
    expectNear(b.y, bias.y, 0.2f * std::fabs(bias.y), "accel bias y within 20%");
    expect(max_pos_err < 0.5f, "static position error stays under 0.5 m");
    if (max_pos_err >= 0.5f) {
        std::fprintf(stderr, "  max static position error %.4g\n", max_pos_err);
    }
}

// 3. trace(P_pos) grows through a dropout and shrinks at the first accepted fix.
void testEkfDropoutCovariance() {
    static fc::ErrorStateEkf ekf;
    ekf.config() = testConfig();
    ekf.initialize(fc::Vec3(), fc::Quat());
    const fc::Vec3 level(0.f, 0.f, -fc::kGravity);
    for (int k = 1; k <= 2000; ++k) {
        ekf.predict(level, fc::Vec3(), 0.005f);
        if (k % 40 == 0) {
            ekf.updatePosition(fc::Vec3(), 1.2f, 2.5f);
        }
    }
    bool monotonic = true;
    float prev = ekf.positionTrace();
    for (int k = 0; k < 2000; ++k) {
        ekf.predict(level, fc::Vec3(), 0.005f);
        float t = ekf.positionTrace();
        if (!(t > prev)) {
            monotonic = false;
        }
        prev = t;
    }
    expect(monotonic, "trace(P_pos) grows every step without GPS");
    expect(ekf.updatePosition(fc::Vec3(), 1.2f, 2.5f), "first fix after dropout accepted");
    expect(ekf.positionTrace() < prev, "trace(P_pos) shrinks after the first fix");
}

// 4. A 100 m outlier is rejected and leaves state and covariance alone.
void testEkfOutlier() {
    static fc::ErrorStateEkf ekf;
    ekf.config() = testConfig();
    ekf.initialize(fc::Vec3(), fc::Quat());
    for (int k = 1; k <= 400; ++k) {
        ekf.predict(fc::Vec3(0.f, 0.f, -fc::kGravity), fc::Vec3(), 0.005f);
        if (k % 40 == 0) {
            ekf.updatePosition(fc::Vec3(), 1.2f, 2.5f);
        }
    }
    const fc::EkfNominal before = ekf.state();
    const float p00 = ekf.covariance(0, 0);
    expect(!ekf.updatePosition(fc::Vec3(100.f, 0.f, 0.f), 1.2f, 2.5f), "100 m outlier rejected");
    const fc::EkfNominal& after = ekf.state();
    expect(after.p.x == before.p.x && after.p.y == before.p.y && after.p.z == before.p.z, "outlier does not move p");
    expect(after.v.x == before.v.x && after.accel_bias.x == before.accel_bias.x, "outlier does not move v or bias");
    expect(ekf.covariance(0, 0) == p00, "outlier does not change P");
    expect(ekf.rejected() == 1, "rejection counter");
}

// 5. 60 s of a level vehicle flying a 10 m circle with yaw following the heading.
void testEkfCovarianceHealth() {
    static fc::ErrorStateEkf ekf;
    ekf.config() = testConfig();
    const float w = 0.3f;
    const float radius = 10.f;
    ekf.initialize(fc::Vec3(radius, 0.f, 0.f), fc::quatFromEuler(0.f, 0.f, 0.5f * fc::kPi));
    fc::EkfNominal x0 = ekf.state();
    x0.v = fc::Vec3(0.f, radius * w, 0.f);
    ekf.setState(x0);
    TestRng rng(777u);
    const float dt = 0.005f;
    for (int k = 1; k <= 12000; ++k) {
        float t = (k - 1) * dt;
        fc::Quat q = fc::quatFromEuler(0.f, 0.f, w * t + 0.5f * fc::kPi);
        fc::Vec3 a_ned(-radius * w * w * std::cos(w * t), -radius * w * w * std::sin(w * t), 0.f);
        fc::Vec3 f_body = q.rotateInverse(a_ned - fc::Vec3(0.f, 0.f, fc::kGravity));
        ekf.predict(f_body + rng.gaussian3(0.05f), fc::Vec3(0.f, 0.f, w) + rng.gaussian3(0.002f), dt);
        if (k % 40 == 0) {
            float tk = k * dt;
            fc::Vec3 z(radius * std::cos(w * tk) + rng.gaussian() * 1.2f, radius * std::sin(w * tk) + rng.gaussian() * 1.2f,
                       rng.gaussian() * 2.5f);
            ekf.updatePosition(z, 1.2f, 2.5f);
        }
    }
    float asym = 0.f;
    bool diag_pos = true;
    for (int i = 0; i < fc::kEkfN; ++i) {
        diag_pos = diag_pos && ekf.covariance(i, i) > 0.f;
        for (int j = 0; j < fc::kEkfN; ++j) {
            asym = std::fmax(asym, std::fabs(ekf.covariance(i, j) - ekf.covariance(j, i)));
        }
    }
    expect(asym < 1e-5f, "P symmetric after 60 s");
    expect(diag_pos, "P diagonal positive after 60 s");
    float tk = 60.f;
    fc::Vec3 truth(radius * std::cos(w * tk), radius * std::sin(w * tk), 0.f);
    expect(norm(ekf.state().p - truth) < 1.5f, "circle position tracked");
}

// 6. Gyro-only rotation at a constant rate for 1 s.
void testEkfGyroRotation() {
    static fc::ErrorStateEkf ekf;
    ekf.config() = testConfig();
    ekf.initialize(fc::Vec3(), fc::Quat());
    const fc::Vec3 rate(0.3f, -0.2f, 0.5f);
    for (int k = 0; k < 1000; ++k) {
        ekf.predict(fc::Vec3(0.f, 0.f, -fc::kGravity), rate, 0.001f);
    }
    // Constant body rate: q(1 s) = exp(rate * 1 s).
    float angle = norm(rate);
    fc::Vec3 axis = rate * (1.f / angle);
    float s = std::sin(0.5f * angle);
    fc::Quat expected(std::cos(0.5f * angle), axis.x * s, axis.y * s, axis.z * s);
    fc::Vec3 err = fc::attitudeError(ekf.state().q, expected);
    expect(norm(err) < 0.5f * fc::kPi / 180.f, "gyro rotation within 0.5 deg");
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
    testAttitudeHelpers();
    testEkfJacobian();
    testEkfBiasConvergence();
    testEkfDropoutCovariance();
    testEkfOutlier();
    testEkfCovarianceHealth();
    testEkfGyroRotation();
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
