#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "fc/flight.hpp"
#include "fc/gps.hpp"
#include "plant.hpp"

namespace {

struct Rng {
    uint32_t state;
    explicit Rng(uint32_t seed) : state(seed) {}
    uint32_t next() {
        uint32_t x = state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        state = x;
        return x;
    }
    float uniform() { return static_cast<float>(next() >> 8) * (1.f / 16777216.f); }
    float gaussian() {
        float u1 = uniform();
        if (u1 < 1e-6f) {
            u1 = 1e-6f;
        }
        float u2 = uniform();
        return std::sqrt(-2.f * std::log(u1)) * std::cos(2.f * fc::kPi * u2);
    }
};

struct Sample {
    float t;
    fc::Vec3 truth;
    fc::Vec3 estimate;
    fc::Vec3 gps;
    fc::Vec3 setpoint;
    bool gps_ok;
    float roll;
    float pitch;
    float yaw;
};

fc::Vec3 waypoint(float t, fc::Vec3& velocity) {
    struct Seg {
        float t0;
        float t1;
        fc::Vec3 a;
        fc::Vec3 b;
    };
    const fc::Vec3 hover(0.f, 0.f, -8.f);
    const fc::Vec3 p1(10.f, 0.f, -8.f);
    const fc::Vec3 p2(10.f, 8.f, -8.f);
    const fc::Vec3 p3(0.f, 8.f, -8.f);
    const Seg segs[] = {
        {0.f, 10.f, hover, hover}, {10.f, 25.f, hover, p1}, {25.f, 40.f, p1, p2},
        {40.f, 52.f, p2, p3},      {52.f, 60.f, p3, p3},
    };
    const int nseg = static_cast<int>(sizeof(segs) / sizeof(segs[0]));
    const Seg* seg = &segs[nseg - 1];
    for (int i = 0; i < nseg; ++i) {
        if (t < segs[i].t1) {
            seg = &segs[i];
            break;
        }
    }
    float duration = seg->t1 - seg->t0;
    float u = (t - seg->t0) / duration;
    u = fc::clampf(u, 0.f, 1.f);
    float s = 0.5f - 0.5f * std::cos(fc::kPi * u);
    float ds = (0.5f * fc::kPi * std::sin(fc::kPi * u)) / duration;
    fc::Vec3 delta = seg->b - seg->a;
    velocity = delta * ds;
    return seg->a + delta * s;
}

std::string makeGga(double lat_deg, double lon_deg, float alt_m) {
    char lat_buf[20];
    char lon_buf[20];
    char hemi_lat = lat_deg >= 0.0 ? 'N' : 'S';
    char hemi_lon = lon_deg >= 0.0 ? 'E' : 'W';
    double alat = std::fabs(lat_deg);
    double alon = std::fabs(lon_deg);
    int lat_d = static_cast<int>(alat);
    int lon_d = static_cast<int>(alon);
    std::snprintf(lat_buf, sizeof(lat_buf), "%02d%08.5f", lat_d, (alat - lat_d) * 60.0);
    std::snprintf(lon_buf, sizeof(lon_buf), "%03d%08.5f", lon_d, (alon - lon_d) * 60.0);
    char body[160];
    std::snprintf(body, sizeof(body), "GNGGA,120000.00,%s,%c,%s,%c,1,10,0.90,%.2f,M,0.0,M,,", lat_buf,
                  hemi_lat, lon_buf, hemi_lon, alt_m);
    uint8_t cs = fc::GpsParser::nmeaChecksum(body, static_cast<int>(std::strlen(body)));
    char sentence[180];
    std::snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, cs);
    return std::string(sentence);
}

double rms(const std::vector<double>& err2) {
    if (err2.empty()) {
        return 0.0;
    }
    double sum = 0.0;
    for (double v : err2) {
        sum += v;
    }
    return std::sqrt(sum / static_cast<double>(err2.size()));
}

void benchEstimator(double& predict_hz, double& update_hz) {
    fc::ErrorStateEkf ekf;
    ekf.initialize(fc::Vec3(), fc::Quat());
    const fc::Vec3 accel(0.02f, -0.01f, -fc::kGravity);
    const fc::Vec3 gyro(0.001f, -0.001f, 0.002f);
    const int n = 200000;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
        ekf.predict(accel, gyro, 0.005f);
    }
    auto t1 = std::chrono::steady_clock::now();
    predict_hz = static_cast<double>(n) / std::chrono::duration<double>(t1 - t0).count();

    const int m = 20000;
    auto t2 = std::chrono::steady_clock::now();
    for (int i = 0; i < m; ++i) {
        ekf.predict(accel, gyro, 0.005f);
        ekf.updatePosition(ekf.state().p, 1.2f, 2.5f);
    }
    auto t3 = std::chrono::steady_clock::now();
    update_hz = static_cast<double>(m) / std::chrono::duration<double>(t3 - t2).count();
}

// Sensor CSV: one row per flightStep call. %.9g round-trips a float exactly and
// %.17g a double, so a replay feeds flightStep bit-identical inputs.
const char* kInputHeader =
    "t,imu_fresh,ax,ay,az,gx,gy,gz,imu_dt,gps_valid,lat_deg,lon_deg,alt_m,"
    "run_control,sp_n,sp_e,sp_d,vsp_n,vsp_e,vsp_d,yaw_sp,control_dt\n";
const char* kOutputHeader =
    "t,predicted,gps_accepted,gps_rejected,controlled,m0,m1,m2,m3,n,e,d,vn,ve,vd,roll,pitch,yaw\n";

void writeInput(std::FILE* f, float t, const fc::FlightInput& in) {
    const fc::Setpoint& sp = in.setpoint;
    bool gps = in.gps != nullptr && in.gps->valid;
    std::fprintf(f, "%.9g,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%.17g,%.17g,%.9g,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                 t, in.imu_fresh ? 1 : 0, in.accel_frd.x, in.accel_frd.y, in.accel_frd.z, in.gyro_frd.x,
                 in.gyro_frd.y, in.gyro_frd.z, in.imu_dt, gps ? 1 : 0, gps ? in.gps->lat_deg : 0.0,
                 gps ? in.gps->lon_deg : 0.0, gps ? in.gps->alt_m : 0.f, in.run_control ? 1 : 0,
                 sp.position_ned.x, sp.position_ned.y, sp.position_ned.z, sp.velocity_ned.x, sp.velocity_ned.y,
                 sp.velocity_ned.z, sp.yaw_rad, in.control_dt);
}

void writeOutput(std::FILE* f, float t, const fc::FlightOutput& o) {
    const float* m = o.command.motor;
    std::fprintf(f, "%.9g,%d,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", t,
                 o.predicted ? 1 : 0, o.gps_accepted ? 1 : 0, o.gps_rejected ? 1 : 0, o.controlled ? 1 : 0, m[0],
                 m[1], m[2], m[3], o.position_ned.x, o.position_ned.y, o.position_ned.z, o.velocity_ned.x,
                 o.velocity_ned.y, o.velocity_ned.z, o.roll, o.pitch, o.yaw);
}

// Open loop: feed a sensor CSV through a fresh FlightState, write every output.
int replay(const char* in_path, const char* out_path) {
    std::FILE* in = std::fopen(in_path, "r");
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", in_path);
        return 2;
    }
    std::FILE* out = std::fopen(out_path, "w");
    if (!out) {
        std::fprintf(stderr, "cannot write %s\n", out_path);
        std::fclose(in);
        return 2;
    }
    std::fputs(kOutputHeader, out);
    fc::FlightState flight;
    flight.reset();
    char line[1024];
    int rows = 0;
    int lineno = 0;
    while (std::fgets(line, sizeof(line), in)) {
        ++lineno;
        if (lineno == 1 && std::strncmp(line, "t,", 2) == 0) {
            continue;
        }
        float t = 0.f;
        int imu = 0, gps_valid = 0, ctl = 0;
        fc::FlightInput fi;
        fc::GpsFix fix;
        int n = std::sscanf(line, "%f,%d,%f,%f,%f,%f,%f,%f,%f,%d,%lf,%lf,%f,%d,%f,%f,%f,%f,%f,%f,%f,%f", &t, &imu,
                            &fi.accel_frd.x, &fi.accel_frd.y, &fi.accel_frd.z, &fi.gyro_frd.x, &fi.gyro_frd.y,
                            &fi.gyro_frd.z, &fi.imu_dt, &gps_valid, &fix.lat_deg, &fix.lon_deg, &fix.alt_m, &ctl,
                            &fi.setpoint.position_ned.x, &fi.setpoint.position_ned.y, &fi.setpoint.position_ned.z,
                            &fi.setpoint.velocity_ned.x, &fi.setpoint.velocity_ned.y, &fi.setpoint.velocity_ned.z,
                            &fi.setpoint.yaw_rad, &fi.control_dt);
        if (n != 22) {
            std::fprintf(stderr, "%s:%d: expected 22 fields, got %d\n", in_path, lineno, n);
            std::fclose(in);
            std::fclose(out);
            return 2;
        }
        fi.imu_fresh = imu != 0;
        fi.run_control = ctl != 0;
        fix.valid = gps_valid != 0;
        fi.gps = fix.valid ? &fix : nullptr;
        writeOutput(out, t, fc::flightStep(flight, fi));
        ++rows;
    }
    std::fclose(in);
    std::fclose(out);
    std::printf("replayed %d rows from %s into %s\n", rows, in_path, out_path);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    bool do_assert = false;
    bool trace = false;
    bool record = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--assert") == 0) {
            do_assert = true;
        } else if (std::strcmp(argv[i], "--trace") == 0) {
            trace = true;
        } else if (std::strcmp(argv[i], "--record") == 0) {
            record = true;
        } else if (std::strcmp(argv[i], "--replay") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--replay needs a sensor CSV path\n");
                return 2;
            }
            std::filesystem::create_directories("sim/output");
            return replay(argv[i + 1], "sim/output/estimates_replay.csv");
        } else {
            std::fprintf(stderr, "usage: fc_sim [--assert] [--trace] [--record] | --replay <sensors.csv>\n");
            return 2;
        }
    }
    std::FILE* rec_in = nullptr;
    std::FILE* rec_out = nullptr;
    if (record) {
        std::filesystem::create_directories("sim/output");
        rec_in = std::fopen("sim/output/sensors.csv", "w");
        rec_out = std::fopen("sim/output/estimates_live.csv", "w");
        if (!rec_in || !rec_out) {
            std::fprintf(stderr, "cannot open sim/output for recording\n");
            return 2;
        }
        std::fputs(kInputHeader, rec_in);
        std::fputs(kOutputHeader, rec_out);
    }
    // Every flightStep call goes through here so --record sees exactly what the filter saw.
    auto step = [&](float t, fc::FlightState& fs, const fc::FlightInput& fi) {
        fc::FlightOutput o = fc::flightStep(fs, fi);
        // Steps with no sensor or control input do not touch FlightState, so they are not logged.
        if (rec_in && (fi.imu_fresh || fi.gps != nullptr || fi.run_control)) {
            writeInput(rec_in, t, fi);
            writeOutput(rec_out, t, o);
        }
        return o;
    };

    const fc::Lla origin(42.3398, -71.0892, 20.0);
    fc::VehicleConfig vehicle;
    fc::FlightState flight;
    flight.vehicle = vehicle;
    flight.reset();

    fc::PlantState plant;
    fc::Vec3 v0;
    plant.position_ned = waypoint(0.f, v0);
    plant.velocity_ned = fc::Vec3();
    plant.q = fc::Quat();
    float hover = vehicle.mass_kg * vehicle.gravity / (4.f * vehicle.thrust_max_n);
    float command[4] = {hover, hover, hover, hover};
    for (int i = 0; i < 4; ++i) {
        plant.thrust_n[i] = hover * vehicle.thrust_max_n;
    }

    const fc::Vec3 accel_bias(0.03f, -0.02f, 0.04f);
    const fc::Vec3 gyro_bias(0.0005f, -0.0004f, 0.0010f);
    const float accel_sigma = 0.05f;
    const float gyro_sigma = 0.002f;
    const float gps_sigma_h = 1.2f;
    const float gps_sigma_v = 2.5f;

    Rng rng(0xA5A501u);
    fc::GpsParser gps_parser;
    fc::Vec3 home_ned;
    bool have_home = false;

    const float plant_dt = 0.001f;
    const int steps = 60000;
    std::vector<Sample> log;
    log.reserve(6000);
    std::vector<double> fused_at_gps;
    std::vector<double> gps_at_gps;
    std::vector<double> fused_drop;
    std::vector<double> track_all;
    std::vector<double> track_drop;
    std::vector<double> track_gps;
    std::vector<double> track_before;
    int gps_rejected = 0;
    int gps_accepted = 0;
    int outliers_rejected = 0;
    float min_alt = 1e9f;
    bool finite = true;

    auto t_wall0 = std::chrono::steady_clock::now();
    for (int k = 0; k < steps; ++k) {
        float t = static_cast<float>(k) * plant_dt;
        bool imu_tick = (k % 5) == 0;
        bool control_tick = (k % 10) == 0;
        bool gps_tick = (k % 200) == 0;
        bool dropout = t >= 20.f && t < 35.f;
        bool outlier = (k == 10000);

        fc::Vec3 specific = fc::specificForceBody(plant, vehicle);
        fc::FlightInput in;
        if (imu_tick) {
            in.imu_fresh = true;
            in.imu_dt = 0.005f;
            in.accel_frd = specific + accel_bias +
                           fc::Vec3(rng.gaussian(), rng.gaussian(), rng.gaussian()) * accel_sigma;
            in.gyro_frd = plant.omega_frd + gyro_bias +
                          fc::Vec3(rng.gaussian(), rng.gaussian(), rng.gaussian()) * gyro_sigma;
        }
        fc::GpsFix parsed;
        bool have_parsed = false;
        fc::Vec3 gps_truth;
        if (gps_tick && !dropout) {
            fc::Vec3 meas = plant.position_ned;
            meas.x += rng.gaussian() * gps_sigma_h;
            meas.y += rng.gaussian() * gps_sigma_h;
            meas.z += rng.gaussian() * gps_sigma_v;
            if (outlier) {
                meas.x += 100.f;
            }
            gps_truth = meas;
            fc::Lla lla = fc::nedToLla(fc::Ned(meas.x, meas.y, meas.z), origin);
            std::string sentence = makeGga(lla.lat_deg, lla.lon_deg, lla.alt_m);
            for (unsigned char c : sentence) {
                gps_parser.feed(c);
            }
            if (gps_parser.takeFix(parsed) && parsed.valid) {
                in.gps = &parsed;
                have_parsed = true;
            }
        }
        fc::FlightOutput out = step(t, flight, in);
        if (out.gps_initialized) {
            fc::Ned hn = fc::llaToNed(fc::Lla(parsed.lat_deg, parsed.lon_deg, parsed.alt_m), origin);
            home_ned = hn.vec();
            have_home = true;
        }
        if (out.gps_rejected) {
            ++gps_rejected;
            if (outlier) {
                ++outliers_rejected;
            }
        }
        if (out.gps_accepted && !out.gps_initialized) {
            ++gps_accepted;
        }

        if (control_tick && have_home) {
            fc::Vec3 vel_sp;
            fc::Vec3 pos_sp = waypoint(t, vel_sp);
            fc::FlightInput cin;
            cin.run_control = true;
            cin.control_dt = 0.01f;
            cin.setpoint.position_ned = pos_sp - home_ned;
            cin.setpoint.velocity_ned = vel_sp;
            cin.setpoint.yaw_rad = 0.f;
            fc::FlightOutput cout = step(t, flight, cin);
            if (cout.controlled) {
                for (int i = 0; i < 4; ++i) {
                    command[i] = cout.command.motor[i];
                }
            }
            fc::Vec3 est_abs = home_ned + cout.position_ned;
            float alt = -plant.position_ned.z;
            if (alt < min_alt) {
                min_alt = alt;
            }
            auto finite3 = [](const fc::Vec3& v) {
                return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
            };
            if (!finite3(est_abs) || !finite3(plant.position_ned)) {
                finite = false;
            }
            fc::Vec3 et = est_abs - plant.position_ned;
            fc::Vec3 tr = plant.position_ned - pos_sp;
            double e2 = static_cast<double>(et.x * et.x + et.y * et.y + et.z * et.z);
            double tr2 = static_cast<double>(tr.x * tr.x + tr.y * tr.y + tr.z * tr.z);
            track_all.push_back(tr2);
            if (dropout) {
                fused_drop.push_back(e2);
                track_drop.push_back(tr2);
            } else {
                track_gps.push_back(tr2);
            }
            if (t < 20.f) {
                track_before.push_back(tr2);
            }
            if (have_parsed && !outlier) {
                fc::Ned gps_ned =
                    fc::llaToNed(fc::Lla(parsed.lat_deg, parsed.lon_deg, parsed.alt_m), origin);
                fc::Vec3 gps_v = gps_ned.vec();
                fc::Vec3 ge = gps_v - plant.position_ned;
                gps_at_gps.push_back(static_cast<double>(ge.x * ge.x + ge.y * ge.y + ge.z * ge.z));
                fused_at_gps.push_back(e2);
            }
            if ((k % 500) == 0) {
                Sample s;
                s.t = t;
                s.truth = plant.position_ned;
                s.estimate = est_abs;
                s.setpoint = pos_sp;
                s.gps = have_parsed ? gps_truth : fc::Vec3();
                s.gps_ok = have_parsed && !outlier;
                s.roll = cout.roll;
                s.pitch = cout.pitch;
                s.yaw = cout.yaw;
                log.push_back(s);
                if (trace) {
                    std::printf("t=%5.1f truth=(%6.2f,%6.2f,%6.2f) est=(%6.2f,%6.2f,%6.2f) sp=(%6.2f,%6.2f,%6.2f)\n",
                                t, s.truth.x, s.truth.y, s.truth.z, s.estimate.x, s.estimate.y, s.estimate.z,
                                s.setpoint.x, s.setpoint.y, s.setpoint.z);
                }
            }
        }

        fc::stepPlant(plant, command, vehicle, plant_dt);
    }
    auto t_wall1 = std::chrono::steady_clock::now();
    if (rec_in) {
        std::fclose(rec_in);
        std::fclose(rec_out);
    }
    double sim_wall_s = std::chrono::duration<double>(t_wall1 - t_wall0).count();

    double predict_hz = 0.0;
    double update_hz = 0.0;
    benchEstimator(predict_hz, update_hz);

    double rms_fused_gps = rms(fused_at_gps);
    double rms_raw_gps = rms(gps_at_gps);
    double rms_fused_drop = rms(fused_drop);
    double rms_track = rms(track_all);
    double rms_track_drop = rms(track_drop);
    double rms_track_gps = rms(track_gps);
    double rms_track_before = rms(track_before);
    double max_drop = 0.0;
    for (double e2 : fused_drop) {
        if (e2 > max_drop) {
            max_drop = e2;
        }
    }
    max_drop = std::sqrt(max_drop);

    std::filesystem::create_directories("sim/output");
    std::ofstream csv("sim/output/log.csv");
    csv << "t,n_truth,e_truth,d_truth,n_est,e_est,d_est,n_sp,e_sp,d_sp,gps_ok,n_gps,e_gps,d_gps,roll,pitch,yaw\n";
    csv.setf(std::ios::fixed);
    csv.precision(5);
    for (const Sample& s : log) {
        csv << s.t << "," << s.truth.x << "," << s.truth.y << "," << s.truth.z << "," << s.estimate.x << ","
            << s.estimate.y << "," << s.estimate.z << "," << s.setpoint.x << "," << s.setpoint.y << ","
            << s.setpoint.z << "," << (s.gps_ok ? 1 : 0) << "," << s.gps.x << "," << s.gps.y << "," << s.gps.z
            << "," << s.roll << "," << s.pitch << "," << s.yaw << "\n";
    }

    std::ofstream metrics("sim/output/metrics.txt");
    auto emit = [&](const char* name, double value) {
        std::printf("%s %.6f\n", name, value);
        metrics << name << " " << value << "\n";
    };
    std::printf("simulation_label desktop_closed_loop\n");
    metrics << "simulation_label desktop_closed_loop\n";
    emit("desktop_ekf_predict_hz", predict_hz);
    emit("desktop_ekf_predict_update_hz", update_hz);
    emit("sim_wall_s", sim_wall_s);
    emit("rms_pos_fused_at_gps_m", rms_fused_gps);
    emit("rms_pos_raw_gps_m", rms_raw_gps);
    emit("rms_pos_fused_dropout_m", rms_fused_drop);
    emit("max_pos_fused_dropout_m", max_drop);
    emit("rms_track_m", rms_track);
    emit("rms_track_with_gps_m", rms_track_gps);
    emit("rms_track_before_dropout_m", rms_track_before);
    emit("rms_track_dropout_m", rms_track_drop);
    emit("min_altitude_m", min_alt);
    emit("gps_accepted", static_cast<double>(gps_accepted));
    emit("gps_rejected", static_cast<double>(gps_rejected));
    emit("outliers_rejected", static_cast<double>(outliers_rejected));
    emit("log_rows", static_cast<double>(log.size()));

    if (!do_assert) {
        return 0;
    }
    int failed = 0;
    auto check = [&](bool cond, const char* message) {
        if (!cond) {
            std::fprintf(stderr, "SIM ASSERT FAIL %s\n", message);
            ++failed;
        }
    };
    check(finite, "estimates stayed finite");
    check(min_alt > 4.0, "vehicle stayed above 4 m in the simulation");
    check(outliers_rejected >= 1, "injected GPS outlier was rejected");
    check(gps_accepted > 100, "GPS updates were accepted outside the dropout");
    check(rms_fused_gps < rms_raw_gps, "fused position RMS beat raw GPS at GPS epochs");
    check(rms_fused_drop < 12.0, "dropout coast stayed bounded");
    // 15.7 m was the old linear filter without bias states; the ESKF must beat it.
    check(max_drop < 15.7, "max dropout position error beat the old filter's 15.7 m");
    check(rms_track < 9.0, "closed-loop tracking RMS stayed bounded");
    check(rms_track_before < 3.0, "tracking before the dropout stayed bounded");
    check(predict_hz > 1000.0, "desktop predict benchmark ran");
    check(!log.empty(), "log captured samples");
    return failed == 0 ? 0 : 1;
}
