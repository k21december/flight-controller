#pragma once

#include <cstddef>
#include <cstdint>

namespace fc {

struct GpsFix {
    double lat_deg;
    double lon_deg;
    float alt_m;
    float speed_mps;
    float course_deg;
    int satellites;
    int quality;
    bool valid;
    bool has_course;
    bool from_ubx;

    GpsFix()
        : lat_deg(0.0),
          lon_deg(0.0),
          alt_m(0.f),
          speed_mps(0.f),
          course_deg(0.f),
          satellites(0),
          quality(0),
          valid(false),
          has_course(false),
          from_ubx(false) {}
};

// Streaming NMEA (GGA/RMC) and UBX NAV-PVT parser. Fixed buffers, no heap.
class GpsParser {
public:
    GpsParser();

    void reset();
    void feed(uint8_t byte);
    // True once per newly parsed sentence. Invalid fixes are still returned
    // with valid == false so the caller can tell a lock from a checksum hit.
    bool takeFix(GpsFix& out);

    static uint8_t nmeaChecksum(const char* body, int length);

private:
    enum Mode { kSeek, kNmea, kUbx };

    void finishNmea();
    void finishUbx();
    bool parseNmea(char* body);
    bool parseUbxNavPvt(const uint8_t* payload, int length);

    Mode mode_;
    char nmea_[128];
    int nmea_len_;
    uint8_t ubx_class_;
    uint8_t ubx_id_;
    uint8_t ubx_len_l_;
    int ubx_len_;
    int ubx_pos_;
    uint8_t ubx_payload_[128];
    uint8_t ubx_cka_;
    uint8_t ubx_ckb_;
    int ubx_state_;
    bool have_fix_;
    GpsFix fix_;
};

}  // namespace fc
