#include "fc/gps.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace fc {

namespace {

bool parseDm(const char* text, double& degrees) {
    if (text == 0 || text[0] == '\0') {
        return false;
    }
    char* end = 0;
    double value = std::strtod(text, &end);
    if (end == text) {
        return false;
    }
    double whole = std::floor(value / 100.0);
    double minutes = value - whole * 100.0;
    if (minutes < 0.0 || minutes >= 60.0) {
        return false;
    }
    degrees = whole + minutes / 60.0;
    return true;
}

bool applyHemisphere(double& degrees, const char* hemisphere, char positive, char negative) {
    if (hemisphere == 0 || hemisphere[0] == '\0') {
        return false;
    }
    if (hemisphere[0] == positive) {
        return true;
    }
    if (hemisphere[0] == negative) {
        degrees = -degrees;
        return true;
    }
    return false;
}

int splitFields(char* body, char** fields, int max_fields) {
    int count = 0;
    fields[count++] = body;
    for (char* p = body; *p != '\0' && count < max_fields; ++p) {
        if (*p == ',') {
            *p = '\0';
            fields[count++] = p + 1;
        }
    }
    return count;
}

uint32_t readU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

}  // namespace

GpsParser::GpsParser() { reset(); }

void GpsParser::reset() {
    mode_ = kSeek;
    nmea_len_ = 0;
    ubx_class_ = 0;
    ubx_id_ = 0;
    ubx_len_l_ = 0;
    ubx_len_ = 0;
    ubx_pos_ = 0;
    ubx_cka_ = 0;
    ubx_ckb_ = 0;
    ubx_state_ = 0;
    have_fix_ = false;
    fix_ = GpsFix();
}

uint8_t GpsParser::nmeaChecksum(const char* body, int length) {
    uint8_t cs = 0;
    for (int i = 0; i < length; ++i) {
        cs = static_cast<uint8_t>(cs ^ static_cast<uint8_t>(body[i]));
    }
    return cs;
}

bool GpsParser::takeFix(GpsFix& out) {
    if (!have_fix_) {
        return false;
    }
    out = fix_;
    have_fix_ = false;
    return true;
}

void GpsParser::feed(uint8_t byte) {
    if (mode_ == kSeek) {
        if (byte == '$') {
            mode_ = kNmea;
            nmea_len_ = 0;
        } else if (byte == 0xB5) {
            mode_ = kUbx;
            ubx_state_ = 1;
        }
        return;
    }

    if (mode_ == kNmea) {
        if (byte == '$') {
            nmea_len_ = 0;
            return;
        }
        if (byte == '\r' || byte == '\n') {
            if (nmea_len_ > 0) {
                finishNmea();
            } else {
                mode_ = kSeek;
            }
            return;
        }
        if (nmea_len_ >= static_cast<int>(sizeof(nmea_)) - 1) {
            mode_ = kSeek;
            nmea_len_ = 0;
            return;
        }
        nmea_[nmea_len_++] = static_cast<char>(byte);
        return;
    }

    if (ubx_state_ == 1) {
        if (byte == 0x62) {
            ubx_state_ = 2;
            ubx_cka_ = 0;
            ubx_ckb_ = 0;
        } else if (byte != 0xB5) {
            mode_ = kSeek;
        }
        return;
    }

    if (ubx_state_ == 2) {
        ubx_class_ = byte;
        ubx_cka_ = static_cast<uint8_t>(ubx_cka_ + byte);
        ubx_ckb_ = static_cast<uint8_t>(ubx_ckb_ + ubx_cka_);
        ubx_state_ = 3;
        return;
    }
    if (ubx_state_ == 3) {
        ubx_id_ = byte;
        ubx_cka_ = static_cast<uint8_t>(ubx_cka_ + byte);
        ubx_ckb_ = static_cast<uint8_t>(ubx_ckb_ + ubx_cka_);
        ubx_state_ = 4;
        return;
    }
    if (ubx_state_ == 4) {
        ubx_len_l_ = byte;
        ubx_len_ = byte;
        ubx_cka_ = static_cast<uint8_t>(ubx_cka_ + byte);
        ubx_ckb_ = static_cast<uint8_t>(ubx_ckb_ + ubx_cka_);
        ubx_state_ = 5;
        return;
    }
    if (ubx_state_ == 5) {
        ubx_len_ = ubx_len_l_ | (static_cast<int>(byte) << 8);
        ubx_cka_ = static_cast<uint8_t>(ubx_cka_ + byte);
        ubx_ckb_ = static_cast<uint8_t>(ubx_ckb_ + ubx_cka_);
        ubx_pos_ = 0;
        if (ubx_len_ < 0 || ubx_len_ > static_cast<int>(sizeof(ubx_payload_))) {
            mode_ = kSeek;
            return;
        }
        ubx_state_ = (ubx_len_ == 0) ? 7 : 6;
        return;
    }
    if (ubx_state_ == 6) {
        ubx_payload_[ubx_pos_++] = byte;
        ubx_cka_ = static_cast<uint8_t>(ubx_cka_ + byte);
        ubx_ckb_ = static_cast<uint8_t>(ubx_ckb_ + ubx_cka_);
        if (ubx_pos_ >= ubx_len_) {
            ubx_state_ = 7;
        }
        return;
    }
    if (ubx_state_ == 7) {
        if (byte != ubx_cka_) {
            mode_ = kSeek;
            return;
        }
        ubx_state_ = 8;
        return;
    }
    if (ubx_state_ == 8) {
        if (byte == ubx_ckb_) {
            finishUbx();
        }
        mode_ = kSeek;
    }
}

void GpsParser::finishNmea() {
    nmea_[nmea_len_] = '\0';
    mode_ = kSeek;
    int star = -1;
    for (int i = 0; i < nmea_len_; ++i) {
        if (nmea_[i] == '*') {
            star = i;
        }
    }
    if (star < 1 || star + 2 >= nmea_len_) {
        return;
    }
    char hex[3] = {nmea_[star + 1], nmea_[star + 2], '\0'};
    char* end = 0;
    long parsed = std::strtol(hex, &end, 16);
    if (end != hex + 2) {
        return;
    }
    if (static_cast<uint8_t>(parsed) != nmeaChecksum(nmea_, star)) {
        return;
    }
    nmea_[star] = '\0';
    parseNmea(nmea_);
}

bool GpsParser::parseNmea(char* body) {
    char* fields[24];
    int count = splitFields(body, fields, 24);
    if (count < 1 || fields[0] == 0) {
        return false;
    }
    const char* type = fields[0];
    int len = static_cast<int>(std::strlen(type));
    bool gga = len >= 3 && std::strcmp(type + len - 3, "GGA") == 0;
    bool rmc = len >= 3 && std::strcmp(type + len - 3, "RMC") == 0;
    if (!gga && !rmc) {
        return false;
    }

    GpsFix fix;
    const char* lat_s = 0;
    const char* ns = 0;
    const char* lon_s = 0;
    const char* ew = 0;
    if (gga) {
        if (count < 10) {
            return false;
        }
        lat_s = fields[2];
        ns = fields[3];
        lon_s = fields[4];
        ew = fields[5];
        fix.quality = std::atoi(fields[6]);
        fix.satellites = std::atoi(fields[7]);
        fix.alt_m = static_cast<float>(std::atof(fields[9]));
        fix.valid = fix.quality > 0;
    } else {
        if (count < 8) {
            return false;
        }
        bool active = fields[2][0] == 'A';
        lat_s = fields[3];
        ns = fields[4];
        lon_s = fields[5];
        ew = fields[6];
        fix.speed_mps = static_cast<float>(std::atof(fields[7]) * 0.514444);
        if (count > 8 && fields[8][0] != '\0') {
            fix.course_deg = static_cast<float>(std::atof(fields[8]));
            fix.has_course = true;
        }
        fix.quality = active ? 1 : 0;
        fix.valid = active;
    }

    double lat = 0.0;
    double lon = 0.0;
    if (!parseDm(lat_s, lat) || !parseDm(lon_s, lon) || !applyHemisphere(lat, ns, 'N', 'S') ||
        !applyHemisphere(lon, ew, 'E', 'W')) {
        return false;
    }
    fix.lat_deg = lat;
    fix.lon_deg = lon;
    fix.from_ubx = false;
    fix_ = fix;
    have_fix_ = true;
    return true;
}

void GpsParser::finishUbx() {
    if (ubx_class_ == 0x01 && ubx_id_ == 0x07) {
        parseUbxNavPvt(ubx_payload_, ubx_len_);
    }
}

bool GpsParser::parseUbxNavPvt(const uint8_t* payload, int length) {
    if (length < 92) {
        return false;
    }
    GpsFix fix;
    fix.from_ubx = true;
    int fix_type = payload[20];
    uint8_t flags = payload[21];
    fix.satellites = payload[23];
    fix.quality = fix_type;
    int32_t lon = static_cast<int32_t>(readU32(payload + 24));
    int32_t lat = static_cast<int32_t>(readU32(payload + 28));
    int32_t hmsl = static_cast<int32_t>(readU32(payload + 36));
    int32_t vel_n = static_cast<int32_t>(readU32(payload + 48));
    int32_t vel_e = static_cast<int32_t>(readU32(payload + 52));
    fix.lat_deg = static_cast<double>(lat) * 1e-7;
    fix.lon_deg = static_cast<double>(lon) * 1e-7;
    fix.alt_m = static_cast<float>(hmsl) / 1000.f;
    float vn = static_cast<float>(vel_n) / 1000.f;
    float ve = static_cast<float>(vel_e) / 1000.f;
    fix.speed_mps = std::sqrt(vn * vn + ve * ve);
    fix.valid = fix_type >= 3 && (flags & 0x01) != 0;
    fix_ = fix;
    have_fix_ = true;
    return true;
}

}  // namespace fc
