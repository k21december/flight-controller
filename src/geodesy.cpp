#include "fc/geodesy.hpp"

namespace fc {

namespace {
constexpr double kEarthRadiusM = 6378137.0;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
}  // namespace

Ned llaToNed(const Lla& point, const Lla& origin) {
    double d_north = (point.lat_deg - origin.lat_deg) * kDegToRad * kEarthRadiusM;
    double d_east = (point.lon_deg - origin.lon_deg) * kDegToRad * kEarthRadiusM *
                    std::cos(origin.lat_deg * kDegToRad);
    double d_down = -(static_cast<double>(point.alt_m) - static_cast<double>(origin.alt_m));
    return Ned(static_cast<float>(d_north), static_cast<float>(d_east), static_cast<float>(d_down));
}

Lla nedToLla(const Ned& point, const Lla& origin) {
    double lat = origin.lat_deg + (static_cast<double>(point.n) / kEarthRadiusM) * kRadToDeg;
    double cos_lat = std::cos(origin.lat_deg * kDegToRad);
    if (std::fabs(cos_lat) < 1e-6) {
        cos_lat = cos_lat < 0.0 ? -1e-6 : 1e-6;
    }
    double lon = origin.lon_deg +
                 (static_cast<double>(point.e) / (kEarthRadiusM * cos_lat)) * kRadToDeg;
    float alt = origin.alt_m - point.d;
    return Lla(lat, lon, alt);
}

}  // namespace fc
