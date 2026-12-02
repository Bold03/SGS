#include "core/Geo.h"

#include <algorithm>
#include <cmath>

namespace sgs {

namespace {

constexpr double kEarthRadiusM = 6371000.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

} // namespace

double distanceMeters(double lat1, double lon1, double lat2, double lon2) {
    const double dLat = (lat2 - lat1) * kDegToRad;
    const double dLon = (lon2 - lon1) * kDegToRad;
    const double a = std::sin(dLat * 0.5) * std::sin(dLat * 0.5) +
                     std::cos(lat1 * kDegToRad) * std::cos(lat2 * kDegToRad) *
                         std::sin(dLon * 0.5) * std::sin(dLon * 0.5);
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
    return kEarthRadiusM * c;
}

double bearingDegrees(double lat1, double lon1, double lat2, double lon2) {
    const double phi1 = lat1 * kDegToRad;
    const double phi2 = lat2 * kDegToRad;
    const double dLon = (lon2 - lon1) * kDegToRad;
    const double y = std::sin(dLon) * std::cos(phi2);
    const double x = std::cos(phi1) * std::sin(phi2) -
                     std::sin(phi1) * std::cos(phi2) * std::cos(dLon);
    return normalizeHeading(std::atan2(y, x) * kRadToDeg);
}

RoutePoint moveTowards(const RoutePoint& from, const RoutePoint& to, double maxMeters) {
    if (maxMeters <= 0.0) {
        return from;
    }
    const double total = distanceMeters(from.lat, from.lon, to.lat, to.lon);
    if (total <= maxMeters || total < 1e-6) {
        return to;
    }
    const double fraction = maxMeters / total;
    RoutePoint result;
    result.lat = from.lat + (to.lat - from.lat) * fraction;
    result.lon = from.lon + (to.lon - from.lon) * fraction;
    return result;
}

RoutePoint offsetPoint(const RoutePoint& origin, double headingDeg, double rightMeters,
                       double forwardMeters) {
    const double heading = headingDeg * kDegToRad;
    // Right of the heading is heading + 90 degrees.
    const double east = rightMeters * std::cos(heading) + forwardMeters * std::sin(heading);
    const double north = -rightMeters * std::sin(heading) + forwardMeters * std::cos(heading);

    constexpr double kMetersPerDegLat = 111132.0;
    const double metersPerDegLon = 111320.0 * std::cos(origin.lat * kDegToRad);

    RoutePoint result;
    result.lat = origin.lat + north / kMetersPerDegLat;
    result.lon = origin.lon +
                 (std::fabs(metersPerDegLon) < 1.0 ? 0.0 : east / metersPerDegLon);
    return result;
}

double normalizeHeading(double degrees) {
    double result = std::fmod(degrees, 360.0);
    if (result < 0.0) {
        result += 360.0;
    }
    return result;
}

double approachHeading(double current, double target, double maxDeltaDegrees) {
    if (maxDeltaDegrees <= 0.0) {
        return normalizeHeading(current);
    }
    current = normalizeHeading(current);
    target = normalizeHeading(target);
    double delta = target - current;
    if (delta > 180.0) {
        delta -= 360.0;
    } else if (delta < -180.0) {
        delta += 360.0;
    }
    if (std::fabs(delta) <= maxDeltaDegrees) {
        return target;
    }
    return normalizeHeading(current + (delta > 0.0 ? maxDeltaDegrees : -maxDeltaDegrees));
}

} // namespace sgs
