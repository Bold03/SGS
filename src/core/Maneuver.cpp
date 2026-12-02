#include "core/Maneuver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sgs {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kMetersPerDegLat = 111132.0;

struct Vec2 {
    double x = 0.0; // east
    double y = 0.0; // north
};

Vec2 operator+(const Vec2& a, const Vec2& b) { return Vec2{a.x + b.x, a.y + b.y}; }
Vec2 operator-(const Vec2& a, const Vec2& b) { return Vec2{a.x - b.x, a.y - b.y}; }
Vec2 operator*(const Vec2& v, double scale) { return Vec2{v.x * scale, v.y * scale}; }

double length(const Vec2& v) { return std::hypot(v.x, v.y); }

Vec2 unit(const Vec2& v) {
    const double len = length(v);
    if (len < 1e-12) {
        return Vec2{};
    }
    return Vec2{v.x / len, v.y / len};
}

// Counter-clockwise (left) and clockwise (right) normals in the east/north
// plane.
Vec2 leftNormal(const Vec2& v) { return Vec2{-v.y, v.x}; }
Vec2 rightNormal(const Vec2& v) { return Vec2{v.y, -v.x}; }

double angleOf(const Vec2& v) { return std::atan2(v.y, v.x); }

double normTwoPi(double angle) {
    double result = std::fmod(angle, kTwoPi);
    if (result < 0.0) {
        result += kTwoPi;
    }
    return result;
}

double ccwFromTo(double from, double to) { return normTwoPi(to - from); }
double cwFromTo(double from, double to) { return normTwoPi(from - to); }

Vec2 direction(double phi) { return Vec2{std::cos(phi), std::sin(phi)}; }

double metersPerDegLon(double latitudeDeg) {
    return 111320.0 * std::cos(latitudeDeg * kDegToRad);
}

Vec2 toLocal(const RoutePoint& origin, const RoutePoint& point) {
    const double mplon = metersPerDegLon(origin.lat);
    return Vec2{(point.lon - origin.lon) * mplon,
                (point.lat - origin.lat) * kMetersPerDegLat};
}

RoutePoint toGeo(const RoutePoint& origin, const Vec2& local) {
    const double mplon = metersPerDegLon(origin.lat);
    RoutePoint result;
    result.lat = origin.lat + local.y / kMetersPerDegLat;
    result.lon = origin.lon +
                 (std::fabs(mplon) < 1.0 ? 0.0 : local.x / mplon);
    return result;
}

struct Candidate {
    bool valid = false;
    double cost = 0.0;
    double radius = 0.0;

    Vec2 c0;
    Vec2 c1;
    double startAngle = 0.0; // angle of the vehicle on the start circle
    double t0Angle = 0.0;    // angle of the tangent point on the start circle
    double t1Angle = 0.0;    // angle of the tangent point on the end circle
    double endAngle = 0.0;   // angle of the vehicle on the end circle
    double turn0 = 0.0;      // radians, always positive
    double turn1 = 0.0;
    bool startLeft = true;
    bool endLeft = true;
    Vec2 t0;
    Vec2 t1;
    double straight = 0.0;
};

Candidate invalidCandidate() { return Candidate{}; }

// Both arcs turn left, joined by an outer tangent.
Candidate makeLsl(const Vec2& p0, double phi0, const Vec2& p1, double phi1,
                  double radius) {
    Candidate c;
    c.radius = radius;
    c.startLeft = true;
    c.endLeft = true;
    c.c0 = p0 + leftNormal(direction(phi0)) * radius;
    c.c1 = p1 + leftNormal(direction(phi1)) * radius;

    const Vec2 d = c.c1 - c.c0;
    const double distance = length(d);
    if (distance < 1e-6) {
        return invalidCandidate();
    }
    const Vec2 u = unit(d);
    const Vec2 n = rightNormal(u);
    c.t0 = c.c0 + n * radius;
    c.t1 = c.c1 + n * radius;

    c.startAngle = angleOf(p0 - c.c0);
    c.t0Angle = angleOf(c.t0 - c.c0);
    c.t1Angle = angleOf(c.t1 - c.c1);
    c.endAngle = angleOf(p1 - c.c1);
    c.turn0 = ccwFromTo(c.startAngle, c.t0Angle);
    c.turn1 = ccwFromTo(c.t1Angle, c.endAngle);
    c.straight = distance;
    c.cost = radius * (c.turn0 + c.turn1) + c.straight;
    c.valid = true;
    return c;
}

// Both arcs turn right.
Candidate makeRsr(const Vec2& p0, double phi0, const Vec2& p1, double phi1,
                  double radius) {
    Candidate c;
    c.radius = radius;
    c.startLeft = false;
    c.endLeft = false;
    c.c0 = p0 + rightNormal(direction(phi0)) * radius;
    c.c1 = p1 + rightNormal(direction(phi1)) * radius;

    const Vec2 d = c.c1 - c.c0;
    const double distance = length(d);
    if (distance < 1e-6) {
        return invalidCandidate();
    }
    const Vec2 u = unit(d);
    const Vec2 n = leftNormal(u);
    c.t0 = c.c0 + n * radius;
    c.t1 = c.c1 + n * radius;

    c.startAngle = angleOf(p0 - c.c0);
    c.t0Angle = angleOf(c.t0 - c.c0);
    c.t1Angle = angleOf(c.t1 - c.c1);
    c.endAngle = angleOf(p1 - c.c1);
    c.turn0 = cwFromTo(c.startAngle, c.t0Angle);
    c.turn1 = cwFromTo(c.t1Angle, c.endAngle);
    c.straight = distance;
    c.cost = radius * (c.turn0 + c.turn1) + c.straight;
    c.valid = true;
    return c;
}

// Left start arc, right end arc, joined by an inner tangent.
Candidate makeLsr(const Vec2& p0, double phi0, const Vec2& p1, double phi1,
                  double radius) {
    Candidate c;
    c.radius = radius;
    c.startLeft = true;
    c.endLeft = false;
    c.c0 = p0 + leftNormal(direction(phi0)) * radius;
    c.c1 = p1 + rightNormal(direction(phi1)) * radius;

    const Vec2 d = c.c1 - c.c0;
    const double distance = length(d);
    if (distance < 2.0 * radius - 1e-6) {
        return invalidCandidate();
    }
    const double alpha = angleOf(d);
    const double gamma =
        std::asin(std::max(-1.0, std::min(1.0, 2.0 * radius / distance)));
    const double beta = alpha + gamma;
    const Vec2 n = rightNormal(direction(beta));
    c.t0 = c.c0 + n * radius;
    c.t1 = c.c1 - n * radius;

    c.startAngle = angleOf(p0 - c.c0);
    c.t0Angle = angleOf(c.t0 - c.c0);
    c.t1Angle = angleOf(c.t1 - c.c1);
    c.endAngle = angleOf(p1 - c.c1);
    c.turn0 = ccwFromTo(c.startAngle, c.t0Angle);
    c.turn1 = cwFromTo(c.t1Angle, c.endAngle);
    c.straight = length(c.t1 - c.t0);
    c.cost = radius * (c.turn0 + c.turn1) + c.straight;
    c.valid = true;
    return c;
}

// Right start arc, left end arc, joined by an inner tangent.
Candidate makeRsl(const Vec2& p0, double phi0, const Vec2& p1, double phi1,
                  double radius) {
    Candidate c;
    c.radius = radius;
    c.startLeft = false;
    c.endLeft = true;
    c.c0 = p0 + rightNormal(direction(phi0)) * radius;
    c.c1 = p1 + leftNormal(direction(phi1)) * radius;

    const Vec2 d = c.c1 - c.c0;
    const double distance = length(d);
    if (distance < 2.0 * radius - 1e-6) {
        return invalidCandidate();
    }
    const double alpha = angleOf(d);
    const double gamma =
        std::asin(std::max(-1.0, std::min(1.0, 2.0 * radius / distance)));
    const double beta = alpha - gamma;
    const Vec2 n = leftNormal(direction(beta));
    c.t0 = c.c0 + n * radius;
    c.t1 = c.c1 - n * radius;

    c.startAngle = angleOf(p0 - c.c0);
    c.t0Angle = angleOf(c.t0 - c.c0);
    c.t1Angle = angleOf(c.t1 - c.c1);
    c.endAngle = angleOf(p1 - c.c1);
    c.turn0 = cwFromTo(c.startAngle, c.t0Angle);
    c.turn1 = ccwFromTo(c.t1Angle, c.endAngle);
    c.straight = length(c.t1 - c.t0);
    c.cost = radius * (c.turn0 + c.turn1) + c.straight;
    c.valid = true;
    return c;
}

void sampleArc(const Vec2& center, double radius, double startAngle, double sweep,
               double step, std::vector<Vec2>& out) {
    if (std::fabs(sweep) < 1e-9 || radius <= 0.0) {
        return;
    }
    const double arcLength = std::fabs(sweep) * radius;
    const int steps = std::max(1, static_cast<int>(std::ceil(arcLength / step)));
    for (int i = 1; i <= steps; ++i) {
        const double angle = startAngle + sweep * (static_cast<double>(i) / steps);
        out.push_back(Vec2{center.x + radius * std::cos(angle),
                           center.y + radius * std::sin(angle)});
    }
}

void sampleStraight(const Vec2& from, const Vec2& to, double step,
                    std::vector<Vec2>& out) {
    const double distance = length(to - from);
    if (distance < 1e-9) {
        return;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(distance / step)));
    for (int i = 1; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        out.push_back(from + (to - from) * t);
    }
}

} // namespace

ManeuverPath dubinsPath(const RoutePoint& start, double startHeadingDeg,
                        const RoutePoint& end, double endHeadingDeg,
                        double radiusMeters, double stepMeters) {
    ManeuverPath result;
    if (!(radiusMeters > 0.5)) {
        radiusMeters = 8.0;
    }
    if (!(stepMeters > 0.2)) {
        stepMeters = 1.5;
    }

    const Vec2 p0 = toLocal(start, start);
    const Vec2 p1 = toLocal(start, end);
    const double phi0 = (90.0 - startHeadingDeg) * kDegToRad;
    const double phi1 = (90.0 - endHeadingDeg) * kDegToRad;

    Candidate candidates[4] = {
        makeLsl(p0, phi0, p1, phi1, radiusMeters),
        makeRsr(p0, phi0, p1, phi1, radiusMeters),
        makeLsr(p0, phi0, p1, phi1, radiusMeters),
        makeRsl(p0, phi0, p1, phi1, radiusMeters),
    };

    const Candidate* best = nullptr;
    for (const Candidate& candidate : candidates) {
        if (!candidate.valid || !std::isfinite(candidate.cost)) {
            continue;
        }
        if (!best || candidate.cost < best->cost) {
            best = &candidate;
        }
    }
    if (!best) {
        return result;
    }

    std::vector<Vec2> points;
    points.push_back(p0);

    const double startSweep = best->startLeft ? best->turn0 : -best->turn0;
    sampleArc(best->c0, best->radius, best->startAngle, startSweep, stepMeters,
              points);
    sampleStraight(best->t0, best->t1, stepMeters, points);
    const double endSweep = best->endLeft ? best->turn1 : -best->turn1;
    sampleArc(best->c1, best->radius, best->t1Angle, endSweep, stepMeters, points);

    // Force the exact end point so the vehicle parks precisely on the target.
    if (!points.empty()) {
        points.back() = p1;

        // Sampling an arc leaves the last chord half a step away from the
        // tangent. Pull the penultimate point onto the final heading so the
        // vehicle arrives already pointed the right way.
        if (points.size() >= 2) {
            Vec2& previous = points[points.size() - 2];
            const double chord = length(p1 - previous);
            if (chord > 1e-6) {
                previous = p1 - direction(phi1) * chord;
            }
        }
    }

    result.points.reserve(points.size());
    for (const Vec2& point : points) {
        result.points.push_back(toGeo(start, point));
    }
    result.length = best->cost;
    result.valid = result.points.size() >= 2;
    return result;
}

std::vector<RoutePoint> alignApproach(const std::vector<RoutePoint>& path,
                                      const RoutePoint& target, double targetHeadingDeg,
                                      double maneuverMeters, double radiusMeters,
                                      double stepMeters) {
    if (path.size() < 2 || !(maneuverMeters > 0.5)) {
        return path;
    }

    // Walk back along the path until there is enough room to turn around.
    std::size_t startIndex = path.size() - 1;
    double back = 0.0;
    while (startIndex > 0 && back < maneuverMeters) {
        back += distanceMeters(path[startIndex - 1].lat, path[startIndex - 1].lon,
                               path[startIndex].lat, path[startIndex].lon);
        --startIndex;
    }

    const RoutePoint& start = path[startIndex];
    if (distanceMeters(start.lat, start.lon, target.lat, target.lon) < 0.5) {
        return path;
    }

    double startHeading = 0.0;
    if (startIndex > 0) {
        const RoutePoint& previous = path[startIndex - 1];
        startHeading =
            bearingDegrees(previous.lat, previous.lon, start.lat, start.lon);
    } else {
        startHeading = bearingDegrees(start.lat, start.lon, path[1].lat, path[1].lon);
    }

    const ManeuverPath curve =
        dubinsPath(start, startHeading, target, targetHeadingDeg, radiusMeters,
                   stepMeters);
    if (!curve.valid || curve.points.size() < 2 || curve.length > 500.0) {
        return path;
    }

    std::vector<RoutePoint> result(path.begin(), path.begin() + startIndex + 1);
    result.reserve(result.size() + curve.points.size());
    for (std::size_t i = 1; i < curve.points.size(); ++i) {
        result.push_back(curve.points[i]);
    }
    return result;
}

} // namespace sgs
