#pragma once

namespace sgs {

// A latitude/longitude pair in decimal degrees (WGS-84).
struct RoutePoint {
    double lat = 0.0;
    double lon = 0.0;
};

// Great-circle distance in metres.
double distanceMeters(double lat1, double lon1, double lat2, double lon2);

// True bearing from point 1 to point 2, in degrees clockwise from north.
double bearingDegrees(double lat1, double lon1, double lat2, double lon2);

// Move from `from` towards `to` by at most `maxMeters`.
// Returns `to` when the step is long enough to arrive.
RoutePoint moveTowards(const RoutePoint& from, const RoutePoint& to, double maxMeters);

// Offset `origin` by `rightMeters` to starboard and `forwardMeters` along the
// given true heading (degrees clockwise from north). Negative values move to
// port / aft. Accurate enough for vehicle-sized offsets.
RoutePoint offsetPoint(const RoutePoint& origin, double headingDeg, double rightMeters,
                       double forwardMeters);

// Normalise an angle in degrees into [0, 360).
double normalizeHeading(double degrees);

// Rotate `current` towards `target` by at most `maxDeltaDegrees`.
double approachHeading(double current, double target, double maxDeltaDegrees);

} // namespace sgs
