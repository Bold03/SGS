#pragma once

#include "core/Geo.h"

#include <vector>

namespace sgs {

struct ManeuverPath {
    std::vector<RoutePoint> points;
    double length = 0.0;
    bool valid = false;
};

// A smooth curve from `start` (travelling on `startHeading`) to `end`
// (arriving on `endHeading`), made of circular arcs of at most
// `radiusMeters` and straight segments (a Dubins path). Use it for parking
// manoeuvres where the vehicle has to turn around instead of snapping its
// heading. Returns valid=false when no curve can be built.
ManeuverPath dubinsPath(const RoutePoint& start, double startHeadingDeg,
                        const RoutePoint& end, double endHeadingDeg,
                        double radiusMeters, double stepMeters = 1.5);

// Replace the tail of `path` with a smooth curve that arrives at `target` on
// `targetHeadingDeg`. The curve starts `maneuverMeters` back along the path, so
// a vehicle that approaches facing the wrong way gets room to turn around
// instead of stopping and snapping to the parking heading. Returns the path
// unchanged when no curve can be built.
std::vector<RoutePoint> alignApproach(const std::vector<RoutePoint>& path,
                                      const RoutePoint& target,
                                      double targetHeadingDeg, double maneuverMeters,
                                      double radiusMeters, double stepMeters = 1.5);

} // namespace sgs
