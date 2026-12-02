#pragma once

#include "core/Config.h"

#include <vector>

namespace sgs {

// Sample a lane into a dense polyline. Closed loops include the closing leg.
// The returned points are spaced approximately `spacingMeters` apart.
std::vector<RoutePoint> resampleRoute(const TrafficRoute& route,
                                      double spacingMeters = 3.0);

// Build a path from `start` to `target` using the lane:
//   start -> nearest lane point -> lane points -> nearest lane point -> target.
// The final leg is always driven individually (outside the lane).
// If the requested direction cannot reach the target along an open lane, the
// path falls back to a direct start -> target leg.
std::vector<RoutePoint> buildLanePath(const TrafficRoute& route, const RoutePoint& start,
                                      const RoutePoint& target,
                                      RouteDirection direction);

// Total length of a path in metres.
double pathLengthMeters(const std::vector<RoutePoint>& path);

} // namespace sgs
