#include "core/Traffic.h"

#include "core/Geo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace sgs {

namespace {

constexpr double kDedupMeters = 0.2;

void appendUnique(std::vector<RoutePoint>& path, const RoutePoint& point) {
    if (path.empty()) {
        path.push_back(point);
        return;
    }
    const RoutePoint& last = path.back();
    if (distanceMeters(last.lat, last.lon, point.lat, point.lon) > kDedupMeters) {
        path.push_back(point);
    }
}

std::size_t nearestIndex(const std::vector<RoutePoint>& points, const RoutePoint& target) {
    std::size_t best = 0;
    double bestDistance = 1e30;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double distance =
            distanceMeters(points[i].lat, points[i].lon, target.lat, target.lon);
        if (distance < bestDistance) {
            bestDistance = distance;
            best = i;
        }
    }
    return best;
}

} // namespace

std::vector<RoutePoint> resampleRoute(const TrafficRoute& route, double spacingMeters) {
    std::vector<RoutePoint> dense;
    if (route.points.empty()) {
        return dense;
    }

    if (!(spacingMeters > 0.5)) {
        spacingMeters = 2.0;
    }

    dense.push_back(route.points.front());
    const std::size_t count = route.points.size();
    if (count < 2) {
        return dense;
    }

    const std::size_t segments = route.loop ? count : count - 1;
    for (std::size_t i = 0; i < segments; ++i) {
        const RoutePoint& a = route.points[i];
        const RoutePoint& b = route.points[(i + 1) % count];
        const double length = distanceMeters(a.lat, a.lon, b.lat, b.lon);
        if (length < 1e-6) {
            continue;
        }

        const int steps =
            std::max(1, static_cast<int>(std::ceil(length / spacingMeters)));
        for (int step = 1; step <= steps; ++step) {
            // The closing sample of a loop is the first point again.
            if (route.loop && i + 1 == count && step == steps) {
                continue;
            }
            const double fraction = static_cast<double>(step) / steps;
            RoutePoint point;
            point.lat = a.lat + (b.lat - a.lat) * fraction;
            point.lon = a.lon + (b.lon - a.lon) * fraction;
            dense.push_back(point);
        }
    }

    return dense;
}

std::vector<RoutePoint> buildLanePath(const TrafficRoute& route, const RoutePoint& start,
                                      const RoutePoint& target,
                                      RouteDirection direction) {
    std::vector<RoutePoint> result;
    appendUnique(result, start);

    const std::vector<RoutePoint> dense = resampleRoute(route);
    if (dense.empty()) {
        appendUnique(result, target);
        return result;
    }

    if (dense.size() == 1) {
        appendUnique(result, dense.front());
        appendUnique(result, target);
        return result;
    }

    const std::size_t n = dense.size();
    const std::size_t startIndex = nearestIndex(dense, start);
    const std::size_t targetIndex = nearestIndex(dense, target);

    std::vector<RoutePoint> lane;

    if (route.loop) {
        const std::size_t forwardSteps = (targetIndex + n - startIndex) % n;
        const std::size_t reverseSteps = (startIndex + n - targetIndex) % n;

        bool forward = true;
        if (direction == RouteDirection::Forward) {
            forward = true;
        } else if (direction == RouteDirection::Reverse) {
            forward = false;
        } else {
            forward = forwardSteps <= reverseSteps;
        }

        const std::size_t steps = forward ? forwardSteps : reverseSteps;
        lane.reserve(steps + 1);
        for (std::size_t step = 0; step <= steps; ++step) {
            const std::size_t index =
                forward ? (startIndex + step) % n
                        : (startIndex + n - (step % n)) % n;
            lane.push_back(dense[index]);
        }
    } else {
        bool forward = targetIndex >= startIndex;
        bool valid = true;

        if (direction == RouteDirection::Forward) {
            forward = true;
            valid = targetIndex >= startIndex;
        } else if (direction == RouteDirection::Reverse) {
            forward = false;
            valid = targetIndex <= startIndex;
        }

        if (!valid) {
            // The requested direction runs away from the target on a one-way
            // open lane, so drive the final leg directly.
            appendUnique(result, target);
            return result;
        }

        if (forward) {
            lane.reserve(targetIndex - startIndex + 1);
            for (std::size_t index = startIndex; index <= targetIndex; ++index) {
                lane.push_back(dense[index]);
            }
        } else {
            lane.reserve(startIndex - targetIndex + 1);
            for (std::size_t index = startIndex + 1; index-- > targetIndex;) {
                lane.push_back(dense[index]);
            }
        }
    }

    for (const RoutePoint& point : lane) {
        appendUnique(result, point);
    }
    appendUnique(result, target);

    return result;
}

double pathLengthMeters(const std::vector<RoutePoint>& path) {
    double total = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        total += distanceMeters(path[i - 1].lat, path[i - 1].lon, path[i].lat,
                                path[i].lon);
    }
    return total;
}

} // namespace sgs
