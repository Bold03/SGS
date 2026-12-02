#pragma once

#include "core/Dynamics.h"
#include "core/Geo.h"

#include <string>
#include <vector>

namespace sgs {

// Travel direction along a named traffic lane.
enum class RouteDirection {
    Auto,
    Forward,
    Reverse,
};

// A named lane through the airport. Vehicles join it at the nearest point and
// leave it when they are close to their target.
struct TrafficRoute {
    std::string name;
    std::vector<RoutePoint> points;
    bool loop = true;
    float speed = 4.0f; // metres per second
};

// One callable ground-service type, for example cargo/baggage.
struct ServiceConfig {
    std::string id;          // "cargo"
    std::string label;       // "Cargo / Baggage"
    bool enabled = true;
    int vehicleCount = 1;

    // Where the vehicle waits / loads, and where it serves the aircraft.
    RoutePoint base;
    float baseHeading = 0.0f;
    RoutePoint stand;
    float standHeading = 0.0f;

    // When enabled, the service point is computed from the user aircraft's live
    // position and heading at CALL time, so vehicles park beside whichever
    // aircraft is actually on the apron. `stand` is the fallback when no
    // aircraft is available. Offsets are in metres; positive right = starboard,
    // positive aft = behind the aircraft.
    bool useAircraftPosition = true;
    float serviceOffsetRight = 8.0f;
    float serviceOffsetAft = 4.0f;
    float serviceHeadingOffset = 0.0f; // relative to the aircraft heading

    // Length of the straight final leg into base / the stand, aligned with the
    // parking heading. 0 disables the aligned approach.
    float approachDistance = 8.0f;

    // Final parking manoeuvre for the stand: the last `maneuverDistance`
    // metres are driven as a smooth curve ending on the parking heading. This
    // gives a vehicle that arrives facing the wrong way room to turn around
    // instead of stopping and rotating in place. 0 keeps the straight approach.
    float maneuverDistance = 24.0f;
    float maneuverRadius = 8.0f;

    // Car-simulator style kinematic effects: slip angle, weight transfer,
    // steering ratio, computed force-feedback torque (not sent to hardware).
    DynamicsConfig dynamics;

    // Named traffic lanes from [traffic:<name>] sections. The per-leg names
    // fall back to `trafficRoute`, then to a direct path. `routeAmbient` is the
    // lane driven while the vehicle is not called.
    std::string trafficRoute;
    std::string routeToCargo;
    std::string routeToStand;
    std::string routeReturn;
    std::string routeAmbient;
    RouteDirection routeDirection = RouteDirection::Auto;

    // Timing in seconds, speed in metres per second.
    float loadingTime = 20.0f;
    float serviceTime = 45.0f;
    float cooldownTime = 10.0f;
    float travelSpeed = 6.0f;
    float ambientSpeed = 4.0f;

    // Closed loop driven while the vehicle is not called. Empty means the
    // vehicle simply waits at base.
    std::vector<RoutePoint> ambientRoute;

    // Model path as written in the INI. Relative paths are resolved against
    // the config folder, then against the plugin folder.
    std::string model = "assets/vehicles/cargo_truck.obj";
    float modelHeadingOffset = 0.0f;
};

struct SceneryConfig {
    std::string name;
    std::string icao;
    std::string sourcePath; // absolute path to groundservice.ini

    // Used to decide whether this config belongs to the current airport.
    RoutePoint anchor;
    bool hasAnchor = false;
    float activationRadiusM = 8000.0f;

    std::vector<ServiceConfig> services;
    std::vector<TrafficRoute> trafficRoutes;

    const TrafficRoute* findTrafficRoute(const std::string& name) const {
        for (const TrafficRoute& route : trafficRoutes) {
            if (route.name == name) {
                return &route;
            }
        }
        return nullptr;
    }
};

struct ConfigLoadResult {
    std::vector<SceneryConfig> configs;
    std::vector<std::string> errors;
};

// Parse one groundservice.ini. Returns false and fills `error` on failure.
bool parseConfigFile(const std::string& path, SceneryConfig& out, std::string& error);

// Find dev configs under <pluginRoot>/configs and active scenery configs from
// Custom Scenery/scenery_packs.ini. Paths are absolute and de-duplicated.
std::vector<std::string> findConfigFiles(const std::string& pluginRoot,
                                         const std::string& systemPath);

// Parse every config returned by findConfigFiles. Bad files are reported in
// ConfigLoadResult::errors instead of aborting the whole load.
ConfigLoadResult loadConfigs(const std::string& pluginRoot,
                             const std::string& systemPath);

} // namespace sgs
