#include "core/Config.h"

#include "core/IniFile.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

namespace fs = std::filesystem;

namespace sgs {

namespace {

bool toDouble(const std::string& text, double& out) {
    try {
        std::size_t consumed = 0;
        const double value = std::stod(text, &consumed);
        if (consumed != text.size() || !std::isfinite(value)) {
            return false;
        }
        out = value;
        return true;
    } catch (...) {
        return false;
    }
}

bool toInt(const std::string& text, int& out) {
    try {
        std::size_t consumed = 0;
        const long value = std::stol(text, &consumed);
        if (consumed != text.size() || value < -1000000L || value > 1000000L) {
            return false;
        }
        out = static_cast<int>(value);
        return true;
    } catch (...) {
        return false;
    }
}

bool toBool(const std::string& text, bool fallback) {
    const std::string value = toLowerAscii(trim(text));
    if (value == "1" || value == "true" || value == "yes" || value == "on") {
        return true;
    }
    if (value == "0" || value == "false" || value == "no" || value == "off") {
        return false;
    }
    return fallback;
}

bool parseLatLon(const std::string& text, RoutePoint& out) {
    const std::size_t comma = text.find(',');
    if (comma == std::string::npos) {
        return false;
    }
    double lat = 0.0;
    double lon = 0.0;
    if (!toDouble(trim(text.substr(0, comma)), lat) ||
        !toDouble(trim(text.substr(comma + 1)), lon)) {
        return false;
    }
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
        return false;
    }
    out.lat = lat;
    out.lon = lon;
    return true;
}

RouteDirection parseRouteDirection(const std::string& text) {
    const std::string value = toLowerAscii(trim(text));
    if (value == "forward" || value == "fwd" || value == "1") {
        return RouteDirection::Forward;
    }
    if (value == "reverse" || value == "rev" || value == "backward" || value == "-1") {
        return RouteDirection::Reverse;
    }
    return RouteDirection::Auto;
}

bool readDouble(const IniSection& section, const std::string& key, double fallback,
                double& out, std::string& error, const std::string& context) {
    const IniEntry* entry = section.find(key);
    if (!entry) {
        out = fallback;
        return true;
    }
    if (!toDouble(entry->value, out)) {
        error = context + ": invalid number for '" + key + "': " + entry->value;
        return false;
    }
    return true;
}

bool readInt(const IniSection& section, const std::string& key, int fallback,
             int& out, std::string& error, const std::string& context) {
    const IniEntry* entry = section.find(key);
    if (!entry) {
        out = fallback;
        return true;
    }
    if (!toInt(entry->value, out)) {
        error = context + ": invalid integer for '" + key + "': " + entry->value;
        return false;
    }
    return true;
}

bool readBool(const IniSection& section, const std::string& key, bool fallback, bool& out) {
    const IniEntry* entry = section.find(key);
    out = entry ? toBool(entry->value, fallback) : fallback;
    return true;
}

std::string readString(const IniSection& section, const std::string& key,
                       const std::string& fallback) {
    const IniEntry* entry = section.find(key);
    return entry ? entry->value : fallback;
}

bool readPoint(const IniSection& section, const std::string& compactKey,
               const std::string& latKey, const std::string& lonKey,
               RoutePoint& out, std::string& error, const std::string& context) {
    const IniEntry* compact = section.find(compactKey);
    if (compact) {
        if (!parseLatLon(compact->value, out)) {
            error = context + ": invalid '" + compactKey + "' value: " + compact->value +
                    " (expected lat,lon)";
            return false;
        }
        return true;
    }

    const IniEntry* latEntry = section.find(latKey);
    const IniEntry* lonEntry = section.find(lonKey);
    if (!latEntry && !lonEntry) {
        error = context + ": missing '" + compactKey + "' (or " + latKey + "/" + lonKey + ")";
        return false;
    }
    if (!latEntry || !lonEntry) {
        error = context + ": both '" + latKey + "' and '" + lonKey + "' are required";
        return false;
    }

    double lat = 0.0;
    double lon = 0.0;
    if (!toDouble(latEntry->value, lat) || !toDouble(lonEntry->value, lon)) {
        error = context + ": invalid latitude/longitude";
        return false;
    }
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
        error = context + ": latitude/longitude out of range";
        return false;
    }
    out.lat = lat;
    out.lon = lon;
    return true;
}

void appendRoutePoints(const IniSection& section, std::vector<RoutePoint>& points,
                       std::string& error, const std::string& context) {
    for (const auto& entry : section.entries) {
        if (entry.key != "point") {
            continue;
        }
        RoutePoint point;
        if (!parseLatLon(entry.value, point)) {
            error = context + ": invalid route point '" + entry.value +
                    "' (expected lat,lon)";
            return;
        }
        points.push_back(point);
    }
}

} // namespace

bool parseConfigFile(const std::string& path, SceneryConfig& out, std::string& error) {
    error.clear();
    IniFile ini;
    std::string iniError;
    if (!ini.load(path, iniError)) {
        error = iniError;
        return false;
    }

    SceneryConfig config;
    config.sourcePath =
        fs::absolute(fs::u8path(path)).lexically_normal().u8string();

    const IniSection* scenery = ini.findSection("scenery");
    if (scenery) {
        config.name = readString(*scenery, "name", "");
        config.icao = readString(*scenery, "icao", "");
        double radius = 8000.0;
        if (!readDouble(*scenery, "activation_radius", 8000.0, radius, error, "scenery")) {
            return false;
        }
        if (radius < 50.0) {
            radius = 50.0;
        }
        config.activationRadiusM = static_cast<float>(radius);

        const IniEntry* anchor = scenery->find("anchor");
        if (anchor) {
            if (!parseLatLon(anchor->value, config.anchor)) {
                error = "scenery: invalid anchor '" + anchor->value + "' (expected lat,lon)";
                return false;
            }
            config.hasAnchor = true;
        } else if (scenery->find("lat") || scenery->find("lon")) {
            RoutePoint point;
            if (!readPoint(*scenery, "anchor", "lat", "lon", point, error, "scenery")) {
                return false;
            }
            config.anchor = point;
            config.hasAnchor = true;
        }
    }

    for (const auto& section : ini.sections()) {
        if (section.name.rfind("traffic:", 0) == 0) {
            const std::string name = section.name.substr(8);
            if (name.empty()) {
                error = "Empty traffic route name in section [" + section.name + "]";
                return false;
            }

            TrafficRoute route;
            route.name = name;
            const std::string type =
                toLowerAscii(trim(readString(section, "type", "loop")));
            route.loop = type != "path" && type != "open";

            appendRoutePoints(section, route.points, error, "traffic:" + name);
            if (!error.empty()) {
                return false;
            }
            if (route.points.size() < 2) {
                error = "traffic:" + name + ": needs at least two point entries";
                return false;
            }

            double speed = 4.0;
            if (!readDouble(section, "speed", 4.0, speed, error, "traffic:" + name)) {
                return false;
            }
            route.speed = static_cast<float>(std::max(0.1, speed));

            config.trafficRoutes.push_back(std::move(route));
            continue;
        }

        if (section.name.rfind("service:", 0) != 0) {
            continue;
        }
        const std::string id = section.name.substr(8);
        if (id.empty()) {
            error = "Empty service id in section [" + section.name + "]";
            return false;
        }

        ServiceConfig service;
        service.id = id;
        service.label = readString(section, "label", id);
        readBool(section, "enabled", true, service.enabled);

        const std::string context = "service:" + id;
        if (!readPoint(section, "base", "base_lat", "base_lon", service.base, error, context)) {
            return false;
        }
        if (!readPoint(section, "stand", "stand_lat", "stand_lon", service.stand, error, context)) {
            return false;
        }

        int vehicleCount = 1;
        if (!readInt(section, "vehicle_count", 1, vehicleCount, error, context)) {
            return false;
        }
        service.vehicleCount = std::max(1, std::min(16, vehicleCount));

        double number = 0.0;
        if (!readDouble(section, "base_heading", 0.0, number, error, context)) {
            return false;
        }
        service.baseHeading = static_cast<float>(number);

        if (!readDouble(section, "stand_heading", 0.0, number, error, context)) {
            return false;
        }
        service.standHeading = static_cast<float>(number);

        readBool(section, "use_aircraft_position", true, service.useAircraftPosition);

        if (!readDouble(section, "service_offset_right", 8.0, number, error, context)) {
            return false;
        }
        service.serviceOffsetRight = static_cast<float>(number);

        if (!readDouble(section, "service_offset_aft", 4.0, number, error, context)) {
            return false;
        }
        service.serviceOffsetAft = static_cast<float>(number);

        if (!readDouble(section, "service_heading_offset", 0.0, number, error, context)) {
            return false;
        }
        service.serviceHeadingOffset = static_cast<float>(number);

        if (!readDouble(section, "approach_distance", 8.0, number, error, context)) {
            return false;
        }
        service.approachDistance =
            static_cast<float>(std::max(0.0, std::min(50.0, number)));

        if (!readDouble(section, "maneuver_distance", 24.0, number, error, context)) {
            return false;
        }
        service.maneuverDistance =
            static_cast<float>(std::max(0.0, std::min(200.0, number)));

        if (!readDouble(section, "maneuver_radius", 8.0, number, error, context)) {
            return false;
        }
        service.maneuverRadius =
            static_cast<float>(std::max(2.0, std::min(30.0, number)));

        // Car-simulator kinematic effects (visual + computed steering/FFB).
        readBool(section, "dynamics", true, service.dynamics.enabled);
        readBool(section, "physics", false, service.dynamics.physics);
        const auto readDyn = [&](const std::string& key, double fallback,
                                 float& target, double lo, double hi) -> bool {
            if (!readDouble(section, key, fallback, number, error, context)) {
                return false;
            }
            target = static_cast<float>(std::max(lo, std::min(hi, number)));
            return true;
        };
        if (!readDyn("slip_angle_factor", 0.35, service.dynamics.slipAngleFactor, 0.0, 1.0) ||
            !readDyn("max_slip_angle", 12.0, service.dynamics.maxSlipAngleDeg, 0.0, 45.0) ||
            !readDyn("weight_transfer", 1.0, service.dynamics.weightTransfer, 0.0, 3.0) ||
            !readDyn("pitch_per_accel", 0.35, service.dynamics.pitchPerAccel, 0.0, 2.0) ||
            !readDyn("roll_per_accel", 0.45, service.dynamics.rollPerAccel, 0.0, 2.0) ||
            !readDyn("max_pitch", 3.0, service.dynamics.maxPitchDeg, 0.0, 15.0) ||
            !readDyn("max_roll", 4.0, service.dynamics.maxRollDeg, 0.0, 15.0) ||
            !readDyn("steering_ratio", 14.0, service.dynamics.steeringRatio, 1.0, 40.0) ||
            !readDyn("max_wheel_angle", 32.0, service.dynamics.maxWheelAngleDeg, 5.0, 60.0) ||
            !readDyn("wheelbase", 3.5, service.dynamics.wheelbaseMeters, 1.0, 10.0) ||
            !readDyn("ffb_gain", 1.0, service.dynamics.ffbGain, 0.0, 3.0)) {
            return false;
        }

        service.trafficRoute = trim(readString(section, "traffic_route", ""));
        service.routeToCargo = trim(readString(section, "route_to_cargo", ""));
        service.routeToStand = trim(readString(section, "route_to_stand", ""));
        service.routeReturn = trim(readString(section, "route_return", ""));
        service.routeAmbient = trim(readString(section, "route_ambient", ""));
        service.routeDirection =
            parseRouteDirection(readString(section, "route_direction", "auto"));

        if (!readDouble(section, "loading_time", 20.0, number, error, context)) {
            return false;
        }
        service.loadingTime = std::max(0.0f, static_cast<float>(number));

        if (!readDouble(section, "service_time", 45.0, number, error, context)) {
            return false;
        }
        service.serviceTime = std::max(0.0f, static_cast<float>(number));

        if (!readDouble(section, "cooldown", 10.0, number, error, context)) {
            return false;
        }
        service.cooldownTime = std::max(0.0f, static_cast<float>(number));

        if (!readDouble(section, "travel_speed", 6.0, number, error, context)) {
            return false;
        }
        service.travelSpeed = static_cast<float>(std::max(0.5, number));

        if (!readDouble(section, "ambient_speed", 4.0, number, error, context)) {
            return false;
        }
        service.ambientSpeed = static_cast<float>(std::max(0.5, number));

        if (!readDouble(section, "model_heading_offset", 0.0, number, error, context)) {
            return false;
        }
        service.modelHeadingOffset = static_cast<float>(number);
        service.model = readString(section, "model", "assets/vehicles/cargo_truck.obj");

        // Ambient route: prefer a named traffic lane (resolved after all
        // sections are parsed), then [route:<id>], then point entries inside
        // the service section itself.
        if (const IniSection* route = ini.findSection("route:" + id)) {
            appendRoutePoints(*route, service.ambientRoute, error, "route:" + id);
            if (!error.empty()) {
                return false;
            }
            if (!readDouble(*route, "speed", service.ambientSpeed, number, error,
                            "route:" + id)) {
                return false;
            }
            service.ambientSpeed = static_cast<float>(std::max(0.5, number));
        } else {
            appendRoutePoints(section, service.ambientRoute, error, context);
            if (!error.empty()) {
                return false;
            }
        }

        config.services.push_back(std::move(service));
    }

    if (config.services.empty()) {
        error = "No [service:<id>] sections found";
        return false;
    }

    // Resolve named ambient lanes now that every [traffic:*] section is known.
    for (ServiceConfig& service : config.services) {
        const std::string& laneName = !service.routeAmbient.empty()
                                          ? service.routeAmbient
                                          : service.trafficRoute;
        if (!laneName.empty()) {
            if (const TrafficRoute* lane = config.findTrafficRoute(laneName)) {
                if (lane->points.size() >= 2) {
                    service.ambientRoute = lane->points;
                    if (lane->speed > 0.0f) {
                        service.ambientSpeed = lane->speed;
                    }
                }
            }
        }
        if (service.ambientRoute.empty()) {
            service.ambientRoute.push_back(service.base);
        }
    }

    if (!config.hasAnchor) {
        config.anchor = config.services.front().base;
        config.hasAnchor = true;
    }
    if (config.name.empty()) {
        config.name = config.icao.empty() ? "SGS Scenery" : config.icao;
    }
    if (config.icao.empty()) {
        config.icao = config.name;
    }

    out = std::move(config);
    return true;
}

std::vector<std::string> findConfigFiles(const std::string& pluginRoot,
                                         const std::string& systemPath) {
    std::vector<std::string> files;
    std::set<std::string> seen;

    const auto addCandidate = [&](const fs::path& candidate) {
        std::error_code ec;
        if (!fs::is_regular_file(candidate, ec)) {
            return;
        }
        const std::string absolute =
            fs::absolute(candidate, ec).lexically_normal().u8string();
        const std::string key = toLowerAscii(absolute);
        if (seen.insert(key).second) {
            files.push_back(absolute);
        }
    };

    // Developer configs shipped with the plugin.
    const fs::path devRoot = fs::u8path(pluginRoot) / "configs";
    std::error_code ec;
    if (fs::is_directory(devRoot, ec)) {
        for (fs::recursive_directory_iterator it(
                 devRoot, fs::directory_options::skip_permission_denied, ec),
             end;
             it != end; it.increment(ec)) {
            if (ec) {
                ec.clear();
                continue;
            }
            if (it->is_regular_file(ec) &&
                toLowerAscii(it->path().filename().string()) == "groundservice.ini") {
                addCandidate(it->path());
            }
        }
    }

    // Active scenery packs, in scenery_packs.ini order.
    const fs::path packsPath =
        fs::u8path(systemPath) / "Custom Scenery" / "scenery_packs.ini";
    std::ifstream packs(packsPath);
    if (packs) {
        std::string line;
        while (std::getline(packs, line)) {
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            line = trim(line);
            if (line.rfind("SCENERY_PACK_DISABLED", 0) == 0) {
                continue;
            }
            if (line.rfind("SCENERY_PACK ", 0) != 0) {
                continue;
            }

            const std::string value = trim(line.substr(13));
            if (value.empty()) {
                continue;
            }

            fs::path packPath = fs::u8path(value);
            if (packPath.is_relative()) {
                packPath = fs::u8path(systemPath) / packPath;
            }
            addCandidate(packPath / "groundservice" / "groundservice.ini");
            addCandidate(packPath / "GroundService" / "groundservice.ini");
        }
    }

    return files;
}

ConfigLoadResult loadConfigs(const std::string& pluginRoot,
                             const std::string& systemPath) {
    ConfigLoadResult result;
    for (const std::string& file : findConfigFiles(pluginRoot, systemPath)) {
        SceneryConfig config;
        std::string error;
        if (parseConfigFile(file, config, error)) {
            result.configs.push_back(std::move(config));
        } else {
            result.errors.push_back(file + ": " + error);
        }
    }
    return result;
}

} // namespace sgs
