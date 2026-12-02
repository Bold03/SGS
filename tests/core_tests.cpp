#include "core/Config.h"
#include "core/Geo.h"
#include "core/IniFile.h"
#include "core/Dynamics.h"
#include "core/KinematicBicycle.h"
#include "core/Maneuver.h"
#include "core/Traffic.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace fs = std::filesystem;

namespace {

int gFailures = 0;

#define CHECK(condition)                                                           \
    do {                                                                           \
        if (!(condition)) {                                                        \
            std::cerr << "FAIL " << __FILE__ << ':' << __LINE__ << ": "            \
                      << #condition << '\n';                                       \
            ++gFailures;                                                           \
        }                                                                          \
    } while (false)

#define CHECK_NEAR(actual, expected, tolerance)                                    \
    do {                                                                           \
        const double checkActual = static_cast<double>(actual);                    \
        const double checkExpected = static_cast<double>(expected);                \
        if (std::fabs(checkActual - checkExpected) > (tolerance)) {                \
            std::cerr << "FAIL " << __FILE__ << ':' << __LINE__ << ": expected "   \
                      << checkExpected << ", got " << checkActual << '\n';         \
            ++gFailures;                                                           \
        }                                                                          \
    } while (false)

const char* kValidConfig = R"ini(
; SGS test scenery
[scenery]
name = WAFO
icao = WAFO
anchor = -2.203148085, 121.664925159
activation_radius = 5000

[service:cargo]
enabled = 1
label = Cargo / Baggage
vehicle_count = 2
base = -2.20360, 121.66490
base_heading = 90
stand = -2.20290, 121.66510
stand_heading = 270
use_aircraft_position = 1
service_offset_right = 9
service_offset_aft = 3
service_heading_offset = 15
approach_distance = 11
maneuver_distance = 20
maneuver_radius = 7
dynamics = 1
slip_angle_factor = 0.4
weight_transfer = 1.2
steering_ratio = 16
ffb_gain = 0.8
loading_time = 20
service_time = 45
cooldown = 15
travel_speed = 6.5
ambient_speed = 4.5
model = assets/vehicles/cargo_truck.obj
model_heading_offset = 0

[route:cargo]
point = -2.20360, 121.66490
point = -2.20360, 121.66530
point = -2.20320, 121.66530
speed = 4.5
)ini";

void writeFile(const fs::path& path, const std::string& contents) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << contents;
}

void testIniFile(const fs::path& temp) {
    const fs::path path = temp / "ini_test.ini";
    writeFile(path, "\xEF\xBB\xBF; comment\n"
                    "[SCENERY]\n"
                    "Name = WAFO ; inline comment\n"
                    "point = 1,2\n"
                    "point = 3,4\n"
                    "  quoted = \"a ; b\"  \n");

    sgs::IniFile ini;
    std::string error;
    CHECK(ini.load(path.u8string(), error));
    CHECK(error.empty());
    CHECK(ini.get("scenery", "name") == "WAFO");
    CHECK(ini.get("Scenery", "NAME") == "WAFO");
    const auto points = ini.getAll("scenery", "point");
    CHECK(points.size() == 2);
    CHECK(points[0] == "1,2");
    CHECK(points[1] == "3,4");
    CHECK(ini.get("scenery", "quoted") == "\"a ; b\"");

    const fs::path malformed = temp / "malformed.ini";
    writeFile(malformed, "[scenery\nname = x\n");
    sgs::IniFile bad;
    CHECK(!bad.load(malformed.u8string(), error));
    CHECK(!error.empty());
}

void testGeo() {
    CHECK_NEAR(sgs::distanceMeters(0.0, 0.0, 0.0, 0.001), 111.19, 0.5);
    CHECK_NEAR(sgs::bearingDegrees(0.0, 0.0, 1.0, 0.0), 0.0, 0.01);
    CHECK_NEAR(sgs::bearingDegrees(0.0, 0.0, 0.0, 1.0), 90.0, 0.01);

    const sgs::RoutePoint from{0.0, 0.0};
    const sgs::RoutePoint to{0.0, 0.002};
    const sgs::RoutePoint half = sgs::moveTowards(from, to, 111.19);
    CHECK_NEAR(half.lon, 0.001, 0.00002);

    CHECK_NEAR(sgs::approachHeading(350.0, 10.0, 5.0), 355.0, 0.01);
    CHECK_NEAR(sgs::approachHeading(10.0, 350.0, 5.0), 5.0, 0.01);
    CHECK_NEAR(sgs::normalizeHeading(-10.0), 350.0, 0.01);

    const sgs::RoutePoint origin{0.0, 0.0};
    const sgs::RoutePoint right = sgs::offsetPoint(origin, 0.0, 8.0, 0.0);
    CHECK_NEAR(right.lat, 0.0, 1e-9);
    CHECK_NEAR(right.lon, 8.0 / 111320.0, 1e-9);

    const sgs::RoutePoint ahead = sgs::offsetPoint(origin, 0.0, 0.0, 10.0);
    CHECK_NEAR(ahead.lat, 10.0 / 111132.0, 1e-9);
    CHECK_NEAR(ahead.lon, 0.0, 1e-9);

    const sgs::RoutePoint behind = sgs::offsetPoint(origin, 0.0, 0.0, -10.0);
    CHECK_NEAR(behind.lat, -10.0 / 111132.0, 1e-9);

    const sgs::RoutePoint headingEast = sgs::offsetPoint(origin, 90.0, 8.0, 0.0);
    CHECK_NEAR(headingEast.lat, -8.0 / 111132.0, 1e-9);
    CHECK_NEAR(headingEast.lon, 0.0, 1e-9);
}

void testConfig(const fs::path& temp) {
    const fs::path path = temp / "groundservice.ini";
    writeFile(path, kValidConfig);

    sgs::SceneryConfig config;
    std::string error;
    CHECK(sgs::parseConfigFile(path.u8string(), config, error));
    CHECK(error.empty());

    CHECK(config.name == "WAFO");
    CHECK(config.icao == "WAFO");
    CHECK(config.hasAnchor);
    CHECK_NEAR(config.anchor.lat, -2.203148085, 1e-9);
    CHECK_NEAR(config.anchor.lon, 121.664925159, 1e-9);
    CHECK_NEAR(config.activationRadiusM, 5000.0, 0.01);

    CHECK(config.services.size() == 1);
    const sgs::ServiceConfig& cargo = config.services.front();
    CHECK(cargo.id == "cargo");
    CHECK(cargo.label == "Cargo / Baggage");
    CHECK(cargo.vehicleCount == 2);
    CHECK_NEAR(cargo.base.lat, -2.20360, 1e-9);
    CHECK_NEAR(cargo.base.lon, 121.66490, 1e-9);
    CHECK_NEAR(cargo.stand.lat, -2.20290, 1e-9);
    CHECK_NEAR(cargo.stand.lon, 121.66510, 1e-9);
    CHECK(cargo.useAircraftPosition);
    CHECK_NEAR(cargo.serviceOffsetRight, 9.0, 0.01);
    CHECK_NEAR(cargo.serviceOffsetAft, 3.0, 0.01);
    CHECK_NEAR(cargo.serviceHeadingOffset, 15.0, 0.01);
    CHECK_NEAR(cargo.approachDistance, 11.0, 0.01);
    CHECK_NEAR(cargo.maneuverDistance, 20.0, 0.01);
    CHECK_NEAR(cargo.maneuverRadius, 7.0, 0.01);
    CHECK(cargo.dynamics.enabled);
    CHECK_NEAR(cargo.dynamics.slipAngleFactor, 0.4, 0.01);
    CHECK_NEAR(cargo.dynamics.weightTransfer, 1.2, 0.01);
    CHECK_NEAR(cargo.dynamics.steeringRatio, 16.0, 0.01);
    CHECK_NEAR(cargo.dynamics.ffbGain, 0.8, 0.01);
    CHECK_NEAR(cargo.loadingTime, 20.0, 0.01);
    CHECK_NEAR(cargo.serviceTime, 45.0, 0.01);
    CHECK_NEAR(cargo.cooldownTime, 15.0, 0.01);
    CHECK_NEAR(cargo.travelSpeed, 6.5, 0.01);
    CHECK_NEAR(cargo.ambientSpeed, 4.5, 0.01);
    CHECK(cargo.ambientRoute.size() == 3);

    const fs::path missingStand = temp / "missing_stand.ini";
    writeFile(missingStand, "[service:cargo]\nbase = 1,2\n");
    sgs::SceneryConfig invalid;
    CHECK(!sgs::parseConfigFile(missingStand.u8string(), invalid, error));
    CHECK(!error.empty());

    const fs::path malformedNumber = temp / "malformed_number.ini";
    writeFile(malformedNumber,
              "[service:cargo]\nbase = 1,2\nstand = 1,3\nloading_time = soon\n");
    CHECK(!sgs::parseConfigFile(malformedNumber.u8string(), invalid, error));
}

void testTraffic() {
    sgs::TrafficRoute loop;
    loop.name = "loop";
    loop.loop = true;
    loop.points = {
        sgs::RoutePoint{0.0, 0.0},
        sgs::RoutePoint{0.0, 0.001},
        sgs::RoutePoint{0.001, 0.001},
        sgs::RoutePoint{0.001, 0.0},
    };

    const auto dense = sgs::resampleRoute(loop, 5.0);
    CHECK(dense.size() > 40);
    CHECK_NEAR(dense.front().lat, 0.0, 1e-12);
    CHECK_NEAR(dense.front().lon, 0.0, 1e-12);

    const sgs::RoutePoint start{0.0, 0.0005};
    const sgs::RoutePoint target{0.001, 0.0005};

    const auto forward =
        sgs::buildLanePath(loop, start, target, sgs::RouteDirection::Forward);
    const auto reverse =
        sgs::buildLanePath(loop, start, target, sgs::RouteDirection::Reverse);
    const auto automatic =
        sgs::buildLanePath(loop, start, target, sgs::RouteDirection::Auto);

    CHECK(forward.size() >= 2);
    CHECK_NEAR(forward.front().lat, start.lat, 1e-9);
    CHECK_NEAR(forward.front().lon, start.lon, 1e-9);
    CHECK_NEAR(forward.back().lat, target.lat, 1e-9);
    CHECK_NEAR(forward.back().lon, target.lon, 1e-9);

    CHECK(forward[1].lon > start.lon);
    CHECK(reverse[1].lon < start.lon);
    CHECK(automatic.size() >= 2);

    const double direct =
        sgs::distanceMeters(start.lat, start.lon, target.lat, target.lon);
    CHECK(sgs::pathLengthMeters(forward) > direct);
    CHECK(sgs::pathLengthMeters(reverse) > direct);

    // Open (one-way) lane: the path must pass through the middle point.
    sgs::TrafficRoute open;
    open.name = "open";
    open.loop = false;
    open.points = {
        sgs::RoutePoint{0.0, 0.0},
        sgs::RoutePoint{0.0, 0.001},
        sgs::RoutePoint{0.0, 0.002},
    };

    const auto openPath = sgs::buildLanePath(open, sgs::RoutePoint{0.0, 0.0002},
                                             sgs::RoutePoint{0.0, 0.0018},
                                             sgs::RouteDirection::Auto);
    CHECK(openPath.size() >= 3);
    bool hasMiddle = false;
    for (const sgs::RoutePoint& point : openPath) {
        if (std::fabs(point.lon - 0.001) < 2e-5) {
            hasMiddle = true;
        }
    }
    CHECK(hasMiddle);

    // Same open lane driven in reverse: the path must still use the lane and
    // end at the target.
    const auto openReverse =
        sgs::buildLanePath(open, sgs::RoutePoint{0.0, 0.0018},
                           sgs::RoutePoint{0.0, 0.0002}, sgs::RouteDirection::Reverse);
    CHECK(openReverse.size() >= 3);
    CHECK_NEAR(openReverse.back().lon, 0.0002, 1e-9);
    bool reverseHasMiddle = false;
    for (const sgs::RoutePoint& point : openReverse) {
        if (std::fabs(point.lon - 0.001) < 2e-5) {
            reverseHasMiddle = true;
        }
    }
    CHECK(reverseHasMiddle);

    // Forward on an open lane with the target behind the start cannot follow
    // the lane, so the path falls back to a direct leg.
    const auto openAgainst =
        sgs::buildLanePath(open, sgs::RoutePoint{0.0, 0.0018},
                           sgs::RoutePoint{0.0, 0.0002}, sgs::RouteDirection::Forward);
    CHECK(openAgainst.size() == 2);
    CHECK_NEAR(openAgainst.back().lon, 0.0002, 1e-9);
}

void testTrafficConfig(const fs::path& temp) {
    const fs::path path = temp / "traffic.ini";
    writeFile(path, R"ini(
[scenery]
name = Traffic Test
icao = TST
anchor = 0,0

[traffic:main]
type = loop
speed = 5.5
point = 0,0
point = 0,0.001
point = 0.001,0.001

[service:cargo]
base = 0,0
stand = 0.001,0.001
traffic_route = main
route_to_stand = main
route_direction = reverse
)ini");

    sgs::SceneryConfig config;
    std::string error;
    CHECK(sgs::parseConfigFile(path.u8string(), config, error));
    CHECK(error.empty());

    CHECK(config.trafficRoutes.size() == 1);
    const sgs::TrafficRoute& lane = config.trafficRoutes.front();
    CHECK(lane.name == "main");
    CHECK(lane.loop);
    CHECK_NEAR(lane.speed, 5.5, 0.01);
    CHECK(lane.points.size() == 3);

    CHECK(config.services.size() == 1);
    const sgs::ServiceConfig& service = config.services.front();
    CHECK(service.trafficRoute == "main");
    CHECK(service.routeToStand == "main");
    CHECK(service.routeDirection == sgs::RouteDirection::Reverse);
    CHECK(service.ambientRoute.size() == 3);
}

void testDynamics() {
    const sgs::DynamicsConfig cfg;

    // Disabled -> rest, rendered heading = body heading.
    {
        sgs::DynamicsConfig off;
        off.enabled = false;
        const sgs::DynamicsState s =
            sgs::updateDynamics(off, sgs::DynamicsState{}, 90.0, 95.0, 4.0f, 10.0f, 2.0f, 0.1f);
        CHECK(s.pitchDeg == 0.0f && s.rollDeg == 0.0f && s.slipAngleDeg == 0.0f);
        CHECK_NEAR(s.renderedHeadingDeg, 90.0, 1e-9);
        CHECK_NEAR(s.ffbTorque, 0.0, 1e-9);
    }

    // Weight transfer: accelerating pitches one way, braking the other.
    {
        const sgs::DynamicsState accel =
            sgs::updateDynamics(cfg, sgs::DynamicsState{}, 0.0, 0.0, 5.0f, 0.0f, 3.0f, 1.0f);
        const sgs::DynamicsState brake =
            sgs::updateDynamics(cfg, sgs::DynamicsState{}, 0.0, 0.0, 5.0f, 0.0f, -3.0f, 1.0f);
        CHECK(accel.pitchDeg > 0.0f);
        CHECK(brake.pitchDeg < 0.0f);
        CHECK(accel.pitchDeg <= cfg.maxPitchDeg + 1e-4f);
        CHECK(brake.pitchDeg >= -cfg.maxPitchDeg - 1e-4f);
    }

    // Cornering produces roll, lateral accel, steering wheel angle, and FFB.
    {
        const sgs::DynamicsState s =
            sgs::updateDynamics(cfg, sgs::DynamicsState{}, 0.0, 0.0, 5.0f, 20.0f, 0.0f, 1.0f);
        CHECK(s.lateralAccel > 0.0f);
        CHECK(std::isfinite(s.rollDeg));
        CHECK(s.wheelAngleDeg > 0.0f);
        CHECK(s.wheelAngleDeg <= cfg.maxWheelAngleDeg + 1e-4f);
        CHECK_NEAR(s.steeringWheelAngleDeg, s.wheelAngleDeg * cfg.steeringRatio, 1e-3);
        CHECK(s.ffbTorque >= -1.0f && s.ffbTorque <= 1.0f);
        CHECK(std::isfinite(s.ffbTorque));
    }

    // Slip angle: body vs actual travel direction; rendered heading includes slip.
    {
        const sgs::DynamicsState s =
            sgs::updateDynamics(cfg, sgs::DynamicsState{}, 0.0, 5.0, 5.0f, 0.0f, 0.0f, 1.0f);
        CHECK(s.slipAngleDeg > 0.0f);
        CHECK_NEAR(s.renderedHeadingDeg, cfg.slipAngleFactor * s.slipAngleDeg, 1e-4);
    }

    CHECK_NEAR(sgs::shortestAngleDeg(350.0, 10.0), 20.0, 1e-9);
    CHECK_NEAR(sgs::shortestAngleDeg(10.0, 350.0), -20.0, 1e-9);
}

void testBicycle() {
    // Straight ahead, no steering, constant speed.
    {
        sgs::BicyclePose s;
        s.speed = 5.0f;
        sgs::BicyclePose n = sgs::stepBicycle(s, 0.0f, 0.0f, 1.0f, 3.5f, 0.3f);
        CHECK_NEAR(n.x, 5.0, 1e-6); // yaw 0 => +x in this local plane
        CHECK_NEAR(n.y, 0.0, 1e-6);
        CHECK_NEAR(n.yawRad, 0.0, 1e-9);
        CHECK_NEAR(n.slipRad, 0.0, 1e-6);
        CHECK_NEAR(n.speed, 5.0, 1e-6);
    }

    // Steering left (negative) turns yaw one way; right turns the other.
    {
        sgs::BicyclePose s;
        s.speed = 5.0f;
        sgs::BicyclePose left = sgs::stepBicycle(s, -0.2f, 0.0f, 0.5f, 3.5f, 0.3f);
        sgs::BicyclePose right = sgs::stepBicycle(s, 0.2f, 0.0f, 0.5f, 3.5f, 0.3f);
        CHECK(left.yawRad < 0.0);
        CHECK(right.yawRad > 0.0);
        CHECK(left.slipRad != 0.0f);
        CHECK(right.slipRad != 0.0f);
        CHECK(left.slipRad * right.slipRad < 0.0f); // opposite slip
    }

    // Acceleration increases speed; braking cannot go below 0.
    {
        sgs::BicyclePose s;
        s.speed = 2.0f;
        CHECK(sgs::stepBicycle(s, 0.0f, 2.0f, 1.0f, 3.5f, 0.3f).speed > 2.0f);
        CHECK(sgs::stepBicycle(s, 0.0f, -10.0f, 1.0f, 3.5f, 0.3f).speed >= 0.0f);
    }

    // dt<=0 is a no-op.
    {
        sgs::BicyclePose s;
        s.x = 3.0;
        s.speed = 4.0f;
        CHECK(sgs::stepBicycle(s, 0.1f, 1.0f, 0.0f, 3.5f, 0.3f).x == 3.0);
    }
}

void testManeuver() {
    const auto endHeadingOf = [](const std::vector<sgs::RoutePoint>& points) {
        for (std::size_t i = points.size(); i >= 2; --i) {
            const sgs::RoutePoint& a = points[i - 2];
            const sgs::RoutePoint& b = points[i - 1];
            if (sgs::distanceMeters(a.lat, a.lon, b.lat, b.lon) > 0.05) {
                return sgs::bearingDegrees(a.lat, a.lon, b.lat, b.lon);
            }
        }
        return 0.0;
    };
    const auto headingError = [](double a, double b) {
        double delta = sgs::normalizeHeading(a - b);
        if (delta > 180.0) {
            delta -= 360.0;
        }
        return std::fabs(delta);
    };

    const sgs::RoutePoint origin{0.0, 0.0};
    struct Case {
        double startHeading;
        sgs::RoutePoint end;
        double endHeading;
    };

    const Case cases[] = {
        // Straight ahead.
        {0.0, sgs::offsetPoint(origin, 0.0, 0.0, 10.0), 0.0},
        // Worst case: the vehicle faces exactly away from the target.
        {0.0, sgs::offsetPoint(origin, 0.0, 0.0, 8.0), 180.0},
        // Quarter turn.
        {0.0, sgs::offsetPoint(origin, 0.0, 10.0, 0.0), 90.0},
        // Start heading east, park facing north.
        {90.0, sgs::offsetPoint(origin, 0.0, 0.0, 10.0), 0.0},
        // Diagonal approach.
        {225.0, sgs::offsetPoint(origin, 45.0, 0.0, 12.0), 45.0},
    };

    for (const Case& item : cases) {
        const sgs::ManeuverPath path =
            sgs::dubinsPath(origin, item.startHeading, item.end, item.endHeading,
                            6.0, 1.5);
        CHECK(path.valid);
        CHECK(path.points.size() > 3);
        if (!path.valid || path.points.size() < 2) {
            continue;
        }

        const sgs::RoutePoint& last = path.points.back();
        CHECK_NEAR(last.lat, item.end.lat, 1e-7);
        CHECK_NEAR(last.lon, item.end.lon, 1e-7);
        const double actualEnd = endHeadingOf(path.points);
        // The final chord is pulled onto the exact parking heading.
        CHECK(headingError(actualEnd, item.endHeading) < 1.0);
        CHECK(path.length >=
              sgs::distanceMeters(origin.lat, origin.lon, item.end.lat, item.end.lon) -
                  0.01);

        for (const sgs::RoutePoint& point : path.points) {
            CHECK(std::isfinite(point.lat));
            CHECK(std::isfinite(point.lon));
        }
    }

    // A degenerate request (no movement) must not produce a bogus path.
    const sgs::ManeuverPath degenerate =
        sgs::dubinsPath(origin, 0.0, origin, 0.0, 6.0);
    CHECK(!degenerate.valid || degenerate.points.size() >= 2);

    // alignApproach rebuilds only the tail and keeps the front of the route.
    {
        const sgs::RoutePoint target = sgs::offsetPoint(origin, 0.0, 0.0, 8.0);
        std::vector<sgs::RoutePoint> path;
        // Lane runs east to `target`, arriving heading west (facing away from
        // the parking heading, which is north). It needs room to turn around.
        path.push_back(sgs::offsetPoint(target, 90.0, 0.0, 40.0));
        for (int i = 8; i >= 1; --i) {
            path.push_back(sgs::offsetPoint(target, 90.0, 0.0, 4.0 * i));
        }
        path.push_back(target);
        const sgs::RoutePoint first = path.front();

        const std::vector<sgs::RoutePoint> aligned =
            sgs::alignApproach(path, target, 0.0, 12.0, 6.0, 1.0);
        CHECK_NEAR(aligned.back().lat, target.lat, 1e-7);
        CHECK_NEAR(aligned.back().lon, target.lon, 1e-7);
        CHECK(headingError(endHeadingOf(aligned), 0.0) < 3.0);
        CHECK(aligned.front().lat == first.lat && aligned.front().lon == first.lon);
        CHECK(aligned.size() >= 4);
        for (const sgs::RoutePoint& point : aligned) {
            CHECK(std::isfinite(point.lat));
            CHECK(std::isfinite(point.lon));
        }

        // maneuverMeters == 0 keeps the route unchanged.
        const std::vector<sgs::RoutePoint> unchanged =
            sgs::alignApproach(path, target, 0.0, 0.0, 6.0);
        CHECK(unchanged.size() == path.size());
    }
}

void testRepositoryConfigs() {
#ifdef SGS_SOURCE_DIR
    const fs::path root = fs::u8path(SGS_SOURCE_DIR);
    const fs::path configs[] = {
        root / "configs" / "dev" / "wafo" / "groundservice.ini",
        root / "sample_scenery" / "WAFO" / "groundservice" / "groundservice.ini",
    };

    for (const fs::path& path : configs) {
        CHECK(fs::is_regular_file(path));
        sgs::SceneryConfig config;
        std::string error;
        CHECK(sgs::parseConfigFile(path.u8string(), config, error));
        if (!error.empty()) {
            std::cerr << "Config error for " << path.u8string() << ": " << error << '\n';
        }
        CHECK(config.name.rfind("WAFO", 0) == 0);
        CHECK(config.services.size() == 1);
        CHECK(config.services.front().id == "cargo");
        CHECK(config.services.front().ambientRoute.size() == 4);
    }

    const fs::path model =
        root / "assets" / "vehicles" / "cargo_truck.obj";
    CHECK(fs::is_regular_file(model));
    CHECK(fs::is_regular_file(model.parent_path() / "cargo_truck.png"));
#endif
}

void testConfigDiscovery(const fs::path& temp) {
    const fs::path system = temp / "X-Plane";
    const fs::path pack = system / "Custom Scenery" / "TestPack";
    writeFile(system / "Custom Scenery" / "scenery_packs.ini",
              "I\n1000 Version\nSCENERY\n"
              "SCENERY_PACK Custom Scenery/TestPack/\n"
              "SCENERY_PACK_DISABLED Custom Scenery/Disabled/\n");
    writeFile(pack / "groundservice" / "groundservice.ini", kValidConfig);
    writeFile(system / "Custom Scenery" / "Disabled" / "groundservice" /
                  "groundservice.ini",
              kValidConfig);

    const fs::path pluginRoot = temp / "SGS";
    writeFile(pluginRoot / "configs" / "dev" / "groundservice.ini", kValidConfig);

    const auto files = sgs::findConfigFiles(pluginRoot.u8string(), system.u8string());
    CHECK(files.size() == 2);

    const sgs::ConfigLoadResult loaded =
        sgs::loadConfigs(pluginRoot.u8string(), system.u8string());
    CHECK(loaded.configs.size() == 2);
    CHECK(loaded.errors.empty());

    for (const auto& config : loaded.configs) {
        CHECK(fs::path(config.sourcePath).is_absolute());
        CHECK(config.services.size() == 1);
    }
}

} // namespace

int main() {
    const fs::path temp =
        fs::temp_directory_path() / "sgs_core_tests";
    std::error_code ec;
    fs::remove_all(temp, ec);
    fs::create_directories(temp, ec);

    testIniFile(temp);
    testGeo();
    testConfig(temp);
    testTraffic();
    testTrafficConfig(temp);
    testDynamics();
    testBicycle();
    testManeuver();
    testRepositoryConfigs();
    testConfigDiscovery(temp);

    fs::remove_all(temp, ec);

    if (gFailures == 0) {
        std::cout << "All SGS core tests passed\n";
        return 0;
    }
    std::cerr << gFailures << " SGS core test(s) failed\n";
    return 1;
}
