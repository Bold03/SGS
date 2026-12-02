#include "plugin/Vehicle.h"

#include "core/Dynamics.h"
#include "core/Geo.h"
#include "core/KinematicBicycle.h"
#include "core/Traffic.h"
#include "plugin/Logger.h"

#include "XPLMGraphics.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sgs {

namespace {

constexpr double kArrivalMeters = 0.35;
// Gentler rotation reads as a smooth turn instead of a snap.
constexpr double kTurnRateDegPerSec = 45.0;
// Ground vehicles slow down for the final parking manoeuvre. At this speed the
// aligned approach has enough time to finish turning before the vehicle stops.
constexpr float kParkingSpeed = 2.5f;
constexpr float kManeuverSpeed = 4.0f;
constexpr double kParkingSlowZone = 2.0;
// Speed ramps (m/s^2): no instant jumps, smooth pull-away and braking.
constexpr float kAccel = 2.0f;
constexpr float kDecel = 2.5f;
// Smoothing for measured travel direction (slip-angle input).
constexpr double kMoveSmoothDegPerSec = 120.0;
constexpr double kPi = 3.14159265358979323846;

bool isMoving(VehicleState state) {
    return state == VehicleState::Ambient || state == VehicleState::ToBase ||
           state == VehicleState::Dispatch || state == VehicleState::Return;
}

float approachFloat(float current, float target, float maxDelta) {
    if (maxDelta <= 0.0f) {
        return current;
    }
    if (current < target) {
        return std::min(target, current + maxDelta);
    }
    return std::max(target, current - maxDelta);
}

} // namespace

Vehicle::Vehicle(std::string name) : name_(std::move(name)) {}

Vehicle::~Vehicle() {
    unloadModel();
}

void Vehicle::unloadModel() {
    if (instance_) {
        XPLMDestroyInstance(instance_);
        instance_ = nullptr;
    }
}

bool Vehicle::configure(const ServiceConfig& config, const std::string& modelPath) {
    config_ = config;
    position_ = config_.base;
    servicePoint_ = config_.stand;
    serviceHeading_ = config_.standHeading;
    plan_.servicePoint = servicePoint_;
    plan_.serviceHeading = serviceHeading_;
    heading_ = config_.baseHeading + config_.modelHeadingOffset;
    targetHeading_ = heading_;
    movementHeading_ = heading_;
    dyn_ = DynamicsState{};
    dyn_.renderedHeadingDeg = heading_;
    speed_ = config_.ambientSpeed;
    state_ = VehicleState::Ambient;
    timer_ = 0.0f;

    setPath(config_.ambientRoute, true);

    XPLMObjectRef object = XPLMLoadObject(modelPath.c_str());
    if (!object) {
        logError(name_ + ": failed to load model: " + modelPath);
        return false;
    }

    instance_ = XPLMCreateInstance(object, nullptr);
    XPLMUnloadObject(object); // the instance keeps its own reference

    if (!instance_) {
        logError(name_ + ": XPLMCreateInstance failed for " + modelPath);
        return false;
    }

    logInfo(name_ + ": model loaded: " + modelPath);
    return true;
}

void Vehicle::setServicePoint(const RoutePoint& point, float heading) {
    servicePoint_ = point;
    serviceHeading_ = heading;
    plan_.servicePoint = point;
    plan_.serviceHeading = heading;
}

void Vehicle::setServicePlan(const ServicePlan& plan) {
    plan_ = plan;
    servicePoint_ = plan.servicePoint;
    serviceHeading_ = plan.serviceHeading;
}

void Vehicle::setPath(std::vector<RoutePoint> points, bool loop) {
    path_ = std::move(points);
    pathIndex_ = 0;
    loopPath_ = loop;
    pathFinished_ = path_.empty();
    movingSpeed_ = 0.0f;
}

void Vehicle::update(float dt, XPLMProbeRef probe, double fallbackElevation) {
    if (dt < 0.0f) {
        dt = 0.0f;
    }

    switch (state_) {
    case VehicleState::Loading:
        timer_ -= dt;
        if (timer_ <= 0.0f) {
            state_ = VehicleState::Dispatch;
            speed_ = config_.travelSpeed;
            if (plan_.toStandPath.empty()) {
                setPath({servicePoint_}, false);
            } else {
                setPath(plan_.toStandPath, false);
            }
            targetHeading_ = serviceHeading_ + config_.modelHeadingOffset;
            logInfo(name_ + ": loading complete, driving to stand");
        }
        break;

    case VehicleState::Service:
        timer_ -= dt;
        if (timer_ <= 0.0f) {
            enterReturn();
        }
        break;

    case VehicleState::Cooldown:
        timer_ -= dt;
        if (timer_ <= 0.0f) {
            state_ = VehicleState::Ambient;
            speed_ = config_.ambientSpeed;
            setPath(config_.ambientRoute, true);
            targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
            logInfo(name_ + ": cooldown finished, back in ambient service");
        }
        break;

    default:
        break;
    }

    const RoutePoint prevPos = position_;
    const double prevHeading = heading_;
    const float prevSpeed = movingSpeed_;

    const bool physicsMode = config_.dynamics.enabled && config_.dynamics.physics;

    if (isMoving(state_)) {
        if (physicsMode) {
            moveAlongPathPhysics(dt);
        } else {
            moveAlongPath(dt);
        }
        if (pathFinished_) {
            finishPath();
        }
    }

    heading_ = approachHeading(heading_, targetHeading_, kTurnRateDegPerSec * dt);

    // ---- Kinematic dynamics: slip, weight transfer, steering, FFB ---------
    const double moved =
        distanceMeters(prevPos.lat, prevPos.lon, position_.lat, position_.lon);
    if (moved > 1e-4) {
        const double rawTravel =
            bearingDegrees(prevPos.lat, prevPos.lon, position_.lat, position_.lon);
        movementHeading_ =
            approachHeading(movementHeading_, rawTravel, kMoveSmoothDegPerSec * dt);
    }

    const float accelLong =
        dt > 1e-4f ? (movingSpeed_ - prevSpeed) / dt : 0.0f;
    const float yawRate = dt > 1e-4f
                              ? static_cast<float>(
                                    shortestAngleDeg(prevHeading, heading_) / dt)
                              : 0.0f;

    const double travelHeading =
        movementHeading_ + config_.modelHeadingOffset;
    dyn_ = updateDynamics(config_.dynamics, dyn_, heading_, travelHeading,
                          movingSpeed_, yawRate, accelLong, dt);
    (void)dyn_.valid;

    updateInstance(probe, fallbackElevation);
}

void Vehicle::moveAlongPath(float dt) {
    if (path_.empty()) {
        pathFinished_ = true;
        return;
    }

    if (path_.size() == 1) {
        position_ = path_.front();
        const float stopHeading =
            state_ == VehicleState::Dispatch ? serviceHeading_ : config_.baseHeading;
        targetHeading_ = stopHeading + config_.modelHeadingOffset;
        if (!loopPath_) {
            pathFinished_ = true;
        }
        return;
    }

    // Smooth speed profile: ramp up/down toward `speed_`, slower through the
    // curved parking manoeuvre and slower still on the final straight.
    float maxSpeed = speed_;
    if (maxSpeed < 0.0f) {
        maxSpeed = 0.0f;
    }
    float desiredSpeed = maxSpeed;
    if (state_ == VehicleState::Dispatch || state_ == VehicleState::ToBase ||
        state_ == VehicleState::Return) {
        const double toEnd = remainingPathMeters();
        const double parkingZone =
            static_cast<double>(config_.approachDistance) + kParkingSlowZone;
        const double maneuverZone =
            parkingZone + static_cast<double>(config_.maneuverDistance);
        if (toEnd <= parkingZone) {
            desiredSpeed = std::min(desiredSpeed, kParkingSpeed);
        } else if (toEnd <= maneuverZone) {
            desiredSpeed = std::min(desiredSpeed, kManeuverSpeed);
        }
    }

    const float ramp = (desiredSpeed > movingSpeed_) ? kAccel : kDecel;
    movingSpeed_ = approachFloat(movingSpeed_, desiredSpeed, ramp * dt);
    if (movingSpeed_ < 0.0f) {
        movingSpeed_ = 0.0f;
    }

    double remaining = static_cast<double>(movingSpeed_) * static_cast<double>(dt);
    int guard = 0;
    while (remaining > 1e-6 && guard++ < 128) {
        if (pathIndex_ >= path_.size()) {
            if (loopPath_) {
                pathIndex_ = 0;
            } else {
                pathFinished_ = true;
                return;
            }
        }

        const RoutePoint& target = path_[pathIndex_];
        const double distance =
            distanceMeters(position_.lat, position_.lon, target.lat, target.lon);

        if (distance <= kArrivalMeters) {
            position_ = target;
            ++pathIndex_;
            if (pathIndex_ >= path_.size()) {
                if (loopPath_) {
                    pathIndex_ = 0;
                } else {
                    pathFinished_ = true;
                    return;
                }
            }
            continue;
        }

        targetHeading_ =
            bearingDegrees(position_.lat, position_.lon, target.lat, target.lon) +
            config_.modelHeadingOffset;

        if (remaining >= distance) {
            position_ = target;
            remaining -= distance;
            ++pathIndex_;
            if (pathIndex_ >= path_.size()) {
                if (loopPath_) {
                    pathIndex_ = 0;
                } else {
                    pathFinished_ = true;
                    return;
                }
            }
        } else {
            position_ = moveTowards(position_, target, remaining);
            remaining = 0.0;
        }
    }
}

// Kinematic bicycle + slip + weight-transfer motion mode. Autonomous steering
// (pure-pursuit toward the path, steering to the parking heading on the final
// approach), speed smoothing + slow zones as in `moveAlongPath`, position and
// yaw integrated with `stepBicycle`, slip smoothed. Precise parking is still
// snapped in `finishPath`.
void Vehicle::moveAlongPathPhysics(float dt) {
    if (path_.empty()) {
        pathFinished_ = true;
        movingSpeed_ = 0.0f;
        return;
    }

    const float stopHeadingBase =
        (state_ == VehicleState::Dispatch ? serviceHeading_ : config_.baseHeading) +
        config_.modelHeadingOffset;

    if (path_.size() == 1) {
        position_ = path_.front();
        movingSpeed_ = 0.0f;
        slipDeg_ = 0.0f;
        targetHeading_ = stopHeadingBase;
        heading_ = approachHeading(heading_, targetHeading_, kTurnRateDegPerSec * dt);
        if (!loopPath_) {
            pathFinished_ = true;
        }
        return;
    }

    // --- speed smoothing + slow zones (same as moveAlongPath) --------------
    float maxSpeed = speed_;
    if (maxSpeed < 0.0f) {
        maxSpeed = 0.0f;
    }
    float desiredSpeed = maxSpeed;
    double toEnd = remainingPathMeters();
    const double parkingZone =
        static_cast<double>(config_.approachDistance) + kParkingSlowZone;
    const double maneuverZone = parkingZone + static_cast<double>(config_.maneuverDistance);
    if (state_ == VehicleState::Dispatch || state_ == VehicleState::ToBase ||
        state_ == VehicleState::Return) {
        if (toEnd <= parkingZone) {
            desiredSpeed = std::min(desiredSpeed, kParkingSpeed);
        } else if (toEnd <= maneuverZone) {
            desiredSpeed = std::min(desiredSpeed, kManeuverSpeed);
        }
    }
    const float ramp = (desiredSpeed > movingSpeed_) ? kAccel : kDecel;
    movingSpeed_ = approachFloat(movingSpeed_, desiredSpeed, ramp * dt);
    if (movingSpeed_ < 0.0f) {
        movingSpeed_ = 0.0f;
    }

    // --- pure-pursuit steering ---------------------------------------------
    const RoutePoint& target = path_[pathIndex_];
    const double bearing =
        bearingDegrees(position_.lat, position_.lon, target.lat, target.lon);
    double steerToDeg = shortestAngleDeg(heading_, bearing);
    if (toEnd <= parkingZone) {
        steerToDeg = shortestAngleDeg(heading_, stopHeadingBase); // line up to park
    }

    const double maxWheelRad = config_.dynamics.maxWheelAngleDeg * kPi / 180.0;
    double steerRad = steerToDeg * (kPi / 180.0);
    steerRad = std::max(-maxWheelRad, std::min(maxWheelRad, steerRad));

    // --- kinematic bicycle + slip integration ------------------------------
    const float wheelbase = config_.dynamics.wheelbaseMeters;
    const float slipFactor = config_.dynamics.slipAngleFactor;
    const double yawRate =
        static_cast<double>(movingSpeed_) / wheelbase * std::tan(steerRad); // rad/s
    heading_ += yawRate * dt * 180.0 / kPi;
    heading_ = normalizeHeading(heading_);

    // slip target ~ slipFactor * yawRate * speedScale; smoothed; clamped
    const double slipTarget =
        slipFactor * yawRate * std::min(1.0, static_cast<double>(movingSpeed_) / 3.0);
    slipDeg_ += (static_cast<float>(slipTarget * 180.0 / kPi) - slipDeg_) *
                std::min(1.0f, 8.0f * dt);
    slipDeg_ = std::max(-20.0f, std::min(20.0f, slipDeg_));

    const double velHeading = heading_ + slipDeg_;
    const double step = static_cast<double>(movingSpeed_) * dt;
    position_ = offsetPoint(position_, velHeading, 0.0, step);

    targetHeading_ = heading_;

    // --- path advancement --------------------------------------------------
    const double distToTarget =
        distanceMeters(position_.lat, position_.lon, target.lat, target.lon);
    if (distToTarget <= kArrivalMeters) {
        position_ = target;
        ++pathIndex_;
        if (pathIndex_ >= path_.size()) {
            if (loopPath_) {
                pathIndex_ = 0;
            } else {
                movingSpeed_ = 0.0f;
                slipDeg_ = 0.0f;
                pathFinished_ = true;
                return;
            }
        }
    }
}

void Vehicle::finishPath() {
    switch (state_) {
    case VehicleState::ToBase:
        enterLoading();
        break;

    case VehicleState::Dispatch:
        state_ = VehicleState::Service;
        timer_ = config_.serviceTime;
        movingSpeed_ = 0.0f;
        position_ = servicePoint_;
        // Turn toward the service heading at the normal turn rate instead of
        // snapping; the straight-in approach makes this almost imperceptible.
        targetHeading_ = serviceHeading_ + config_.modelHeadingOffset;
        logInfo(name_ + ": arrived at stand, servicing");
        break;

    case VehicleState::Return:
        state_ = VehicleState::Cooldown;
        timer_ = config_.cooldownTime;
        position_ = config_.base;
        targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
        logInfo(name_ + ": returned to base");
        break;

    default:
        break;
    }
}

bool Vehicle::call() {
    if (!canCall()) {
        return false;
    }

    state_ = VehicleState::ToBase;
    speed_ = config_.travelSpeed;
    if (plan_.toBasePath.empty()) {
        setPath({config_.base}, false);
    } else {
        setPath(plan_.toBasePath, false);
    }
    targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;

    const double toBase =
        distanceMeters(position_.lat, position_.lon, config_.base.lat, config_.base.lon);
    if (toBase <= kArrivalMeters) {
        position_ = config_.base;
        enterLoading();
    } else {
        logInfo(name_ + ": called, returning to base");
    }
    return true;
}

bool Vehicle::cancel() {
    if (!canCancel()) {
        return false;
    }

    logInfo(name_ + ": cancelled, returning to base");
    const double toBase =
        distanceMeters(position_.lat, position_.lon, config_.base.lat, config_.base.lon);
    if (toBase <= kArrivalMeters) {
        position_ = config_.base;
        state_ = VehicleState::Cooldown;
        timer_ = config_.cooldownTime;
        targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
    } else {
        // A cancelled vehicle may be anywhere, so drive straight home instead
        // of first returning to the stand to pick up the planned lane path.
        state_ = VehicleState::Return;
        speed_ = config_.travelSpeed;
        setPath({config_.base}, false);
        targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
    }
    return true;
}

void Vehicle::enterLoading() {
    state_ = VehicleState::Loading;
    timer_ = config_.loadingTime;
    speed_ = 0.0f;
    movingSpeed_ = 0.0f;
    position_ = config_.base;
    targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
    logInfo(name_ + ": at base, loading for " + std::to_string(static_cast<int>(timer_)) +
                        " s");
}

void Vehicle::enterReturn() {
    state_ = VehicleState::Return;
    speed_ = config_.travelSpeed;
    if (plan_.returnPath.empty()) {
        setPath({config_.base}, false);
    } else {
        setPath(plan_.returnPath, false);
    }
    targetHeading_ = config_.baseHeading + config_.modelHeadingOffset;
    logInfo(name_ + ": service complete, returning to base");
}

bool Vehicle::canCall() const {
    return state_ == VehicleState::Ambient;
}

bool Vehicle::canCancel() const {
    return state_ == VehicleState::ToBase || state_ == VehicleState::Loading ||
           state_ == VehicleState::Dispatch || state_ == VehicleState::Service ||
           state_ == VehicleState::Return;
}

bool Vehicle::isBusy() const {
    return state_ != VehicleState::Ambient && state_ != VehicleState::Cooldown;
}

const char* Vehicle::stateLabel() const {
    switch (state_) {
    case VehicleState::Ambient:
        return config_.ambientRoute.size() > 1 ? "Ambient patrol" : "Idle at base";
    case VehicleState::ToBase:
        return "Returning to base";
    case VehicleState::Loading:
        return "Loading cargo";
    case VehicleState::Dispatch:
        return "Driving to stand";
    case VehicleState::Service:
        return "Servicing aircraft";
    case VehicleState::Return:
        return "Returning to base";
    case VehicleState::Cooldown:
        return "Cooldown";
    }
    return "Unknown";
}

double Vehicle::remainingPathMeters() const {
    if (path_.empty() || pathIndex_ >= path_.size()) {
        return 0.0;
    }

    double total = distanceMeters(position_.lat, position_.lon, path_[pathIndex_].lat,
                                  path_[pathIndex_].lon);
    for (std::size_t i = pathIndex_ + 1; i < path_.size(); ++i) {
        total += distanceMeters(path_[i - 1].lat, path_[i - 1].lon, path_[i].lat,
                                path_[i].lon);
    }
    return total;
}

double Vehicle::legMeters(const RoutePoint& from, const RoutePoint& to) const {
    return distanceMeters(from.lat, from.lon, to.lat, to.lon);
}

double Vehicle::etaSeconds() const {
    const double standLeg =
        plan_.toStandPath.empty() ? legMeters(config_.base, servicePoint_)
                                  : pathLengthMeters(plan_.toStandPath);
    const double returnLeg =
        plan_.returnPath.empty() ? legMeters(servicePoint_, config_.base)
                                 : pathLengthMeters(plan_.returnPath);
    const double loadingLeg = standLeg / std::max(0.5f, config_.travelSpeed);
    const double returnTravel = returnLeg / std::max(0.5f, config_.travelSpeed);

    switch (state_) {
    case VehicleState::Ambient:
        return 0.0;

    case VehicleState::ToBase:
        return remainingPathMeters() / std::max(0.5f, config_.travelSpeed) +
               config_.loadingTime + loadingLeg + config_.serviceTime;

    case VehicleState::Loading:
        return timer_ + loadingLeg + config_.serviceTime;

    case VehicleState::Dispatch:
        return remainingPathMeters() / std::max(0.5f, config_.travelSpeed) +
               config_.serviceTime;

    case VehicleState::Service:
        return timer_ + returnTravel;

    case VehicleState::Return:
        return remainingPathMeters() / std::max(0.5f, config_.travelSpeed);

    case VehicleState::Cooldown:
        return timer_;
    }
    return 0.0;
}

void Vehicle::updateInstance(XPLMProbeRef probe, double fallbackElevation) {
    if (!instance_) {
        return;
    }

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    XPLMWorldToLocal(position_.lat, position_.lon, 0.0, &x, &y, &z);

    float ground = static_cast<float>(fallbackElevation);
    if (probe) {
        XPLMProbeInfo_t info{};
        info.structSize = sizeof(info);
        const float startY = static_cast<float>(fallbackElevation) + 1000.0f;
        if (XPLMProbeTerrainXYZ(probe, static_cast<float>(x), startY,
                                static_cast<float>(z), &info) == xplm_ProbeHitTerrain) {
            ground = info.locationY;
        }
    }

    XPLMDrawInfo_t draw{};
    draw.structSize = sizeof(draw);
    draw.x = static_cast<float>(x);
    draw.y = ground + 0.02f;
    draw.z = static_cast<float>(z);
    draw.pitch = dyn_.pitchDeg;
    draw.heading = static_cast<float>(dyn_.valid ? dyn_.renderedHeadingDeg : heading_);
    draw.roll = dyn_.rollDeg;

    XPLMInstanceSetPosition(instance_, &draw, nullptr);
}

} // namespace sgs
