#pragma once

#include "core/Config.h"

#include "XPLMInstance.h"
#include "XPLMScenery.h"

#include <string>
#include <vector>

namespace sgs {

enum class VehicleState {
    Ambient,
    ToBase,
    Loading,
    Dispatch,
    Service,
    Return,
    Cooldown,
};

// Paths prepared by the plugin for one service call. Empty paths fall back to
// the direct base/stand lines.
struct ServicePlan {
    RoutePoint servicePoint;
    float serviceHeading = 0.0f;
    std::vector<RoutePoint> toBasePath;
    std::vector<RoutePoint> toStandPath;
    std::vector<RoutePoint> returnPath;
};

class Vehicle {
public:
    explicit Vehicle(std::string name);
    ~Vehicle();

    Vehicle(const Vehicle&) = delete;
    Vehicle& operator=(const Vehicle&) = delete;

    // Loads the OBJ, creates an instance and starts the ambient route.
    bool configure(const ServiceConfig& config, const std::string& modelPath);

    // Sets the point (and vehicle heading) used for the next service call.
    // Called by the plugin with the live aircraft-relative position.
    void setServicePoint(const RoutePoint& point, float heading);

    // Sets the full route plan (service point plus precomputed lane paths).
    void setServicePlan(const ServicePlan& plan);
    const RoutePoint& position() const { return position_; }

    void update(float dt, XPLMProbeRef probe, double fallbackElevation);

    // Returns true when the request was accepted.
    bool call();
    bool cancel();

    bool canCall() const;
    bool canCancel() const;
    bool isBusy() const;

    VehicleState state() const { return state_; }
    const char* stateLabel() const;
    double etaSeconds() const;

    // Car-simulator kinematic effects (see src/core/Dynamics.h). Slip angle and
    // weight transfer are rendered; steering ratio and `ffbTorque` are computed
    // values. No physical steering wheel / FFB device is connected.
    float slipAngle() const { return dyn_.slipAngleDeg; }
    float bodyPitch() const { return dyn_.pitchDeg; }
    float bodyRoll() const { return dyn_.rollDeg; }
    float wheelAngle() const { return dyn_.wheelAngleDeg; }
    float steeringWheelAngle() const { return dyn_.steeringWheelAngleDeg; }
    float ffbTorque() const { return dyn_.ffbTorque; }
    float longitudinalAccel() const { return dyn_.longitudinalAccel; }
    float lateralAccel() const { return dyn_.lateralAccel; }
    const DynamicsState& dynamics() const { return dyn_; }

    const std::string& name() const { return name_; }
    const ServiceConfig& config() const { return config_; }

private:
    void setPath(std::vector<RoutePoint> points, bool loop);
    void moveAlongPath(float dt);
    void moveAlongPathPhysics(float dt);
    void finishPath();
    void updateInstance(XPLMProbeRef probe, double fallbackElevation);
    double remainingPathMeters() const;
    double legMeters(const RoutePoint& from, const RoutePoint& to) const;
    void enterLoading();
    void enterReturn();
    void unloadModel();

    std::string name_;
    ServiceConfig config_;
    ServicePlan plan_;

    VehicleState state_ = VehicleState::Ambient;
    RoutePoint position_;
    RoutePoint servicePoint_;
    float serviceHeading_ = 0.0f;
    double heading_ = 0.0;
    double targetHeading_ = 0.0;
    float speed_ = 4.0f;     // target speed for the current state
    float movingSpeed_ = 0.0f; // smoothed actual speed (accel/decel ramps)
    float timer_ = 0.0f;

    // Car-simulator kinematic effects (slip, weight transfer, steering, FFB).
    DynamicsState dyn_;
    double movementHeading_ = 0.0;
    float slipDeg_ = 0.0f; // kinematic-bicycle slip angle (physics mode)

    std::vector<RoutePoint> path_;
    std::size_t pathIndex_ = 0;
    bool loopPath_ = false;
    bool pathFinished_ = false;

    XPLMInstanceRef instance_ = nullptr;
};

} // namespace sgs
