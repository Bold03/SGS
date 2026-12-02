#pragma once

#include <algorithm>
#include <cmath>

namespace sgs {

// Car-simulator style kinematic effects layered on top of the smooth path
// follower. These do NOT add rigid-body physics; the vehicle still follows its
// route exactly. The outputs drive visual body pitch/roll/yaw and expose
// steering / force-feedback values. No physical steering wheel or FFB device is
// connected; `ffbTorque` is a computed request, not an output.
struct DynamicsConfig {
    bool enabled = true;

    // Slip angle: body yaw vs actual travel direction. `slipAngleFactor`
    // controls how much of the measured slip is rendered as body yaw.
    float slipAngleFactor = 0.35f;
    float maxSlipAngleDeg = 12.0f;

    // Weight transfer: body pitch (braking/accel) and roll (cornering).
    float weightTransfer = 1.0f;
    float pitchPerAccel = 0.35f;
    float rollPerAccel = 0.45f;
    float maxPitchDeg = 3.0f;
    float maxRollDeg = 4.0f;

    // Steering: front wheel angle and steering-wheel angle.
    float steeringRatio = 14.0f;   // steering wheel : road wheel
    float maxWheelAngleDeg = 32.0f;
    float wheelbaseMeters = 3.5f;

    // Force feedback: normalized torque request (-1..1); not sent to hardware.
    float ffbGain = 1.0f;

    // Kinematic-bicycle motion mode (see src/core/KinematicBicycle.h). When
    // enabled, position + yaw are integrated with a kinematic bicycle model +
    // slip instead of direct path tracking; precise parking is still snapped.
    bool physics = false;
};

struct DynamicsState {
    float slipAngleDeg = 0.0f;
    float pitchDeg = 0.0f;
    float rollDeg = 0.0f;
    float wheelAngleDeg = 0.0f;
    float steeringWheelAngleDeg = 0.0f;
    float ffbTorque = 0.0f;
    float longitudinalAccel = 0.0f;
    float lateralAccel = 0.0f;
    double renderedHeadingDeg = 0.0;
    bool valid = false;
};

namespace detail {

constexpr double kPi = 3.14159265358979323846;

inline double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}

inline float approachFloat(float current, float target, float maxDelta) {
    if (maxDelta <= 0.0f) {
        return current;
    }
    if (current < target) {
        return std::min(target, current + maxDelta);
    }
    return std::max(target, current - maxDelta);
}

} // namespace detail

// Shortest signed angle from `a` to `b`, in degrees, range [-180, 180].
inline double shortestAngleDeg(double a, double b) {
    double delta = std::fmod(b - a, 360.0);
    if (delta > 180.0) {
        delta -= 360.0;
    } else if (delta < -180.0) {
        delta += 360.0;
    }
    return delta;
}

inline DynamicsState updateDynamics(const DynamicsConfig& cfg,
                                    const DynamicsState& prev,
                                    double bodyHeadingDeg, double travelHeadingDeg,
                                    float speedMps, float yawRateDegPerSec,
                                    float accelLongMps2, float dt) {
    DynamicsState out = prev;
    if (dt <= 0.0f) {
        dt = 1.0f / 60.0f;
    }

    if (!cfg.enabled) {
        out.slipAngleDeg = 0.0f;
        out.pitchDeg = 0.0f;
        out.rollDeg = 0.0f;
        out.wheelAngleDeg = 0.0f;
        out.steeringWheelAngleDeg = 0.0f;
        out.ffbTorque = 0.0f;
        out.longitudinalAccel = 0.0f;
        out.lateralAccel = 0.0f;
        out.renderedHeadingDeg = bodyHeadingDeg;
        out.valid = true;
        return out;
    }

    const float smooth = std::min(1.0f, 6.0f * dt);

    // ---- Slip angle (body yaw vs actual travel direction) -----------------
    const double measuredSlip =
        detail::clampd(shortestAngleDeg(bodyHeadingDeg, travelHeadingDeg),
                       -cfg.maxSlipAngleDeg, cfg.maxSlipAngleDeg);
    out.slipAngleDeg = detail::approachFloat(
        prev.slipAngleDeg, static_cast<float>(measuredSlip), 60.0f * dt);

    // ---- Longitudinal / lateral acceleration ------------------------------
    out.longitudinalAccel =
        detail::approachFloat(prev.longitudinalAccel, accelLongMps2, 8.0f * dt);

    const double yawRateRad = yawRateDegPerSec * (detail::kPi / 180.0);
    const float lateral =
        static_cast<float>(speedMps * yawRateRad); // m/s^2 toward inside
    out.lateralAccel = detail::approachFloat(prev.lateralAccel, lateral, 8.0f * dt);

    // ---- Weight transfer --------------------------------------------------
    const float pitchTarget = detail::clampf(
        cfg.pitchPerAccel * out.longitudinalAccel * cfg.weightTransfer,
        -cfg.maxPitchDeg, cfg.maxPitchDeg);
    // Body rolls toward the outside of the turn (opposite centripetal accel).
    const float rollTarget = detail::clampf(
        -cfg.rollPerAccel * out.lateralAccel * cfg.weightTransfer,
        -cfg.maxRollDeg, cfg.maxRollDeg);
    out.pitchDeg = detail::approachFloat(prev.pitchDeg, pitchTarget, 30.0f * dt);
    out.rollDeg = detail::approachFloat(prev.rollDeg, rollTarget, 30.0f * dt);

    // ---- Steering ratio ---------------------------------------------------
    float wheelDeg = 0.0f;
    if (speedMps > 0.5f) {
        const double wheelRad =
            std::atan((cfg.wheelbaseMeters * yawRateRad) / speedMps);
        wheelDeg = detail::clampf(static_cast<float>(wheelRad * 180.0 / detail::kPi),
                                  -cfg.maxWheelAngleDeg, cfg.maxWheelAngleDeg);
    }
    out.wheelAngleDeg = detail::approachFloat(prev.wheelAngleDeg, wheelDeg, 60.0f * dt);
    out.steeringWheelAngleDeg = out.wheelAngleDeg * cfg.steeringRatio;

    // ---- Force feedback (computed torque, not emitted to hardware) --------
    const float wheelNorm =
        cfg.maxWheelAngleDeg > 0.0f ? out.wheelAngleDeg / cfg.maxWheelAngleDeg : 0.0f;
    const float aligning =
        static_cast<float>((speedMps * speedMps) * (out.wheelAngleDeg * detail::kPi / 180.0)) *
        0.002f * cfg.ffbGain;
    const float damper = -0.05f * yawRateDegPerSec;
    out.ffbTorque = detail::approachFloat(
        prev.ffbTorque,
        detail::clampf(0.6f * wheelNorm * cfg.ffbGain + aligning + damper, -1.0f, 1.0f),
        8.0f * dt);

    // ---- Rendered heading with visual slip --------------------------------
    out.renderedHeadingDeg =
        bodyHeadingDeg + cfg.slipAngleFactor * out.slipAngleDeg;
    out.valid = true;
    (void)smooth;
    return out;
}

} // namespace sgs
