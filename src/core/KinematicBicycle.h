#pragma once

#include <algorithm>
#include <cmath>

namespace sgs {

// Simple kinematic bicycle model with a kinematic slip-angle approximation.
// Local metres (x east, y north), yaw in radians (counter-clockwise in the
// x/y plane; callers convert to/from X-Plane heading). Not a full dynamic
// (Pacejka) tire model: slip is a smoothed approximation, and weight transfer
// is applied separately by `Dynamics`. Pure + unit-testable; no X-Plane calls.
struct BicyclePose {
    double x = 0.0;      // east, metres
    double y = 0.0;      // north, metres
    double yawRad = 0.0; // body heading
    float speed = 0.0f;  // m/s
    float slipRad = 0.0f; // slip angle (body vs velocity)
};

namespace detail_bicycle {

constexpr double kPi = 3.14159265358979323846;

inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}

} // namespace detail_bicycle

inline BicyclePose stepBicycle(const BicyclePose& s, float steerRad, float accel,
                               float dt, float wheelbaseMeters, float slipFactor) {
    BicyclePose out = s;
    if (dt <= 0.0f) {
        return out;
    }
    if (!(wheelbaseMeters > 0.1f)) {
        wheelbaseMeters = 3.5f;
    }

    const float v = s.speed;
    const double yawRate =
        static_cast<double>(v) / wheelbaseMeters * std::tan(steerRad); // rad/s
    out.yawRad = s.yawRad + yawRate * dt;

    // Kinematic slip approximation: slip grows with yaw rate * speed, smoothed.
    const double slipTarget =
        slipFactor * yawRate * std::min(1.0, static_cast<double>(v) / 3.0);
    const float slipBlend = std::min(1.0f, 8.0f * dt);
    out.slipRad = s.slipRad + (static_cast<float>(slipTarget) - s.slipRad) * slipBlend;
    out.slipRad = detail_bicycle::clampf(out.slipRad, -0.35f, 0.35f); // ~20 deg

    // Velocity direction lags/leads body by slip; integrate position.
    const double velAngle = out.yawRad + out.slipRad;
    out.x = s.x + static_cast<double>(v) * std::cos(velAngle) * dt;
    out.y = s.y + static_cast<double>(v) * std::sin(velAngle) * dt;

    out.speed = s.speed + accel * dt;
    if (out.speed < 0.0f) {
        out.speed = 0.0f;
    }
    return out;
}

} // namespace sgs
