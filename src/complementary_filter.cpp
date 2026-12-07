#include "imu/complementary_filter.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace imu {

namespace {
constexpr double kRadToDeg = 180.0 / std::numbers::pi;
}

ComplementaryFilter::ComplementaryFilter(double alpha) : alpha_(std::clamp(alpha, 0.0, 1.0)) {}

Orientation ComplementaryFilter::accel_tilt(const ImuData& sample)
{
    Orientation tilt{};
    tilt.roll_deg = std::atan2(sample.ay, sample.az) * kRadToDeg;
    tilt.pitch_deg = std::atan2(-sample.ax, std::hypot(sample.ay, sample.az)) * kRadToDeg;
    return tilt;
}

Orientation ComplementaryFilter::update(const ImuData& sample, double dt_s)
{
    const Orientation tilt = accel_tilt(sample);

    if (!initialized_ || dt_s <= 0.0) {
        if (!initialized_) {
            state_ = tilt;
            initialized_ = true;
        }
        return state_;
    }

    const double gyro_roll = state_.roll_deg + sample.gx * dt_s;
    const double gyro_pitch = state_.pitch_deg + sample.gy * dt_s;

    state_.roll_deg = alpha_ * gyro_roll + (1.0 - alpha_) * tilt.roll_deg;
    state_.pitch_deg = alpha_ * gyro_pitch + (1.0 - alpha_) * tilt.pitch_deg;
    return state_;
}

}  // namespace imu
