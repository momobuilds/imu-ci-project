#pragma once

#include "imu/imu_data.hpp"

namespace imu {

struct Orientation {
    double roll_deg{};
    double pitch_deg{};
};

/// Complementary filter fusing gyroscope integration (accurate short-term)
/// with accelerometer tilt (drift-free long-term) to estimate roll and pitch.
class ComplementaryFilter {
public:
    /// alpha is the gyroscope weight in [0, 1]; values outside are clamped.
    explicit ComplementaryFilter(double alpha = 0.98);

    /// Update with a new sample taken dt_s seconds after the previous one.
    /// The first call initialises the estimate from the accelerometer.
    Orientation update(const ImuData& sample, double dt_s);

    [[nodiscard]] Orientation orientation() const { return state_; }
    [[nodiscard]] double alpha() const { return alpha_; }
    void reset() { initialized_ = false; }

    /// Tilt from gravity alone (valid when the sensor is not accelerating).
    [[nodiscard]] static Orientation accel_tilt(const ImuData& sample);

private:
    double alpha_;
    Orientation state_{};
    bool initialized_{false};
};

}  // namespace imu
