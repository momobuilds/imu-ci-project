#pragma once

namespace imu {

/// One IMU sample in physical units.
struct ImuData {
    double ax{};  ///< Acceleration X [m/s^2]
    double ay{};  ///< Acceleration Y [m/s^2]
    double az{};  ///< Acceleration Z [m/s^2]

    double gx{};  ///< Angular rate X [deg/s]
    double gy{};  ///< Angular rate Y [deg/s]
    double gz{};  ///< Angular rate Z [deg/s]

    double temperature{};  ///< Die temperature [deg C]
};

}  // namespace imu
