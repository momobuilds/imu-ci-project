#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "imu/i2c_bus.hpp"
#include "imu/imu_data.hpp"

namespace imu {

enum class AccelRange : std::uint8_t { G2 = 0, G4 = 1, G8 = 2, G16 = 3 };
enum class GyroRange : std::uint8_t { Dps250 = 0, Dps500 = 1, Dps1000 = 2, Dps2000 = 3 };

enum class Status : std::uint8_t {
    Ok,
    BusError,     ///< I2C transfer failed (wiring, address, power)
    WrongDevice,  ///< WHO_AM_I did not match the ICM-20948
};

struct Icm20948Config {
    std::uint8_t address{0x68};  ///< 0x68 with AD0 low, 0x69 with AD0 high
    AccelRange accel_range{AccelRange::G4};
    GyroRange gyro_range{GyroRange::Dps500};
};

/// Driver for the TDK InvenSense ICM-20948 accelerometer + gyroscope.
///
/// Embedded-style: no heap allocation and no exceptions; errors are reported
/// through Status / std::optional. The delay function is injected so tests
/// run instantly and the driver stays independent of the OS.
class Icm20948 {
public:
    using DelayFn = void (*)(std::chrono::milliseconds);

    static constexpr std::uint8_t kWhoAmIValue = 0xEA;

    Icm20948(I2cBus& bus, DelayFn delay, Icm20948Config config = {});

    /// Verify identity, reset, wake the sensor and apply the configured ranges.
    [[nodiscard]] Status init();

    /// Read accelerometer, gyroscope and temperature in one burst transfer.
    /// Returns std::nullopt if not initialised or on a bus error.
    [[nodiscard]] std::optional<ImuData> read();

    [[nodiscard]] bool initialized() const { return initialized_; }

    /// Raw-count to physical-unit conversion factors (exposed for testing).
    [[nodiscard]] static double accel_lsb_per_g(AccelRange range);
    [[nodiscard]] static double gyro_lsb_per_dps(GyroRange range);

private:
    bool select_bank(std::uint8_t bank);
    bool write(std::uint8_t bank, std::uint8_t reg, std::uint8_t value);

    static constexpr std::uint8_t kUnknownBank = 0xFF;

    I2cBus& bus_;
    DelayFn delay_;
    Icm20948Config config_;
    std::uint8_t current_bank_{kUnknownBank};
    bool initialized_{false};
};

}  // namespace imu
