#pragma once

#include <cstdint>
#include <span>

namespace imu {

/// Hardware abstraction for an I2C master.
///
/// Drivers depend only on this interface, so they can be unit-tested
/// against a mock on any host and run on Linux through LinuxI2cBus.
class I2cBus {
public:
    virtual ~I2cBus() = default;

    /// Write one byte to a device register. Returns false on a bus error/NACK.
    virtual bool write_register(std::uint8_t device, std::uint8_t reg, std::uint8_t value) = 0;

    /// Burst-read consecutive registers starting at start_reg into out.
    /// Returns false on a bus error/NACK.
    virtual bool read_registers(std::uint8_t device, std::uint8_t start_reg,
                                std::span<std::uint8_t> out) = 0;
};

}  // namespace imu
