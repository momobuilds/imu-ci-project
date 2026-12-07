#pragma once

#include <optional>
#include <string>

#include "imu/i2c_bus.hpp"

namespace imu {

/// I2cBus implementation on the Linux i2c-dev interface (/dev/i2c-N),
/// e.g. /dev/i2c-1 on a Raspberry Pi. Owns the file descriptor (RAII).
class LinuxI2cBus final : public I2cBus {
public:
    /// Open an i2c-dev adapter. Returns std::nullopt if it cannot be opened.
    static std::optional<LinuxI2cBus> open(const std::string& device_path);

    LinuxI2cBus(const LinuxI2cBus&) = delete;
    LinuxI2cBus& operator=(const LinuxI2cBus&) = delete;
    LinuxI2cBus(LinuxI2cBus&& other) noexcept;
    LinuxI2cBus& operator=(LinuxI2cBus&& other) noexcept;
    ~LinuxI2cBus() override;

    bool write_register(std::uint8_t device, std::uint8_t reg, std::uint8_t value) override;
    bool read_registers(std::uint8_t device, std::uint8_t start_reg,
                        std::span<std::uint8_t> out) override;

private:
    explicit LinuxI2cBus(int fd) : fd_(fd) {}
    void close_fd();

    int fd_{-1};
};

}  // namespace imu
