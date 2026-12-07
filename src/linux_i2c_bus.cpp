#include "imu/linux_i2c_bus.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <limits>
#include <utility>

namespace imu {

std::optional<LinuxI2cBus> LinuxI2cBus::open(const std::string& device_path)
{
    const int fd = ::open(device_path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        return std::nullopt;
    }
    return LinuxI2cBus{fd};
}

LinuxI2cBus::LinuxI2cBus(LinuxI2cBus&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}

LinuxI2cBus& LinuxI2cBus::operator=(LinuxI2cBus&& other) noexcept
{
    if (this != &other) {
        close_fd();
        fd_ = std::exchange(other.fd_, -1);
    }
    return *this;
}

LinuxI2cBus::~LinuxI2cBus() { close_fd(); }

void LinuxI2cBus::close_fd()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool LinuxI2cBus::write_register(std::uint8_t device, std::uint8_t reg, std::uint8_t value)
{
    std::array<std::uint8_t, 2> payload{reg, value};
    i2c_msg message{};
    message.addr = device;
    message.flags = 0;
    message.len = static_cast<__u16>(payload.size());
    message.buf = payload.data();

    i2c_rdwr_ioctl_data transfer{&message, 1};
    return ::ioctl(fd_, I2C_RDWR, &transfer) == 1;
}

bool LinuxI2cBus::read_registers(std::uint8_t device, std::uint8_t start_reg,
                                 std::span<std::uint8_t> out)
{
    if (out.empty() || out.size() > std::numeric_limits<__u16>::max()) {
        return false;
    }

    // Write the start register, then read with a repeated START (no STOP in
    // between), so the register pointer cannot be changed by another master.
    std::array<i2c_msg, 2> messages{};
    messages[0].addr = device;
    messages[0].flags = 0;
    messages[0].len = 1;
    messages[0].buf = &start_reg;

    messages[1].addr = device;
    messages[1].flags = I2C_M_RD;
    messages[1].len = static_cast<__u16>(out.size());
    messages[1].buf = out.data();

    i2c_rdwr_ioctl_data transfer{messages.data(), static_cast<__u32>(messages.size())};
    return ::ioctl(fd_, I2C_RDWR, &transfer) == static_cast<int>(messages.size());
}

}  // namespace imu
