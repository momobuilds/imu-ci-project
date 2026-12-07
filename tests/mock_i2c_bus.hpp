#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "imu/i2c_bus.hpp"

namespace imu::test {

/// Simulates an ICM-20948 register file (4 banks x 128 registers) so the
/// driver can be tested without hardware. Records every register write.
class MockI2cBus final : public I2cBus {
public:
    struct Write {
        std::uint8_t bank;
        std::uint8_t reg;
        std::uint8_t value;
        bool operator==(const Write&) const = default;
    };

    explicit MockI2cBus(std::uint8_t address = 0x68) : address_(address)
    {
        reg(0, 0x00) = 0xEA;  // WHO_AM_I
    }

    bool write_register(std::uint8_t device, std::uint8_t reg_addr, std::uint8_t value) override
    {
        if (fail || device != address_) {
            return false;
        }
        if (reg_addr == kRegBankSel) {
            bank_ = static_cast<std::uint8_t>((value >> 4U) & 0x03U);
            return true;
        }
        reg(bank_, reg_addr) = value;
        writes.push_back({bank_, reg_addr, value});
        return true;
    }

    bool read_registers(std::uint8_t device, std::uint8_t start_reg,
                        std::span<std::uint8_t> out) override
    {
        if (fail || device != address_ || start_reg + out.size() > kRegsPerBank) {
            return false;
        }
        ++reads;
        for (std::size_t i = 0; i < out.size(); ++i) {
            out[i] = reg(bank_, static_cast<std::uint8_t>(start_reg + i));
        }
        return true;
    }

    std::uint8_t& reg(std::uint8_t bank, std::uint8_t reg_addr)
    {
        return registers_.at(bank).at(reg_addr);
    }

    /// Store a big-endian 16-bit value at reg_addr / reg_addr+1 in bank 0.
    void set_int16(std::uint8_t reg_addr, std::int16_t value)
    {
        const auto raw = static_cast<std::uint16_t>(value);
        reg(0, reg_addr) = static_cast<std::uint8_t>(raw >> 8U);
        reg(0, static_cast<std::uint8_t>(reg_addr + 1)) = static_cast<std::uint8_t>(raw & 0xFFU);
    }

    std::uint8_t current_bank() const { return bank_; }

    bool fail{false};
    std::vector<Write> writes;
    int reads{0};

private:
    static constexpr std::uint8_t kRegBankSel = 0x7F;
    static constexpr std::size_t kRegsPerBank = 128;

    std::uint8_t address_;
    std::uint8_t bank_{0};
    std::array<std::array<std::uint8_t, kRegsPerBank>, 4> registers_{};
};

}  // namespace imu::test
