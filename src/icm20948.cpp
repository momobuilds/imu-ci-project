#include "imu/icm20948.hpp"

#include <array>

namespace imu {

namespace {

// Register map (ICM-20948 datasheet DS-000189). Registers are split into
// four user banks selected through REG_BANK_SEL, which exists in every bank.
constexpr std::uint8_t kRegBankSel = 0x7F;

// Bank 0
constexpr std::uint8_t kWhoAmI = 0x00;
constexpr std::uint8_t kPwrMgmt1 = 0x06;
constexpr std::uint8_t kPwrMgmt2 = 0x07;
constexpr std::uint8_t kAccelXoutH = 0x2D;  // accel(6) gyro(6) temp(2) follow

// Bank 2
constexpr std::uint8_t kGyroConfig1 = 0x01;
constexpr std::uint8_t kAccelConfig = 0x14;

constexpr std::uint8_t kDeviceReset = 0x80;
constexpr std::uint8_t kClockAutoSelect = 0x01;  // wake (SLEEP=0), best clock
constexpr std::uint8_t kEnableAccelGyro = 0x00;
constexpr std::uint8_t kDlpfEnable = 0x01;  // FCHOICE bit

constexpr std::size_t kBurstLength = 14;

constexpr double kStandardGravity = 9.80665;  // m/s^2
constexpr double kTempSensitivity = 333.87;   // LSB/deg C
constexpr double kTempOffsetDegC = 21.0;

constexpr auto kResetDelay = std::chrono::milliseconds{100};
constexpr auto kStartupDelay = std::chrono::milliseconds{50};

std::int16_t to_int16(std::uint8_t high, std::uint8_t low)
{
    return static_cast<std::int16_t>(static_cast<std::uint16_t>((high << 8U) | low));
}

}  // namespace

Icm20948::Icm20948(I2cBus& bus, DelayFn delay, Icm20948Config config)
    : bus_(bus), delay_(delay), config_(config)
{
}

double Icm20948::accel_lsb_per_g(AccelRange range)
{
    switch (range) {
        case AccelRange::G2:
            return 16384.0;
        case AccelRange::G4:
            return 8192.0;
        case AccelRange::G8:
            return 4096.0;
        case AccelRange::G16:
            return 2048.0;
    }
    return 16384.0;
}

double Icm20948::gyro_lsb_per_dps(GyroRange range)
{
    switch (range) {
        case GyroRange::Dps250:
            return 131.0;
        case GyroRange::Dps500:
            return 65.5;
        case GyroRange::Dps1000:
            return 32.8;
        case GyroRange::Dps2000:
            return 16.4;
    }
    return 131.0;
}

bool Icm20948::select_bank(std::uint8_t bank)
{
    if (bank == current_bank_) {
        return true;
    }
    if (!bus_.write_register(config_.address, kRegBankSel, static_cast<std::uint8_t>(bank << 4U))) {
        current_bank_ = kUnknownBank;
        return false;
    }
    current_bank_ = bank;
    return true;
}

bool Icm20948::write(std::uint8_t bank, std::uint8_t reg, std::uint8_t value)
{
    return select_bank(bank) && bus_.write_register(config_.address, reg, value);
}

Status Icm20948::init()
{
    initialized_ = false;
    current_bank_ = kUnknownBank;

    std::array<std::uint8_t, 1> who_am_i{};
    if (!select_bank(0) || !bus_.read_registers(config_.address, kWhoAmI, who_am_i)) {
        return Status::BusError;
    }
    if (who_am_i[0] != kWhoAmIValue) {
        return Status::WrongDevice;
    }

    if (!write(0, kPwrMgmt1, kDeviceReset)) {
        return Status::BusError;
    }
    delay_(kResetDelay);
    current_bank_ = kUnknownBank;  // reset returns the device to bank 0

    const auto gyro_cfg = static_cast<std::uint8_t>(
        (static_cast<std::uint8_t>(config_.gyro_range) << 1U) | kDlpfEnable);
    const auto accel_cfg = static_cast<std::uint8_t>(
        (static_cast<std::uint8_t>(config_.accel_range) << 1U) | kDlpfEnable);

    const bool ok = write(0, kPwrMgmt1, kClockAutoSelect) &&
                    write(0, kPwrMgmt2, kEnableAccelGyro) && write(2, kGyroConfig1, gyro_cfg) &&
                    write(2, kAccelConfig, accel_cfg) && select_bank(0);
    if (!ok) {
        return Status::BusError;
    }
    delay_(kStartupDelay);

    initialized_ = true;
    return Status::Ok;
}

std::optional<ImuData> Icm20948::read()
{
    if (!initialized_) {
        return std::nullopt;
    }

    std::array<std::uint8_t, kBurstLength> raw{};
    if (!select_bank(0) || !bus_.read_registers(config_.address, kAccelXoutH, raw)) {
        return std::nullopt;
    }

    const double accel_scale = kStandardGravity / accel_lsb_per_g(config_.accel_range);
    const double gyro_scale = 1.0 / gyro_lsb_per_dps(config_.gyro_range);

    ImuData data{};
    data.ax = to_int16(raw[0], raw[1]) * accel_scale;
    data.ay = to_int16(raw[2], raw[3]) * accel_scale;
    data.az = to_int16(raw[4], raw[5]) * accel_scale;
    data.gx = to_int16(raw[6], raw[7]) * gyro_scale;
    data.gy = to_int16(raw[8], raw[9]) * gyro_scale;
    data.gz = to_int16(raw[10], raw[11]) * gyro_scale;
    data.temperature = to_int16(raw[12], raw[13]) / kTempSensitivity + kTempOffsetDegC;
    return data;
}

}  // namespace imu
