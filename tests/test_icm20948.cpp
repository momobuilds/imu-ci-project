#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <vector>

#include "imu/icm20948.hpp"
#include "mock_i2c_bus.hpp"

using imu::test::MockI2cBus;

namespace {

std::vector<std::chrono::milliseconds> g_delays;

void record_delay(std::chrono::milliseconds duration) { g_delays.push_back(duration); }

constexpr double kG = 9.80665;

}  // namespace

TEST_CASE("init configures the ICM-20948")
{
    g_delays.clear();
    MockI2cBus bus;
    imu::Icm20948 sensor{bus, record_delay};

    REQUIRE(sensor.init() == imu::Status::Ok);
    REQUIRE(sensor.initialized());

    SECTION("device reset happens before wake-up, with a delay after reset")
    {
        const auto reset =
            std::find(bus.writes.begin(), bus.writes.end(), MockI2cBus::Write{0, 0x06, 0x80});
        const auto wake =
            std::find(bus.writes.begin(), bus.writes.end(), MockI2cBus::Write{0, 0x06, 0x01});
        REQUIRE(reset != bus.writes.end());
        REQUIRE(wake != bus.writes.end());
        CHECK(reset < wake);
        REQUIRE_FALSE(g_delays.empty());
        CHECK(g_delays.front() >= std::chrono::milliseconds{100});
    }

    SECTION("accelerometer and gyroscope are enabled") { CHECK(bus.reg(0, 0x07) == 0x00); }

    SECTION("default ranges are +-4 g and +-500 dps with DLPF on (bank 2)")
    {
        CHECK(bus.reg(2, 0x14) == 0x03);  // ACCEL_CONFIG: FS_SEL=1, FCHOICE=1
        CHECK(bus.reg(2, 0x01) == 0x03);  // GYRO_CONFIG_1: FS_SEL=1, FCHOICE=1
    }

    SECTION("driver leaves the device in bank 0") { CHECK(bus.current_bank() == 0); }
}

TEST_CASE("init applies custom ranges and address")
{
    MockI2cBus bus{0x69};
    imu::Icm20948 sensor{bus,
                         record_delay,
                         {.address = 0x69,
                          .accel_range = imu::AccelRange::G16,
                          .gyro_range = imu::GyroRange::Dps2000}};

    REQUIRE(sensor.init() == imu::Status::Ok);
    CHECK(bus.reg(2, 0x14) == 0x07);
    CHECK(bus.reg(2, 0x01) == 0x07);
}

TEST_CASE("init reports a wrong device")
{
    MockI2cBus bus;
    bus.reg(0, 0x00) = 0x71;  // e.g. an MPU-9250 on the bus
    imu::Icm20948 sensor{bus, record_delay};

    CHECK(sensor.init() == imu::Status::WrongDevice);
    CHECK_FALSE(sensor.initialized());
    CHECK(bus.writes.empty());  // nothing written to an unknown device
}

TEST_CASE("init reports bus errors")
{
    SECTION("bus down")
    {
        MockI2cBus bus;
        bus.fail = true;
        imu::Icm20948 sensor{bus, record_delay};
        CHECK(sensor.init() == imu::Status::BusError);
    }

    SECTION("wrong address (NACK)")
    {
        MockI2cBus bus{0x69};
        imu::Icm20948 sensor{bus, record_delay};  // default 0x68
        CHECK(sensor.init() == imu::Status::BusError);
    }
}

TEST_CASE("read converts raw counts to physical units")
{
    MockI2cBus bus;
    imu::Icm20948 sensor{bus, record_delay};  // +-4 g (8192 LSB/g), +-500 dps (65.5 LSB/dps)
    REQUIRE(sensor.init() == imu::Status::Ok);

    bus.set_int16(0x2D, -8192);  // ax = -1 g
    bus.set_int16(0x2F, 4096);   // ay = 0.5 g
    bus.set_int16(0x31, 8192);   // az = 1 g
    bus.set_int16(0x33, 655);    // gx = 10 dps
    bus.set_int16(0x35, -131);   // gy = -2 dps
    bus.set_int16(0x37, 0);      // gz = 0
    bus.set_int16(0x39, 3339);   // ~ 31 deg C

    const auto data = sensor.read();
    REQUIRE(data.has_value());
    CHECK(data->ax == Catch::Approx(-kG));
    CHECK(data->ay == Catch::Approx(0.5 * kG));
    CHECK(data->az == Catch::Approx(kG));
    CHECK(data->gx == Catch::Approx(10.0));
    CHECK(data->gy == Catch::Approx(-2.0));
    CHECK(data->gz == Catch::Approx(0.0));
    CHECK(data->temperature == Catch::Approx(31.0).margin(0.01));
}

TEST_CASE("read uses a single burst transfer")
{
    MockI2cBus bus;
    imu::Icm20948 sensor{bus, record_delay};
    REQUIRE(sensor.init() == imu::Status::Ok);

    const int reads_before = bus.reads;
    REQUIRE(sensor.read().has_value());
    CHECK(bus.reads - reads_before == 1);
}

TEST_CASE("read fails safely")
{
    MockI2cBus bus;
    imu::Icm20948 sensor{bus, record_delay};

    SECTION("before init") { CHECK_FALSE(sensor.read().has_value()); }

    SECTION("on a bus error")
    {
        REQUIRE(sensor.init() == imu::Status::Ok);
        bus.fail = true;
        CHECK_FALSE(sensor.read().has_value());
    }
}

TEST_CASE("scale factors match the datasheet")
{
    CHECK(imu::Icm20948::accel_lsb_per_g(imu::AccelRange::G2) == 16384.0);
    CHECK(imu::Icm20948::accel_lsb_per_g(imu::AccelRange::G16) == 2048.0);
    CHECK(imu::Icm20948::gyro_lsb_per_dps(imu::GyroRange::Dps250) == 131.0);
    CHECK(imu::Icm20948::gyro_lsb_per_dps(imu::GyroRange::Dps2000) == 16.4);
}
