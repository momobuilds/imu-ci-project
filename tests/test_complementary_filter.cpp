#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "imu/complementary_filter.hpp"

namespace {

constexpr double kG = 9.80665;

imu::ImuData level()
{
    imu::ImuData data{};
    data.az = kG;
    return data;
}

}  // namespace

TEST_CASE("accelerometer tilt")
{
    SECTION("level sensor")
    {
        const auto tilt = imu::ComplementaryFilter::accel_tilt(level());
        CHECK(tilt.roll_deg == Catch::Approx(0.0).margin(1e-9));
        CHECK(tilt.pitch_deg == Catch::Approx(0.0).margin(1e-9));
    }

    SECTION("rolled 90 degrees")
    {
        imu::ImuData data{};
        data.ay = kG;
        CHECK(imu::ComplementaryFilter::accel_tilt(data).roll_deg == Catch::Approx(90.0));
    }

    SECTION("pitched nose-up 45 degrees")
    {
        imu::ImuData data{};
        data.ax = -kG * 0.70710678;
        data.az = kG * 0.70710678;
        CHECK(imu::ComplementaryFilter::accel_tilt(data).pitch_deg == Catch::Approx(45.0));
    }
}

TEST_CASE("first update initialises from the accelerometer")
{
    imu::ComplementaryFilter filter;
    imu::ImuData data{};
    data.ay = kG;
    CHECK(filter.update(data, 0.01).roll_deg == Catch::Approx(90.0));
}

TEST_CASE("gyroscope integration dominates short-term")
{
    imu::ComplementaryFilter filter{1.0};  // gyro only
    static_cast<void>(filter.update(level(), 0.01));

    imu::ImuData rotating = level();
    rotating.gx = 10.0;  // deg/s
    for (int i = 0; i < 100; ++i) {
        static_cast<void>(filter.update(rotating, 0.01));  // 1 s total
    }
    CHECK(filter.orientation().roll_deg == Catch::Approx(10.0));
}

TEST_CASE("accelerometer removes gyroscope bias drift")
{
    imu::ComplementaryFilter filter{0.98};
    static_cast<void>(filter.update(level(), 0.01));

    imu::ImuData biased = level();
    biased.gx = 1.0;  // constant 1 deg/s bias while the sensor is still
    for (int i = 0; i < 10000; ++i) {
        static_cast<void>(filter.update(biased, 0.01));
    }
    // Pure integration would drift 100 deg; the filter settles near
    // alpha * bias * dt / (1 - alpha) = 0.49 deg.
    CHECK(filter.orientation().roll_deg == Catch::Approx(0.49).margin(0.01));
}

TEST_CASE("alpha is clamped to [0, 1]")
{
    CHECK(imu::ComplementaryFilter{1.5}.alpha() == 1.0);
    CHECK(imu::ComplementaryFilter{-0.2}.alpha() == 0.0);
}

TEST_CASE("non-positive dt leaves the estimate unchanged")
{
    imu::ComplementaryFilter filter;
    static_cast<void>(filter.update(level(), 0.01));
    imu::ImuData rotating = level();
    rotating.gx = 1000.0;
    CHECK(filter.update(rotating, 0.0).roll_deg == Catch::Approx(0.0).margin(1e-9));
}
