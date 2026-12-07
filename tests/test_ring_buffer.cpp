#include <catch2/catch_test_macros.hpp>

#include "imu/ring_buffer.hpp"

TEST_CASE("RingBuffer starts empty")
{
    imu::RingBuffer<int, 3> buffer;
    CHECK(buffer.empty());
    CHECK_FALSE(buffer.full());
    CHECK(buffer.size() == 0);
    CHECK(buffer.capacity() == 3);
    CHECK(buffer.front() == nullptr);
    CHECK_FALSE(buffer.pop().has_value());
}

TEST_CASE("RingBuffer is FIFO")
{
    imu::RingBuffer<int, 3> buffer;
    CHECK(buffer.push(1));
    CHECK(buffer.push(2));
    REQUIRE(buffer.front() != nullptr);
    CHECK(*buffer.front() == 1);
    CHECK(buffer.pop() == 1);
    CHECK(buffer.pop() == 2);
    CHECK(buffer.empty());
}

TEST_CASE("RingBuffer rejects pushes when full")
{
    imu::RingBuffer<int, 2> buffer;
    CHECK(buffer.push(1));
    CHECK(buffer.push(2));
    CHECK(buffer.full());
    CHECK_FALSE(buffer.push(3));
    CHECK(buffer.pop() == 1);
    CHECK(buffer.pop() == 2);
}

TEST_CASE("RingBuffer push_overwrite drops the oldest item")
{
    imu::RingBuffer<int, 3> buffer;
    for (int i = 1; i <= 5; ++i) {
        buffer.push_overwrite(i);
    }
    CHECK(buffer.size() == 3);
    CHECK(buffer.pop() == 3);
    CHECK(buffer.pop() == 4);
    CHECK(buffer.pop() == 5);
}

TEST_CASE("RingBuffer wraps around many times")
{
    imu::RingBuffer<int, 4> buffer;
    for (int i = 0; i < 1000; ++i) {
        REQUIRE(buffer.push(i));
        REQUIRE(buffer.pop() == i);
    }
    CHECK(buffer.empty());
}

TEST_CASE("RingBuffer clear empties the buffer")
{
    imu::RingBuffer<int, 2> buffer;
    buffer.push_overwrite(1);
    buffer.push_overwrite(2);
    buffer.clear();
    CHECK(buffer.empty());
    CHECK(buffer.push(7));
    CHECK(buffer.pop() == 7);
}
