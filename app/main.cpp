// imu_logger: reads an ICM-20948 over Linux I2C at a fixed rate, estimates
// roll/pitch with a complementary filter and streams CSV to stdout.
//
// Usage: imu_logger [--bus /dev/i2c-1] [--address 0x68] [--rate 100] [--count 0]

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <thread>

#include "imu/complementary_filter.hpp"
#include "imu/icm20948.hpp"
#include "imu/linux_i2c_bus.hpp"
#include "imu/ring_buffer.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handle_signal(int /*signal*/) { g_stop = 1; }

struct Options {
    std::string bus{"/dev/i2c-1"};
    std::uint8_t address{0x68};
    double rate_hz{100.0};
    long count{0};  // 0 = run until SIGINT/SIGTERM
};

bool parse_options(int argc, char** argv, Options& options)
{
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (i + 1 >= argc) {
            return false;
        }
        const char* value = argv[++i];
        if (arg == "--bus") {
            options.bus = value;
        } else if (arg == "--address") {
            options.address = static_cast<std::uint8_t>(std::strtoul(value, nullptr, 0));
        } else if (arg == "--rate") {
            options.rate_hz = std::strtod(value, nullptr);
        } else if (arg == "--count") {
            options.count = std::strtol(value, nullptr, 10);
        } else {
            return false;
        }
    }
    return options.rate_hz > 0.0 && options.rate_hz <= 1000.0 && options.count >= 0 &&
           (options.address == 0x68 || options.address == 0x69);
}

void sleep_for(std::chrono::milliseconds duration) { std::this_thread::sleep_for(duration); }

struct Sample {
    double t_s{};
    imu::ImuData data{};
    imu::Orientation orientation{};
};

template <std::size_t N>
void flush(imu::RingBuffer<Sample, N>& buffer)
{
    while (auto sample = buffer.pop()) {
        const auto& d = sample->data;
        std::printf("%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n", sample->t_s, d.ax, d.ay,
                    d.az, d.gx, d.gy, d.gz, d.temperature, sample->orientation.roll_deg,
                    sample->orientation.pitch_deg);
    }
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv)
{
    Options options;
    if (!parse_options(argc, argv, options)) {
        std::fprintf(stderr,
                     "usage: %s [--bus /dev/i2c-1] [--address 0x68|0x69] [--rate 1-1000] "
                     "[--count N]\n",
                     argv[0]);
        return EXIT_FAILURE;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    auto bus = imu::LinuxI2cBus::open(options.bus);
    if (!bus) {
        std::fprintf(stderr, "cannot open %s (is I2C enabled? are you in the i2c group?)\n",
                     options.bus.c_str());
        return EXIT_FAILURE;
    }

    imu::Icm20948 sensor{*bus, sleep_for, imu::Icm20948Config{.address = options.address}};
    if (const auto status = sensor.init(); status != imu::Status::Ok) {
        std::fprintf(stderr, "ICM-20948 init failed: %s\n",
                     status == imu::Status::WrongDevice ? "wrong WHO_AM_I" : "I2C error");
        return EXIT_FAILURE;
    }

    imu::ComplementaryFilter filter;
    imu::RingBuffer<Sample, 32> buffer;  // batch output to reduce write() calls

    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / options.rate_hz));
    const auto start = std::chrono::steady_clock::now();
    auto next = start;
    auto previous = start;
    long read_errors = 0;

    std::printf("t_s,ax,ay,az,gx,gy,gz,temp_c,roll_deg,pitch_deg\n");

    for (long n = 0; g_stop == 0 && (options.count == 0 || n < options.count); ++n) {
        next += period;
        std::this_thread::sleep_until(next);

        const auto now = std::chrono::steady_clock::now();
        const auto sample = sensor.read();
        if (!sample) {
            ++read_errors;
            continue;
        }

        const double dt = std::chrono::duration<double>(now - previous).count();
        previous = now;

        const Sample entry{std::chrono::duration<double>(now - start).count(), *sample,
                           filter.update(*sample, dt)};
        if (!buffer.push(entry)) {
            flush(buffer);
            static_cast<void>(buffer.push(entry));
        }
    }
    flush(buffer);

    if (read_errors > 0) {
        std::fprintf(stderr, "%ld read errors\n", read_errors);
    }
    return EXIT_SUCCESS;
}
