# IMU CI Project

[![C++ CI](https://github.com/momobuilds/imu-ci-project/actions/workflows/ci.yml/badge.svg)](https://github.com/momobuilds/imu-ci-project/actions/workflows/ci.yml)

A C++20 driver and logger for the **TDK InvenSense ICM-20948** IMU on
**Embedded Linux** (Raspberry Pi), built with a professional workflow:
hardware abstraction, unit tests with mocks, sanitizers, cross-compilation
and CI-gated pull requests.

## Features

- **ICM-20948 driver** (`Icm20948`): WHO_AM_I check, reset and wake-up
  sequence, register-bank handling, configurable accelerometer (±2–16 g)
  and gyroscope (±250–2000 dps) ranges, single 14-byte burst read
  converted to m/s², deg/s and °C.
- **Hardware abstraction** (`I2cBus`): the driver depends only on an
  interface, implemented by `LinuxI2cBus` (Linux `i2c-dev`, `I2C_RDWR`
  with repeated START) and by a register-level mock in the tests.
- **Embedded-style C++**: no heap allocation or exceptions in the driver;
  errors through `Status` / `std::optional`; RAII ownership of the file
  descriptor; injected delay function.
- **`RingBuffer<T, N>`**: fixed-capacity, allocation-free FIFO template.
- **`ComplementaryFilter`**: roll/pitch estimation fusing gyroscope
  integration with accelerometer tilt (removes gyro bias drift).
- **`imu_logger`** app: fixed-rate sampling, CSV output, clean shutdown on
  SIGINT/SIGTERM, ready to run as a **systemd** service.

## Architecture

```text
 app/main.cpp (imu_logger)
        │
        ├── ComplementaryFilter ── RingBuffer<Sample, 32>
        │
     Icm20948 driver  ──depends on──►  I2cBus (interface)
                                          ├── LinuxI2cBus  (/dev/i2c-1, Raspberry Pi)
                                          └── MockI2cBus   (unit tests, any host)
```

## Build and test (any host)

```bash
cmake -S . -B build -DIMU_ENABLE_SANITIZERS=ON -DIMU_WARNINGS_AS_ERRORS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

The driver, filter and ring buffer build on macOS and Linux; the Linux I2C
bus and `imu_logger` build only on Linux.

## Run on a Raspberry Pi

Wiring (3.3 V): VIN→3V3, GND→GND, SDA→GPIO2 (pin 3), SCL→GPIO3 (pin 5).

```bash
sudo raspi-config nonint do_i2c 0      # enable I2C
i2cdetect -y 1                         # expect 0x68 (or 0x69)

cmake -S . -B build -DIMU_BUILD_TESTS=OFF && cmake --build build
./build/imu_logger --bus /dev/i2c-1 --rate 100 --count 500 > imu.csv
```

### Cross-compile from x86_64 Linux

```bash
sudo apt-get install g++-aarch64-linux-gnu
cmake -S . -B build-pi -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/aarch64-linux-gnu.cmake \
      -DIMU_BUILD_TESTS=OFF
cmake --build build-pi
scp build-pi/imu_logger pi@raspberrypi.local:/tmp/
```

### Run as a systemd service

```bash
sudo install -m 755 build/imu_logger /usr/local/bin/
sudo cp deploy/imu-logger.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now imu-logger
journalctl -u imu-logger -f
```

## CI/CD

GitHub Actions runs on every pull request:

| Job | What it checks |
|---|---|
| clang-format | Code style (pinned clang-format version) |
| test (gcc / clang, sanitizers) | Warnings as errors, AddressSanitizer + UBSan, all unit tests |
| cross-compile (aarch64) | Builds `imu_logger` for the Raspberry Pi and uploads the binary |
| build-and-test | Gate: required to pass before merging into the protected `main` branch |

## Project layout

```text
include/imu/   public headers (driver, bus interface, ring buffer, filter)
src/           implementations (portable core + Linux I2C bus)
app/           imu_logger application
tests/         Catch2 unit tests and the mock I2C bus
cmake/         cross-compilation toolchain
deploy/        systemd service
```
