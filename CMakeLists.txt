cmake_minimum_required(VERSION 3.21)

project(imu_ci_project VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(IMU_BUILD_TESTS "Build unit tests" ${PROJECT_IS_TOP_LEVEL})
option(IMU_ENABLE_SANITIZERS "Build with AddressSanitizer and UBSan" OFF)
option(IMU_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

# Compiler warnings, applied to every target of this project.
add_library(imu_warnings INTERFACE)
target_compile_options(imu_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion
                                              -Wsign-conversion -Wold-style-cast)
if(IMU_WARNINGS_AS_ERRORS)
    target_compile_options(imu_warnings INTERFACE -Werror)
endif()

if(IMU_ENABLE_SANITIZERS)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer
                        -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
endif()

# Portable core: driver, filter and ring buffer (no OS dependencies).
add_library(imu
    src/icm20948.cpp
    src/complementary_filter.cpp
)
target_include_directories(imu PUBLIC include)
target_link_libraries(imu PRIVATE imu_warnings)

# Linux-only parts: i2c-dev bus and the logger application.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_library(imu_linux src/linux_i2c_bus.cpp)
    target_link_libraries(imu_linux PUBLIC imu PRIVATE imu_warnings)

    add_executable(imu_logger app/main.cpp)
    target_link_libraries(imu_logger PRIVATE imu_linux imu_warnings)

    include(GNUInstallDirs)
    install(TARGETS imu_logger RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(IMU_BUILD_TESTS)
    include(FetchContent)
    FetchContent_Declare(
        Catch2
        GIT_REPOSITORY https://github.com/catchorg/Catch2.git
        GIT_TAG v3.8.1
    )
    FetchContent_MakeAvailable(Catch2)

    enable_testing()
    add_executable(imu_tests
        tests/test_icm20948.cpp
        tests/test_ring_buffer.cpp
        tests/test_complementary_filter.cpp
    )
    target_link_libraries(imu_tests PRIVATE imu imu_warnings Catch2::Catch2WithMain)

    include(Catch)
    catch_discover_tests(imu_tests)
endif()
