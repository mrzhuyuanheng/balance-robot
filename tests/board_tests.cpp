#include "robot/v4_board.hpp"
#include "robot/v4_output_permit.hpp"
#include "robot/emergency_stop.hpp"
#include "bsp/esp-bsp.h"
#include "driver/gpio.h"
#include "test_support.hpp"
#include <cstring>
#include <cstdint>
#include <algorithm>
#include <vector>

// Compile the actual BSP C sources. Peripheral doubles check wiring and
// ownership, not electrical behavior, RTOS concurrency or the real power gate.
struct Bus
{
    unsigned port;
} buses[2];

struct Device
{
    unsigned address;
} devices[3];

int levels[40] = {};
unsigned bus_calls = 0;
unsigned device_count = 0;
int fail_port = -1;
bool fail_gpio = false;
std::vector<int> writes;
std::vector<std::uint64_t> configurations;

extern "C" esp_err_t gpio_config(const gpio_config_t *config)
{
    CHECK(config->mode == GPIO_MODE_OUTPUT);
    configurations.push_back(config->pin_bit_mask);
    return fail_gpio ? ESP_FAIL : ESP_OK;
}

extern "C" esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level)
{
    CHECK(pin >= 0 && pin < 40);
    if (fail_gpio)
    {
        return ESP_FAIL;
    }
    writes.push_back(pin);
    levels[pin] = static_cast<int>(level);
    return ESP_OK;
}

extern "C" esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *config,
                                        i2c_master_bus_handle_t *out)
{
    ++bus_calls;
    const unsigned port = config->i2c_port;
    CHECK(port < 2);
    CHECK(config->sda_io_num == (port == 0 ? 19 : 23));
    CHECK(config->scl_io_num == (port == 0 ? 18 : 5));
    if (static_cast<int>(port) == fail_port)
    {
        return ESP_FAIL;
    }
    *out = &buses[port];
    return ESP_OK;
}

extern "C" esp_err_t i2c_del_master_bus(i2c_master_bus_handle_t)
{
    return ESP_OK;
}

extern "C" esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus,
                                               const i2c_device_config_t *config,
                                               i2c_master_dev_handle_t *out)
{
    CHECK(bus == &buses[0] || bus == &buses[1]);
    CHECK(config->scl_speed_hz == 400000);
    CHECK(device_count < 3);
    *out = &devices[device_count++];
    (*out)->address = config->device_address;
    return ESP_OK;
}

void disabled()
{
    std::fill(std::begin(levels), std::end(levels), -1);
    CHECK(robot::initialize_disabled_board() == ESP_OK);
    const int pins[] = {12, 32, 33, 25, 26, 27, 14};
    for (int pin : pins)
    {
        CHECK(levels[pin] == 0);
    }
    CHECK(writes.size() >= 7 && configurations.size() == 7);
    for (unsigned i = 0; i < 7; ++i)
    {
        CHECK(writes[i] == pins[i]); // Gate LOW is written before any PWM GPIO.
        CHECK(configurations[i] == (1ULL << pins[i]));
    }
    const auto old = bsp_motor_gate_generation();
    robot::revoke_board_outputs(nullptr);
    CHECK(!bsp_motor_gate_is_enabled());
    CHECK(bsp_motor_gate_generation() != old);
    CHECK(bsp_motor_gate_enable(old) == ESP_ERR_INVALID_STATE);
    CHECK(levels[12] == 0);
}

void shared_buses()
{
    robot::V4Board board;
    CHECK(board.initialize_buses() == ESP_OK);
    CHECK(board.initialize_buses() == ESP_OK);
    CHECK(bus_calls == 2);
    i2c_master_dev_handle_t imu = nullptr, m0 = nullptr, m1 = nullptr;
    CHECK(board.add_device(0, 0x69, imu) == ESP_OK);
    CHECK(board.add_device(0, 0x36, m0) == ESP_OK);
    CHECK(board.add_device(1, 0x36, m1) == ESP_OK);
    CHECK(imu->address == 0x69 && m0->address == 0x36 && m1->address == 0x36);
    CHECK(board.add_device(0, 0x69, imu) == ESP_ERR_INVALID_ARG);
    CHECK(board.add_device(2, 0x69, imu) == ESP_ERR_INVALID_ARG);
}

void partial_failure()
{
    robot::V4Board board;
    i2c_master_dev_handle_t device = nullptr;
    CHECK(board.add_device(0, 0x69, device) == ESP_ERR_INVALID_STATE);
    fail_port = 0;
    CHECK(board.initialize_buses() == ESP_FAIL);
    CHECK(bus_calls == 2); // Failed M0 must not prevent M1 diagnostics.
    CHECK(board.add_device(1, 0x36, device) == ESP_OK);
    fail_port = -1;
    CHECK(board.initialize_buses() == ESP_OK);
    CHECK(bus_calls == 3); // Only the failed port is retried.
}

void initialization_failure()
{
    fail_gpio = true;
    CHECK(robot::initialize_disabled_board() == ESP_FAIL);
    CHECK(!bsp_motor_gate_is_enabled());
    fail_gpio = false;
    CHECK(robot::initialize_disabled_board() == ESP_OK);
    CHECK(levels[12] == 0);
}

void permit_atomic_gate()
{
    std::fill(std::begin(levels), std::end(levels), -1);
    robot::V4OutputPermit permit;
    // Uninitialized permit refuses enable and leaves GPIO12 untouched.
    CHECK(!permit.acquire_enable(0));
    CHECK(!permit.enabled());

    CHECK(permit.initialize() == ESP_OK);
    const int pins[] = {12, 32, 33, 25, 26, 27, 14};
    for (int pin : pins)
    {
        CHECK(levels[pin] == 0);
    }
    CHECK(permit.generation() == 0);
    CHECK(!permit.latched());
    CHECK(!permit.enabled());

    // Wrong generation is rejected atomically.
    CHECK(!permit.acquire_enable(7));
    CHECK(levels[12] == 0 && !permit.enabled());

    // Matching generation enables shared GPIO12 power rail.
    CHECK(permit.acquire_enable(0));
    CHECK(levels[12] == 1 && permit.enabled());

    // Normal Standby/Disarm disable turns off GPIO12 without advancing emergency generation.
    permit.disable();
    CHECK(levels[12] == 0 && !permit.enabled());
    CHECK(permit.generation() == 0 && !permit.latched());
    CHECK(permit.acquire_enable(0));
    CHECK(levels[12] == 1 && permit.enabled());
}

void permit_permanent_latch()
{
    std::fill(std::begin(levels), std::end(levels), -1);
    robot::V4OutputPermit permit;
    CHECK(permit.initialize() == ESP_OK);
    robot::EmergencyStop stop(robot::V4OutputPermit::revoke_callback, &permit);

    CHECK(permit.generation() == stop.generation());
    CHECK(permit.acquire_enable(permit.generation()));
    CHECK(levels[12] == 1 && permit.enabled());

    // EmergencyStop revokes GPIO12, advances unified generation, and permanently latches until
    // reboot. Even passing the NEW generation to acquire_enable MUST fail (zero TOCTOU).
    stop.trigger();
    CHECK(levels[12] == 0);
    CHECK(!permit.enabled());
    CHECK(permit.latched());
    CHECK(stop.latched());
    CHECK(permit.generation() == 1 && stop.generation() == 1);
    CHECK(!permit.acquire_enable(0));
    CHECK(!permit.acquire_enable(permit.generation()));
    CHECK(levels[12] == 0 && !permit.enabled());
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (std::strcmp(argv[1], "disabled") == 0)
    {
        disabled();
    }
    else if (std::strcmp(argv[1], "shared_buses") == 0)
    {
        shared_buses();
    }
    else if (std::strcmp(argv[1], "partial_failure") == 0)
    {
        partial_failure();
    }
    else if (std::strcmp(argv[1], "initialization_failure") == 0)
    {
        initialization_failure();
    }
    else if (std::strcmp(argv[1], "permit_atomic_gate") == 0)
    {
        permit_atomic_gate();
    }
    else if (std::strcmp(argv[1], "permit_permanent_latch") == 0)
    {
        permit_permanent_latch();
    }
    else
    {
        return 2;
    }
}
