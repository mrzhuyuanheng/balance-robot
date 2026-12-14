#include "robot/sensor_decode.hpp"
#include "robot/readonly_sensors.hpp"
#include <array>
#include "test_support.hpp"
#include <cstring>
#include <cmath>

using namespace robot;

void imu()
{
    // Little endian gyro: +32.8 deg/s at 1000 dps range; acceleration +1 g.
    const std::uint8_t data[12] = {0, 0, 0x34, 0x04, 0, 0, 0, 0, 0, 0, 0, 0x40};
    const auto sample = decode_bmi160(data, 123);
    CHECK(sample.valid);
    CHECK(std::fabs(sample.acceleration_mps2.z - 9.80665f) < 1e-5f);
    CHECK(std::fabs(sample.gyro_radps.y - 32.8f * 3.14159265f / 180) < 0.001f);
    CHECK(sample.captured_us == 123);
    std::uint8_t negative[12] = {};
    negative[6] = 0;
    negative[7] = 0xc0;
    CHECK(std::fabs(decode_bmi160(negative, 124).acceleration_mps2.x + 9.80665f) < 1e-5f);
}

void encoder()
{
    CHECK(std::fabs(decode_as5600(0x08, 0) - 3.14159265f) < 1e-5f);
    CHECK(as5600_magnet_ok(0x20));
    CHECK(!as5600_magnet_ok(0));
    CHECK(!as5600_magnet_ok(0x30));
    CHECK(!as5600_magnet_ok(0x28));
    CHECK(std::fabs(decode_as5600(0xf8, 0) - 3.14159265f) < 1e-5f);
}

void freshness()
{
    SampleHealth health;
    CHECK(!health.valid(100, 1000));
    health.success(100);
    CHECK(health.valid(100, 1000));
    CHECK(!health.valid(99, 1000));
    CHECK(!health.valid(1100, 1000));
    health.failure();
    CHECK(!health.valid(101, 1000));
    CHECK(health.captured_us == 100);
    CHECK(health.failures == 1);
    health.success(200);
    CHECK(health.valid(201, 1000));
    CHECK(health.failures == 1);
}

class Registers final : public SensorRegisters
{
public:
    std::array<std::uint8_t, 256> regs{};
    bool fail = false;
    bool corrupt = false;
    int fail_device = -1;
    int fail_register = -1;
    TimeUs clock = 500;
    unsigned writes = 0;

    Registers()
    {
        regs[0] = 0xd1;
        regs[3] = 0x14;
        regs[0x1b] = 0xc0;
    }

    bool read(unsigned device, std::uint8_t reg, std::uint8_t *data, std::size_t size) override
    {
        if (fail || (static_cast<int>(device) == fail_device && reg == fail_register))
        {
            return false;
        }
        if (device == 0)
        {
            for (std::size_t i = 0; i < size; ++i)
            {
                data[i] = regs[reg + i];
            }
            if (corrupt && reg == 0x40)
            {
                data[0] = 0;
            }
        }
        else if (reg == 0x0b)
        {
            data[0] = 0x20;
        }
        else
        {
            data[0] = 0x08;
            data[1] = 0;
        }
        return true;
    }

    bool write(unsigned, std::uint8_t reg, std::uint8_t value) override
    {
        ++writes;
        if (fail)
        {
            return false;
        }
        regs[reg] = value;
        return true;
    }

    void wait_ms(unsigned) override {}

    TimeUs now() override
    {
        return clock++;
    }
};

void polling()
{
    Registers registers;
    ReadonlySensors sensors(registers);
    CHECK(sensors.initialize_imu());
    sensors.poll();
    CHECK(sensors.snapshot().imu_health.valid(505, 100));
    CHECK(sensors.snapshot().encoders[0].health.valid(505, 100));
    CHECK(sensors.snapshot().encoders[1].health.valid(505, 100));
    const auto last = sensors.snapshot().imu_health.captured_us;
    registers.regs[0x1b] = 0;
    sensors.poll();
    CHECK(sensors.snapshot().imu_health.captured_us == last);
    registers.fail = true;
    sensors.poll();
    CHECK(!sensors.snapshot().imu.valid);
    CHECK(sensors.snapshot().imu_health.captured_us == last);
    CHECK(!sensors.snapshot().encoders[1].health.latest_ok);
    registers.fail = false;
    registers.regs[0x1b] = 0xc0;
    sensors.poll();
    CHECK(sensors.snapshot().imu_health.captured_us > last);
    CHECK(sensors.snapshot().imu.valid);
    // Reinitialization failure must invalidate previously valid IMU immediately.
    registers.corrupt = true;
    CHECK(!sensors.initialize_imu());
    CHECK(!sensors.snapshot().imu_initialized);
    CHECK(!sensors.snapshot().imu.valid);
    CHECK(!sensors.snapshot().imu_health.latest_ok);
}

void initialization()
{
    Registers registers;
    registers.regs[0] = 0;
    ReadonlySensors sensors(registers);
    CHECK(!sensors.initialize_imu());
    CHECK(registers.writes == 0);
    registers.regs[0] = 0xd1;
    registers.regs[3] = 0;
    CHECK(!sensors.initialize_imu());
    registers.regs[3] = 0x14;
    CHECK(sensors.initialize_imu());
    CHECK(registers.regs[0x41] == 0x03);
    CHECK(registers.regs[0x43] == 0x01);
}

void isolated_failures()
{
    Registers registers;
    ReadonlySensors sensors(registers);
    CHECK(sensors.initialize_imu());
    sensors.poll();
    const auto imu_time = sensors.snapshot().imu.captured_us;
    const auto m0_time = sensors.snapshot().encoders[0].health.captured_us;
    registers.fail_device = 1;
    registers.fail_register = 0x0c;
    sensors.poll();
    CHECK(!sensors.snapshot().encoders[0].health.latest_ok);
    CHECK(sensors.snapshot().encoders[0].health.captured_us == m0_time);
    CHECK(sensors.snapshot().encoders[1].health.latest_ok);
    CHECK(sensors.snapshot().imu.captured_us > imu_time);
    registers.fail_device = 0;
    const auto last = sensors.snapshot().imu.captured_us;
    sensors.poll();
    CHECK(!sensors.snapshot().imu.valid);
    CHECK(sensors.snapshot().imu.captured_us == last);
    CHECK(sensors.snapshot().encoders[0].health.latest_ok);
    registers.fail_device = -1;
    sensors.poll(); // Restore a genuinely successful sample before testing aging.
    const auto recovered = sensors.snapshot().imu.captured_us;
    CHECK(recovered > last);
    CHECK(sensors.snapshot().imu_health.valid(recovered, 100000));
    registers.regs[0x1b] = 0;
    for (unsigned i = 0; i < 10; ++i)
    {
        sensors.poll();
    }
    CHECK(sensors.snapshot().imu.captured_us == recovered);
    CHECK(sensors.snapshot().imu_health.latest_ok);
    CHECK(!sensors.snapshot().imu_health.valid(recovered + 100000, 100000));
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    if (std::strcmp(argv[1], "imu") == 0)
    {
        imu();
    }
    else if (std::strcmp(argv[1], "encoder") == 0)
    {
        encoder();
    }
    else if (std::strcmp(argv[1], "freshness") == 0)
    {
        freshness();
    }
    else if (std::strcmp(argv[1], "polling") == 0)
    {
        polling();
    }
    else if (std::strcmp(argv[1], "isolated_failures") == 0)
    {
        isolated_failures();
    }
    else if (std::strcmp(argv[1], "initialization") == 0)
    {
        initialization();
    }
    else
    {
        return 2;
    }
}
