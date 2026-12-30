#include "robot/sensor_decode.hpp"
#include "robot/sample_health.hpp"
#include "robot/bmi160.hpp"
#include "robot/as5600.hpp"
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

class Registers final : public RegisterIO
{
public:
    std::array<std::uint8_t, 256> regs{};
    bool fail = false;
    bool corrupt = false;
    int fail_register = -1;
    unsigned writes = 0;
    unsigned status_reads = 0;
    unsigned angle_reads = 0;
    TimeUs clock = 500;

    Registers()
    {
        regs[0] = 0xd1;
        regs[3] = 0x14;
        regs[0x1b] = 0xc0;
        regs[0x0b] = 0x20;
    }

    bool read(std::uint8_t reg, std::uint8_t *data, std::size_t size) override
    {
        if (reg == 0x0b)
        {
            ++status_reads;
        }
        if (reg == 0x0c)
        {
            ++angle_reads;
        }
        if (fail || reg == fail_register)
        {
            return false;
        }
        for (std::size_t i = 0; i < size; ++i)
        {
            data[i] = regs[reg + i];
        }
        if (corrupt && reg == 0x40)
        {
            data[0] = 0;
        }
        return true;
    }

    bool write(std::uint8_t reg, std::uint8_t value) override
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
    Registers r;
    Bmi160 imu(r);
    CHECK(imu.initialize());
    const auto sample = imu.read();
    CHECK(sample.valid && sample.captured_us == 500);
    r.regs[0x1b] = 0;
    CHECK(imu.read().captured_us == sample.captured_us);
    r.fail = true;
    CHECK(!imu.read().valid);
    CHECK(imu.health().captured_us == 500);
    r.fail = false;
    r.regs[0x1b] = 0xc0;
    CHECK(imu.read().valid);
    CHECK(imu.health().captured_us > 500);
    r.corrupt = true;
    CHECK(!imu.initialize());
    CHECK(!imu.initialized() && !imu.read().valid && !imu.health().latest_ok);
}

void initialization()
{
    Registers r;
    Bmi160 imu(r);
    r.regs[0] = 0;
    CHECK(!imu.initialize() && r.writes == 0);
    r.regs[0] = 0xd1;
    r.regs[3] = 0;
    CHECK(!imu.initialize());
    r.regs[3] = 0x14;
    CHECK(imu.initialize());
    CHECK(r.regs[0x40] == 0x29 && r.regs[0x42] == 0x29);
    CHECK(r.regs[0x41] == 3 && r.regs[0x43] == 1);
}

void isolated_failures()
{
    Registers r, e0, e1;
    Bmi160 imu(r);
    As5600 m0(e0), m1(e1);
    CHECK(imu.initialize());
    auto initial = imu.read();
    const auto first = m0.read();
    CHECK(first.valid && m1.read().valid);
    e0.fail_register = 0x0c;
    CHECK(!m0.read().valid && m0.health().captured_us == first.captured_us);
    CHECK(m1.read().valid && imu.read().valid);
    r.fail_register = 0x0c;
    CHECK(!imu.read().valid && m1.read().valid);
    r.fail_register = -1;
    const auto recovered = imu.read();
    CHECK(recovered.valid && recovered.captured_us > initial.captured_us);
    r.regs[0x1b] = 0;
    for (unsigned i = 0; i < 10; ++i)
    {
        CHECK(imu.read().captured_us == recovered.captured_us);
    }
    CHECK(imu.health().latest_ok);
    CHECK(!imu.health().valid(recovered.captured_us + 100000, 100000));
    e0.fail_register = -1;
    e0.regs[0x0b] = 0x30;
    CHECK(!m0.read().valid);
    e0.regs[0x0b] = 0x20;
    CHECK(m0.read().valid);
}

void decimated_status()
{
    // Interval=20, initial_phase=2 checks magnet status on ticks 1, 4, 24, 44...
    // so 1kHz M0 status checks never collide with 200Hz BMI160 ticks (5, 10, 15, 20...).
    Registers r;
    r.regs[0x0c] = 0x04;
    As5600 encoder(r, 20, 2);
    for (unsigned tick = 1; tick <= 45; ++tick)
    {
        const unsigned before = r.status_reads;
        CHECK(encoder.read().valid);
        const bool checked = r.status_reads > before;
        if (tick % 5 == 0)
        {
            CHECK(!checked);
        }
        if (tick == 1 || tick == 4 || tick == 24 || tick == 44)
        {
            CHECK(checked);
        }
    }
    CHECK(r.angle_reads == 45);
    CHECK(r.status_reads == 4);

    // Any angle read failure forces immediate magnet status re-verification on recovery.
    r.fail_register = 0x0c;
    CHECK(!encoder.read().valid);
    r.fail_register = -1;
    const unsigned before_recovery = r.status_reads;
    CHECK(encoder.read().valid);
    CHECK(r.status_reads == before_recovery + 1);

    // Regression: after LoopCadence::seed() resets phase to 0, resync_status_phase() must align
    // M0 (phase=2) and M1 (phase=10) 0x0B reads back onto 2ms slow slices (tick % 4 == 0).
    Registers r2;
    r2.regs[0x0c] = 0x04;
    Registers r3;
    r3.regs[0x0c] = 0x04;
    As5600 m0(r2, 16, 2);
    As5600 m1(r3, 16, 10);
    for (unsigned i = 0; i < 5; ++i)
    {
        CHECK(m0.read().valid);
        CHECK(m1.read().valid);
    }
    m0.resync_status_phase();
    m1.resync_status_phase();
    for (unsigned tick = 1; tick <= 32; ++tick)
    {
        const unsigned b0 = r2.status_reads;
        const unsigned b1 = r3.status_reads;
        CHECK(m0.read().valid);
        CHECK(m1.read().valid);
        const bool c0 = r2.status_reads > b0;
        const bool c1 = r3.status_reads > b1;
        CHECK(c0 == (tick == 4 || tick == 20));
        CHECK(c1 == (tick == 12 || tick == 28));
        if (tick % 4 != 0)
        {
            CHECK(!c0 && !c1);
        }
    }

    // Active 2ms+3ms (slow_divider=2, interval=8, phase=0/4) schedule: after tick #1 boot check,
    // M0 checks 0x0B strictly on slow slices {2, 10, 18, 26} and M1 on {6, 14, 22, 30}.
    Registers r4;
    r4.regs[0x0c] = 0x04;
    Registers r5;
    r5.regs[0x0c] = 0x04;
    As5600 m0_400(r4, 8, 0);
    As5600 m1_400(r5, 8, 4);
    for (unsigned tick = 1; tick <= 32; ++tick)
    {
        const unsigned b0 = r4.status_reads;
        const unsigned b1 = r5.status_reads;
        CHECK(m0_400.read().valid);
        CHECK(m1_400.read().valid);
        const bool c0 = r4.status_reads > b0;
        const bool c1 = r5.status_reads > b1;
        CHECK(c0 == (tick == 1 || tick == 2 || tick == 10 || tick == 18 || tick == 26));
        CHECK(c1 == (tick == 1 || tick == 6 || tick == 14 || tick == 22 || tick == 30));
        if (tick > 1 && tick % 2 != 0)
        {
            CHECK(!c0 && !c1);
        }
    }
    // Mid-cycle drift followed by resync_status_phase() must restore the exact same slow slices.
    for (unsigned i = 0; i < 3; ++i)
    {
        CHECK(m0_400.read().valid);
        CHECK(m1_400.read().valid);
    }
    m0_400.resync_status_phase();
    m1_400.resync_status_phase();
    for (unsigned tick = 1; tick <= 32; ++tick)
    {
        const unsigned b0 = r4.status_reads;
        const unsigned b1 = r5.status_reads;
        CHECK(m0_400.read().valid);
        CHECK(m1_400.read().valid);
        const bool c0 = r4.status_reads > b0;
        const bool c1 = r5.status_reads > b1;
        CHECK(c0 == (tick == 2 || tick == 10 || tick == 18 || tick == 26));
        CHECK(c1 == (tick == 6 || tick == 14 || tick == 22 || tick == 30));
        if (tick % 2 != 0)
        {
            CHECK(!c0 && !c1);
        }
    }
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
    else if (std::strcmp(argv[1], "decimated_status") == 0)
    {
        decimated_status();
    }
    else
    {
        return 2;
    }
}
