#pragma once

#include <atomic>
#include <cstdint>

namespace robot
{

// Atomic board-level motor power permit boundary.
// Once revoke_emergency() is called, latched() remains true until MCU reboot and
// acquire_enable() MUST fail atomically even if called with the updated generation.
class OutputPermit
{
public:
    virtual ~OutputPermit() = default;
    virtual std::uint32_t generation() const = 0;
    virtual bool latched() const = 0;
    virtual bool enabled() const = 0;
    virtual bool acquire_enable(std::uint32_t expected_generation) = 0;
    virtual void disable() = 0;
    virtual void revoke_emergency() = 0;
};

// Pure C++ permit double: tracks generation, enable state and permanent emergency latch.
class MemoryOutputPermit final : public OutputPermit
{
public:
    explicit MemoryOutputPermit(bool allow_output = true) : allow_output_(allow_output) {}

    std::uint32_t generation() const override
    {
        return generation_.load(std::memory_order_acquire);
    }

    bool latched() const override
    {
        return latched_.load(std::memory_order_acquire);
    }

    bool enabled() const override
    {
        return enabled_.load(std::memory_order_acquire);
    }

    bool acquire_enable(std::uint32_t expected_generation) override
    {
        if (!allow_output_ || latched() || expected_generation != generation())
        {
            enabled_.store(false, std::memory_order_release);
            return false;
        }
        enabled_.store(true, std::memory_order_release);
        return true;
    }

    void disable() override
    {
        enabled_.store(false, std::memory_order_release);
    }

    void revoke_emergency() override
    {
        latched_.store(true, std::memory_order_release);
        enabled_.store(false, std::memory_order_release);
        generation_.fetch_add(1, std::memory_order_acq_rel);
    }

private:
    bool allow_output_ = true;
    std::atomic<bool> latched_{false};
    std::atomic<bool> enabled_{false};
    std::atomic<std::uint32_t> generation_{0};
};

} // namespace robot
