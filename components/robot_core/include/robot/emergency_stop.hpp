#pragma once

#include <atomic>
#include <cstdint>

namespace robot
{
// Task-context revoke-only path. No recovery/enable API in the read-only phase.
// The callback must be bounded, thread-safe and must never enable outputs.
class EmergencyStop
{
public:
    using Disable = void (*)(void *);

    EmergencyStop(Disable disable, void *context) : disable_(disable), context_(context) {}

    void trigger()
    {
        latched_.store(true, std::memory_order_release);
        generation_.fetch_add(1, std::memory_order_acq_rel);
        disable_(context_);
    }

    bool latched() const
    {
        return latched_.load(std::memory_order_acquire);
    }

    std::uint32_t generation() const
    {
        return generation_.load(std::memory_order_acquire);
    }

private:
    Disable disable_;
    void *context_;
    std::atomic<bool> latched_{false};
    std::atomic<std::uint32_t> generation_{0};
};
} // namespace robot
