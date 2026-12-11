#include "robot/command_arbiter.hpp"
#include <cmath>

namespace robot
{
bool CommandArbiter::fresh(const CommandContext &context, TimeUs now) const
{
    return limits_.lease_us > 0 && context.received_us <= now &&
           now - context.received_us < limits_.lease_us;
}

void CommandArbiter::expire(TimeUs now)
{
    if (owner_.source != Source::None && !fresh(owner_, now))
    {
        clear();
    }
}

Reason CommandArbiter::acquire(const CommandContext &context, TimeUs now)
{
    expire(now);
    if (context.source == Source::None || context.session == 0)
    {
        return Reason::InvalidArgument;
    }
    if (!fresh(context, now))
    {
        return Reason::Stale;
    }
    if (owner_.source != Source::None)
    {
        return Reason::Busy;
    }

    owner_ = context;
    reference_ = {};
    return Reason::Ok;
}

Reason CommandArbiter::update(const CommandContext &context, MotionReference reference, TimeUs now)
{
    expire(now);
    if (owner_.source == Source::None || context.source != owner_.source ||
        context.session != owner_.session)
    {
        return Reason::NotOwner;
    }
    if (!fresh(context, now) || context.received_us < owner_.received_us ||
        context.sequence <= owner_.sequence)
    {
        return Reason::Stale;
    }
    if (!std::isfinite(reference.speed_mps) || !std::isfinite(reference.yaw_rate_radps) ||
        !std::isfinite(limits_.max_speed_mps) || !std::isfinite(limits_.max_yaw_rate_radps) ||
        limits_.max_speed_mps <= 0 || limits_.max_yaw_rate_radps <= 0 ||
        std::fabs(reference.speed_mps) > limits_.max_speed_mps ||
        std::fabs(reference.yaw_rate_radps) > limits_.max_yaw_rate_radps)
    {
        return Reason::InvalidArgument;
    }

    owner_ = context;
    reference_ = reference;
    return Reason::Ok;
}

Reason CommandArbiter::release(const CommandContext &context, TimeUs now)
{
    expire(now);
    if (owner_.source == Source::None || context.source != owner_.source ||
        context.session != owner_.session)
    {
        return Reason::NotOwner;
    }
    if (!fresh(context, now) || context.received_us < owner_.received_us ||
        context.sequence <= owner_.sequence)
    {
        return Reason::Stale;
    }
    clear();
    return Reason::Ok;
}

MotionReference CommandArbiter::reference(TimeUs now)
{
    expire(now);
    return reference_;
}

Source CommandArbiter::owner(TimeUs now)
{
    expire(now);
    return owner_.source;
}

std::uint32_t CommandArbiter::session(TimeUs now)
{
    expire(now);
    return owner_.session;
}

void CommandArbiter::stop()
{
    reference_ = {};
}

void CommandArbiter::clear()
{
    owner_ = {};
    stop();
}
} // namespace robot
