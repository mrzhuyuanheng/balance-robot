#include "robot/runtime.hpp"
#include <cmath>

namespace robot
{
void Runtime::emergency(TimeUs now)
{
    Request request;
    request.action = Action::Emergency;
    request.context = {Source::Serial, 1, 0, 0, now};
    handle(request, now);
}

Result Runtime::handle_guarded(const Request &request, TimeUs now,
                               std::uint32_t submitted_generation, std::uint32_t generation,
                               bool latched)
{
    if (latched)
    {
        emergency(now);
    }
    const bool query = request.action == Action::Status || request.action == Action::Help;
    if (!query && request.action != Action::Emergency &&
        (latched || submitted_generation != generation))
    {
        return {request.context.request_id, ResultCode::Rejected,
                latched ? Reason::Faulted : Reason::Stale, snapshot(now)};
    }
    return handle(request, now);
}

Runtime::Runtime(Controller &controller, RuntimeConfig config)
    : controller_(controller), config_(config), input_(config.input)
{
}

void Runtime::start()
{
    if (state_.mode == Mode::Boot)
    {
        controller_.reset();
        state_.mode = Mode::Standby;
    }
}

bool Runtime::ready(TimeUs now) const
{
    return valid_state(state_.state) && state_.state.captured_us <= now &&
           now - state_.state.captured_us < config_.max_state_age_us && motors_ready_ &&
           timing_valid_ && controller_.ready() && std::isfinite(config_.wheel_torque_limit_nm) &&
           config_.wheel_torque_limit_nm > 0;
}

void Runtime::latch_fault(Fault fault)
{
    state_.mode = Mode::Fault;
    state_.fault = fault;
    state_.motors = {};
    input_.clear();
    controller_.reset();
}

Result Runtime::handle(const Request &request, TimeUs now)
{
    Reason reason = Reason::Ok;
    const auto action = request.action;
    const auto &context = request.context;
    const bool query = action == Action::Status || action == Action::Help;
    const bool protective =
        action == Action::Stop || action == Action::Emergency || action == Action::Disarm;

    if (query)
    {
        // 查询只读取快照，不续租，也不改变车辆运行模式。
    }
    else if (context.source == Source::None || context.session == 0)
    {
        reason = Reason::InvalidArgument;
    }
    else if (!protective &&
             (context.received_us > now || now - context.received_us >= config_.input.lease_us))
    {
        reason = Reason::Stale;
    }
    else if (state_.mode == Mode::Boot)
    {
        reason = Reason::NotReady;
    }
    else if (action == Action::Emergency)
    {
        latch_fault(Fault::Emergency);
    }
    else if (action == Action::Stop)
    {
        input_.clear(); // 停车同时撤销驾驶权，积压的 drive 不能恢复旧目标。
    }
    else if (state_.mode == Mode::Fault && action != Action::Reset)
    {
        reason = Reason::Faulted;
    }
    else
    {
        switch (action)
        {
        case Action::Acquire:
            reason = input_.acquire(context, now);
            break;
        case Action::Release:
            reason = input_.release(context, now);
            break;
        case Action::Drive:
            reason = input_.update(context, request.reference, now);
            break;
        case Action::Arm:
            if (state_.mode != Mode::Standby)
            {
                reason = Reason::InvalidMode;
            }
            else if (!ready(now))
            {
                reason = Reason::NotReady;
            }
            else
            {
                input_.clear(); // 从零驾驶目标开始平衡，丢弃待机时设置的目标。
                controller_.reset();
                state_.mode = Mode::Balancing;
            }
            break;
        case Action::Disarm:
            input_.clear();
            controller_.reset();
            state_.motors = {};
            state_.mode = Mode::Standby;
            break;
        case Action::Reset:
            if (state_.mode != Mode::Fault)
            {
                reason = Reason::InvalidMode;
            }
            else if (!ready(now))
            {
                reason = Reason::NotReady;
            }
            else
            {
                controller_.reset();
                state_.fault = Fault::None;
                state_.mode = Mode::Standby;
            }
            break;
        default:
            reason = Reason::InvalidArgument;
            break;
        }
    }

    return {context.request_id, reason == Reason::Ok ? ResultCode::Applied : ResultCode::Rejected,
            reason, snapshot(now)};
}

MotorCommand Runtime::tick(const RobotState &state, bool motors_ready, float dt_s, TimeUs now)
{
    state_.state = state;
    state_.updated_us = now;
    motors_ready_ = motors_ready;
    timing_valid_ = std::isfinite(dt_s) && std::isfinite(config_.max_tick_dt_s) && dt_s > 0 &&
                    dt_s <= config_.max_tick_dt_s;
    state_.reference = input_.reference(now);

    if (state_.mode != Mode::Balancing)
    {
        state_.motors = {};
        return state_.motors;
    }
    if (!timing_valid_)
    {
        latch_fault(Fault::Timing);
    }
    else if (!ready(now))
    {
        latch_fault(Fault::InvalidState);
    }
    else
    {
        const auto output = controller_.step(state, state_.reference, dt_s);
        state_.motors = allocate_torque(output, config_.wheel_torque_limit_nm);
        if (!state_.motors.enabled)
        {
            latch_fault(Fault::InvalidControl);
        }
    }
    return state_.motors;
}

Snapshot Runtime::snapshot(TimeUs now)
{
    state_.owner = input_.owner(now);
    state_.owner_session = input_.session(now);
    state_.reference = input_.reference(now);
    state_.ready = ready(now);
    return state_;
}
} // namespace robot
