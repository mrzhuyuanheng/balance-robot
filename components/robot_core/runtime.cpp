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

bool Runtime::consume_calibration_request()
{
    if (!calibration_requested_ || state_.mode != Mode::Calibrating)
    {
        calibration_requested_ = false;
        return false;
    }
    calibration_requested_ = false;
    return true;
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
    if (request.action == Action::SetTelemetry)
    {
        if (submitted_generation != generation)
        {
            return {request.context.request_id, ResultCode::Rejected, Reason::Stale, snapshot(now)};
        }
        return handle(request, now);
    }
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
    state_.telemetry_mode = config_.initial_telemetry;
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
           config_.wheel_torque_limit_nm > 0 && std::isfinite(config_.max_tilt_rad) &&
           config_.max_tilt_rad > 0 && std::fabs(state_.state.pitch_rad) <= config_.max_tilt_rad;
}

void Runtime::latch_fault(Fault fault)
{
    state_.mode = Mode::Fault;
    state_.fault = fault;
    state_.motors = {};
    calibration_requested_ = false;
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
    else if (action == Action::SetTelemetry)
    {
        // 输出模式切换仅改变遥测与应答编码格式，允许在待机/校准/平衡/故障态切换，
        // 避免进入紧急停机后终端卡在二进制流无法切回可读文本。
        state_.telemetry_mode = request.telemetry_mode;
    }
    else if (state_.mode == Mode::Fault && action != Action::Reset)
    {
        reason = Reason::Faulted;
    }
    else if (state_.mode == Mode::Calibrating && action != Action::Disarm)
    {
        reason = Reason::InvalidMode;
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
        case Action::SetParam:
            if (state_.mode != Mode::Standby)
            {
                reason = Reason::InvalidMode;
            }
            else if (!std::isfinite(request.param_value))
            {
                reason = Reason::InvalidArgument;
            }
            else if (request.param == TuningParam::PitchOffsetRad)
            {
                constexpr float max_pitch_offset_rad = 0.5f;
                if (std::fabs(request.param_value) > max_pitch_offset_rad)
                {
                    reason = Reason::InvalidArgument;
                }
                else
                {
                    state_.pitch_offset_rad = request.param_value;
                }
            }
            else if (request.param == TuningParam::MaxTiltRad)
            {
                constexpr float max_tilt_bound_rad = 1.2f;
                if (request.param_value <= 0 || request.param_value > max_tilt_bound_rad)
                {
                    reason = Reason::InvalidArgument;
                }
                else
                {
                    config_.max_tilt_rad = request.param_value;
                }
            }
            else if (request.param == TuningParam::WheelTorqueLimitNm)
            {
                if (request.param_value <= 0)
                {
                    reason = Reason::InvalidArgument;
                }
                else
                {
                    config_.wheel_torque_limit_nm = request.param_value;
                }
            }
            else if (!controller_.set_parameter(request.param, request.param_value))
            {
                reason = Reason::InvalidArgument;
            }
            break;
        case Action::Calibrate:
            if (state_.mode != Mode::Standby)
            {
                reason = Reason::InvalidMode;
            }
            else if (calibration_ == CalibrationState::Unavailable)
            {
                reason = Reason::NotReady;
            }
            else
            {
                input_.clear();
                controller_.reset();
                state_.motors = {};
                state_.mode = Mode::Calibrating;
                calibration_requested_ = true;
            }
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
            calibration_requested_ = false;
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
            else if (state_.fault == Fault::Calibration)
            {
                if (calibration_ == CalibrationState::Unavailable)
                {
                    reason = Reason::NotReady;
                }
                else
                {
                    controller_.reset();
                    state_.fault = Fault::None;
                    state_.mode = Mode::Standby;
                }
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
    return tick(state, motors_ready, dt_s, now,
                motors_ready ? CalibrationState::Ready : CalibrationState::Unavailable);
}

MotorCommand Runtime::tick(const RobotState &state, bool motors_ready, float dt_s, TimeUs now,
                           CalibrationState calibration)
{
    state_.state = state;
    state_.updated_us = now;
    motors_ready_ = motors_ready;
    calibration_ = calibration;
    timing_valid_ = std::isfinite(dt_s) && std::isfinite(config_.max_tick_dt_s) && dt_s > 0 &&
                    dt_s <= config_.max_tick_dt_s;
    state_.reference = input_.reference(now);

    if (state_.mode == Mode::Calibrating)
    {
        state_.motors = {};
        if (!timing_valid_)
        {
            latch_fault(Fault::Timing);
        }
        else if (calibration == CalibrationState::Failed ||
                 calibration == CalibrationState::Unavailable)
        {
            latch_fault(Fault::Calibration);
        }
        else if (calibration == CalibrationState::Ready && motors_ready)
        {
            controller_.reset();
            state_.mode = Mode::Standby;
        }
        return state_.motors;
    }

    if (state_.mode != Mode::Balancing)
    {
        state_.motors = {};
        return state_.motors;
    }
    if (!timing_valid_)
    {
        latch_fault(Fault::Timing);
    }
    else if (valid_state(state) && std::isfinite(config_.max_tilt_rad) &&
             config_.max_tilt_rad > 0 && std::fabs(state.pitch_rad) > config_.max_tilt_rad)
    {
        latch_fault(Fault::Tilt);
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

MotorCommand step_motor_lifecycle(Runtime &runtime, MotorIO &motors, const RobotState &state,
                                  float dt_s, TimeUs now, std::uint32_t permit_generation,
                                  bool emergency_latched)
{
    if (emergency_latched)
    {
        motors.disable();
        runtime.emergency(now);
    }
    if (runtime.consume_calibration_request())
    {
        if (!motors.start_calibration(permit_generation))
        {
            motors.disable();
        }
    }
    const auto mode_before = runtime.snapshot(now).mode;
    if (mode_before != Mode::Calibrating && mode_before != Mode::Balancing)
    {
        motors.disable();
    }
    const auto command = runtime.tick(state, motors.ready(), dt_s, now, motors.calibration_state());
    const auto mode_after = runtime.snapshot(now).mode;
    if (mode_after == Mode::Balancing && command.enabled)
    {
        motors.write(command);
    }
    else if (mode_after == Mode::Calibrating)
    {
        motors.write({});
    }
    else
    {
        motors.write({});
        motors.disable();
    }
    return command;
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
