#include "robot/protocol.hpp"
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace robot
{
namespace
{
bool number(std::string_view token, float &result)
{
    char buffer[48];
    if (token.empty() || token.size() >= sizeof(buffer))
    {
        return false;
    }
    std::memcpy(buffer, token.data(), token.size());
    buffer[token.size()] = '\0';
    char *end = nullptr;
    errno = 0;
    result = std::strtof(buffer, &end);
    return errno != ERANGE && end == buffer + token.size() && std::isfinite(result);
}
} // namespace

ParseResult parse_request(std::string_view line, CommandContext context)
{
    std::array<std::string_view, 4> tokens;
    std::size_t count = 0;
    while (!line.empty())
    {
        const auto start = line.find_first_not_of(" \t");
        if (start == std::string_view::npos)
        {
            break;
        }
        line.remove_prefix(start);
        const auto end = line.find_first_of(" \t");
        if (count == tokens.size())
        {
            return {};
        }
        tokens[count++] = line.substr(0, end);
        if (end == std::string_view::npos)
        {
            break;
        }
        line.remove_prefix(end);
    }
    if (count == 0)
    {
        return {};
    }

    Request request;
    request.context = context;
    if (tokens[0] == "drive")
    {
        if (count != 3 || !number(tokens[1], request.reference.speed_mps) ||
            !number(tokens[2], request.reference.yaw_rate_radps))
        {
            return {};
        }
        request.action = Action::Drive;
    }
    else if (tokens[0] == "set")
    {
        if (count != 3 || !number(tokens[2], request.param_value))
        {
            return {};
        }

        const struct
        {
            std::string_view name;
            TuningParam param;
        } params[] = {{"pitch_offset", TuningParam::PitchOffsetRad},
                      {"max_tilt", TuningParam::MaxTiltRad},
                      {"torque_limit", TuningParam::WheelTorqueLimitNm},
                      {"pitch_kp", TuningParam::PitchKp},
                      {"pitch_kd", TuningParam::PitchKd},
                      {"speed_kp", TuningParam::SpeedKp},
                      {"speed_ki", TuningParam::SpeedKi},
                      {"yaw_kp", TuningParam::YawKp},
                      {"max_pitch", TuningParam::MaxPitchRad},
                      {"max_i_pitch", TuningParam::MaxIntegralPitchRad},
                      {"lqr_k0", TuningParam::LqrK0},
                      {"lqr_k1", TuningParam::LqrK1},
                      {"lqr_k2", TuningParam::LqrK2},
                      {"lqr_k3", TuningParam::LqrK3}};

        bool found = false;
        for (const auto &entry : params)
        {
            if (tokens[1] == entry.name)
            {
                request.param = entry.param;
                found = true;
                break;
            }
        }
        if (!found)
        {
            return {};
        }
        request.action = Action::SetParam;
    }
    else if (tokens[0] == "telemetry")
    {
        if (count != 2)
        {
            return {};
        }
        if (tokens[1] == "off")
        {
            request.telemetry_mode = TelemetryMode::Off;
        }
        else if (tokens[1] == "text")
        {
            request.telemetry_mode = TelemetryMode::Text;
        }
        else if (tokens[1] == "binary")
        {
            request.telemetry_mode = TelemetryMode::Binary;
        }
        else
        {
            return {};
        }
        request.action = Action::SetTelemetry;
    }
    else
    {
        if (count != 1)
        {
            return {};
        }

        const struct
        {
            std::string_view name;
            Action action;
        } actions[] = {{"help", Action::Help},
                       {"status", Action::Status},
                       {"acquire", Action::Acquire},
                       {"release", Action::Release},
                       {"stop", Action::Stop},
                       {"calibrate", Action::Calibrate},
                       {"arm", Action::Arm},
                       {"disarm", Action::Disarm},
                       {"emergency", Action::Emergency},
                       {"reset", Action::Reset}};

        bool found = false;
        for (const auto &entry : actions)
        {
            if (tokens[0] == entry.name)
            {
                request.action = entry.action;
                found = true;
                break;
            }
        }
        if (!found)
        {
            return {};
        }
    }
    return {true, request, nullptr};
}

const char *help_text()
{
    return "help | status | acquire | release | drive <m/s> <rad/s> | stop | set <param> <val> | "
           "telemetry <off|text|binary> | calibrate | arm | disarm | emergency | reset\n"
           "Demo only: motors disabled. stop clears the driving lease; reacquire before drive.\n"
           "Send drive periodically to renew the lease. Enable local echo in your terminal.\n";
}

const char *mode_name(Mode mode)
{
    switch (mode)
    {
    case Mode::Boot:
        return "boot";
    case Mode::Standby:
        return "standby";
    case Mode::Calibrating:
        return "calibrating";
    case Mode::Balancing:
        return "balancing";
    case Mode::Fault:
        return "fault";
    }
    return "unknown";
}

const char *reason_name(Reason reason)
{
    switch (reason)
    {
    case Reason::Ok:
        return "ok";
    case Reason::InvalidArgument:
        return "invalid_argument";
    case Reason::Busy:
        return "busy";
    case Reason::NotOwner:
        return "not_owner";
    case Reason::Stale:
        return "stale";
    case Reason::NotReady:
        return "not_ready";
    case Reason::Faulted:
        return "faulted";
    case Reason::InvalidMode:
        return "invalid_mode";
    }
    return "unknown";
}

const char *fault_name(Fault fault)
{
    switch (fault)
    {
    case Fault::None:
        return "none";
    case Fault::Emergency:
        return "emergency";
    case Fault::InvalidState:
        return "invalid_state";
    case Fault::InvalidControl:
        return "invalid_control";
    case Fault::Timing:
        return "timing";
    case Fault::Tilt:
        return "tilt";
    case Fault::Calibration:
        return "calibration";
    }
    return "unknown";
}

const char *source_name(Source source)
{
    switch (source)
    {
    case Source::None:
        return "none";
    case Source::Serial:
        return "serial";
    case Source::Gamepad:
        return "gamepad";
    case Source::PhoneBluetooth:
        return "phone_ble";
    case Source::Wifi:
        return "wifi";
    }
    return "unknown";
}

const char *telemetry_mode_name(TelemetryMode mode)
{
    switch (mode)
    {
    case TelemetryMode::Off:
        return "off";
    case TelemetryMode::Text:
        return "text";
    case TelemetryMode::Binary:
        return "binary";
    }
    return "unknown";
}

bool format_result(const Result &result, char *buffer, std::size_t capacity)
{
    if (!buffer || capacity == 0)
    {
        return false;
    }
    const auto &s = result.snapshot;
    const int written = std::snprintf(
        buffer, capacity,
        "result id=%lu %s reason=%s mode=%s ready=%u owner=%s session=%lu "
        "speed=%.4f yaw_rate=%.4f output=%s fault=%s telemetry=%s\n",
        static_cast<unsigned long>(result.request_id),
        result.code == ResultCode::Applied ? "applied" : "rejected", reason_name(result.reason),
        mode_name(s.mode), static_cast<unsigned>(s.ready), source_name(s.owner),
        static_cast<unsigned long>(s.owner_session), static_cast<double>(s.reference.speed_mps),
        static_cast<double>(s.reference.yaw_rate_radps), s.motors.enabled ? "enabled" : "disabled",
        fault_name(s.fault), telemetry_mode_name(s.telemetry_mode));
    return written >= 0 && static_cast<std::size_t>(written) < capacity;
}
} // namespace robot
