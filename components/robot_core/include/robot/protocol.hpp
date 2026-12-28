#pragma once

#include "robot/types.hpp"
#include <cstddef>
#include <string_view>

namespace robot
{

struct ParseResult
{
    bool ok = false;
    Request request;
    const char *error = "invalid_command";
};

ParseResult parse_request(std::string_view line, CommandContext context);
const char *help_text();
const char *mode_name(Mode mode);
const char *reason_name(Reason reason);
const char *fault_name(Fault fault);
const char *source_name(Source source);
const char *telemetry_mode_name(TelemetryMode mode);
// Returns false when the caller's buffer cannot hold the entire frame.
bool format_result(const Result &result, char *buffer, std::size_t capacity);

} // namespace robot
