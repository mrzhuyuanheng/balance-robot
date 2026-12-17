#pragma once
#include "robot/diagnostics.hpp"
#include <cstddef>

namespace robot
{
// Same framing contract as format_result: false on truncation; do not send the
// partial buffer. Ages are checked at formatting time, not remote receipt time.
bool format_diagnostics(const DiagnosticFrame &frame, TimeUs now, char *text, std::size_t capacity);
} // namespace robot
