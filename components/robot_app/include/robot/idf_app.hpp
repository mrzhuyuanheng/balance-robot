#pragma once

namespace robot
{
// Start one V4 read-only hardware application and byte-protocol RX/TX tasks.
// Driver outputs stay disabled; no motor calibration or real balancing.
void start_app();
} // namespace robot
