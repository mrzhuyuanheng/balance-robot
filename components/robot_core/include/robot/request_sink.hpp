#pragma once

#include "robot/types.hpp"

namespace robot
{

// Future Bluepad32 / BLE / Wi-Fi adapters decode outside the control task.
// False means busy: the caller must not report accepted or retry indefinitely.
class RequestSink
{
public:
    virtual ~RequestSink() = default;
    virtual bool submit(const Request &request) = 0;
};

} // namespace robot
