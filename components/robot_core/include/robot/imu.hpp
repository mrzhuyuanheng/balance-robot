#pragma once
#include "robot/types.hpp"

namespace robot
{
// SI sample in the sensor's native axes. Driver timestamps successful reception;
// mounting/bias correction is separate and must precede vehicle control.
class ImuReader
{
public:
    virtual ~ImuReader() = default;
    virtual bool initialize() = 0;
    virtual ImuSample read() = 0;
};
} // namespace robot
