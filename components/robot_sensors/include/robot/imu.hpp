#pragma once

#include "robot/types.hpp"

namespace robot
{

class ImuReader
{
public:
    virtual ~ImuReader() = default;
    virtual ImuSample read(TimeUs now) = 0;
};

class StationaryDemoImu final : public ImuReader
{
public:
    ImuSample read(TimeUs now) override
    {
        return {{0, 0, 9.80665f}, {}, now, true};
    }
};

} // namespace robot
