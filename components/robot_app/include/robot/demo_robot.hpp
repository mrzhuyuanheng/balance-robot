#pragma once

#include "robot/demo_config.hpp"
#include "robot/estimator.hpp"
#include "robot/imu.hpp"
#include "robot/motors.hpp"
#include "robot/runtime.hpp"

namespace robot
{

// Shared assembly for host and ESP32 demos. All members belong to one task.
class DemoRobot
{
public:
    DemoRobot() : controller_(PidConfig{}), runtime_(controller_, demo_config())
    {
        runtime_.start();
    }

    void tick(float dt_s, TimeUs now)
    {
        const auto state = estimator_.update(imu_.read(now), motors_.feedback(now));
        motors_.write(runtime_.tick(state, motors_.ready(), dt_s, now));
        motors_.service(now);
    }

    Result handle(const Request &request, TimeUs now)
    {
        auto result = runtime_.handle(request, now);
        motors_.write(result.snapshot.motors);
        return result;
    }

    // Called by the owning application task, never from communication/ISR context.
    void emergency(TimeUs now)
    {
        Request request;
        request.action = Action::Emergency;
        request.context = {Source::Serial, 1, 0, 0, now};
        handle(request, now);
    }

    Result handle_guarded(const Request &request, TimeUs now, std::uint32_t submitted_generation,
                          std::uint32_t generation, bool latched)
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

    Snapshot snapshot(TimeUs now)
    {
        return runtime_.snapshot(now);
    }

private:
    PidController controller_;
    Runtime runtime_;
    StationaryDemoImu imu_;
    StationaryDemoEstimator estimator_;
    NullMotors motors_;
};

} // namespace robot
