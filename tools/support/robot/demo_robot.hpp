#include "robot/pid_controller.hpp"
#include "robot/lqr_controller.hpp"
#pragma once

#include "robot/demo_config.hpp"
#include "robot/demo_sensors.hpp"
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
        step_motor_lifecycle(runtime_, motors_, state, dt_s, now, 0, false);
        motors_.service(now);
    }

    Result handle(const Request &request, TimeUs now)
    {
        auto result = runtime_.handle(request, now);
        if (result.snapshot.mode != Mode::Balancing && result.snapshot.mode != Mode::Calibrating)
        {
            motors_.write({});
            motors_.disable();
        }
        else
        {
            motors_.write(result.snapshot.motors);
        }
        return result;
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
