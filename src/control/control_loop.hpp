#pragma once

#include "leg_controller.hpp"
#include "mpc_controller.hpp"
#include "communicator.hpp"

class ControlLoop : public Logger, ParameterSpace
{
public:
    ControlLoop(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
        : Logger("control_loop"), ParameterSpace(pm), cfg(pm), com(communicator),
        mpc_controller(pm, &cfg), leg_controller(pm, &cfg) {}

    bool create();
    bool destroy();

    bool create_controllers();
    bool destroy_controllers();

    void iteration(TrajectoryPoint& imu_data, JointStates& js, double time);

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    MPCController mpc_controller;
    LegController leg_controller;
};