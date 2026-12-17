#pragma once

#include "communicator.hpp"
#include "../command_filter.hpp"
#include "foot_trajectory_controller.hpp"

class StaticWalkSystem : public Logger, ParameterSpace
{
public:
    StaticWalkSystem(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
      : Logger("walk_system"), ParameterSpace(pm), cfg(pm), com(communicator), cmd_filter(pm), trajectory_controller(pm) {}

    bool create();

    std::array<std::array<Eigen::Vector3d, 2>, 4> step(JointStates& js);

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    CommandFilter cmd_filter;
    FootTrajectoryController trajectory_controller;

    double gait_duration;
    GaitType gait_type;
};