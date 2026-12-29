#pragma once

#include "../command_filter.hpp"
#include "foot_trajectory_controller.hpp"
#include "../mechanics_controller.hpp"
#include "../robot_state_estimator.hpp"
#include "../gait_scheduler.hpp"

class StaticWalkSystem : public Logger, ParameterSpace
{
public:
    StaticWalkSystem(std::shared_ptr<ParameterSpaceManager> pm, std::shared_ptr<Communicator> communicator)
      : Logger("static_walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        gait_scheduler(pm), cmd_filter(pm), trajectory_controller(pm), leg_controller(pm, &cfg), state_estimator(pm, &cfg) {}

    bool create();
    bool step(JointStates& js, ImuData& imu_data, std::array<joint_pd_values, 4>& pd_values_out);

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    GaitScheduler gait_scheduler;
    CommandFilter cmd_filter;
    FootTrajectoryController trajectory_controller;
    MechanicsController leg_controller;
    RobotStateEstimator state_estimator;

    bool always_stance_pd;
};