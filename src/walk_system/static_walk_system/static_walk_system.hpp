#pragma once

#include "communicator.hpp"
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

    std::array<joint_pd_values, 4> step(JointStates& js);

    TrajectoryPoint imu;
    void update_imu(const TrajectoryPoint& imu_data) {imu = imu_data;}

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    GaitScheduler gait_scheduler;
    CommandFilter cmd_filter;
    FootTrajectoryController trajectory_controller;
    MechanicsController leg_controller;
    RobotStateEstimator state_estimator;

    bool always_stance_pd;
};