#pragma once

#include "communicator.hpp"
#include "../command_filter.hpp"
#include "foot_trajectory_controller.hpp"
#include "../leg_controller.hpp"
#include "../robot_state_estimator.hpp"

class StaticWalkSystem : public Logger, ParameterSpace
{
public:
    StaticWalkSystem(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
      : Logger("static_walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        cmd_filter(pm), trajectory_controller(pm), leg_controller(pm, &cfg), state_estimator(pm, &cfg) {}

    bool create();

    std::array<joint_pd_values, 4> step(JointStates& js);

    TrajectoryPoint imu;
    void update_imu(const TrajectoryPoint& imu_data) {imu = imu_data;}

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    CommandFilter cmd_filter;
    FootTrajectoryController trajectory_controller;
    LegController leg_controller;
    RobotStateEstimator state_estimator;

    double gait_duration;
    GaitType gait_type;

    bool always_stance_pd;
};