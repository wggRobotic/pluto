#pragma once

#include "leg_controller.hpp"
#include "mpc_controller.hpp"
#include "gait_scheduler.hpp"
#include "foot_trajectory/foot_trajectory_controller.hpp"
#include "communicator.hpp"

class BasicWalkSystem : public Logger, ParameterSpace
{
public:
    BasicWalkSystem(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
        : Logger("walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        mpc_controller(pm, &cfg), leg_controller(pm, &cfg), gait_scheduler(pm), trajectory_controller(pm) {}

    bool create();
    void destroy();

    std::array<Eigen::Vector3d, 4> step(JointStates& js);

    void update_imu(const TrajectoryPoint& imu_data) {imu = imu_data;}

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    TrajectoryPoint imu;

    GaitScheduler gait_scheduler;
    MPCController mpc_controller;
    LegController leg_controller;
    FootTrajectoryController trajectory_controller;

    LegPhaseTarget phase_targets[4];
    Eigen::Vector3d filtered_joint_accelerations[4];
    JointStates last_joint_states;

    double joint_acc_filter_alpha;
};