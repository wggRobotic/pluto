#pragma once

#include "leg_controller.hpp"
#include "mpc_controller.hpp"
#include "gait_scheduler.hpp"
#include "swing_trajectory.hpp"
#include "communicator.hpp"

class BasicWalkSystem : public Logger, ParameterSpace
{
public:
    BasicWalkSystem(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
        : Logger("walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        mpc_controller(pm, &cfg), leg_controller(pm, &cfg), gait_scheduler(pm) {}

    bool create();
    void destroy();

    std::array<Eigen::Vector3d, 4> step(JointStates& js, double time);

    void update_imu(const TrajectoryPoint& imu_data);
    void set_gait(const std::string& gait, double time);
    void set_command(const TrajectoryPoint& cmd);

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    TrajectoryPoint imu;

    GaitScheduler gait_scheduler;
    MPCController mpc_controller;
    LegController leg_controller;

    LegPhaseTarget phase_targets[4];
    SwingTrajectory swing_trajectories[4];
    struct {double T_0_rel, T_1_rel, jerk_rel, height;} swing;
};