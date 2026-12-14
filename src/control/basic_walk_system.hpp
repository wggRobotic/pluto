#pragma once

#include "leg_controller.hpp"
#include "mpc_controller.hpp"
#include "gait_scheduler.hpp"
#include "foot_trajectory_controller.hpp"
#include "robot_state_estimator.hpp"
#include "communicator.hpp"

class BasicWalkSystem : public Logger, ParameterSpace
{
public:
    BasicWalkSystem(std::shared_ptr<ParameterManager>& pm, std::shared_ptr<Communicator> communicator)
      : Logger("walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        gait_scheduler(pm), mpc_controller(pm, &cfg), leg_controller(pm, &cfg),
        trajectory_controller(pm), state_estimator(pm, &cfg) {}

    bool create();
    
    RobotCommand get_bounded_cmd();

    void copy_to_mpc();
    void copy_from_mpc();
    void run_mpc();

    std::array<Eigen::Vector3d, 4> step(JointStates& js);

    void update_imu(const TrajectoryPoint& imu_data) {imu = imu_data;}

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    TrajectoryPoint imu;

    GaitScheduler gait_scheduler;
    MPCController mpc_controller;
    LegController leg_controller;
    FootTrajectoryController trajectory_controller;
    RobotStateEstimator state_estimator;

    struct
    {
        double time;
        std::array<TrajectoryPoint, 4> current_foot_states, ref_foot_states;
        std::array<LegPhaseTarget, 4> phase_targets;
        std::array<Eigen::Vector3d, 4> joint_acc_lpf;
        JointStates last_js;

        std::array<Eigen::Vector3d, 4> ground_forces;
    } frame;

    struct
    {
        double time;
        std::vector<TrajectoryPoint> planned_robot_trajectory;
        std::array<LegPhaseTarget, 4> phase_targets;
        std::array<Eigen::Vector3d, 4> foot_positions;

        std::array<Eigen::Vector3d, 4> ground_forces;
    } mpc_frame;

    struct
    {
        double roll_max, pitch_max, height_max;
        double lin_vel_max, ang_vel_max;
    } cmd_bounds;

    double joint_acc_filter_alpha;  double robot_trajectory_dt;
    uint32_t robot_trajectory_length;

    std::array<std::vector<Eigen::Vector3d>, 4> sampled_swing_trajectories;
    uint32_t swing_trajectory_sample_count;
};