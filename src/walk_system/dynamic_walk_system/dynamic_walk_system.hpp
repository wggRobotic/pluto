#pragma once

#include "../mechanics_controller.hpp"
#include "mpc_controller.hpp"
#include "../gait_scheduler.hpp"
#include "swing_trajectory_controller.hpp"
#include "../robot_state_estimator.hpp"
#include "../command_filter.hpp"
#include "foot_contact_estimator.hpp"
#include "communicator.hpp"

class DynamicWalkSystem : public Logger, ParameterSpace
{
public:
    DynamicWalkSystem(std::shared_ptr<ParameterSpaceManager> pm, std::shared_ptr<Communicator> communicator)
      : Logger("dynamic_walk_system"), ParameterSpace(pm), cfg(pm), com(communicator),
        gait_scheduler(pm), mpc_controller(pm), leg_controller(pm, &cfg),
        swing_controller(pm, com.get()), state_estimator(pm, &cfg), contact_estimator(pm), cmd_filter(pm) {}

    bool create();

    void copy_to_mpc();
    void copy_from_mpc();
    uint32_t run_mpc();

    std::array<joint_pd_values, 4> step(JointStates& js);

    void update_imu(const TrajectoryPoint& imu_data) {imu = imu_data;}

    RobotConfig cfg;
    std::shared_ptr<Communicator> com;

    TrajectoryPoint imu;

    GaitScheduler gait_scheduler;
    MPCController mpc_controller;
    MechanicsController leg_controller;
    SwingTrajectoryController swing_controller;
    RobotStateEstimator state_estimator;
    FootContactEstimator contact_estimator;
    CommandFilter cmd_filter;

    struct
    {
        std::array<LinearTrajectoryPoint, 4> current_foot_states, ref_foot_states;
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
        robot_mass_state mass_state;

        std::array<Eigen::Vector3d, 4> ground_forces;
    } mpc_frame;


    double joint_acc_filter_alpha;  double robot_trajectory_dt;
    uint32_t robot_trajectory_length;
};