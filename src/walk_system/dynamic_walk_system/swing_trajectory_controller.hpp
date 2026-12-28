#pragma once

#include <pluto_common.hpp>
#include "../foot_trajectory_function.hpp"
#include "communicator.hpp"

class SwingTrajectoryController : public Logger, ParameterSpace
{
public:
    SwingTrajectoryController(std::shared_ptr<ParameterSpaceManager>& pm, Communicator* com) : Logger("swing_trajectory_controller"), ParameterSpace(pm), com(com) {}

    bool create();
    Eigen::Vector3d plan(double start_time, const Eigen::Vector3d& start, double end_time, double stance_duration, uint32_t leg_i, const Eigen::Vector3d& twist, const Eigen::Vector3d& current_vel);
    LinearTrajectoryPoint eval(double t, uint32_t leg_i);
    
    struct {double T_0_rel, T_1_rel, jerk_rel, height;} param;
    struct
    {
        double start_time, half_duration;
        Eigen::Vector2d xy_direction;
        Eigen::Vector3d start;
        foot_trajectory_function_2d func_I, func_II;

        std::vector<LinearTrajectoryPoint> sampled_points;
    }
    trajectories[4];
    Eigen::Vector3d base_positions[4];

    Communicator* com;
};