#pragma once

#include <pluto_common.hpp>
#include "../foot_trajectory_function.hpp"

class FootTrajectoryController : public Logger, ParameterSpace
{
public:
    FootTrajectoryController(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("foot_trajectory_controller"), ParameterSpace(pm) {}

    struct {double T_0_rel, T_1_rel, jerk_rel, height, stance_amplitude;} param;
    Eigen::Vector3d base_positions[4];

    struct
    {
        foot_trajectory_function_2d stance_func, swing_I_func, swing_II_func;
        Eigen::Vector2d xy_direction;
    } trajectories [4];

    double stance_duration, swing_duration;

    bool create();
    bool plan(double stance_duration, double swing_duration, const Eigen::Vector3d& twist);
    LinearTrajectoryPoint eval(double t, uint32_t leg_i);
};