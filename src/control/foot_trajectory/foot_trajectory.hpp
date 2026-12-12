#pragma once

#include "foot_trajectory_function.hpp"
#include "common.hpp"

class FootTrajectory
{    
public: 
    
    struct
    {
        bool is;
        double start_time, half_duration;
        Eigen::Vector2d xy_direction;
        Eigen::Vector3d start;
    } swing_only;
    
    bool plan_swing(double start_time, const Eigen::Vector3d& start, double end_time, const Eigen::Vector3d& end, double mid_height, double T_0_rel, double T_1_rel, double jerk_rel);
    TrajectoryPoint get_state(double t);

    foot_trajectory_function_2d stance_function;
    foot_trajectory_function_2d swing_I_function;
    foot_trajectory_function_2d swing_II_function;
};