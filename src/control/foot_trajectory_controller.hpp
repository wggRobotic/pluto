#pragma once

#include "common.hpp"
#include "foot_trajectory_function.hpp"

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

class FootTrajectoryController : public Logger, ParameterSpace
{
public:
    FootTrajectoryController(std::shared_ptr<ParameterManager>& pm) : Logger("foot_trajectory_controller"), ParameterSpace(pm) {}

    bool create();
    Eigen::Vector3d plan_swing(double start_time, const Eigen::Vector3d& start, double end_time, double stance_duration, uint32_t leg_i, const Eigen::Vector3d& twist);

    TrajectoryPoint get_state(double t, uint32_t leg_i) {return foot_trajectories[leg_i].get_state(t);}
    
    struct {double T_0_rel, T_1_rel, jerk_rel, height;} swing;
    FootTrajectory foot_trajectories[4];
    Eigen::Vector3d base_positions[4];
};