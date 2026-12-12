#pragma once

#include "swing_trajectory_function.hpp"
#include "common.hpp"

class SwingTrajectory
{    
public: 
    
    struct
    {
        bool is;
        double start_time, half_duration;
        Eigen::Vector2d xy_direction, start;
    } swing_only;
    
    bool plan_swing(double start_time, Eigen::Vector3d& start, double end_time, Eigen::Vector3d& end, double mid_height, double T_0_rel, double T_1_rel, double jerk_rel)
    {
        swing_only.is = true;
        swing_only.start_time = start_time;
        swing_only.start = start;
        swing_only.half_duration = (start_time - end_time)/2.0;

        if (!swing_I_function.f_y.make_polynomial_through_points(
            eq_point<0>(0.0, 0),
            eq_point<1>(0.0, 0.3/swing_only.half_duration),
            eq_point<2>(0.0, -0.04/(swing_only.half_duration*swing_only.half_duration)),

            eq_point<0>(swing_only.half_duration, mid_height + (start.z() + end.z())/2.0),
            eq_point<1>(swing_only.half_duration, 0.0),
            eq_point<2>(swing_only.half_duration, 0.0),
            eq_point<3>(swing_only.half_duration, jerk_rel /(swing_only.half_duration*swing_only.half_duration * swing_only.half_duration))
        )) return false;

        if (!swing_II_function.f_y.make_polynomial_through_points(
            eq_point<0>(0.0, mid_height + (start.z() + end.z())/2.0),
            eq_point<1>(0.0, 0.0),
            eq_point<2>(0.0, 0.0),
            eq_point<3>(0.0, jerk_rel /(swing_only.half_duration*swing_only.half_duration * swing_only.half_duration)),

            eq_point<0>(swing_only.half_duration, end.z() - start.z()),
            eq_point<1>(swing_only.half_duration, -0.2/swing_only.half_duration),
            eq_point<2>(swing_only.half_duration, -0.04/(swing_only.half_duration*swing_only.half_duration))
        )) return false;

        double xy_length = (end.segment<2>(0)-start.segment<2>(0)).norm();
        swing_only.xy_direction = (end.segment<2>(0)-start.segment<2>(0)).normalized();

        if (!swing_I_function.f_x.make_polynomial_through_points(

            eq_point<0>(0.0, 0.0),
            eq_point<1>(0.0, -xy_length * 0.05 / swing_only.half_duration),
            eq_point<2>(0.0, 0),

            eq_point<0>(swing_only.half_duration, xy_length/2),
            eq_point<2>(swing_only.half_duration, 0.0),
            eq_point<1>(T_0_rel*2.0 * swing_only.half_duration, 0.0)
        )) return false;

        if (!swing_I_function.f_x.make_polynomial_through_points(

            eq_point<0>(0, 0.0),
            eq_point<2>(0, 0.0),
            eq_point<1>((T_1_rel*2.0 - 1.0) * swing_only.half_duration, 0.0),

            eq_point<0>(swing_only.half_duration, xy_length),
            eq_point<1>(swing_only.half_duration, -xy_length * 0.05 / swing_only.half_duration),
            eq_point<2>(swing_only.half_duration, 0)
        )) return false;

        return true;
    }

    TrajectoryPoint get_state(double t)
    {
        TrajectoryPoint p; t -= swing_only.start_time;

        if (swing_only.is)
        {
            swing_trajectory_function_2d* func;
            if (t < swing_only.half_duration) func = &swing_I_function;
            else { t-= swing_only.half_duration; func = &swing_II_function;}

            p.pose.translation() << swing_only.xy_direction * func->f_x.eval_d<0>(t), func->f_y.eval_d<0>(t);
            p.pose.translation() += swing_only.start;
            p.lin_vel            << swing_only.xy_direction * func->f_x.eval_d<1>(t), func->f_y.eval_d<1>(t);
            p.lin_acc            << swing_only.xy_direction * func->f_x.eval_d<2>(t), func->f_y.eval_d<2>(t);
        }

        return p;
    }

    swing_trajectory_function_2d stance_function;
    swing_trajectory_function_2d swing_I_function;
    swing_trajectory_function_2d swing_II_function;
};