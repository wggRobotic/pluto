#include "foot_trajectory_controller.hpp"

bool FootTrajectoryController::create()
{
    swing.height   = parameter("swing.height")  .asDouble().get(0.04);
    swing.T_0_rel  = parameter("swing.T_0_rel") .asDouble().get(0.2);
    swing.T_1_rel  = parameter("swing.T_1_rel") .asDouble().get(0.8);
    swing.jerk_rel = parameter("swing.jerk_rel").asDouble().get(150);

    auto base_pos = parameter("base_foot_offsets").asDoubleArray().getStrict();
    if (!base_pos) LOG_RETURN_FALSE("ERROR: DoubleArray parameter 'base_foot_offsets' not set");
    if (base_pos->size() != 3) LOG_RETURN_FALSE("ERROR: parameter 'base_foot_offsets'.size (%d) is not 3", base_pos->size());
    for (uint32_t i = 0; i < 4; i++) base_positions[i] = Eigen::Vector3d((i/2 ? -1.0 : 1.0) * base_pos->at(0), (i%2 ? -1.0 : 1.0) * base_pos->at(1), -base_pos->at(2));

    return true;
}

Eigen::Vector3d FootTrajectoryController::plan_swing(double start_time, const Eigen::Vector3d& start, double end_time, double stance_duration, uint32_t leg_i, const Eigen::Vector3d& twist)
{
    Eigen::Vector3d end_pos = {
        (twist[0] - twist[2] * base_positions[leg_i][1]) * stance_duration / 2.0 + base_positions[leg_i][0],
        (twist[1] + twist[2] * base_positions[leg_i][0]) * stance_duration / 2.0 + base_positions[leg_i][1],
        base_positions[leg_i][2]
    };

    if (!foot_trajectories[leg_i].plan_swing(
        start_time, start,
        end_time, end_pos,
        swing.height, swing.T_0_rel, swing.T_1_rel, swing.jerk_rel
    )) Log("ERROR: Failed to plan swing trajectory for leg %d", leg_i);

    return end_pos;
}

bool FootTrajectory::plan_swing(double start_time, const Eigen::Vector3d& start, double end_time, const Eigen::Vector3d& end, double mid_height, double T_0_rel, double T_1_rel, double jerk_rel)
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

    if (!swing_II_function.f_x.make_polynomial_through_points(

        eq_point<0>(0, 0.0),
        eq_point<2>(0, 0.0),
        eq_point<1>((T_1_rel*2.0 - 1.0) * swing_only.half_duration, 0.0),

        eq_point<0>(swing_only.half_duration, xy_length),
        eq_point<1>(swing_only.half_duration, -xy_length * 0.05 / swing_only.half_duration),
        eq_point<2>(swing_only.half_duration, 0)
    )) return false;

    return true;
}

TrajectoryPoint FootTrajectory::get_state(double t)
{
    TrajectoryPoint p; t -= swing_only.start_time;

    if (swing_only.is)
    {
        foot_trajectory_function_2d* func;
        if (t < swing_only.half_duration) func = &swing_I_function;
        else { t-= swing_only.half_duration; func = &swing_II_function;}

        p.pose.translation() << swing_only.xy_direction * func->f_x.eval_d<0>(t), func->f_y.eval_d<0>(t);
        p.pose.translation() += swing_only.start;
        p.lin_vel            << swing_only.xy_direction * func->f_x.eval_d<1>(t), func->f_y.eval_d<1>(t);
        p.lin_acc            << swing_only.xy_direction * func->f_x.eval_d<2>(t), func->f_y.eval_d<2>(t);
    }

    return p;
}