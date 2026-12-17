#include "swing_trajectory_controller.hpp"

bool SwingTrajectoryController::create()
{
    param.height   = parameter("swing.height")  .asDouble().get(0.04);
    param.T_0_rel  = parameter("swing.T_0_rel") .asDouble().get(0.2);
    param.T_1_rel  = parameter("swing.T_1_rel") .asDouble().get(0.8);
    param.jerk_rel = parameter("swing.jerk_rel").asDouble().get(150);

    auto base_pos = parameter("base_stance_position").asDoubleArray().getStrict();
    if (!base_pos) LOG_RETURN_FALSE("ERROR: DoubleArray parameter 'base_foot_offsets' not set");
    if (base_pos->size() != 2) LOG_RETURN_FALSE("ERROR: parameter 'base_foot_offsets'.size (%d) is not 2", base_pos->size());
    for (uint32_t i = 0; i < 4; i++) base_positions[i] = Eigen::Vector3d((i/2 ? -1.0 : 1.0) * base_pos->at(0), (i%2 ? -1.0 : 1.0) * base_pos->at(1), 0);

    uint32_t sample_count = parameter("swing_trajectory_sample_count").asInt().get(21);
    for (uint32_t i = 0; i < 4; i++) trajectories[i].sampled_points.resize(sample_count); 

    return true;
}

Eigen::Vector3d SwingTrajectoryController::plan(double start_time, const Eigen::Vector3d& start, double end_time, double stance_duration, uint32_t leg_i, const Eigen::Vector3d& twist)
{
    auto& traj = trajectories[leg_i];

    Eigen::Vector3d end = {
        (twist[0] - twist[2] * base_positions[leg_i][1]) * stance_duration / 2.0 + base_positions[leg_i][0],
        (twist[1] + twist[2] * base_positions[leg_i][0]) * stance_duration / 2.0 + base_positions[leg_i][1],
        0.0
    };

    traj.start_time = start_time;
    traj.start = start;
    traj.half_duration = (end_time - start_time)/2.0;

    traj.func_I.f_y.make_polynomial_through_points(
        eq_point<0>(0.0, 0),
        eq_point<1>(0.0, 0),

        eq_point<0>(traj.half_duration, param.height + (start.z() + end.z())/2.0),
        eq_point<1>(traj.half_duration, 0.0),
        eq_point<2>(traj.half_duration, 0.0),
        eq_point<3>(traj.half_duration, param.jerk_rel /(traj.half_duration*traj.half_duration*traj.half_duration))
    );

    traj.func_II.f_y.make_polynomial_through_points(
        eq_point<0>(0.0, param.height + (start.z() + end.z())/2.0),
        eq_point<1>(0.0, 0.0),
        eq_point<2>(0.0, 0.0),
        eq_point<3>(0.0, param.jerk_rel / (traj.half_duration*traj.half_duration*traj.half_duration)),

        eq_point<0>(traj.half_duration, end.z() - start.z()),
        eq_point<1>(traj.half_duration, 0)
    );

    double xy_length = (end.segment<2>(0)-start.segment<2>(0)).norm();
    traj.xy_direction = (end.segment<2>(0)-start.segment<2>(0)).normalized();

    traj.func_I.f_x.make_polynomial_through_points(

        eq_point<0>(0.0, 0.0),
        eq_point<1>(0.0, -xy_length * 0.05 / traj.half_duration),
        eq_point<2>(0.0, 0),

        eq_point<0>(traj.half_duration, xy_length/2),
        eq_point<2>(traj.half_duration, 0.0),
        eq_point<1>(param.T_0_rel*2.0 * traj.half_duration, 0.0)
    );

    traj.func_II.f_x.make_polynomial_through_points(

        eq_point<0>(0, xy_length/2),
        eq_point<2>(0, 0.0),
        eq_point<1>((param.T_1_rel*2.0 - 1.0) * traj.half_duration, 0.0),

        eq_point<0>(traj.half_duration, xy_length),
        eq_point<1>(traj.half_duration, -xy_length * 0.05 / traj.half_duration),
        eq_point<2>(traj.half_duration, 0)
    );

    for (uint32_t j = 0; j < traj.sampled_points.size(); j++)
    {
        double sample_time = start_time + (end_time - start_time) * (double)j / (double)(traj.sampled_points.size()-1);
        traj.sampled_points[j] = eval(sample_time, leg_i).pos;
    }
    com->pub_sampled_swing_trajectory(leg_i, traj.sampled_points);

    return end;
}

LinearTrajectoryPoint SwingTrajectoryController::eval(double t, uint32_t leg_i)
{
    auto& traj = trajectories[leg_i];

    LinearTrajectoryPoint p; t -= traj.start_time;

    foot_trajectory_function_2d* func;
    if (t < traj.half_duration) func = &traj.func_I;
    else { t-= traj.half_duration; func = &traj.func_II;}

    p.pos << traj.xy_direction * func->f_x.eval_d<0>(t), func->f_y.eval_d<0>(t);
    p.pos += traj.start;
    p.vel << traj.xy_direction * func->f_x.eval_d<1>(t), func->f_y.eval_d<1>(t);
    p.acc << traj.xy_direction * func->f_x.eval_d<2>(t), func->f_y.eval_d<2>(t);

    return p;
}