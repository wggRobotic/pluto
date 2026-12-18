#include "foot_trajectory_controller.hpp"

bool FootTrajectoryController::create()
{
    param.height   = parameter("swing.height")  .asDouble().get(0.04);
    param.T_0_rel  = parameter("swing.T_0_rel") .asDouble().get(0.2);
    param.T_1_rel  = parameter("swing.T_1_rel") .asDouble().get(0.8);
    param.jerk_rel = parameter("swing.jerk_rel").asDouble().get(150);
    param.stance_amplitude = parameter("stance_amplitude").asDouble().get(0.001);

    auto base_pos = parameter("base_stance_position").asDoubleArray().getStrict();
    if (!base_pos) LOG_RETURN_FALSE("ERROR: DoubleArray parameter 'base_foot_offsets' not set");
    if (base_pos->size() != 2) LOG_RETURN_FALSE("ERROR: parameter 'base_foot_offsets'.size (%d) is not 2", base_pos->size());
    for (uint32_t i = 0; i < 4; i++) base_positions[i] = Eigen::Vector3d((i/2 ? -1.0 : 1.0) * base_pos->at(0), (i%2 ? -1.0 : 1.0) * base_pos->at(1), 0);

    return true;
}

bool FootTrajectoryController::plan(double stance_duration, double swing_duration, const Eigen::Vector3d& twist)
{
    this->stance_duration = stance_duration; this->swing_duration = swing_duration;

    for (uint32_t i = 0; i < 4; i++)
    {
        auto& traj = trajectories[i];

        Eigen::Vector2d v = {twist[0] - twist[2] * base_positions[i][1], twist[1] + twist[2] * base_positions[i][0] };
        
        double duration = stance_duration + swing_duration;
        double speed = v.norm();
        double step_length = speed * stance_duration;
        traj.xy_direction = v.normalized();

        traj.stance_func.f_x.make_polynomial({step_length / 2.0, -speed});
        traj.stance_func.f_y.make_cosine(0, param.stance_amplitude, M_PI/2.0, M_PI/stance_duration);

        if (!traj.swing_I_func.f_x.make_polynomial_through_points(

            eq_point<0>(0.0, traj.stance_func.f_x.eval_d<0>(stance_duration)),
            eq_point<1>(0.0, traj.stance_func.f_x.eval_d<1>(stance_duration)),
            eq_point<2>(0.0, traj.stance_func.f_x.eval_d<2>(stance_duration)),
            eq_point<3>(0.0, traj.stance_func.f_x.eval_d<3>(stance_duration)),

            eq_point<1>(param.T_0_rel * swing_duration, 0.0),

            eq_point<0>(swing_duration/2.0, 0.0),
            eq_point<2>(swing_duration/2.0, 0.0)
        )) LOG_RETURN_FALSE("ERROR: Failed to create swing_I_x function");

        if (!traj.swing_II_func.f_x.make_polynomial_through_points(

            eq_point<0>(0, 0.0),
            eq_point<2>(0, 0.0),

            eq_point<1>(param.T_1_rel*swing_duration - swing_duration/2.0, 0.0),

            eq_point<0>(swing_duration/2.0, traj.stance_func.f_x.eval_d<0>(0.0)),
            eq_point<1>(swing_duration/2.0, traj.stance_func.f_x.eval_d<1>(0.0)),
            eq_point<2>(swing_duration/2.0, traj.stance_func.f_x.eval_d<2>(0.0)),
            eq_point<3>(swing_duration/2.0, traj.stance_func.f_x.eval_d<3>(0.0))
        )) LOG_RETURN_FALSE("ERROR: Failed to create swing_II_x function");

        if (!traj.swing_I_func.f_y.make_polynomial_through_points(

            eq_point<0>(0.0, traj.stance_func.f_y.eval_d<0>(stance_duration)),
            eq_point<1>(0.0, traj.stance_func.f_y.eval_d<1>(stance_duration)),
            eq_point<2>(0.0, traj.stance_func.f_y.eval_d<2>(stance_duration)),
            eq_point<3>(0.0, traj.stance_func.f_y.eval_d<3>(stance_duration)),

            eq_point<0>(swing_duration/2.0, param.height),
            eq_point<1>(swing_duration/2.0, 0.0),
            eq_point<2>(swing_duration/2.0, 0.0),
            eq_point<3>(swing_duration/2.0, param.jerk_rel / (duration*duration*duration))
        )) LOG_RETURN_FALSE("ERROR: Failed to create swing_I_y function");

        if (!traj.swing_II_func.f_y.make_polynomial_through_points(

            eq_point<0>(0.0, param.height),
            eq_point<1>(0.0, 0.0),
            eq_point<2>(0.0, 0.0),
            eq_point<3>(0.0, param.jerk_rel / (duration*duration*duration)),

            eq_point<0>(swing_duration/2.0, traj.stance_func.f_y.eval_d<0>(0.0)),
            eq_point<1>(swing_duration/2.0, traj.stance_func.f_y.eval_d<1>(0.0)),
            eq_point<2>(swing_duration/2.0, traj.stance_func.f_y.eval_d<2>(0.0)),
            eq_point<3>(swing_duration/2.0, traj.stance_func.f_y.eval_d<3>(0.0))  
        )) LOG_RETURN_FALSE("ERROR: Failed to create swing_II_y function");
    }

    return true;
}

LinearTrajectoryPoint FootTrajectoryController::eval(double t, uint32_t leg_i)
{
    auto& traj = trajectories[leg_i];

    t = std::fmod(t, stance_duration+swing_duration);

    foot_trajectory_function_2d* func;

    if (t < stance_duration)           func = &traj.stance_func;
    else {
        t -= stance_duration;

        if (t < swing_duration/2.0) { func = &traj.swing_I_func;}
        else                        { func = &traj.swing_II_func; t -= swing_duration/2.0;}
    }

    LinearTrajectoryPoint p;

    p.pos << traj.xy_direction * func->f_x.eval_d<0>(t), func->f_y.eval_d<0>(t);
    p.pos += base_positions[leg_i];
    p.vel << traj.xy_direction * func->f_x.eval_d<1>(t), func->f_y.eval_d<1>(t);
    p.acc << traj.xy_direction * func->f_x.eval_d<2>(t), func->f_y.eval_d<2>(t);

    return p;
}