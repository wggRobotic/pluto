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