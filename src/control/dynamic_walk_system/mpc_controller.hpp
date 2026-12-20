#pragma once

#include "../robot_config.hpp"

class MPCController : public Logger, ParameterSpace
{
public:
    MPCController(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("mpc"), ParameterSpace(pm), cfg(robot_cfg) {}

    bool create();

    std::array<Eigen::Vector3d, 4> calculate_ground_forces(
        const std::array<Eigen::Vector3d, 4>& foot_positions, const std::array<LegPhaseTarget, 4>& phase_targets,
        const std::vector<TrajectoryPoint>& traj, double dt, double time, uint32_t& iterations_took
    );

    RobotConfig* cfg;

    double robot_mu, mpc_alpha;
    std::vector<double> robot_f_range;
    uint32_t mpc_max_iter;
    bool debug_log;

    Eigen::Vector<double, 13> q_weights;
};