#pragma once

#include "../mechanics_controller.hpp"

class MPCController : public Logger, ParameterSpace
{
public:
    MPCController(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("mpc"), ParameterSpace(pm) {}

    bool create();

    std::array<Eigen::Vector3d, 4> calculate_ground_forces(
        const std::array<Eigen::Vector3d, 4>& foot_positions, const robot_mass_state& mass_state,
        const std::array<LegPhaseTarget, 4>& phase_targets, const std::vector<TrajectoryPoint>& traj, double dt,
        double time, uint32_t& iterations_took
    );

    double robot_mu, mpc_alpha;
    std::vector<double> robot_f_range;
    uint32_t mpc_max_iter;
    bool debug_log;

    // Q-Matrix diagonal weights Θ(3), P(3), ω(3), v(3), g(1)
    Eigen::Vector<double, 13> q_weights;
};