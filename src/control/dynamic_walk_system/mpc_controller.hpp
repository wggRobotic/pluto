#pragma once

#include "common.hpp"
#include "../robot_config.hpp"

#include <qpOASES.hpp>

using Vector13 = Eigen::Vector<double, 13>;
using Matrix13 = Eigen::Matrix<double, 13, 13>;
using Matrix13x12 = Eigen::Matrix<double, 13, 12>;
using MatrixXdRM = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

static_assert(std::is_same_v<qpOASES::real_t, double>, "qpOASES::real_t IS NOT double");

const double G_ACCEL = 9.81;

class MPCController : public Logger, ParameterSpace
{
public:
    MPCController(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("mpc"), ParameterSpace(pm), cfg(robot_cfg) {}

    bool create();

    std::array<Eigen::Vector3d, 4> calculate_ground_forces(
        const std::array<Eigen::Vector3d, 4>& foot_positions, const std::array<LegPhaseTarget, 4>& phase_targets,
        const std::vector<TrajectoryPoint>& traj, double dt, double time
    );

    RobotConfig* cfg;

    double robot_mu, mpc_alpha;
    std::vector<double> robot_f_range;
    uint32_t mpc_max_iter;

    Vector13 q_weights;

    qpOASES::Options qp_options;
};