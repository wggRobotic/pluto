#pragma once

#include "common.hpp"
#include "robot_config.hpp"

#include <qpOASES.hpp>

using Vector13 = Eigen::Vector<double, 13>;
using Matrix13 = Eigen::Matrix<double, 13, 13>;
using Matrix13x12 = Eigen::Matrix<double, 13, 12>;
using MatrixXdRM = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

static_assert(std::is_same_v<qpOASES::real_t, double>, "qpOASES::real_t IS NOT double");

const int state_dim = 13, input_dim = 12;
const double G_ACCEL = 9.81;

class MPCController : public Logger, ParameterSpace
{
public:
    MPCController(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("mpc"), ParameterSpace(pm), cfg(robot_cfg) {}

    bool create();
    void destory();

    void calculate_forces();

    RobotConfig* cfg;

    std::vector<Eigen::Vector3d> forces_send, forces;
    std::vector<TrajectoryPoint> trajectory_rec;
    std::array<double, 2> partial_durations_rec = {1.0, 0.0};
    std::array<double, 4> periods_rec = {0.0, 0.0, 0.0, 0.0};
    std::mutex mutex;
    
    bool debug_log;

    double robot_mass, robot_mu, mpc_alpha, mpc_dt;
    std::vector<double> robot_f_range;
    Eigen::Matrix3d robot_I_body;
    uint32_t mpc_N, mpc_max_iter, nV;

    // work quantities
    std::vector<Matrix13> A_powers;
    std::vector<Vector13> x_ref_sequence;
    std::vector<Matrix13x12> B_hat_sequence;

    MatrixXdRM H, B_qp, A, Q;
    Eigen::VectorXd g, solution, errors, lbA, ubA, lb, ub;
    std::vector<std::array<bool, 4>> foot_contacts;
};