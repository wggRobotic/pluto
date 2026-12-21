#include "mpc_controller.hpp"

#include <qpOASES.hpp>

static_assert(std::is_same_v<qpOASES::real_t, double>, "qpOASES::real_t IS NOT double");

const double G_ACCEL = 9.81;

using Vector13 = Eigen::Vector<double, 13>;
using Matrix13 = Eigen::Matrix<double, 13, 13>;
using Matrix13x12 = Eigen::Matrix<double, 13, 12>;
using MatrixXdRM = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

bool MPCController::create()
{
    robot_f_range = parameter("mpc.robot.f_range").asDoubleArray().get({});
    if (robot_f_range.size() < 2) robot_f_range = {0.0, 300.0};
    robot_mu      = parameter("mpc.robot.mu")     .asDouble()     .get(0.6);
    mpc_max_iter  = parameter("mpc.max_iter")     .asInt()        .get(100);
    mpc_alpha     = parameter("mpc.alpha")        .asDouble()     .get(0.0001);
    debug_log     = parameter("mpc.debug_log")    .asBool()       .get(false);

    // Q-Matrix diagonal weights Θ(3), P(3), ω(3), v(3), g(1)
    auto Q_weights_vec = parameter("mpc.Q_weights").asDoubleArray().getStrict();

    if (!Q_weights_vec) LOG_RETURN_FALSE("DoubleArray parmeter mpc.Q_weights not set");
    if (Q_weights_vec->size() != 13) LOG_RETURN_FALSE("parameter mpc.Q_weights.size (%zu) is not 13", Q_weights_vec->size());
    q_weights = Eigen::Map<Vector13>(Q_weights_vec->data());
    
    return true;
}

Eigen::Vector3d quat_to_rpy(const Eigen::Quaterniond& q)
{
    Eigen::Matrix3d R = q.normalized().toRotationMatrix();
    return {
        std::atan2(R(2, 1), R(2, 2)),
        std::atan2(-R(2, 0), std::hypot(R(2, 1),
        R(2, 2))), std::atan2(R(1, 0), R(0, 0))
    };
}

std::array<Eigen::Vector3d, 4> MPCController::calculate_ground_forces(
    const std::array<Eigen::Vector3d, 4>& foot_positions, const robot_mass_state& mass_state,
    const std::array<LegPhaseTarget, 4>& phase_targets, const std::vector<TrajectoryPoint>& traj, double dt,
    double time, uint32_t& iterations_took
)
{
    std::array<Eigen::Vector3d, 4> forces = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    if (traj.size() <= 1) return forces;
    uint32_t step_N = traj.size() - 1;
    iterations_took = 0;

    std::vector<Eigen::Vector3d> rpy(step_N + 1);
    for (uint32_t i = 0; i <= step_N; i++) rpy[i] = quat_to_rpy(traj[i].pose.so3().unit_quaternion());
    for (uint32_t i = 1; i <= step_N; i++) rpy[i][2] = rpy[i-1][2] + std::remainder(rpy[i][2] - rpy[i-1][2], 2.0 * M_PI);

    double avg_yaw = 0;
    for (uint32_t i = 1; i <= step_N; i++) avg_yaw += rpy[i][2] / (double)step_N;

    Matrix13 A_c = Matrix13::Zero();
    A_c.block<3,3>(0,6) = Sophus::SO3d::rotZ(avg_yaw).matrix().transpose();
    A_c.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity();
    A_c(11,12) = -1.0; 

    std::vector<Matrix13> A_hat_powers(step_N+1); A_hat_powers[0].setIdentity(); A_hat_powers[1] = Matrix13::Identity() + dt*A_c + 0.5*dt*dt*A_c*A_c;

    auto foot_world_positions = foot_positions;
    bool phase_switched[4] = {false, false, false, false};
    std::vector<std::array<bool, 4>> foot_contacts(step_N);

    Vector13 x_current; x_current << rpy[0], traj[0].pose.translation(), traj[0].ang_vel, traj[0].lin_vel, G_ACCEL;

    Eigen::VectorXd errors; errors.resize(13 * step_N);
    std::vector<Matrix13x12> B_hat_sequence(step_N);
    std::vector<std::array<int32_t, 4>> col(step_N); int32_t nF = 0;

    for (uint32_t n = 0; n < step_N; n++)
    {
        Matrix13x12 B_c = Matrix13x12::Zero();
        auto rot_mat = traj[n].pose.so3().matrix();
        Eigen::Matrix3d I_hat_inv = (rot_mat * mass_state.inertia * rot_mat.transpose()).inverse();

        for (uint32_t l = 0; l < 4; l++)
        {
            bool prev_phase_switched = phase_switched[l];
            phase_switched[l] = time + dt*n >= phase_targets[l].end_time;
            if (!prev_phase_switched && phase_switched[l] && !phase_targets[l].stance) foot_world_positions[l] = phase_targets[l].swing_target;

            col[n][l] = (foot_contacts[n][l] = (phase_targets[l].stance ^ phase_switched[l])) ? 3*nF++ : -1;

            Eigen::Vector3d r = foot_world_positions[l] - traj[n].pose.translation();
            Eigen::Matrix3d r_cross; r_cross << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
            
            B_c.block<3,3>(6, 3*l) = I_hat_inv * r_cross;
            B_c.block<3,3>(9, 3*l).diagonal().setConstant(1.0/mass_state.mass);
        }
        
        B_hat_sequence[n] = dt*B_c + 0.5*dt*dt*A_c*B_c;

        errors.segment<13>(13 * n) = (A_hat_powers[n + 1] = A_hat_powers[n] * A_hat_powers[1]) * x_current
            - (Vector13() << rpy[n+1], traj[n+1].pose.translation(), traj[n+1].ang_vel, traj[n+1].lin_vel, G_ACCEL).finished();
    }

    if (nF == 0) return forces;
    uint32_t nV = 3 * nF, nC = 4 * nF;

    MatrixXdRM B_qp = MatrixXdRM::Zero(13 * step_N, nV);
    
    for (uint32_t n = 0; n < step_N; n++) for (uint32_t l = 0; l < 4; l++)
    {
        if (col[n][l] < 0) continue;
        for (uint32_t m = n; m < step_N; m++) B_qp.block<13,3>(13*m, col[n][l]) = A_hat_powers[m - n] * B_hat_sequence[n].middleCols<3>(3 * l);
    }

    Eigen::VectorXd Q_diag = q_weights.replicate(step_N, 1);

    MatrixXdRM H = 2.0 * B_qp.transpose() * Q_diag.asDiagonal() * B_qp;
    H.diagonal().array() += 2.0 * mpc_alpha;
    H = (H + H.transpose()) * 0.5;
    Eigen::VectorXd g = 2.0 * B_qp.transpose() * Q_diag.cwiseProduct(errors);

    if (H.hasNaN()) {Log("ERROR: H contains NaN!"); return forces; }
    if (g.hasNaN()) {Log("ERROR: g contains NaN!"); return forces; }

    MatrixXdRM A = MatrixXdRM::Zero(nC, nV);
    std::vector<double> lb(nV), ub(nV), lbA(nC, -qpOASES::INFTY), ubA(nC, 0);
    
    for (uint32_t n = 0, r = 0; n < step_N; n++) for (uint32_t l = 0; l < 4; l++)
    {
        int32_t c = col[n][l]; if (c < 0) continue;

        lb[c]   = lb[c+1] = -qpOASES::INFTY;  ub[c]   = ub[c+1] = qpOASES::INFTY;
        lb[c+2] = robot_f_range[0];           ub[c+2] = robot_f_range[1];

        A(r,   c  ) =  1; A(r,   c+2) = -robot_mu; // fx <= mu fz
        A(r+1, c  ) = -1; A(r+1, c+2) = -robot_mu; // -fx <= mu fz
        A(r+2, c+1) =  1; A(r+2, c+2) = -robot_mu;
        A(r+3, c+1) = -1; A(r+3, c+2) = -robot_mu;
        
        r += 4;
    }

    qpOASES::Options qp_options;
    qp_options.setToMPC();
    qp_options.printLevel = (debug_log ? qpOASES::PL_DEBUG_ITER : qpOASES::PL_NONE);
    qp_options.enableRegularisation = qpOASES::BT_TRUE;
    qp_options.enableFlippingBounds = qpOASES::BT_FALSE;

    qpOASES::QProblem qp_solver(nV, nC); qp_solver.setOptions(qp_options);
    qpOASES::int_t nWSR = mpc_max_iter;
    qpOASES::returnValue status = qp_solver.init(H.data(), g.data(), A.data(), lb.data(), ub.data(), lbA.data(), ubA.data(), nWSR, NULL, NULL, NULL, NULL, NULL, NULL);
    Eigen::VectorXd solution; solution.resize(nV);

    if (status == qpOASES::SUCCESSFUL_RETURN || status == qpOASES::RET_MAX_NWSR_REACHED) qp_solver.getPrimalSolution(solution.data());
    else { Log("ERROR: QP failed! Status: %d - %s", (int32_t)status, qpOASES::MessageHandling::getErrorCodeMessage(status)); return forces; }

    for (uint32_t l = 0; l < 4; l++) if (col[0][l] >= 0) forces[l] = solution.segment<3>(col[0][l]);
    iterations_took = nWSR;

    return forces;
}