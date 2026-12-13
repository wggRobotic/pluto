#include "mpc_controller.hpp"

bool MPCController::create()
{
    debug_log     = parameter("mpc.debug_log")    .asBool()       .get(false);
    robot_mass    = parameter("mpc.robot.mass")   .asDouble()     .get(5);
    robot_f_range = parameter("mpc.robot.f_range").asDoubleArray().get({0.0, 300.0});

    mpc_dt       = parameter("mpc.dt")      .asDouble().get(0.03);
    mpc_N        = parameter("mpc.N")       .asInt()   .get(12);
    mpc_max_iter = parameter("mpc.max_iter").asInt()   .get(100);
    mpc_alpha    = parameter("mpc.alpha")   .asDouble().get(0.0001);

    // Q-Matrix diagonal weights Θ(3), P(3), ω(3), v(3), g(1)
    auto Q_weights_vec = parameter("mpc.Q_weights").asDoubleArray().get({0.25, 0.25, 10.0, 2.0, 2.0, 50.0, 0.0, 0.0, 0.3, 0.2, 0.2, 0.1, 0.0}, 13, 13);
    Q = Eigen::Map<Vector13>(Q_weights_vec.data()).replicate(mpc_N, 1).asDiagonal();

    nV = input_dim * mpc_N;
    uint32_t max_nC = 4*6*mpc_N;

    foot_contacts.resize(mpc_N); x_ref_sequence.resize(mpc_N); B_hat_sequence.resize(mpc_N);

    H.resize(nV, nV);
    g.resize(nV);
    B_qp.resize(state_dim * mpc_N, nV);
    A_powers.resize(mpc_N+1);

    solution.resize(nV);
    errors.resize(state_dim * mpc_N);

    A.resize(max_nC, nV);
    lbA.resize(max_nC); ubA.resize(max_nC); lb.resize(nV); ub.resize(nV);
        
    forces_send.resize(4, Eigen::Vector3d::Zero()); forces.resize(4);

    return true;
}

void MPCController::destory() { }

void MPCController::onFrame()
{
    for (uint32_t i = 0; i < 4; i++) forces[i].setZero();

    double start_time = pond::get_monotonic_time();
    calculate_forces();
    if (debug_log) POND_LOG("MPC iteration complete: %.2f ms", (pond::get_monotonic_time() - start_time)*1000.0);

    std::lock_guard<std::mutex> lock(mutex);
    forces_send = forces;
}

void MPCController::calculate_forces()
{
    mutex.lock();

    std::vector<TrajectoryPoint> target_traj = trajectory_rec;
    double gait_duration = partial_durations_rec[0] + partial_durations_rec[1];
    double stance_duration = partial_durations_rec[0];
    auto gait_periods = periods_rec;

    mutex.unlock();

    if (target_traj.size() == 0) return;

    GetFrameTransformRequest tf_request;
    std::array<Eigen::Vector3d, 4> foot_r_world;
    for (uint32_t i = 0; i < 4; i++)
    {
        if (!tfGetTransform(cfg.foot_link_names[i], cfg.base_link_name, 0, tf_request)) return;
        foot_r_world[i] = target_traj[0].pose.so3() * tf_request.tf.translation() + Eigen::Vector3d(0,0, -cfg.legs[i].foot_radius);
    }

    double avg_yaw = 0;
    for (uint32_t i = 1; i < mpc_N+1; i++) avg_yaw += target_traj[i].rpy[2] / (double)mpc_N;

    Matrix13 A_c = Matrix13::Zero();
    A_c.block<3,3>(0,6) = Sophus::SO3d::rotZ(avg_yaw).matrix().transpose();
    A_c.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity();
    A_c(11,12) = -1.0; 

    Matrix13 A_hat = Matrix13::Identity() + mpc_dt*A_c + 0.5*mpc_dt*mpc_dt*A_c*A_c;

    A_powers[0] = Matrix13::Identity();
    for (uint32_t n = 0; n < mpc_N; n++) A_powers[n+1] = A_powers[n] * A_hat;
    
    for (uint32_t n = 0; n < mpc_N; n++)
    {
        Matrix13x12 B_c = Matrix13x12::Zero();
        auto yaw_rot = Sophus::SO3d::rotZ(target_traj[n].rpy[2]).matrix();
        Eigen::Matrix3d I_hat_inv = (yaw_rot * robot_I_body * yaw_rot.transpose()).inverse();

        for (uint32_t i = 0; i < 4; i++)
        {
            auto& r = foot_r_world[i];
            Eigen::Matrix3d r_cross; r_cross << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
            
            B_c.block<3,3>(6, 3*i) = I_hat_inv * r_cross;
            B_c.block<3,3>(9, 3*i).setIdentity();
            B_c.block<3,3>(9, 3*i) /= robot_mass;

            r -= target_traj[n+1].pose.translation() - target_traj[n].pose.translation();
        }
        
        B_hat_sequence[n] = mpc_dt*B_c + 0.5*mpc_dt*mpc_dt*A_c*B_c;

        x_ref_sequence[n] << target_traj[n+1].rpy, target_traj[n+1].pose.translation(), target_traj[n+1].ang_vel, target_traj[n+1].lin_vel, G_ACCEL;
    }

    Vector13 x_current; x_current << target_traj[0].rpy, target_traj[0].pose.translation(), target_traj[0].ang_vel, target_traj[0].lin_vel, G_ACCEL;

    B_qp.setZero();
    for (uint32_t n = 0; n < mpc_N; n++) for (uint32_t j = 0; j <= n; j++)
        B_qp.block<state_dim, input_dim>(state_dim * n, input_dim * j) = A_powers[n - j] * B_hat_sequence[j];

    for (uint32_t n = 0; n < mpc_N; n++) errors.segment<state_dim>(state_dim * n) = A_powers[n + 1] * x_current - x_ref_sequence[n];

    H.setZero();
    H.selfadjointView<Eigen::Lower>().rankUpdate((Q.cwiseSqrt() * B_qp).transpose(), 2.0);
    H.triangularView<Eigen::StrictlyUpper>() = H.triangularView<Eigen::StrictlyLower>().transpose();
    H.diagonal().array() += 2.0 * mpc_alpha;

    g.noalias() = 2.0 * B_qp.transpose() * Q * errors;

    uint32_t nC = 0;

    // Count constraints for active feet only
    for (uint32_t n = 0; n < mpc_N; n++) for (uint32_t leg = 0; leg < 4; leg++)
        if (foot_contacts[n][leg] = (std::fmod(gait_periods[leg] + (double)n * mpc_dt, gait_duration) <= stance_duration))
            nC += 6;

    // Quick check for NaN in H and g or no stance feet
    if (bool H_nan = H.hasNaN(), g_nan = g.hasNaN(); H_nan || g_nan || nC == 0)
    {
        if (H_nan) Log("ERROR: H contains NaN!");
        if (g_nan) Log("ERROR: g contains NaN!");
        return;
    }

    A.setConstant(0.0); 
    lbA.setConstant(-qpOASES::INFTY); ubA.setConstant(+qpOASES::INFTY);
    lb .setConstant(-qpOASES::INFTY); ub .setConstant(+qpOASES::INFTY);

    uint32_t constraint_idx = 0;
    
    for (uint32_t n = 0; n < mpc_N; n++) for (uint32_t leg = 0; leg < 4; leg++)
    {   
        uint32_t idx = n * 12 + leg * 3;

        if (foot_contacts[n][leg])
        {
            // 0)  f_z ≥ f_min      1)  f_z ≤ f_max  
            // 2)  f_x ≤ μ·f_z      3) -f_x ≤ μ·f_z
            // 4)  f_y ≤ μ·f_z      5) -f_y ≤ μ·f_z

            Eigen::Vector3d A_vals[] = {
                {0, 0, 1},         {0, 0, 1}, 
                {1, 0, -robot_mu}, {-1, 0, -robot_mu},
                {0, 1, -robot_mu}, {0, -1, -robot_mu}
            };

            Eigen::Vector2d bounds[] = {
                {robot_f_range[0], qpOASES::INFTY}, {-qpOASES::INFTY, robot_f_range[1]},
                {-qpOASES::INFTY, 0},               {-qpOASES::INFTY, 0},
                {-qpOASES::INFTY, 0},               {-qpOASES::INFTY, 0},
            };

            for (uint32_t i = 0; i < 6; i++, constraint_idx++)
            {
                A.block<1, 3>(constraint_idx, idx) = A_vals[i];
                lbA[constraint_idx] = bounds[i][0]; ubA[constraint_idx] = bounds[i][1];
            }
        }
        else lb[idx] = ub[idx] = lb[idx+1] = ub[idx+1] = lb[idx+2] = ub[idx+2] = 0.0; // Set force for airborne feet to 0
    }

    qpOASES::QProblem qp_solver(nV, nC);
    qpOASES::int_t nWSR = mpc_max_iter;
    
    qpOASES::Options options;
    options.setToMPC();
    options.printLevel = (debug_log ? qpOASES::PL_DEBUG_ITER : qpOASES::PL_NONE);
    options.enableRegularisation = qpOASES::BT_TRUE;  // DEBUG: Enable for stability
    options.enableFlippingBounds = qpOASES::BT_FALSE;
    qp_solver.setOptions(options);

    double qp_start_time = common::get_monotonic_time();

    qpOASES::returnValue status = qp_solver.init(H.data(), g.data(), A.data(), lb.data(), ub.data(), lbA.data(), ubA.data(), nWSR, NULL, NULL, NULL, NULL, NULL, NULL);
    
    if (debug_log) Log("QP solve time: %.2f ms (%d iterations)", (common::get_monotonic_time() - qp_start_time)*1000.0, nWSR);

    if (status == qpOASES::SUCCESSFUL_RETURN || status == qpOASES::RET_MAX_NWSR_REACHED)
    {
        qp_solver.getPrimalSolution(solution.data());
        if (debug_log && status == qpOASES::RET_MAX_NWSR_REACHED) Log("Max iterations reached (%d)", mpc_max_iter);
    }
    else
    {
        Log("ERROR: QP failed! Status: %d - %s", status, qpOASES::MessageHandling::getErrorCodeMessage(status));
        Log("Trying unconstrained Eigen fallback solution...");

        Eigen::LLT<Eigen::MatrixXd> llt(H + 1e-4 * Eigen::MatrixXd::Identity(nV, nV));
        
        if (llt.info() == Eigen::Success)
        {
            solution = llt.solve(-g);
            double fallback_norm = solution.norm();
            Log("Eigen fallback succeeded, solution norm: %.4f", fallback_norm);
        }
        else Log("ERROR: Eigen LLT decomposition failed");
    }
    if (double solution_norm = solution.norm(); solution_norm < 1e-10) Log("Solution is all zeros (norm=%.2e)", solution_norm);

    for (uint32_t i = 0; i < 4; i++) forces[i] = solution.segment<3>(3 * i);
}