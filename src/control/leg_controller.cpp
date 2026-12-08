#include "leg_controller.hpp"

bool LegController::calculate_leg_dynamics(uint32_t leg_i, leg_dynamics& dynamics, Eigen::Vector3d& q, Eigen::Vector3d& q_dot, Sophus::SO3d& orientation)
{
    Eigen::Vector3d torques;
    auto& leg = cfg->legs[leg_i];

    Sophus::SO3d R[3];
    Eigen::Vector3d p[4] = { Eigen::Vector3d::Zero()};

    R[0] = Sophus::SO3d::rotX(q[0]);
    p[1] = p[0] + R[0] * Eigen::Vector3d(0, (leg_i%2 ? -1.0 : 1.0) * leg.segments[0].length, 0);

    R[1] = R[0] * Sophus::SO3d::rotY(q[1]);
    p[2] = p[1] + R[1] * Eigen::Vector3d(0, 0, -leg.segments[1].length);

    R[2] = R[1] * Sophus::SO3d::rotY(q[2]);
    p[3] = p[2] + R[2] * Eigen::Vector3d(0, 0, -leg.segments[2].length);

    dynamics.p_foot = p[3] + leg.origin_pos;

    Eigen::Vector3d w[3] = {
        Eigen::Vector3d::UnitX(),
        R[0] * Eigen::Vector3d::UnitY(),
        R[1] * Eigen::Vector3d::UnitY()
    };

    dynamics.jacobian.col(0) = w[0].cross(p[3] - p[0]);
    dynamics.jacobian.col(1) = w[1].cross(p[3] - p[1]);
    dynamics.jacobian.col(2) = w[2].cross(p[3] - p[2]);

    dynamics.v_foot = dynamics.jacobian * q_dot;

    Eigen::Vector3d omega[3];

    omega[0] = w[0] * q_dot[0];
    omega[1] = omega[0] + w[1] * q_dot[1];
    omega[2] = omega[1] + w[2] * q_dot[2];

    Eigen::Vector3d w_dot[3];

    w_dot[0] = Eigen::Vector3d::Zero();
    w_dot[1] = omega[0].cross(w[1]);
    w_dot[2] = omega[1].cross(w[2]);

    Eigen::Vector3d p_dot[4] = {Eigen::Vector3d::Zero()};

    for (uint32_t i = 0; i < 3; i++) p_dot[i+1] = p_dot[i] + omega[i].cross(p[i+1] - p[i]);

    for (uint32_t i = 0; i < 3; i++) dynamics.jacobian_dot.col(i) = w_dot[i].cross(p[3] - p[i]) + w[i].cross(p_dot[3] - p_dot[i]);

    Eigen::Vector3d alpha[3] = {Eigen::Vector3d::Zero()};

    alpha[1] = alpha[0] + w_dot[1] * q_dot[1];
    alpha[2] = alpha[1] + w_dot[2] * q_dot[2];

    Eigen::Vector3d a_link[4] = {Eigen::Vector3d::Zero()};

    for (uint32_t k = 0; k < 3; k++)
        a_link[k+1] = a_link[k] + alpha[k].cross(p[k+1] - p[k]) + omega[k].cross(omega[k].cross(p[k+1] - p[k]));
    
    dynamics.m.setZero(); dynamics.g.setZero(); dynamics.c_qdot.setZero();

    for (uint32_t k = 0; k < 3; k++)
    {
        Eigen::Vector3d r_com = R[k] * leg.segments[k].com.translation();

        Eigen::Matrix3d R_com = (R[k] * leg.segments[k].com.so3()).matrix();

        Eigen::Matrix3d I_base_k = R_com * (leg.segments[k].inertia * R_com.transpose());

        Eigen::Matrix3d Jv_com = Eigen::Matrix3d::Zero(), Jw_com = Eigen::Matrix3d::Zero();

        for (uint32_t i = 0; i <= k; i++) Jv_com.col(i) = w[i].cross((p[k] + r_com) - p[i]);
        for (uint32_t i = 0; i <= k; i++) Jw_com.col(i) = w[i];

        dynamics.m += leg.segments[k].mass * (Jv_com.transpose() * Jv_com) + Jw_com.transpose() * (I_base_k * Jw_com);

        dynamics.g -= Jv_com.transpose() * (leg.segments[k].mass * (orientation.inverse() * Eigen::Vector3d(0.0, 0.0, -9.81)));

        Eigen::Vector3d angular_inertia = I_base_k * alpha[k] + omega[k].cross(I_base_k * omega[k]);

        Eigen::Vector3d a_com_k = a_link[k] + alpha[k].cross(r_com) + omega[k].cross(omega[k].cross(r_com));

        dynamics.c_qdot += Jv_com.transpose() * (leg.segments[k].mass * a_com_k) + Jw_com.transpose() * angular_inertia;
    }

    dynamics.m = 0.5 * (dynamics.m + dynamics.m.transpose());

    Eigen::LDLT<Eigen::Matrix3d> mass_solver(dynamics.m);
    if (mass_solver.info() != Eigen::Success || !mass_solver.isPositive()) LOG_RETURN_FALSE("ERROR: mass_solver init");

    Eigen::LDLT<Eigen::Matrix3d> lambda_solver(dynamics.jacobian *  mass_solver.solve(dynamics.jacobian.transpose()));
    if (lambda_solver.info() != Eigen::Success || !lambda_solver.isPositive()) LOG_RETURN_FALSE("ERROR: lambda_solver init");

    dynamics.lambda = lambda_solver.solve(Eigen::Matrix3d::Identity());
    return true;
}

Eigen::Vector3d LegController::calculate_leg_torques(uint32_t leg_i, bool stance, TrajectoryPoint& leg_ref, Eigen::Vector3d& ground_force, Eigen::Vector3d& q, Eigen::Vector3d& q_dot, Sophus::SO3d& orientation)
{
    Eigen::Vector3d torques;
    auto& leg = cfg->legs[leg_i];

    leg_dynamics dyn;
    if (!calculate_leg_dynamics(leg_i, dyn, q, q_dot, orientation)) return Eigen::Vector3d::Zero();

    Eigen::Vector3d foot_force;

    if (stance) foot_force = ground_force;
    else {
        Eigen::Matrix3d Kp = natural_frequency * natural_frequency * dyn.lambda.diagonal().asDiagonal();
        Eigen::Matrix3d Kd =               2.0 * natural_frequency * dyn.lambda.diagonal().asDiagonal();

        Eigen::Vector3d pos_error = orientation.inverse() * leg_ref.pose.translation() - dyn.p_foot;
        Eigen::Vector3d vel_error = orientation.inverse() * leg_ref.lin_vel            - dyn.v_foot;
        Eigen::Vector3d acc_error = orientation.inverse() * leg_ref.lin_acc            - dyn.jacobian_dot * q_dot;

        foot_force = Kp*pos_error + Kd*vel_error + dyn.lambda*acc_error;
    }
    
    return dyn.jacobian.transpose() * foot_force + dyn.c_qdot + dyn.g;
}

bool LegController::create()
{
    natural_frequency = parameter("swing.natural_frequency").asDouble().get(180.0);

    return true;
}

double law_of_cosines(double l1, double l2, double b)
{
    return acos(std::clamp((l1*l1 + l2*l2 - b*b)/(2*l1*l2), -1.0, 1.0));
};

Eigen::Vector3d LegController::calculate_positions(uint32_t leg_i, TrajectoryPoint& leg_ref, TrajectoryPoint& robot_state)
{
    Eigen::Vector3d angles;

    auto& leg = cfg->legs[leg_i];
    Eigen::Vector3d target = leg_ref.pose.translation() - leg.origin_pos;
    
    if (leg_i%2) target.y() *= -1;

    double shoulder_to_foot = std::sqrt(std::max(0.0, target.z() * target.z() + target.y() * target.y() - leg.segments[0].length * leg.segments[0].length));

    angles[0] = std::atan2(target.y(), -target.z()) + std::atan2(shoulder_to_foot, leg.segments[0].length) - M_PI_2;

    double plane_distance = std::sqrt(target.x() * target.x() + shoulder_to_foot * shoulder_to_foot);

    angles[1] = law_of_cosines(leg.segments[1].length, plane_distance, leg.segments[2].length) - std::atan2(target.x(), shoulder_to_foot);
    angles[2] = law_of_cosines(leg.segments[1].length, leg.segments[2].length, plane_distance) - M_PI;

    if (leg_i%2) angles[0] *= -1;

    for (uint32_t i = 0; i < 3; i++) angles[i] = std::clamp(angles[i], leg.segments[i].joint_min, leg.segments[i].joint_max);

    return angles;
}