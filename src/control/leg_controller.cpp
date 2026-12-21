#include "leg_controller.hpp"

void LegController::update_mechanics(const std::array<leg_joint_frame, 4>& leg_joint_frames, const Eigen::Vector3d& gravity)
{
    for (uint32_t leg_i = 0; leg_i < 4; leg_i++)
    {
        auto& leg = cfg->legs[leg_i];
        auto& mec  = mechanics[leg_i];

        mec.q        = leg_joint_frames[leg_i].q;
        mec.q_dot    = leg_joint_frames[leg_i].q_dot;
        mec.q_dotdot = leg_joint_frames[leg_i].q_dotdot;
        
        Sophus::SO3d R[3];
        Eigen::Vector3d p[4] = { Eigen::Vector3d::Zero()};

        R[0] = Sophus::SO3d::rotX(mec.q[0]);
        p[1] = p[0] + R[0] * Eigen::Vector3d(0, (leg_i%2 ? -1.0 : 1.0) * leg.segments[0].length, 0);

        R[1] = R[0] * Sophus::SO3d::rotY(mec.q[1]);
        p[2] = p[1] + R[1] * Eigen::Vector3d(0, 0, -leg.segments[1].length);

        R[2] = R[1] * Sophus::SO3d::rotY(mec.q[2]);
        p[3] = p[2] + R[2] * Eigen::Vector3d(0, 0, -leg.segments[2].length);

        mec.foot.pos = p[3] + leg.origin_pos;

        Eigen::Vector3d w[3] = {
            Eigen::Vector3d::UnitX(),
            R[0] * Eigen::Vector3d::UnitY(),
            R[1] * Eigen::Vector3d::UnitY()
        };

        mec.jacobian.col(0) = w[0].cross(p[3] - p[0]);
        mec.jacobian.col(1) = w[1].cross(p[3] - p[1]);
        mec.jacobian.col(2) = w[2].cross(p[3] - p[2]);

        mec.foot.vel = mec.jacobian * mec.q_dot;

        Eigen::Vector3d omega[3];

        omega[0] =            w[0] * mec.q_dot[0];
        omega[1] = omega[0] + w[1] * mec.q_dot[1];
        omega[2] = omega[1] + w[2] * mec.q_dot[2];

        Eigen::Vector3d w_dot[3];

        w_dot[0] = Eigen::Vector3d::Zero();
        w_dot[1] = omega[0].cross(w[1]);
        w_dot[2] = omega[1].cross(w[2]);

        Eigen::Vector3d p_dot[4] = {Eigen::Vector3d::Zero()};

        for (uint32_t i = 0; i < 3; i++) p_dot[i+1] = p_dot[i] + omega[i].cross(p[i+1] - p[i]);

        for (uint32_t i = 0; i < 3; i++) mec.jacobian_dot.col(i) = w_dot[i].cross(p[3] - p[i]) + w[i].cross(p_dot[3] - p_dot[i]);

        mec.foot.acc = mec.jacobian_dot * mec.q_dot + mec.jacobian * mec.q_dotdot;

        Eigen::Vector3d alpha[3] = {Eigen::Vector3d::Zero()};

        alpha[1] = alpha[0] + w_dot[1] * mec.q_dot[1];
        alpha[2] = alpha[1] + w_dot[2] * mec.q_dot[2];

        Eigen::Vector3d a_link[4] = {Eigen::Vector3d::Zero()};

        for (uint32_t k = 0; k < 3; k++)
            a_link[k+1] = a_link[k] + alpha[k].cross(p[k+1] - p[k]) + omega[k].cross(omega[k].cross(p[k+1] - p[k]));
        
        mec.m.setZero(); mec.g.setZero(); mec.c_qdot.setZero();

        for (uint32_t k = 0; k < 3; k++)
        {
            Eigen::Vector3d r_com = R[k] * leg.segments[k].com.translation();

            Eigen::Matrix3d R_com = (R[k] * leg.segments[k].com.so3()).matrix();

            Eigen::Matrix3d I_base_k = R_com * (leg.segments[k].inertia * R_com.transpose());

            Eigen::Matrix3d Jv_com = Eigen::Matrix3d::Zero(), Jw_com = Eigen::Matrix3d::Zero();

            for (uint32_t i = 0; i <= k; i++) Jv_com.col(i) = w[i].cross((p[k] + r_com) - p[i]);
            for (uint32_t i = 0; i <= k; i++) Jw_com.col(i) = w[i];

            mec.m += leg.segments[k].mass * (Jv_com.transpose() * Jv_com) + Jw_com.transpose() * (I_base_k * Jw_com);

            mec.g -= Jv_com.transpose() * (leg.segments[k].mass * gravity);

            Eigen::Vector3d angular_inertia = I_base_k * alpha[k] + omega[k].cross(I_base_k * omega[k]);

            Eigen::Vector3d a_com_k = a_link[k] + alpha[k].cross(r_com) + omega[k].cross(omega[k].cross(r_com));

            mec.c_qdot += Jv_com.transpose() * (leg.segments[k].mass * a_com_k) + Jw_com.transpose() * angular_inertia;
        }

        mec.m = 0.5 * (mec.m + mec.m.transpose());
    }

    {
        struct Body { double m; Sophus::SE3d pose; Eigen::Matrix3d I; };
        std::array<Body, 13> bodies;
        int n = 0;

        bodies[n++] = {cfg->body.mass, cfg->body.com, cfg->body.inertia};

        for (int l = 0; l < 4; ++l)
        {
            const auto& leg = cfg->legs[l];
            const double side = leg.origin_pos.y() > 0 ? 1.0 : -1.0;
            Sophus::SE3d T(Sophus::SO3d(), leg.origin_pos);

            for (int i = 0; i < 3; ++i)
            {
                auto& seg = leg.segments[i];
                
                Sophus::SO3d Rj = (i == 0) ? Sophus::SO3d::rotX(mechanics[l].q[i]) : Sophus::SO3d::rotY(mechanics[l].q[i]);
                
                T = T * Sophus::SE3d(Rj, Eigen::Vector3d::Zero());
                bodies[n++] = {seg.mass, T * seg.com, seg.inertia};

                Eigen::Vector3d next = (i == 0)
                    ? Eigen::Vector3d(0, side * seg.length, 0)
                    : Eigen::Vector3d(0, 0, -seg.length);
                T = T * Sophus::SE3d(Sophus::SO3d(), next);
            }
        }

        robot.mass = 0.0; robot.com.setZero(); robot.inertia.setZero();

        for (const auto& b : bodies)
        {
            robot.mass += b.m;
            robot.com  += b.m * b.pose.translation();
        }

        robot.com /= robot.mass;

        for (const auto& b : bodies)
        {
            Eigen::Matrix3d R = b.pose.rotationMatrix();
            Eigen::Vector3d d = b.pose.translation() - robot.com;

            robot.inertia += R * b.I * R.transpose() + b.m * (d.squaredNorm() * Eigen::Matrix3d::Identity() - d * d.transpose());
        }
    }
}

double law_of_cosines_clamped(double l1, double l2, double b)
{
    return acos(std::clamp((l1*l1 + l2*l2 - b*b)/(2*l1*l2), -1.0, 1.0));
};

leg_joint_frame LegController::inverse_kinematics_bounded(uint32_t leg_i, LinearTrajectoryPoint& leg_ref)
{
    auto& leg = cfg->legs[leg_i];

    Eigen::Vector3d target = leg_ref.pos - leg.origin_pos;
    if (leg_i%2) target.y() *= -1;

    double shoulder_to_foot = std::sqrt(std::max(0.0, target.z() * target.z() + target.y() * target.y() - leg.segments[0].length * leg.segments[0].length));
    double plane_distance = std::sqrt(target.x() * target.x() + shoulder_to_foot * shoulder_to_foot);

    Eigen::Vector3d q(
        (leg_i%2 ? -1.0 : 1.0) * (std::atan2(target.y(), -target.z()) + std::atan2(shoulder_to_foot, leg.segments[0].length) - M_PI_2),
        law_of_cosines_clamped(leg.segments[1].length, plane_distance, leg.segments[2].length) - std::atan2(target.x(), shoulder_to_foot),
        law_of_cosines_clamped(leg.segments[1].length, leg.segments[2].length, plane_distance) - M_PI
    );

    for (uint32_t i = 0; i < 3; i++) q[i] = std::clamp(q[i], leg.segments[i].joint.pos_min, leg.segments[i].joint.pos_max);

    Sophus::SO3d R[3];
    Eigen::Vector3d p[4] = { Eigen::Vector3d::Zero()};

    R[0] = Sophus::SO3d::rotX(q[0]);
    p[1] = p[0] + R[0] * Eigen::Vector3d(0, (leg_i%2 ? -1.0 : 1.0) * leg.segments[0].length, 0);

    R[1] = R[0] * Sophus::SO3d::rotY(q[1]);
    p[2] = p[1] + R[1] * Eigen::Vector3d(0, 0, -leg.segments[1].length);

    R[2] = R[1] * Sophus::SO3d::rotY(q[2]);
    p[3] = p[2] + R[2] * Eigen::Vector3d(0, 0, -leg.segments[2].length);

    Eigen::Vector3d w[3] = {
        Eigen::Vector3d::UnitX(),
        R[0] * Eigen::Vector3d::UnitY(),
        R[1] * Eigen::Vector3d::UnitY()
    };

    Eigen::Matrix3d jacobian;
    jacobian.col(0) = w[0].cross(p[3] - p[0]);
    jacobian.col(1) = w[1].cross(p[3] - p[1]);
    jacobian.col(2) = w[2].cross(p[3] - p[2]);

    Eigen::Vector3d q_dot = jacobian.inverse() * leg_ref.vel;
    
    for (uint32_t i = 0; i < 3; i++) q_dot[i] = std::clamp(q_dot[i], -leg.segments[i].joint.vel_max, leg.segments[i].joint.vel_max);
    
    Eigen::Vector3d omega[3];
    omega[0] =            w[0] * q_dot[0];
    omega[1] = omega[0] + w[1] * q_dot[1];
    omega[2] = omega[1] + w[2] * q_dot[2];

    Eigen::Vector3d w_dot[3];
    w_dot[0] = Eigen::Vector3d::Zero();
    w_dot[1] = omega[0].cross(w[1]);
    w_dot[2] = omega[1].cross(w[2]);

    Eigen::Vector3d p_dot[4] = {Eigen::Vector3d::Zero()};
    p_dot[1] = p_dot[0] + omega[0].cross(p[1]-p[0]);
    p_dot[2] = p_dot[1] + omega[1].cross(p[2]-p[1]);
    p_dot[3] = p_dot[2] + omega[2].cross(p[3]-p[2]);

    Eigen::Matrix3d jacobian_dot;
    jacobian_dot.col(0) = w_dot[0].cross(p[3]-p[0]) + w[0].cross(p_dot[3]-p_dot[0]);
    jacobian_dot.col(1) = w_dot[1].cross(p[3]-p[1]) + w[1].cross(p_dot[3]-p_dot[1]);
    jacobian_dot.col(2) = w_dot[2].cross(p[3]-p[2]) + w[2].cross(p_dot[3]-p_dot[2]);

    Eigen::Vector3d q_dotdot = jacobian.inverse() * (leg_ref.acc - jacobian_dot*q_dot);

    for (uint32_t i = 0; i < 3; i++)
    {
        if ((q_dot[i] > 0 && q_dotdot[i] > 0) || (q_dot[i] < 0 && q_dotdot[i] < 0))
            q_dotdot[i] = std::clamp(q_dotdot[i], -leg.segments[i].joint.acc_max, leg.segments[i].joint.acc_max);
        else 
            q_dotdot[i] = std::clamp(q_dotdot[i], -leg.segments[i].joint.dec_max, leg.segments[i].joint.dec_max);
    }

    return {q, q_dot, q_dotdot};
}

joint_pd_values LegController::calc_from_ground_force(uint32_t leg_i, Eigen::Vector3d ground_force)
{
    auto& mec  = mechanics[leg_i];

    joint_pd_values values;
    values.ff_torque = mec.jacobian.transpose() * (-ground_force) + mec.c_qdot + mec.g;

    return values;
}

joint_pd_values LegController::calc_from_swing_cartesian_pd(uint32_t leg_i, LinearTrajectoryPoint& leg_ref)
{
    auto& mec  = mechanics[leg_i];

    joint_pd_values values;

    Eigen::Matrix3d lambda = (mec.jacobian * mec.m.inverse() * mec.jacobian.transpose()).inverse();

    Eigen::Matrix3d Kp =   (natural_frequency * natural_frequency) * lambda;
    Eigen::Matrix3d Kd = (2.0 * damping_ratio * natural_frequency) * lambda;

    Eigen::Vector3d swing_force = Kp*(leg_ref.pos - mec.foot.pos) + Kd*(leg_ref.vel - mec.foot.vel) + lambda*(leg_ref.acc - mec.jacobian_dot * mec.q_dot);

    values.ff_torque = mec.jacobian.transpose() * swing_force + mec.c_qdot + mec.g;
    
    return values;
}

joint_pd_values LegController::calc_for_swing_joint_pd(uint32_t leg_i, leg_joint_frame& leg_ref)
{
    auto& mec  = mechanics[leg_i];

    joint_pd_values values;
    values.q_target = leg_ref.q;
    values.q_dot_target = leg_ref.q_dot;

    values.kp = mec.m * (natural_frequency * natural_frequency);
    values.kd = mec.m * (2.0 * natural_frequency * damping_ratio);
    values.ff_torque = mec.m * leg_ref.q_dotdot + mec.c_qdot + mec.q;
    
    return values;
}

joint_pd_values LegController::calc_for_stance_joint_pd(uint32_t leg_i, leg_joint_frame& leg_ref)
{
    joint_pd_values values;
    values.q_target = leg_ref.q;
    values.q_dot_target = leg_ref.q_dot;

    values.kp = stance_kp.asDiagonal();
    values.kd = stance_kd.asDiagonal();

    return values;
} 

bool LegController::create()
{
    natural_frequency = parameter("pd.natural_frequency").asDouble().get(180.0);
    damping_ratio = parameter("pd.damping_ratio").asDouble().get(1.0);

    auto stance_kp_vec = parameter("pd.stance_kp").asDoubleArray().get({});
    auto stance_kd_vec = parameter("pd.stance_kd").asDoubleArray().get({});

    if (stance_kp_vec.size() < 3) stance_kp = Eigen::Vector3d(100, 80, 30);
    else stance_kp = Eigen::Vector3d(stance_kp_vec[0], stance_kp_vec[1], stance_kp_vec[2]);

    if (stance_kd_vec.size() < 3) stance_kd = Eigen::Vector3d(0.08, 0.08, 0.08);
    else stance_kd = Eigen::Vector3d(stance_kd_vec[0], stance_kd_vec[1], stance_kd_vec[2]);


    return true;
}