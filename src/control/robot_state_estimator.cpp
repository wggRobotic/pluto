// logic copied from https://github.com/mit-biomimetics/Cheetah-Software/blob/master/common/src/Controllers/PositionVelocityEstimator.cpp

#include "robot_state_estimator.hpp"

bool RobotStateEstimator::create()
{
    noise.sensor.foot_position  = parameter("noise.sensor.foot_position") .asDouble().get(0.001);
    noise.sensor.foot_velocity  = parameter("noise.sensor.foot_velocity") .asDouble().get(0.1);
    noise.sensor.foot_height    = parameter("noise.sensor.foot_height")   .asDouble().get(0.001);
    noise.process.foot_position = parameter("noise.process.foot_position").asDouble().get(0.002);
    noise.process.imu_position  = parameter("noise.process.imu_position") .asDouble().get(0.02);
    noise.process.imu_velocity  = parameter("noise.process.imu_velocity") .asDouble().get(0.02);

    last_time = -1;

    ps.setZero(); vs.setZero();
    
    P = Matrix18x18::Identity() * 100.0;

    return true;
}

void RobotStateEstimator::estimate(TrajectoryPoint& imu_data, leg_mechanics& mechanics, double time)
{
    if (last_time < 0)
    {
        // initial guess
        x_hat.setZero();
        x_hat[2] = 0.18;

        last_time = time;
        return;
    }

    double dt = time - last_time;
    last_time = time;

    Matrix18x18 A = Matrix18x18::Identity();
    A.block<3,3>(0, 3).diagonal().setConstant(dt);

    Matrix18x3 B = Matrix18x3::Zero();
    B.block<3,3>(3, 0).diagonal().setConstant(dt);

    Matrix28x18 C = Matrix28x18::Zero();    
    C.block<12, 12>(0, 6).diagonal().setConstant(-1.0);

    for (uint32_t i = 0; i < 4; i++)
    {
        C.block<3, 3>(3 * i,      0).diagonal().setOnes();
        C.block<3, 3>(3 * i + 12, 3).diagonal().setOnes();

        C(27 - i, 17 - 3 * i) = 1.0;
    }
    
    Matrix18x18 Q = Matrix18x18::Zero();
    Q.diagonal().segment< 3>(0).setConstant(dt        / 20.f * noise.process.imu_position);
    Q.diagonal().segment< 3>(3).setConstant(dt * 9.8f / 20.f * noise.process.imu_velocity);
    Q.diagonal().segment<12>(6).setConstant(dt               * noise.process.foot_position);

    Matrix28x28 R = Matrix28x28::Zero();
    R.diagonal().segment<12>( 0).setConstant(noise.sensor.foot_position);
    R.diagonal().segment<12>(12).setConstant(noise.sensor.foot_velocity);
    R.diagonal().segment< 4>(24).setConstant(noise.sensor.foot_height);

    Eigen::Matrix3d Rbod = imu_data.pose.so3().matrix().transpose();

    Eigen::Vector3d a = imu_data.pose.so3() * imu_data.lin_acc + Eigen::Vector3d(0, 0, -9.81);

    Eigen::Vector4d pzs = Eigen::Vector4d::Zero();
    Eigen::Vector4d trusts = Eigen::Vector4d::Zero();

    Eigen::Vector3d p0 = x_hat.segment<3>(0), v0 = x_hat.segment<3>(3);

    for (uint32_t i = 0, i1 = 0; i < 4; i++, i1 = 3*i)
    {
        Eigen::Vector3d p_f = Rbod * mechanics.p_foot;
        Eigen::Vector3d dp_f = Rbod * (imu_data.ang_vel.cross(mechanics.p_foot) + mechanics.v_foot);

        double trust = 1.0, trust_window = 0.2;
        double phase = fmin(/*MISSING contact estimate*/ 0.5, 1.0);

        if      (phase <        trust_window ) trust =        phase  / trust_window;
        else if (phase > (1.0 - trust_window)) trust = (1.0 - phase) / trust_window;
        
        double high_suspect_number = 100;

        Q.block<3,3>( 6+i1,  6+i1) *= (1.0 + (1.0 - trust) * high_suspect_number);
        R.block<3,3>(   i1,    i1) *= 1.0;
        R.block<3,3>(12+i1, 12+i1) *= (1.0 + (1.0 - trust) * high_suspect_number);
        R           (     24+ i,      24+ i) *= (1.0 + (1.0 - trust) * high_suspect_number);

        trusts(i) = trust;

        ps.segment<3>(i1) = -p_f;
        vs.segment<3>(i1) = (1.0f - trust) * v0 + trust * (-dp_f);
        pzs(i) = (1.0f - trust) * (p0(2) + p_f(2));
    }

    x_hat = A * x_hat + B * a;

    Matrix18x18 Pm = A * P * A.transpose() + Q;
    Matrix28x28 S = C * Pm * C.transpose() + R;
    
    Vector28 ey = (Vector28() << ps, vs, pzs).finished() - C * x_hat;

    x_hat += Pm * C.transpose() * S.lu().solve(ey);

    P = (Matrix18x18::Identity() - Pm * C.transpose() * S.lu().solve(C)) * Pm;
    P = (P + P.transpose()) / 2.0;

    if (P.block<2,2>(0, 0).determinant() > 1e-6)
    {
        P.block<2,16>(0, 2).setZero();
        P.block<16,2>(2, 0).setZero();
        P.block<2,2>(0, 0) /= 10.0;
    }

    trajectory_point.stamp.frame_id = cfg.base_link_name;
    trajectory_point.stamp.time = imu_data_in[0]->stamp.time;
    trajectory_point.pose = Sophus::SE3d(imu_data_in[0]->orientation, x_hat.segment<3>(0));
    trajectory_point.lin_vel = x_hat.segment<3>(3);
    trajectory_point.ang_vel = imu_data_in[0]->orientation * imu_data_in[0]->ang_vel;
    trajectory_point.lin_acc = a;

    Eigen::Matrix3d R_mat = imu_data_in[0]->orientation.matrix();
    Sophus::SO3d R_aligned = Sophus::SO3d::rotZ(-std::atan2(R_mat(1, 0), R_mat(0, 0))) * imu_data_in[0]->orientation;

    aligned_trajectory_point.stamp.frame_id = cfg.base_link_name;
    aligned_trajectory_point.stamp.time = imu_data_in[0]->stamp.time;
    aligned_trajectory_point.pose = Sophus::SE3d(R_aligned, Eigen::Vector3d(0, 0, x_hat[2]));
    aligned_trajectory_point.lin_vel = x_hat.segment<3>(3);
    aligned_trajectory_point.ang_vel = R_aligned * imu_data_in[0]->ang_vel;
    aligned_trajectory_point.lin_acc = R_aligned * imu_data_in[0]->lin_acc + Eigen::Vector3d(0, 0, -9.81);
}