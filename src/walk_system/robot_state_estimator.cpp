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

    high_suspect_number = parameter("high_suspect_number").asDouble().get(100.0);

    last_time = -1;
    
    P = Matrix18x18::Identity() * 100.0;

    return true;
}

TrajectoryPoint RobotStateEstimator::estimate_state(TrajectoryPoint& body_imu_data, leg_mechanics (&mechanics)[4], std::array<double, 4>& contact_trusts, double time)
{
    Eigen::Vector3d a = body_imu_data.pose.so3() * body_imu_data.lin_acc + Eigen::Vector3d(0, 0, -9.81);

    if (last_time < 0) // initialize
    {
        x_hat.setZero();

        Eigen::Vector3d p_rel[4];
        for (uint32_t i = 0; i < 4; i++)
        {
            p_rel[i] = body_imu_data.pose.so3() * mechanics[i].foot.pos + Eigen::Vector3d(0, 0, -cfg->legs[i].foot_radius);
            x_hat(2) -= p_rel[i].z() / 4.0;
        }

        for (uint32_t i = 0; i < 4; i++) x_hat.segment<3>(6 + 3*i) = x_hat.segment<3>(0) + p_rel[i];
    }
    else
    {
        double dt = time - last_time;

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

        Eigen::Vector4d pzs = Eigen::Vector4d::Zero();

        Eigen::Vector3d p0 = x_hat.segment<3>(0), v0 = x_hat.segment<3>(3);
        Vector12 ps, vs;

        for (uint32_t i = 0; i < 4; i++)
        {
            Q.block<3,3>( 6+3*i,  6+3*i) *= (1.0 + (1.0 - contact_trusts[i]) * high_suspect_number);
            R.block<3,3>(   3*i,    3*i) *= 1.0;
            R.block<3,3>(12+3*i, 12+3*i) *= (1.0 + (1.0 - contact_trusts[i]) * high_suspect_number);
            R           (     24+  i,      24+  i) *= (1.0 + (1.0 - contact_trusts[i]) * high_suspect_number);


            ps.segment<3>(3*i) = -(body_imu_data.pose.so3() * mechanics[i].foot.pos) + Eigen::Vector3d(0, 0, cfg->legs[i].foot_radius);
            vs.segment<3>(3*i) = (1.0 - contact_trusts[i]) * v0 - contact_trusts[i] * (body_imu_data.pose.so3() * (body_imu_data.ang_vel.cross(mechanics[i].foot.pos) + mechanics[i].foot.vel));
            
            pzs(i) = (1.0 - contact_trusts[i]) * (p0(2) - ps(3*i+2));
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
    }
    
    TrajectoryPoint state;
    state.pose = Sophus::SE3d(body_imu_data.pose.so3(), x_hat.segment<3>(0));
    state.lin_vel = x_hat.segment<3>(3);
    state.ang_vel = body_imu_data.pose.so3() * body_imu_data.ang_vel;
    state.lin_acc = a;

    last_time = time;
    return state;
}