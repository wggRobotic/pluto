#pragma once

#include <sophus/se3.hpp>

struct ImuData
{
    double time = 0;
    Sophus::SO3d orientation;
    Eigen::Vector3d ang_vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d lin_acc = Eigen::Vector3d::Zero();
};

struct TrajectoryPoint
{
    Sophus::SE3d pose;
    Eigen::Vector3d lin_vel = Eigen::Vector3d::Zero(), lin_acc = Eigen::Vector3d::Zero();
    Eigen::Vector3d ang_vel = Eigen::Vector3d::Zero(), ang_acc = Eigen::Vector3d::Zero();
};

struct LinearTrajectoryPoint { double time = 0; Eigen::Vector3d pos = Eigen::Vector3d::Zero(), vel = Eigen::Vector3d::Zero(), acc = Eigen::Vector3d::Zero(); };

struct LegPhaseTarget
{
    bool stance;
    double end_time;
    Eigen::Vector3d swing_target;
};

struct JointStates {
    struct {
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d vel = Eigen::Vector3d::Zero();
        Eigen::Vector3d torque = Eigen::Vector3d::Zero();
    } legs[4]; 

    double time = 0;
};

struct joint_pd_values
{
    Eigen::Vector3d q_target = Eigen::Vector3d::Zero(), q_dot_target = Eigen::Vector3d::Zero(), ff_torque = Eigen::Vector3d::Zero();
    Eigen::Matrix3d kp = Eigen::Matrix3d::Zero(), kd = Eigen::Matrix3d::Zero();
};

struct RobotCommand
{
    double lin_x = 0, lin_y = 0, ang_z = 0, roll = 0, pitch = 0, height = 0;
};