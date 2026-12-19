#pragma once

#include <sophus/se3.hpp>

struct TrajectoryPoint
{
    Sophus::SE3d pose;
    Eigen::Vector3d lin_vel{0,0,0}, lin_acc{0,0,0};
    Eigen::Vector3d ang_vel{0,0,0}, ang_acc{0,0,0};
};

struct LinearTrajectoryPoint { Eigen::Vector3d pos{0,0,0}, vel{0,0,0}, acc{0,0,0}; };

enum GaitType
{
    STAND = 0,
    WALK = 1,
    TROT = 2,
};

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