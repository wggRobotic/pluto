#pragma once

#include <sophus/se3.hpp>
#include <stdint.h>

#include <pluto_common.hpp>


class RobotConfig : public Logger, ParameterSpace
{
public:
    RobotConfig(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("robot_config"), ParameterSpace(pm) {}

    bool load_from_urdf(const std::string& urdf);

    struct {
        Eigen::Vector3d origin_pos;
        double foot_radius;

        struct {
            double length;
            double mass;
            Sophus::SE3d com;
            Eigen::Matrix3d inertia;

            struct
            {
                std::string name;
                double pos_min, pos_max, vel_max, acc_max, dec_max, jerk_max, torque_max;
            } joint;
        } segments[3];
    } legs[4];

    struct {
        std::string root_link_name;

        Sophus::SE3d com;
        Eigen::Matrix3d inertia;
        double mass;
    } body;

    Sophus::SE3d imu_pose;
};