#pragma once

#include <sophus/se3.hpp>
#include <stdint.h>

#include "common.hpp"


class RobotConfig : public Logger, ParameterSpace
{
public:
    RobotConfig(std::shared_ptr<ParameterManager>& pm) : Logger("robot_config"), ParameterSpace(pm) {}

    bool load_from_urdf(const std::string& urdf);

    struct {
        Eigen::Vector3d origin_pos;
        double foot_radius;

        struct {
            double length;
            double mass;
            Sophus::SE3d com;
            Eigen::Matrix3d inertia;

            double joint_min, joint_max;
            std::string joint_name;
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