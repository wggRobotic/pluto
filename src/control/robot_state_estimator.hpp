#pragma once

#include "common.hpp"
#include "robot_config.hpp"
#include "leg_controller.hpp"

using Matrix12x12 = Eigen::Matrix<double, 12, 12>;
using Matrix18x3  = Eigen::Matrix<double, 18, 3>;
using Matrix18x18 = Eigen::Matrix<double, 18, 18>;
using Matrix28x18 = Eigen::Matrix<double, 28, 18>;
using Matrix28x28 = Eigen::Matrix<double, 28, 28>;
using Vector12    = Eigen::Matrix<double, 12, 1>;
using Vector18    = Eigen::Matrix<double, 18, 1>;
using Vector28    = Eigen::Matrix<double, 28, 1>;

class RobotStateEstimator : public Logger, ParameterSpace
{
public:
    RobotStateEstimator(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("state_estimator"), ParameterSpace(pm), cfg(robot_cfg) {}

    bool create();
    TrajectoryPoint estimate_state(TrajectoryPoint& body_imu_data, leg_mechanics (&mechanics)[4], std::array<double, 4>& contact_trusts, double time);

    struct
    {
        struct { double foot_position, foot_velocity, foot_height; } sensor;
        struct { double foot_position, imu_position, imu_velocity; } process;
    } noise;

    double high_suspect_number;
    double last_time;
    RobotConfig* cfg;

    TrajectoryPoint trajectory_point, aligned_trajectory_point;

    // work data
    Vector18 x_hat;
    Matrix18x18 P;
};