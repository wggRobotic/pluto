#pragma once

#include "common.hpp"
#include "robot_config.hpp"

struct leg_mechanics
{
    Eigen::Vector3d q, q_dot;
    Eigen::Vector3d p_foot, v_foot;

    Eigen::Matrix3d jacobian;
    Eigen::Matrix3d jacobian_dot;

    Eigen::Matrix3d m, lambda;
    Eigen::Vector3d c_qdot, g;
};

class LegController : public Logger, ParameterSpace
{
public:
    LegController(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("leg_controller"), ParameterSpace(pm), cfg(robot_cfg) {}

    RobotConfig* cfg;
    double natural_frequency;

    leg_mechanics mechanics[4];

    bool create();

    bool calculate_leg_mechanics(uint32_t leg_i, Eigen::Vector3d& q, Eigen::Vector3d& q_dot, const Eigen::Vector3d& gravity);

    Eigen::Vector3d calculate_leg_torques(uint32_t leg_i, bool stance, TrajectoryPoint& leg_ref, Eigen::Vector3d ground_force);

    Eigen::Vector3d calculate_positions(uint32_t leg_i, TrajectoryPoint& leg_ref, TrajectoryPoint& robot_state);
};