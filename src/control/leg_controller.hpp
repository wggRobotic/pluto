#pragma once

#include "common.hpp"
#include "robot_config.hpp"

struct leg_joint_frame{ Eigen::Vector3d q, q_dot, q_dotdot; };

struct leg_mechanics : public leg_joint_frame
{
    LinearTrajectoryPoint foot;

    Eigen::Matrix3d jacobian, jacobian_dot;

    Eigen::Matrix3d m;
    Eigen::Vector3d c_qdot, g;
};

class LegController : public Logger, ParameterSpace
{
public:
    LegController(std::shared_ptr<ParameterManager>& pm, RobotConfig* robot_cfg) : Logger("leg_controller"), ParameterSpace(pm), cfg(robot_cfg) {}

    RobotConfig* cfg;
    double natural_frequency, damping_ratio;
    Eigen::Vector3d stance_kp, stance_kd;

    leg_mechanics mechanics[4];

    bool create();

    void update_mechanics(uint32_t leg_i, const leg_joint_frame& joint_frame, const Eigen::Vector3d& gravity);
    
    joint_pd_values calculate_ref_ik_and_joint_pd_values(uint32_t leg_i, bool stance, LinearTrajectoryPoint& leg_ref);
    Eigen::Vector3d calculate_cartesian_pd_torques(uint32_t leg_i, bool stance, LinearTrajectoryPoint& leg_ref, Eigen::Vector3d ground_force);
};