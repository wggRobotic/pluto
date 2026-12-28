#pragma once

#include <pluto_common.hpp>
#include "robot_config.hpp"

struct leg_joint_frame{ Eigen::Vector3d q, q_dot, q_dotdot; };

struct leg_mechanics
{
    Eigen::Vector3d q, q_dot, q_dotdot;

    LinearTrajectoryPoint foot;

    Eigen::Matrix3d jacobian, jacobian_dot;

    Eigen::Matrix3d m;
    Eigen::Vector3d c_qdot, g;
};

struct robot_mass_state
{
    double mass;
    Eigen::Vector3d com;
    Eigen::Matrix3d inertia;
};

class MechanicsController : public Logger, ParameterSpace
{
public:
    MechanicsController(std::shared_ptr<ParameterSpaceManager>& pm, RobotConfig* robot_cfg) : Logger("leg_controller"), ParameterSpace(pm), cfg(robot_cfg) {}

    RobotConfig* cfg;
    double natural_frequency, damping_ratio;
    Eigen::Vector3d stance_kp, stance_kd;

    leg_mechanics mechanics[4];
    robot_mass_state robot;

    bool create();

    void update_mechanics(const std::array<leg_joint_frame, 4>& leg_joint_frames, const Eigen::Vector3d& gravity);
 
    leg_joint_frame inverse_kinematics_bounded(uint32_t leg_i, LinearTrajectoryPoint& leg_ref);

    joint_pd_values calc_from_ground_force(uint32_t leg_i, Eigen::Vector3d ground_force);
    joint_pd_values calc_from_swing_cartesian_pd(uint32_t leg_i, LinearTrajectoryPoint& leg_ref);
    joint_pd_values calc_for_swing_joint_pd(uint32_t leg_i, leg_joint_frame& leg_ref);
    joint_pd_values calc_for_stance_joint_pd(uint32_t leg_i, leg_joint_frame& leg_ref);  
};