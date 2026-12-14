#pragma once

#include "common.hpp"
#include "control/robot_config.hpp"

class Communicator
{
public:
    virtual std::string get_description() {return "";}
    virtual RobotCommand get_cmd() { return RobotCommand();}
    virtual double get_gait_duration() { return 1.0;}
    virtual GaitType get_gait_type() {return GaitType::STAND;}

    virtual void pub_trajectories(std::array<TrajectoryPoint, 4>& targets, std::array<TrajectoryPoint, 4>& currents, double time) {}
    virtual void pub_mpc_ground_forces(std::array<Eigen::Vector3d, 4>& forces, double time) {}
    virtual void pub_target_joint_torques(std::array<Eigen::Vector3d, 4>& torques, double time) {}
    virtual void pub_target_joint_positions(std::array<Eigen::Vector3d, 4>& positions, double time) {}
    virtual void pub_joint_state(RobotConfig& cfg, JointStates& js) {}
    virtual void pub_tf(Sophus::SE3d& pose, const std::string& parent, const std::string& child) {}
    virtual void pub_sampled_swing_trajectory(uint32_t leg_i, const std::vector<Eigen::Vector3d>& trajectory) {}

    virtual ~Communicator() {}

    static std::shared_ptr<Communicator> create_communicator(std::shared_ptr<ParameterManager>& pm);
};