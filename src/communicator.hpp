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

    virtual void pub_gait_times(std::array<double, 4>& times) {}
    virtual void pub_trajectories(std::array<LinearTrajectoryPoint, 4>& targets, std::array<LinearTrajectoryPoint, 4>& currents, double time) {}
    virtual void pub_mpc_data(std::array<Eigen::Vector3d, 4>& forces, uint32_t iteration_count, double frame_duration, double time) {}
    virtual void pub_pd_values(std::array<joint_pd_values, 4>& pd_values, double time) {}
    virtual void pub_joint_state(RobotConfig& cfg, JointStates& js) {}
    virtual void pub_tf(Sophus::SE3d& pose, const std::string& parent, const std::string& child) {}
    virtual void pub_sampled_swing_trajectory(uint32_t leg_i, const std::vector<Eigen::Vector3d>& trajectory) {}

    virtual ~Communicator() {}

    static std::shared_ptr<Communicator> create_communicator(const std::shared_ptr<ParameterManager>& pm);
    static std::shared_ptr<Communicator> create_communicator_from_ros2_node(const std::shared_ptr<ParameterManager>& pm, void* node);
    static std::shared_ptr<Communicator> create_communicator_from_ros2_lifecycle_node(const std::shared_ptr<ParameterManager>& pm, void* node);
};