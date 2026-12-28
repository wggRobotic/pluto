#pragma once

#include <pluto_common.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <nav_msgs/msg/path.hpp>

template <typename NodeType>
class ROSCommunicator : public Communicator, Logger, ParameterSpace
{
public:
    ROSCommunicator(const std::shared_ptr<ParameterSpaceManager> &pm, typename NodeType::SharedPtr external_node);
    ~ROSCommunicator() override;

    void set_joint_names(const std::array<std::string, 12>& names) override;

    std::string get_description() override;
    RobotCommand get_cmd() override;
    double get_gait_duration() override;
    std::string get_gait_type() override;

    void pub_walk_system_time(double time) override;
    void pub_gait_types(const std::string& gait_types_string) override;
    void pub_gait_times(std::array<double, 4>& times) override;
    void pub_trajectories(std::array<LinearTrajectoryPoint, 4>& targets, std::array<LinearTrajectoryPoint, 4>& currents, double time) override;
    void pub_mpc_data(std::array<Eigen::Vector3d, 4>& forces, uint32_t iteration_count, double frame_duration, double time) override;
    void pub_pd_values(std::array<joint_pd_values, 4>& pd_values, double time) override;
    void pub_joint_state(JointStates& js) override;
    void pub_tf(Sophus::SE3d& pose, const std::string& parent, const std::string& child) override;
    void pub_sampled_swing_trajectory(uint32_t leg_i, const std::vector<LinearTrajectoryPoint>& trajectory) override;

private:
    std::thread spin_thread;
    typename NodeType::SharedPtr node;
    bool external;

    bool pub_debug_data;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub;
    common::Atomic<std::string> description;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gait_type_sub; rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gait_duration_sub;
    common::Atomic<std::string> gait_type; std::atomic<double> gait_duration{1.0};

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub;
    common::Atomic<geometry_msgs::msg::TwistStamped> twist_msg; common::Atomic<geometry_msgs::msg::PoseStamped> pose_msg;
    double cmd_timeout;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr walk_system_time_pub;
    std_msgs::msg::Float64 walk_system_time_msg;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gait_types_pub;
    std_msgs::msg::String gait_types_msg;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gait_times_pub;
    std_msgs::msg::Float64MultiArray gait_times_msg;

    rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr target_trajectories_pub, current_trajectories_pub;
    trajectory_msgs::msg::MultiDOFJointTrajectory target_trajectories_msg, current_trajectories_msg;

    struct
    {
        rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr ground_forces_pub;
        rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr iteration_count_pub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr frame_duration_pub;

        geometry_msgs::msg::PoseArray ground_forces_msg;
        std_msgs::msg::Int32 iteration_count_msg;
        std_msgs::msg::Float64 frame_duration_msg;
    } mpc;

    struct
    {
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pos_pub, vel_pub, ff_torque_pub, kp_pub, kd_pub; 
        std_msgs::msg::Float64MultiArray pos_msg, vel_msg, ff_torque_msg, kp_msg, kd_msg;
    } pdff;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub;
    sensor_msgs::msg::JointState joint_state_msg; bool joint_names_set = false;

    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr estimated_state_pub;
    tf2_msgs::msg::TFMessage estimated_state_msg;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr swing_trajectories_pubs[4];
    nav_msgs::msg::Path swing_trajectories_msgs[4];
};