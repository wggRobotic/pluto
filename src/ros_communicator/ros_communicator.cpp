#include "ros_communicator.hpp"

static inline rclcpp::Time to_ros_time(double time) {return rclcpp::Time((int64_t)(time * 1e9), RCL_SYSTEM_TIME); }

template <typename NodeType>
ROSCommunicator<NodeType>::ROSCommunicator(const std::shared_ptr<ParameterSpaceManager> &pm, typename NodeType::SharedPtr external_node) : ParameterSpace(pm), Logger("ros_communicator")
{
    if (external_node)
    {
        external = true;
        node = external_node;
    }
    else
    {
        rclcpp::init(0, NULL, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        node = std::make_shared<NodeType>("pluto_walking");
        spin_thread = std::thread([this](){rclcpp::spin(node->get_node_base_interface());});
    }
    
    cmd_timeout = parameter("cmd_timeout").asDouble().get(0.5, 0.0, std::nullopt);
    pub_debug_data = parameter("ros.pub_debug_data").asBool().get(true);
    
    description_sub = node->template create_subscription<std_msgs::msg::String>("robot_description", rclcpp::QoS(1).transient_local(), 
        [this](std_msgs::msg::String::ConstSharedPtr msg) {Log("Received description"); description.set(msg->data);}
    );

    gait_type_sub = node->template create_subscription<std_msgs::msg::String>("gait_mode", 1, 
        [this](std_msgs::msg::String::ConstSharedPtr msg) { gait_type.set(msg->data); }
    );

    gait_duration_sub = node->template create_subscription<std_msgs::msg::Float64>("gait_duration", 1, 
        [this](std_msgs::msg::Float64::ConstSharedPtr msg) {gait_duration.store(msg->data);}
    );

    twist_sub = node->template create_subscription<geometry_msgs::msg::TwistStamped>("cmd_vel_stamped", 1, 
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
            if (rclcpp::Time(msg->header.stamp).seconds() + cmd_timeout > common::get_time()) twist_msg.set(*msg);
        }
    );

    pose_sub = node->template create_subscription<geometry_msgs::msg::PoseStamped>("cmd_pose", 1, 
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
            if (rclcpp::Time(msg->header.stamp).seconds() + cmd_timeout > common::get_time()) pose_msg.set(*msg);
        }
    );
    pose_msg.value.pose.position.z = parameter("initial_cmd_height").asDouble().get(0.18);

    joint_state_pub = node->template create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);
    joint_state_msg.position.resize(12);
    joint_state_msg.velocity.resize(12);
    joint_state_msg.effort.resize(12);
    joint_state_msg.name.resize(12);

    estimated_state_pub = node->template create_publisher<tf2_msgs::msg::TFMessage>("tf", 1);
    estimated_state_msg.transforms.resize(1);

    walk_system_time_pub = node->template create_publisher<std_msgs::msg::Float64>("debug/walk_system_time", 1);

    gait_types_pub = node->template create_publisher<std_msgs::msg::String>("available_gait_types", rclcpp::QoS(1).transient_local());

    if (!pub_debug_data) return;

    gait_times_pub = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/gait_times", 1);
    gait_times_msg.data.resize(4);

    target_trajectories_pub = node->template create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>("debug/target_foot_trajectories", 1);
    current_trajectories_pub = node->template create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>("debug/current_foot_trajectories", 1);
    target_trajectories_msg.points.resize(4); current_trajectories_msg.points.resize(4);
    for (uint32_t i = 0; i < 4; i++)
    {
        target_trajectories_msg.points[i].transforms.resize(1);    current_trajectories_msg.points[i].transforms.resize(1);
        target_trajectories_msg.points[i].velocities.resize(1);    current_trajectories_msg.points[i].velocities.resize(1);
        target_trajectories_msg.points[i].accelerations.resize(1); current_trajectories_msg.points[i].accelerations.resize(1);
    }
    
    mpc.iteration_count_pub = node->template create_publisher<std_msgs::msg::Int32>         ("debug/mpc/iteration_count",  1);
    mpc.frame_duration_pub  = node->template create_publisher<std_msgs::msg::Float64>       ("debug/mpc/frame_duration",   1);
    mpc.ground_forces_pub   = node->template create_publisher<geometry_msgs::msg::PoseArray>("debug/mpc/ground_forces",    1);
    mpc.ground_forces_msg.poses.resize(4);

    pdff.pos_pub       = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/joint_control/positions", 1);
    pdff.vel_pub       = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/joint_control/velocities", 1);
    pdff.ff_torque_pub = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/joint_control/feed_forward_torques", 1);
    pdff.kp_pub        = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/joint_control/Kp_values", 1);
    pdff.kd_pub        = node->template create_publisher<std_msgs::msg::Float64MultiArray>("debug/joint_control/Kd_values", 1);

    pdff.pos_msg.data.resize(12); pdff.vel_msg.data.resize(12); pdff.ff_torque_msg.data.resize(12); pdff.kp_msg.data.resize(12); pdff.kd_msg.data.resize(12);

    std::string swing_topics[] = {"FL", "FR", "BL", "BR"}; 
    for (uint32_t i = 0; i < 4; i++)
    {
        swing_trajectories_pubs[i] = node->template create_publisher<nav_msgs::msg::Path>("debug/swing_paths/"+swing_topics[i], 1);
        swing_trajectories_msgs[i].header.frame_id = "base_link";
    }
}
template <typename NodeType>
ROSCommunicator<NodeType>::~ROSCommunicator<NodeType>() {if (!external) {rclcpp::shutdown(); spin_thread.join(); } };

template <typename NodeType>
std::string ROSCommunicator<NodeType>::get_description()
{
    uint32_t tries = parameter("ros.description_wait_tries").asInt().get(3);
    for (uint32_t i = 0; i < tries; i++)
    {
        for (uint32_t j = 0; j < 100; j++)
        {
            if (auto desc = description.get(); !desc.empty()) return desc;
            common::sleep(0.01);
        }
        
        Log("Waiting for description ... (%d)", i+1);
    }
    return "";
}

template <typename NodeType>
double ROSCommunicator<NodeType>::get_gait_duration() {return gait_duration.load();}

template <typename NodeType>
std::string ROSCommunicator<NodeType>::get_gait_type() {return gait_type.get();}

template <typename NodeType>
RobotCommand ROSCommunicator<NodeType>::get_cmd()
{
    RobotCommand cmd;
    auto twist = twist_msg.get();
    auto pose = pose_msg.get();

    Eigen::Matrix3d R = Eigen::Quaterniond(pose.pose.orientation.w, pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z).normalized().toRotationMatrix();
    cmd.roll = std::atan2(R(2, 1), R(2, 2));
    cmd.pitch = std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2)));
    cmd.height = pose.pose.position.z;

    if (rclcpp::Time(twist.header.stamp).seconds() + cmd_timeout > common::get_time())
    { cmd.lin_x = twist.twist.linear.x; cmd.lin_y = twist.twist.linear.y; cmd.ang_z = twist.twist.angular.z; }

    return cmd;
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_walk_system_time(double time)
{
    walk_system_time_msg.data = time; walk_system_time_pub->publish(walk_system_time_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_gait_types(const std::string& gait_types_string)
{
    gait_types_msg.data = gait_types_string;
    gait_types_pub->publish(gait_types_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_gait_times(std::array<double, 4>& times)
{   if (!pub_debug_data) return;
    for (uint32_t i = 0; i < 4; i++) gait_times_msg.data[i] = times[i];

    gait_times_pub->publish(gait_times_msg);
}

static inline void linear_trajectory_point_to_ros(LinearTrajectoryPoint& point, trajectory_msgs::msg::MultiDOFJointTrajectoryPoint& ros)
{
    ros.transforms[0].translation.x = point.pos.x();
    ros.transforms[0].translation.y = point.pos.y();
    ros.transforms[0].translation.z = point.pos.z();

    ros.velocities[0].linear.x = point.vel.x();
    ros.velocities[0].linear.y = point.vel.y();
    ros.velocities[0].linear.z = point.vel.z();

    ros.accelerations[0].linear.x = point.acc.x();
    ros.accelerations[0].linear.y = point.acc.y();
    ros.accelerations[0].linear.z = point.acc.z();
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_trajectories(std::array<LinearTrajectoryPoint, 4>& targets, std::array<LinearTrajectoryPoint, 4>& currents, double time)
{   if (!pub_debug_data) return;
    target_trajectories_msg.header.stamp = current_trajectories_msg.header.stamp = to_ros_time(time);

    for (uint32_t i = 0; i < 4; i++)
    {
        linear_trajectory_point_to_ros(targets[i], target_trajectories_msg.points[i]);
        linear_trajectory_point_to_ros(currents[i], current_trajectories_msg.points[i]);
    }

    target_trajectories_pub->publish(target_trajectories_msg);
    current_trajectories_pub->publish(current_trajectories_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_mpc_data(std::array<Eigen::Vector3d, 4>& forces, uint32_t iteration_count, double frame_duration, double time)
{   if (!pub_debug_data) return;
    mpc.ground_forces_msg.header.stamp = to_ros_time(time);

    for (uint32_t i = 0; i < 4; i++)
    {
        mpc.ground_forces_msg.poses[i].position.x = forces[i].x();
        mpc.ground_forces_msg.poses[i].position.y = forces[i].y();
        mpc.ground_forces_msg.poses[i].position.z = forces[i].z();
    }

    mpc.iteration_count_msg.data = iteration_count;
    mpc.frame_duration_msg.data = frame_duration;

    mpc.ground_forces_pub->publish(mpc.ground_forces_msg);
    mpc.iteration_count_pub->publish(mpc.iteration_count_msg);
    mpc.frame_duration_pub->publish(mpc.frame_duration_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_pd_values(std::array<joint_pd_values, 4>& pd_values, double time)
{   if (!pub_debug_data) return;
    for (uint32_t l = 0; l < 4; l++) for (uint32_t j = 0; j < 3; j++)
    {
        pdff.pos_msg.data       [3*l+j] = pd_values[l].q_target[j];
        pdff.vel_msg.data       [3*l+j] = pd_values[l].q_dot_target[j];
        pdff.ff_torque_msg.data [3*l+j] = pd_values[l].ff_torque[j];
        pdff.kp_msg.data        [3*l+j] = pd_values[l].kp(j ,j);
        pdff.kd_msg.data        [3*l+j] = pd_values[l].kd(j, j);
    }
    
    pdff.pos_pub->publish(pdff.pos_msg);
    pdff.vel_pub->publish(pdff.vel_msg);
    pdff.ff_torque_pub->publish(pdff.ff_torque_msg);
    pdff.kp_pub->publish(pdff.kp_msg);
    pdff.kd_pub->publish(pdff.kd_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::set_joint_names(const std::array<std::string, 12>& names)
{
    joint_names_set = true;
    for (uint32_t i = 0; i < 12; i++) joint_state_msg.name[i] = names[i];
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_joint_state(JointStates& js)
{
    if (!joint_names_set) LOG_RETURN("Error: Tried to publish joint states with names not set")

    for (uint32_t i = 0; i < 12; i++)
    {
        joint_state_msg.position[i] = js.legs[i/3].pos[i%3];
        joint_state_msg.velocity[i] = js.legs[i/3].vel[i%3];
        joint_state_msg.effort[i]   = js.legs[i/3].torque[i%3];
    }

    joint_state_msg.header.stamp = rclcpp::Time((int64_t)(common::get_time() * 1e9), RCL_SYSTEM_TIME);

    joint_state_pub->publish(joint_state_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_tf(Sophus::SE3d& pose, const std::string& parent, const std::string& child)
{
    estimated_state_msg.transforms[0].header.stamp = rclcpp::Time((int64_t)(common::get_time() * 1e9), RCL_SYSTEM_TIME);
    estimated_state_msg.transforms[0].header.frame_id = parent;
    estimated_state_msg.transforms[0].child_frame_id = child;

    estimated_state_msg.transforms[0].transform.translation.x = pose.translation().x();
    estimated_state_msg.transforms[0].transform.translation.y = pose.translation().y();
    estimated_state_msg.transforms[0].transform.translation.z = pose.translation().z();

    estimated_state_msg.transforms[0].transform.rotation.w = pose.so3().unit_quaternion().w();
    estimated_state_msg.transforms[0].transform.rotation.x = pose.so3().unit_quaternion().x();
    estimated_state_msg.transforms[0].transform.rotation.y = pose.so3().unit_quaternion().y();
    estimated_state_msg.transforms[0].transform.rotation.z = pose.so3().unit_quaternion().z();

    estimated_state_pub->publish(estimated_state_msg);
}

template <typename NodeType>
void ROSCommunicator<NodeType>::pub_sampled_swing_trajectory(uint32_t leg_i, const std::vector<LinearTrajectoryPoint>& trajectory)
{   if (!pub_debug_data) return;
    swing_trajectories_msgs[leg_i].poses.resize(trajectory.size());
    for (uint32_t j = 0; j < trajectory.size(); j++)
    {
        swing_trajectories_msgs[leg_i].poses[j].header.frame_id = "base_link";
        swing_trajectories_msgs[leg_i].poses[j].header.stamp = to_ros_time(trajectory[j].time);
        swing_trajectories_msgs[leg_i].poses[j].pose.position.x = trajectory[j].pos.x();
        swing_trajectories_msgs[leg_i].poses[j].pose.position.y = trajectory[j].pos.y();
        swing_trajectories_msgs[leg_i].poses[j].pose.position.z = trajectory[j].pos.z();
    }

    swing_trajectories_pubs[leg_i]->publish(swing_trajectories_msgs[leg_i]);
}

template class ROSCommunicator<rclcpp::Node>;
template class ROSCommunicator<rclcpp_lifecycle::LifecycleNode>;