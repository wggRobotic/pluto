// Simplified ROS 2 robot state publisher using Eigen and Sophus.

// ORIGINAL COPYRIGHT NOTICE START
//
// Copyright (c) 2008, Willow Garage, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
/* Author: Wim Meeussen */
//
// ORIGINAL COPYRIGHT NOTICE END

#include <Eigen/Eigen>
#include <sophus/se3.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <urdf_model/model.hpp>
#include <urdf_parser/urdf_parser.hpp>

class RobotStatePublisher
{
    public:
    struct Joint
    {
        std::string parent, child;
        uint32_t type;
        Sophus::SE3d origin;
        Eigen::Vector3d axis;
        std::string mimic_joint;
        double mimic_multiplier, mimic_offset;
    };

    rclcpp::Node::SharedPtr node;
    urdf::ModelInterfaceSharedPtr model;
    std::unordered_map<std::string, Joint> joints;
    std::vector<Joint> fixed_joints;

    std::string frame_prefix_;
    bool ignore_timestamp_{false};

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr description_pub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster;

    RobotStatePublisher() = default;

    bool init()
    {
        try {
            node = std::make_shared<rclcpp::Node>("robot_state_publisher");

            auto description = node->declare_parameter<std::string>("robot_description", "");
            frame_prefix_ = node->declare_parameter<std::string>("frame_prefix", "");
            ignore_timestamp_ = node->declare_parameter<bool>("ignore_timestamp", false);

            if (description.empty()) {RCLCPP_ERROR(node->get_logger(), "Initialization failed: robot_description parameter is empty"); return false;}

            if (!(model = urdf::parseURDF(description))) {
                RCLCPP_ERROR(node->get_logger(),"Initialization failed: could not parse robot_description");
                return false;
            }

            buildJointTable();

            tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
            static_tf_broadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node);

            description_pub = node->create_publisher<std_msgs::msg::String>("robot_description", rclcpp::QoS(1).transient_local());

            std_msgs::msg::String description_msg;
            description_msg.data = description;
            description_pub->publish(description_msg);

            joint_state_sub = node->create_subscription<sensor_msgs::msg::JointState>(
                "joint_states", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {publishJointState(*msg);}
            );

            publishFixedTransforms();
            RCLCPP_INFO(node->get_logger(), "Robot initialized");
            return true;
        }
        catch (const std::exception & e)
        {
            if (node) RCLCPP_ERROR(node->get_logger(), "Initialization failed: %s", e.what());
            else RCLCPP_ERROR(rclcpp::get_logger("robot_state_publisher"), "Initialization failed: %s", e.what());
            
            return false;
        }
    }

    void buildJointTable()
    {
        joints.clear();
        fixed_joints.clear();

        for (const auto & [name, urdf_joint] : model->joints_)
        {
            Joint joint;
            joint.parent = urdf_joint->parent_link_name;
            joint.child = urdf_joint->child_link_name;
            joint.type = urdf_joint->type;
            joint.origin = Sophus::SE3d(
                Eigen::Quaterniond(
                    urdf_joint->parent_to_joint_origin_transform.rotation.w,
                    urdf_joint->parent_to_joint_origin_transform.rotation.x,
                    urdf_joint->parent_to_joint_origin_transform.rotation.y,
                    urdf_joint->parent_to_joint_origin_transform.rotation.z
                ),
                Eigen::Vector3d (
                    urdf_joint->parent_to_joint_origin_transform.position.x,
                    urdf_joint->parent_to_joint_origin_transform.position.y,
                    urdf_joint->parent_to_joint_origin_transform.position.z
                )
            );

            if (joint.type == urdf::Joint::REVOLUTE || joint.type == urdf::Joint::CONTINUOUS || joint.type == urdf::Joint::PRISMATIC)
            {
                joint.axis = Eigen::Vector3d(urdf_joint->axis.x, urdf_joint->axis.y, urdf_joint->axis.z);
                if (joint.axis.norm() < 1e-12)
                {
                    RCLCPP_WARN(node->get_logger(), "Joint '%s' has a zero axis; using X axis", name.c_str());
                    joint.axis = Eigen::Vector3d::UnitX();
                }
                else joint.axis.normalize();
            }

            if (urdf_joint->mimic)
            {
                joint.mimic_joint = urdf_joint->mimic->joint_name;
                joint.mimic_multiplier = urdf_joint->mimic->multiplier;
                joint.mimic_offset = urdf_joint->mimic->offset;
            }

            if (joint.type == urdf::Joint::FIXED) fixed_joints.push_back(std::move(joint));
            else if (joint.type == urdf::Joint::REVOLUTE || joint.type == urdf::Joint::CONTINUOUS || joint.type == urdf::Joint::PRISMATIC) joints.emplace(name, std::move(joint));
            else RCLCPP_WARN(node->get_logger(), "Skipping unsupported joint '%s' (type %d)", name.c_str(), static_cast<int>(joint.type));
        }
    }

    geometry_msgs::msg::TransformStamped toTf(const Joint& joint, const Sophus::SE3d& tranform, const builtin_interfaces::msg::Time& stamp) const
    {
        geometry_msgs::msg::TransformStamped msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_prefix_ + joint.parent;
        msg.child_frame_id = frame_prefix_ + joint.child;

        Eigen::Vector3d t = tranform.translation();
        Eigen::Quaterniond q(tranform.so3().unit_quaternion());

        msg.transform.translation.x = t.x();
        msg.transform.translation.y = t.y();
        msg.transform.translation.z = t.z();
        msg.transform.rotation.x = q.x();
        msg.transform.rotation.y = q.y();
        msg.transform.rotation.z = q.z();
        msg.transform.rotation.w = q.w();
        return msg;
    }

    void publishFixedTransforms()
    {
        std::vector<geometry_msgs::msg::TransformStamped> messages;
        messages.reserve(fixed_joints.size());

        auto stamp = node->now();
        for (const auto& joint : fixed_joints) messages.push_back(toTf(joint, joint.origin, stamp));

        if (!messages.empty()) static_tf_broadcaster->sendTransform(messages);
    }

    void publishJointState(const sensor_msgs::msg::JointState & msg)
    {
        if (msg.name.size() != msg.position.size()) {
            RCLCPP_WARN(node->get_logger(), "Ignoring JointState: name/position size mismatch");
            return;
        }

        if (!ignore_timestamp_ && rclcpp::Time(msg.header.stamp).nanoseconds() == 0)
        {
            RCLCPP_WARN_ONCE( node->get_logger(), "Ignoring JointState with zero stamp; set ignore_timestamp=true to accept it");
            return;
        }

        // Last value wins if a joint appears more than once in the message.
        std::unordered_map<std::string, double> positions;
        positions.reserve(msg.name.size());
        for (size_t i = 0; i < msg.name.size(); ++i) positions[msg.name[i]] = msg.position[i];


        // Resolve mimic joints from the source joint value in this same message.
        for (const auto & [name, joint] : joints)
        {
            if (!joint.mimic_joint.empty())
            {
                const auto source = positions.find(joint.mimic_joint);
                if (source != positions.end()) positions[name] = source->second * joint.mimic_multiplier + joint.mimic_offset;
            }
        }

        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        transforms.reserve(positions.size());

        for (const auto& [name, position] : positions)
        {
            const auto it = joints.find(name);
            if (it == joints.end()) continue;

            Sophus::SE3d parent_T_child = it->second.origin;
            
            if (it->second.type == urdf::Joint::REVOLUTE || it->second.type == urdf::Joint::CONTINUOUS)
                parent_T_child *= Sophus::SE3d(Sophus::SO3d::exp(position * it->second.axis), Eigen::Vector3d::Zero());

            if (it->second.type == urdf::Joint::PRISMATIC)
                parent_T_child *= Sophus::SE3d(Sophus::SO3d(), it->second.axis * position);
            
            transforms.push_back(toTf(it->second, parent_T_child, msg.header.stamp));
        }

        if (!transforms.empty()) tf_broadcaster->sendTransform(transforms);
    }
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto publisher = std::make_shared<RobotStatePublisher>();
    if (publisher->init()) rclcpp::spin(publisher->node);
    
    rclcpp::shutdown();
    return 0;
}