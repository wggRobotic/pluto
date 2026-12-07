#include "communicator.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class ROSCommunicator : public Communicator, Logger, ParameterSpace
{
public:
    ROSCommunicator(std::shared_ptr<ParameterManager> &pm) : ParameterSpace(pm), Logger("ros_communicator")
    {
        rclcpp::init(0, NULL, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        
        node = std::make_shared<rclcpp::Node>("pluto_walking");
        description_sub = node->create_subscription<std_msgs::msg::String>("robot_description", rclcpp::QoS(1).transient_local(), 
            [this](std_msgs::msg::String::ConstSharedPtr msg) {Log("Received description"); description.set(msg->data);}
        );

        joint_state_pub = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 1);

        spin_thread = std::thread([this](){rclcpp::spin(node);});
    }
    virtual ~ROSCommunicator() {rclcpp::shutdown(); spin_thread.join();};

    std::thread spin_thread;

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub;
    sensor_msgs::msg::JointState joint_state_msg;
    common::Atomic<std::string> description;

    virtual std::string get_description() override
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

    bool js_pub_init = false;

    virtual void pub_joint_state(RobotConfig& cfg, JointStates& js, double time) override
    {
        if (!js_pub_init)
        {
            joint_state_msg.position.resize(12);
            joint_state_msg.velocity.resize(12);
            joint_state_msg.effort.resize(12);
            joint_state_msg.name.resize(12);
            for (uint32_t i = 0; i < 12; i++) joint_state_msg.name[i] = cfg.legs[i/3].segments[i%3].joint_name;

            joint_state_msg.header.frame_id = cfg.body.root_link_name;

            js_pub_init = true;
        }

        for (uint32_t i = 0; i < 12; i++)
        {
            joint_state_msg.position[i] = js.legs[i/3].pos[i%3];
            joint_state_msg.velocity[i] = js.legs[i/3].vel[i%3];
            joint_state_msg.effort[i]   = js.legs[i/3].torque[i%3];
        }

        joint_state_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(common::get_time() * (double)1e9), RCL_SYSTEM_TIME);

        joint_state_pub->publish(joint_state_msg);
    }
};

std::shared_ptr<Communicator> Communicator::create_communicator(std::shared_ptr<ParameterManager>& pm)
{
    return std::make_shared<ROSCommunicator>(pm);;
}