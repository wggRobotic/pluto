#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/plugin/Register.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/transport/Node.hh>

#include <sensor_msgs/msg/imu.hpp>

#include <pluginlib/class_loader.hpp>
#include <controller_interface/controller_interface.hpp>

using namespace std::chrono;

namespace pluto_gazebo
{

class ControllerManager : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:

    ControllerManager() : loader("controller_interface", "controller_interface::ControllerInterface") {}

    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf, gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& eventMgr) override
    {
        rclcpp::init(0, NULL);

        model = gz::sim::Model(entity);

        if (!sdf->HasElement("joints")) { gzerr << "No joints configured!\n"; return;}
        auto joints_element = sdf->GetElementImpl("joints");

        joints.reserve(12);

        for (auto joint = joints_element->GetElement("joint"); joint; joint = joint->GetNextElement("joint"))
        {
            std::string name = joint->Get<std::string>();
            auto entity = model.JointByName(ecm, name);

            if (entity == gz::sim::kNullEntity) { gzerr << "Joint not found: " << name << "\n"; return;}
            else joints.emplace_back(name, entity);

            ecm.CreateComponent(entity, gz::sim::components::JointPosition());
            ecm.CreateComponent(entity, gz::sim::components::JointVelocity());
            ecm.CreateComponent(entity, gz::sim::components::JointTransmittedWrench());

            ecm.CreateComponent(entity, gz::sim::components::JointForceCmd({0}));

            gz::sim::Joint gzJoint(entity);
            auto axes = gzJoint.Axis(ecm);
            if (!axes || axes->empty()) {gzerr << "No axis for joint " << name << "\n"; return;}

            joints.back().axis = axes->at(0).Xyz();
        }

        if (joints.size() != 12) { gzerr << "Got " << joints.size() << "instead of 12 joints\n"; return;}

        controller = loader.createSharedInstance(sdf->Get<std::string>("controller_plugin"));

        unsigned int update_rate = sdf->Get<int>("controller_update_rate");
        if (update_rate == 0) { gzerr << "controller_update_rate is zero\n"; return;}

        max_torque = sdf->Get<double>("max_torque");
        if (!(max_torque >= 1.0 || max_torque <= 100.0)) { gzerr << "max_torque has unusable value (" << max_torque << ")\n"; return;}

        control_dt = 1.0 / (double)update_rate;
        
        controller_interface::ControllerInterfaceParams params;
        params.controller_name = sdf->Get<std::string>("controller_name");
        params.robot_description = "";
        params.update_rate = update_rate;
        params.controller_manager_update_rate = update_rate;
        params.node_options.arguments({
            "--ros-args",
            "--params-file", sdf->Get<std::string>("config_file")
        });
        params.node_options.automatically_declare_parameters_from_overrides(true);

        auto result = controller->init(params);

        spin_thread = std::thread([this](){
            rclcpp::executors::SingleThreadedExecutor executor;

            executor.add_node(controller->get_node()->get_node_base_interface());

            executor.spin();
        });

        if (controller->on_init() != controller_interface::CallbackReturn::SUCCESS) return;

        imu_publisher = controller->get_node()->create_publisher<sensor_msgs::msg::Imu>("imu", 1);
    
        if (!gazebo_node.Subscribe<gz::msgs::IMU>("imu", [this](const gz::msgs::IMU &in)
        {
            sensor_msgs::msg::Imu out;
            out.header.stamp.sec = in.header().stamp().sec();
            out.header.stamp.nanosec = in.header().stamp().nsec();
            out.header.frame_id = "imu";
        
            if (in.has_orientation())
            {
                out.orientation.x = in.orientation().x();
                out.orientation.y = in.orientation().y();
                out.orientation.z = in.orientation().z();
                out.orientation.w = in.orientation().w();
            }
        
            out.angular_velocity.x = in.angular_velocity().x();
            out.angular_velocity.y = in.angular_velocity().y();
            out.angular_velocity.z = in.angular_velocity().z();
        
            out.linear_acceleration.x = in.linear_acceleration().x();
            out.linear_acceleration.y = in.linear_acceleration().y();
            out.linear_acceleration.z = in.linear_acceleration().z();
        
            imu_publisher->publish(out);

        })) { gzerr << "Could not subscribe to gazebo topic 'imu'\n"; return;}

        // ignore
        controller->state_interface_configuration();
        controller->command_interface_configuration();

        if (controller->on_configure(rclcpp_lifecycle::State()/*irrelevant*/) != controller_interface::CallbackReturn::SUCCESS) return;

        std::vector<hardware_interface::LoanedCommandInterface> cmd_interfaces; cmd_interfaces.reserve(12*5);
        std::vector<hardware_interface::LoanedStateInterface> state_interfaces; state_interfaces.reserve(12*3);
        
        for (auto& j : joints)
        {
            j.cmd_ifs.reserve(5);
            for (auto cmd : {"position", "velocity", "effort", "kp", "kd"})
            {
                hardware_interface::InterfaceInfo info; info.name = cmd;
                j.cmd_ifs.emplace_back(hardware_interface::InterfaceDescription(j.name, info));

                cmd_interfaces.emplace_back(j.cmd_ifs.back());
            }

            j.state_ifs.reserve(3);
            for (auto state : {"position", "velocity", "effort"})
            {
                hardware_interface::InterfaceInfo info; info.name = state;
                j.state_ifs.emplace_back(hardware_interface::InterfaceDescription(j.name, info));

                state_interfaces.emplace_back(j.state_ifs.back());
            }
        }

        controller->assign_interfaces(std::move(cmd_interfaces),  std::move(state_interfaces));

        if (controller->on_activate(rclcpp_lifecycle::State()/*irrelevant*/) != controller_interface::CallbackReturn::SUCCESS) return;

        configured = true;
    }

    ~ControllerManager()
    {
        if (controller)
        {
            controller->on_deactivate(rclcpp_lifecycle::State()/*irrelevant*/);
            controller->on_cleanup(rclcpp_lifecycle::State()/*irrelevant*/);
            controller->on_shutdown(rclcpp_lifecycle::State()/*irrelevant*/);
        }
        
        rclcpp::shutdown();
        if (spin_thread.joinable()) spin_thread.join();
    }

    virtual void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager & ecm) override
    {
        if (!configured || info.paused) return;
        double sim_sec = std::chrono::duration<double>(info.simTime).count();

        if (sim_sec >= last_control_frame_time+control_dt)
        {
            for (auto& j : joints)
            {
                gz::sim::Joint gzJoint(j.entity);

                auto pos_comp = ecm.Component<gz::sim::components::JointPosition>(j.entity);
                auto vel_comp = ecm.Component<gz::sim::components::JointVelocity>(j.entity);
                auto eff_comp = ecm.Component<gz::sim::components::JointTransmittedWrench>(j.entity);

                if (!pos_comp || !vel_comp || !eff_comp) { gzerr << "No position, velocity or torque available for joint " << j.name << "\n"; return;}
                if (pos_comp->Data().empty() || vel_comp->Data().empty() || !eff_comp->Data().has_torque()) return;
                
                double pos = pos_comp->Data()[0];
                double vel = vel_comp->Data()[0];
                double eff = eff_comp->Data().torque().x() * j.axis.X() + eff_comp->Data().torque().y() * j.axis.Y() + eff_comp->Data().torque().z() * j.axis.Z();

                if(!j.state_ifs[0].set_value<double>(pos)) RCLCPP_ERROR(controller->get_node()->get_logger(), "Could not set position state interface");
                if(!j.state_ifs[1].set_value<double>(vel)) RCLCPP_ERROR(controller->get_node()->get_logger(), "Could not set velocity state interface");
                if(!j.state_ifs[2].set_value<double>(eff)) RCLCPP_ERROR(controller->get_node()->get_logger(), "Could not set effort   state interface");
            }

            while (sim_sec >= last_control_frame_time+control_dt) last_control_frame_time+=control_dt;

            controller->update(rclcpp::Time(static_cast<int64_t>(sim_sec * 1e9), RCL_ROS_TIME), rclcpp::Duration(0ns));
        }
        
        if (last_control_frame_time > 0.0) for (auto& j : joints)
        {
            gz::sim::Joint gzJoint(j.entity);

            auto position = gzJoint.Position(ecm), velocity = gzJoint.Velocity(ecm);

            if (!position || !velocity) continue;;

            double torque =
                j.cmd_ifs[3].get_optional().value() * (j.cmd_ifs[0].get_optional().value() - position->at(0)) +
                j.cmd_ifs[4].get_optional().value() * (j.cmd_ifs[1].get_optional().value() - velocity->at(0)) +
                j.cmd_ifs[2].get_optional().value();

            auto torque_cmd = ecm.Component<gz::sim::components::JointForceCmd>(j.entity);
            if (!torque_cmd) { gzerr << "No torque commanding available for joint " << j.name << "\n"; continue;}

            *torque_cmd = gz::sim::components::JointForceCmd({std::clamp(torque, -max_torque, max_torque)});
        }
    }

private:

    struct JointData
    {
        JointData(const std::string name, gz::sim::Entity e) : entity(e), name(name) {}

        gz::sim::Entity entity;
        std::string name; 

        gz::math::Vector3d axis;

        // pos, vel, eff, kp, kd
        std::vector<hardware_interface::CommandInterface> cmd_ifs;
        std::vector<hardware_interface::StateInterface> state_ifs;
    };

    std::thread spin_thread;

    double last_control_frame_time = -1, control_dt;
    double max_torque;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;
    gz::transport::Node gazebo_node;

    pluginlib::ClassLoader<controller_interface::ControllerInterface> loader;
    std::shared_ptr<controller_interface::ControllerInterface> controller;

    gz::sim::Model model;

    std::vector<JointData> joints;

    bool configured = false;
};

}

GZ_ADD_PLUGIN(pluto_gazebo::ControllerManager, gz::sim::System, pluto_gazebo::ControllerManager::ISystemConfigure, pluto_gazebo::ControllerManager::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(pluto_gazebo::ControllerManager, "pluto_gazebo::ControllerManager")