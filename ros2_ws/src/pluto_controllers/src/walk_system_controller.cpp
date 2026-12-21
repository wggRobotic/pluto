#include <pluginlib/class_list_macros.hpp>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include <sensor_msgs/msg/imu.hpp>

#include <control/static_walk_system/static_walk_system.hpp>
#include <control/dynamic_walk_system/dynamic_walk_system.hpp>
#include <communicator.hpp>

namespace pluto_controllers
{

class ParameterManagerROS : public ParameterManager
{
public:
    ParameterManagerROS(rclcpp_lifecycle::LifecycleNode* node) : node(node) {}

    virtual bool get_parameter(const std::string& name, uint32_t type, Parameter& param) {
        
        rclcpp::Parameter p;

        if (node->get_parameter(name, p))
        {
            switch (type)
            {
                case PARAMETER_STRING:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING)        
                        {param.String = p.as_string(); return true; }
                        return false;

                case PARAMETER_STRING_ARRAY:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) 
                        {param.StringArray = p.as_string_array(); return true; }
                        return false;

                case PARAMETER_INT:
                if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)       
                    {param.Int = p.as_int(); return true; }
                    return false;

                case PARAMETER_INT_ARRAY:
                if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
                    {auto arr = p.as_integer_array(); param.IntArray.clear(); param.IntArray.reserve(arr.size()); for (auto x : arr) param.IntArray.push_back(x); return true; }
                    return false;

                case PARAMETER_DOUBLE:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)        
                        {param.Double = p.as_double(); return true; }
                        return false;

                case PARAMETER_DOUBLE_ARRAY:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)  
                        {param.DoubleArray = p.as_double_array(); return true; }
                        return false;

                case PARAMETER_BOOL:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)          
                        {param.Bool = p.as_bool(); return true; }
                        return false;

                case PARAMETER_BOOL_ARRAY:
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL_ARRAY)    
                        {param.BoolArray = p.as_bool_array(); return true; }
                        return false;
            }
        }

        return false;
    }

    rclcpp_lifecycle::LifecycleNode* node;
};

class WalkSystemController : public controller_interface::ControllerInterface
{
public:
    WalkSystemController() {}

    controller_interface::CallbackReturn on_init() override
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override
    {
        pm = std::make_shared<ParameterManagerROS>(get_node().get());
        com = Communicator::create_communicator_from_ros2_lifecycle_node(pm, get_node().get());

        get_node()->declare_parameter<bool>("dynamic_system", false);
        dynamic_system = get_node()->get_parameter("dynamic_system").as_bool();

        if (dynamic_system)
        {
            dynamic_walk = std::make_shared<DynamicWalkSystem>(pm, com);
            if (!dynamic_walk->create()) return controller_interface::CallbackReturn::ERROR;
            cfg = &dynamic_walk->cfg;

            imu_sub = get_node()->create_subscription<sensor_msgs::msg::Imu>(
                "imu", 1,
                [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                    TrajectoryPoint imu_point;

                    imu_point.lin_acc = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
                    imu_point.ang_vel = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
                    imu_point.pose.so3().setQuaternion(Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z));

                    walk_mutex.lock();
                    dynamic_walk->update_imu(imu_point);
                    walk_mutex.unlock();
                }
            );
        }
        else
        {
            static_walk = std::make_shared<StaticWalkSystem>(pm, com);
            if (!static_walk->create()) return controller_interface::CallbackReturn::ERROR;
            cfg = &static_walk->cfg;
        }

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::InterfaceConfiguration state_interface_configuration() const override
    {
        controller_interface::InterfaceConfiguration conf;
        conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        conf.names.reserve(12*4);
        
        for (int i = 0; i < 12; i++)
        {
            auto prefix = cfg->legs[i/3].segments[i%3].joint.name + "/";

            conf.names.push_back(prefix+hardware_interface::HW_IF_POSITION);
            conf.names.push_back(prefix+hardware_interface::HW_IF_VELOCITY);
            conf.names.push_back(prefix+hardware_interface::HW_IF_EFFORT);
        }
        return conf;
    }

    controller_interface::InterfaceConfiguration command_interface_configuration() const override
    {
        controller_interface::InterfaceConfiguration conf;
        conf.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        conf.names.reserve(12*4);
        
        for (int i = 0; i < 12; i++)
        {
            auto prefix = cfg->legs[i/3].segments[i%3].joint.name + "/";

            conf.names.push_back(prefix+"position");
            conf.names.push_back(prefix+"velocity");
            conf.names.push_back(prefix+"effort");
            conf.names.push_back(prefix+"kp");
            conf.names.push_back(prefix+"kd");
        }
        return conf;
    }

    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override
    {
        for (uint32_t l = 0; l < 4; l++) for (uint32_t j = 0; j < 3; j++)
        {
            auto name = cfg->legs[l].segments[j].joint.name;

            if ((legs[l].joints[j].state.pos = get_state_interface_id(name, "position")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/position not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }

            if ((legs[l].joints[j].state.vel = get_state_interface_id(name, "velocity")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/velocity not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }

            if ((legs[l].joints[j].state.eff = get_state_interface_id(name, "effort")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/effort not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }


            if ((legs[l].joints[j].cmd.pos = get_cmd_interface_id(name, "position")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "cmd if %s/position not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }

            if ((legs[l].joints[j].cmd.vel = get_cmd_interface_id(name, "velocity")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "cmd if %s/velocity not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }


            if ((legs[l].joints[j].cmd.eff = get_cmd_interface_id(name, "effort")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "cmd if %s/effort not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }


            if ((legs[l].joints[j].cmd.kp = get_cmd_interface_id(name, "kp")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "cmd if %s/kp not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }


            if ((legs[l].joints[j].cmd.kd = get_cmd_interface_id(name, "kd")) == -1)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "cmd if %s/kd not found", name.c_str());
                return controller_interface::CallbackReturn::ERROR;
            }
        }

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override
    {
        double sec_time = time.seconds();
        if (start_time < 0) start_time = sec_time;

        JointStates js;
        js.time = sec_time - start_time;

        for (uint32_t l = 0; l < 4; l++) for (uint32_t j = 0; j < 3; j++)
        {
            auto& name = cfg->legs[l].segments[j].joint.name;

            auto opt_pos = state_interfaces_[legs[l].joints[j].state.pos].get_optional();
            auto opt_vel = state_interfaces_[legs[l].joints[j].state.vel].get_optional();
            auto opt_eff = state_interfaces_[legs[l].joints[j].state.eff].get_optional();

            if (!opt_pos)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/position is empty", name.c_str());
                return controller_interface::return_type::ERROR;
            }

            if (!opt_vel)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/velocity is empty", name.c_str());
                return controller_interface::return_type::ERROR;
            }

            if (!opt_eff)
            {
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/effort is empty", name.c_str());
                return controller_interface::return_type::ERROR;
            }

            js.legs[l].pos[j] = opt_pos.value(); js.legs[l].vel[j] = opt_vel.value(); js.legs[l].torque[j] = opt_eff.value();
        }

        std::array<joint_pd_values, 4> pd_values;
        if (dynamic_system)
        {
            walk_mutex.lock();
            pd_values = dynamic_walk->step(js);
            walk_mutex.unlock();
        }
        else pd_values = static_walk->step(js);
        

        for (uint32_t l = 0; l < 4; l++) for (uint32_t j = 0; j < 3; j++)
        {
            command_interfaces_[legs[l].joints[j].cmd.pos].set_value(pd_values[l].q_target[j]);
            command_interfaces_[legs[l].joints[j].cmd.vel].set_value(pd_values[l].q_dot_target[j]);
            command_interfaces_[legs[l].joints[j].cmd.eff].set_value(pd_values[l].ff_torque[j]);
            command_interfaces_[legs[l].joints[j].cmd.kp].set_value(pd_values[l].kp(j, j));
            command_interfaces_[legs[l].joints[j].cmd.kd].set_value(pd_values[l].kd(j, j));
        }

        return controller_interface::return_type::OK;
    }

private:
    int get_state_interface_id(const std::string& joint_name, const std::string& interface_name)
    {
        for (int i = 0; i < state_interfaces_.size(); i++) if (
            state_interfaces_[i].get_prefix_name() == joint_name &&
            state_interfaces_[i].get_interface_name() == interface_name
        ) return i;

        return -1;
    }

    int get_cmd_interface_id(const std::string& joint_name, const std::string& interface_name)
    {
        for (int i = 0; i < command_interfaces_.size(); i++) if (
            command_interfaces_[i].get_prefix_name() == joint_name &&
            command_interfaces_[i].get_interface_name() == interface_name
        ) return i;

        return -1;
    }

    std::mutex walk_mutex;
    std::shared_ptr<StaticWalkSystem> static_walk;
    std::shared_ptr<DynamicWalkSystem> dynamic_walk;
    RobotConfig* cfg;
    std::shared_ptr<Communicator> com;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    std::shared_ptr<ParameterManagerROS> pm;

    struct
    {
        struct
        {
            struct { int32_t pos, vel, eff; } state;
            struct { int32_t pos, vel, eff, kp, kd; } cmd;
        } joints[3];
    } legs [4];

    double start_time = -1;
    bool dynamic_system;
};

} 

PLUGINLIB_EXPORT_CLASS(pluto_controllers::WalkSystemController, controller_interface::ControllerInterface)