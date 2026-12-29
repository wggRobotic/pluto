#include <pluginlib/class_list_macros.hpp>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <sensor_msgs/msg/imu.hpp>

#include <static_walk_system/static_walk_system.hpp>
#include <dynamic_walk_system/dynamic_walk_system.hpp>
#include <ros_communicator.hpp>

using namespace std::chrono;

namespace pluto_controllers
{

class ParameterSpaceManagerROS : public ParameterSpaceManager
{
public:
    ParameterSpaceManagerROS() = delete;
    ParameterSpaceManagerROS(rclcpp_lifecycle::LifecycleNode* node, const std::string ros_prefix, const std::string& name_space) : ParameterSpaceManager(name_space), node(node), ros_prefix(ros_prefix) {}

    virtual std::vector<std::shared_ptr<ParameterSpaceManager>> get_array(const std::string path) override
    {
        std::vector<std::shared_ptr<ParameterSpaceManager>> vec;
        vec.reserve(node->list_parameters({ros_prefix+path}, 1).prefixes.size());

        for (uint32_t i = 0;;i++)
        {
            std::string element_ns = ros_prefix+path+"."+std::to_string(i)+"_";
            auto result = node->list_parameters({element_ns}, 1);
            if (result.prefixes.empty() && result.names.empty()) break;

            vec.emplace_back(std::make_shared<ParameterSpaceManagerROS>(node, element_ns+".", name_space+path+"["+std::to_string(i)+"]."));   
        }

        return vec;
    }

    virtual bool get_parameter(const std::string& name, uint32_t type, Parameter& param) override
    {    
        rclcpp::Parameter p;

        if (node->get_parameter(ros_prefix+name, p))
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
                    {param.IntArray = p.as_integer_array(); return true; }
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

    std::string ros_prefix;
    rclcpp_lifecycle::LifecycleNode* node;
};

class WalkSystemController : public controller_interface::ControllerInterface
{
public:
    WalkSystemController() {}

    controller_interface::CallbackReturn on_init() override
    {
        pm = std::make_shared<ParameterSpaceManagerROS>(get_node().get(), "", "");
        com = ROSCommunicator::construct_from_lifecycle_node(pm, get_node());
        if (!com) return controller_interface::CallbackReturn::ERROR;

        dynamic_system = ParameterSpace(pm).parameter("dynamic_system").asBool().get(false);

        auto joint_names = ParameterSpace(pm).parameter("joint_names").asStringArray().getStrict(12, 12);
        if (!joint_names) { RCLCPP_ERROR(get_node()->get_logger(), "Config does not contain exactly 12 joint_names"); return controller_interface::CallbackReturn::ERROR; }
        for (uint32_t i = 0; i < 12; i++) legs[i/3].joints[i%3].name = joint_names->at(i);
        
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override
    {
        if (dynamic_system)
        {
            dynamic_walk = std::make_shared<DynamicWalkSystem>(pm, com);
            if (!dynamic_walk->create()) return controller_interface::CallbackReturn::ERROR;

            mpc_frame_dt = 1.0 / ParameterSpace(pm).parameter("mpc_rate").asDouble().get(30.0, 1.0, 1000.0);

            mpc_thread = std::thread([this](){

                while (!stop_mpc_thread.load())
                {
                    if (run_mpc_frame.load())
                    {
                        run_mpc_frame.store(false);

                        walk_mutex.lock();
                        dynamic_walk->copy_to_mpc();
                        walk_mutex.unlock();

                        dynamic_walk->run_mpc();

                        walk_mutex.lock();
                        dynamic_walk->copy_from_mpc();
                        walk_mutex.unlock();   
                    }
                    else rclcpp::sleep_for(1000000ns);
                }
            });
        }
        else
        {
            static_walk = std::make_shared<StaticWalkSystem>(pm, com);
            if (!static_walk->create()) return controller_interface::CallbackReturn::ERROR;
        }

        imu_sub = get_node()->create_subscription<sensor_msgs::msg::Imu>(
            "imu", 1,
            [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                TrajectoryPoint imu_point;

                imu_point.lin_acc = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
                imu_point.ang_vel = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
                imu_point.pose.so3().setQuaternion(Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z));

                walk_mutex.lock();
                if (dynamic_system) dynamic_walk->update_imu(imu_point);
                else                static_walk->update_imu(imu_point);
                walk_mutex.unlock();
            }
        );

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override
    {
        if (dynamic_system)
        {
            stop_mpc_thread.store(true);
            if (mpc_thread.joinable()) mpc_thread.join();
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
            auto prefix = legs[i/3].joints[i%3].name + "/";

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
            auto prefix = legs[i/3].joints[i%3].name + "/";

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
        #define get_if(type, element, interface)\
            if ((legs[l].joints[j].type.element = get_##type##_interface_id(legs[l].joints[j].name, interface)) == -1)\
            {\
                RCLCPP_ERROR(get_node()->get_logger(), #type" interface %s/%s not found", legs[l].joints[j].name.c_str(), interface);\
                return controller_interface::CallbackReturn::ERROR;\
            }

            get_if(state, pos, "position")
            get_if(state, vel, "velocity")
            get_if(state, eff, "effort")
            
            get_if(cmd, pos, "position")
            get_if(cmd, vel, "velocity")
            get_if(cmd, eff, "effort")
            get_if(cmd, kp, "kp")
            get_if(cmd, kd, "kd")
        }

        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override
    {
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
        #define get_state_if_val(element, js_element, interface)\
            if (auto opt_##element = state_interfaces_[legs[l].joints[j].state.element].get_optional(); !opt_##element)\
            {\
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/%s is empty", legs[l].joints[j].name.c_str(), interface);\
                return controller_interface::return_type::ERROR;\
            }\
            else if (!std::isfinite(opt_##element.value()))\
            {\
                RCLCPP_ERROR(get_node()->get_logger(), "state if %s/%s is has invalid value %f", legs[l].joints[j].name.c_str(), interface, opt_##element.value());\
                return controller_interface::return_type::ERROR;\
            }\
            else js.legs[l].js_element[j] = opt_##element.value();\

            get_state_if_val(pos, pos, "position")
            get_state_if_val(vel, vel, "velocity")
            get_state_if_val(eff, torque, "effort")
        }

        std::array<joint_pd_values, 4> pd_values;
        walk_mutex.lock();
        if (dynamic_system) pd_values = dynamic_walk->step(js);
        else                pd_values = static_walk->step(js);
        walk_mutex.unlock();

        if (last_mpc_start_time + mpc_frame_dt <= js.time)
        {
            last_mpc_start_time = js.time;
            run_mpc_frame.store(true);
        }
        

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
    int32_t get_state_interface_id(const std::string& joint_name, const std::string& interface_name)
    {
        for (uint32_t i = 0; i < state_interfaces_.size(); i++) if (
            state_interfaces_[i].get_prefix_name() == joint_name &&
            state_interfaces_[i].get_interface_name() == interface_name
        ) return i;

        return -1;
    }

    int32_t get_cmd_interface_id(const std::string& joint_name, const std::string& interface_name)
    {
        for (uint32_t i = 0; i < command_interfaces_.size(); i++) if (
            command_interfaces_[i].get_prefix_name() == joint_name &&
            command_interfaces_[i].get_interface_name() == interface_name
        ) return i;

        return -1;
    }

    std::mutex walk_mutex;
    std::atomic<bool> run_mpc_frame{false}, stop_mpc_thread{false};
    std::thread mpc_thread;

    std::shared_ptr<StaticWalkSystem> static_walk;
    std::shared_ptr<DynamicWalkSystem> dynamic_walk;
    std::shared_ptr<Communicator> com;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    std::shared_ptr<ParameterSpaceManagerROS> pm;

    struct
    {
        struct
        {
            std::string name;
            struct { int32_t pos, vel, eff; } state;
            struct { int32_t pos, vel, eff, kp, kd; } cmd;
        } joints[3];
    } legs [4];

    double start_time = -1;
    bool dynamic_system;
    double mpc_frame_dt, last_mpc_start_time = -1;
};

} 

PLUGINLIB_EXPORT_CLASS(pluto_controllers::WalkSystemController, controller_interface::ControllerInterface)