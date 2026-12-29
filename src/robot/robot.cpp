#include <static_walk_system/static_walk_system.hpp>
#include <dynamic_walk_system/dynamic_walk_system.hpp>
#include <ros_communicator.hpp>

#include "steadywin_cmd.hpp"

static std::atomic_int interrupt = 0;
static void handle_sigint(int sig) {printf("Caught interrupt, exiting ... \n"); fflush(stdout); interrupt.store(1);}

class Robot : public Logger, ParameterSpace
{
public:
    Robot(const std::shared_ptr<ParameterSpaceManager>& pm) :
        Logger("Robot"), ParameterSpace(pm),
        com(std::make_shared<ROSCommunicator<rclcpp::Node>>(pm, nullptr)),
        motor_cmd(pm),
        static_walk(pm, com), dynamic_walk(pm, com) {}

    std::shared_ptr<Communicator> com;
    SteadywinCMD motor_cmd;
    StaticWalkSystem static_walk; DynamicWalkSystem dynamic_walk;


    void run()
    {
        signal(SIGINT, handle_sigint);

        bool dynamic_system = parameter("dynamic_system").asBool().get(false);
        
        if (dynamic_system) {if (!dynamic_walk.create()) return; }
        else                {if (!static_walk.create()) return; }

        if (!motor_cmd.create()) return;

        while (interrupt.load() == 0)
        {
            JointStates js;
            if (motor_cmd.read_feedback(js))
            {
                std::array<joint_pd_values, 4> pd_values;
                if (dynamic_system) pd_values = dynamic_walk.step(js);
                else                pd_values = static_walk.step(js);

                motor_cmd.write_commands(pd_values);
            }
        }

        motor_cmd.destroy();
    }
};

void robot_main(const std::shared_ptr<ParameterSpaceManager>& pm)
{
    Robot robot(pm);
    robot.run();
}
