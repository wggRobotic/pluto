#include <walk_system_manager.hpp>

#include "steadywin_cmd.hpp"

static std::atomic_int interrupt = 0;
static void handle_sigint(int sig) {printf("Caught interrupt, exiting ... \n"); fflush(stdout); interrupt.store(1);}

class Robot : public Logger, ParameterSpace
{
public:
    Robot(const std::shared_ptr<ParameterSpaceManager>& pm, const std::shared_ptr<Communicator>& com) :
        Logger("Robot"), ParameterSpace(pm),
        com(com), motor_cmd(pm), walk_system_manager(pm, com) {}

    std::shared_ptr<Communicator> com;
    SteadywinCMD motor_cmd;
    WalkSystemManager walk_system_manager;

    void run()
    {
        signal(SIGINT, handle_sigint);

        bool dynamic_system = parameter("dynamic_system").asBool().get(false);

        if (!walk_system_manager.create(true)) return;
        if (!motor_cmd.create()) return;

        while (interrupt.load() == 0)
        {
            JointStates js;
            if (motor_cmd.read_feedback(js))
            {
                ImuData imu = com->get_imu_data();
                if (imu.time > 0.0)
                {
                    std::array<joint_pd_values, 4> pd_values;
                    if (!walk_system_manager.step(js, imu, pd_values)) break;

                    motor_cmd.write_commands(pd_values);
                }
            }
        }

        motor_cmd.destroy();
        walk_system_manager.destroy();
    }
};

void robot_main(const std::shared_ptr<ParameterSpaceManager>& pm, const std::shared_ptr<Communicator>& com)
{
    Robot robot(pm, com);
    robot.run();
}
