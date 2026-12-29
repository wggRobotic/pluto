#pragma once

#include <pluto_common.hpp>

class SteadywinCMD : public Logger, ParameterSpace
{
public:
    SteadywinCMD(const std::shared_ptr<ParameterSpaceManager>& pm) : Logger("SteadywinCMD"), ParameterSpace(pm) {}

    bool set_axis_states(uint32_t state);
    bool create();
    void destroy();

    bool read_feedback(JointStates& js);
    void write_commands(const std::array<joint_pd_values, 4>& cmd_values);

private:
    struct motor
    {
        std::string joint_name;
        uint32_t node_id;

        double pos_offset, inversion_factor;
        struct {double pos_min, pos_max, vel_max, ff_max, kp_max, kd_max;} bounds;
        
        struct { double pos, kp, vel, kd, ff;} cmd;

        struct {double pos, vel, ff;} hw_state;
    } motors[12];

    int can_socket;
};