#pragma once

#include <pluto_common.hpp>

class CommandFilter : public Logger, ParameterSpace
{
public:
    CommandFilter(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("command_filter"), ParameterSpace(pm) {}

    struct
    {
        double roll_max, pitch_max, height_max;
        double lin_vel_max, ang_vel_max;
    } bounds;

    void create()
    {
        bounds.roll_max    = parameter("cmd_bounds.roll_max").asDouble().get(0.4);
        bounds.pitch_max   = parameter("cmd_bounds.pitch_max").asDouble().get(0.4);
        bounds.height_max  = parameter("cmd_bounds.height_max").asDouble().get(0.2);
        bounds.lin_vel_max = parameter("cmd_bounds.lin_vel_max").asDouble().get(0.4);
        bounds.ang_vel_max = parameter("cmd_bounds.ang_vel_max").asDouble().get(0.4);
    }

    RobotCommand filter_cmd(const RobotCommand& raw)
    {
        RobotCommand cmd = raw;

        cmd.roll   = std::clamp(-bounds.roll_max,  cmd.roll,  bounds.roll_max);
        cmd.pitch  = std::clamp(-bounds.pitch_max, cmd.pitch, bounds.pitch_max);
        cmd.height = std::clamp(0.0, cmd.height, bounds.height_max);

        Eigen::Vector2d lin(cmd.lin_x, cmd.lin_y); double lin_norm = lin.norm();
        if (lin_norm > bounds.lin_vel_max) lin = lin / lin_norm * bounds.lin_vel_max;
        cmd.lin_x = lin.x(); cmd.lin_y = lin.y();
        cmd.ang_z = std::clamp(-bounds.ang_vel_max, cmd.ang_z, bounds.ang_vel_max);

        return cmd;
    }
};