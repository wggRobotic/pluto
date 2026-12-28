#pragma once

#include <pluto_common.hpp>

#include <queue>

#define GAIT_STAND -1

struct gait_definition
{
    std::string name;

    double swing_duration;
    double swing_offsets[4];
};

class GaitScheduler : public Logger, ParameterSpace
{
public:
    GaitScheduler(std::shared_ptr<ParameterSpaceManager>& pm) : Logger("gait_schdeuler"), ParameterSpace(pm) {}

    void create();
    void set_gait_duration(double duration);
    void frame(double time);

    // IMPORTANT: current should be in the offset frame from the 0-frame, which the trajectory is integrated from
    void plan_robot_trajectory(uint32_t length, double dt, RobotCommand& cmd, TrajectoryPoint& current_rel);
    void set_gait(std::string name);

    struct gait_phase
    {
        double duration;
        bool stance;
    };

    struct
    {
        std::queue<gait_phase> future_phases;

        bool phase_switch;
        gait_phase phase;
        double phase_start_time;
    } legs[4];

    double stance_time, swing_time, gait_duration, last_time;
    int32_t gait; std::string gait_name;

    std::vector<TrajectoryPoint> planned_trajectory;

    std::vector<gait_definition> gait_defs;
    std::string gait_types_string;
};