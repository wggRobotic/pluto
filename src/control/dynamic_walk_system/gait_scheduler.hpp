#pragma once

#include "common.hpp"

#include <queue>

class GaitScheduler : public Logger, ParameterSpace
{
public:
    GaitScheduler(std::shared_ptr<ParameterManager>& pm) : Logger("gait_schdeuler"), ParameterSpace(pm) {}

    void create();
    void set_gait_duration(double duration);
    void frame(double time);

    // IMPORTANT: current should be in the offset frame from the 0-frame, which the trajectory is integrated from
    void plan_robot_trajectory(uint32_t length, double dt, RobotCommand& cmd, TrajectoryPoint& current_rel);
    void set_gait(GaitType target_gait);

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
    GaitType gait;

    std::vector<TrajectoryPoint> planned_trajectory;

    Eigen::Vector4d swing_offsets[3] = {{0.0, 0.0, 0.0, 0.0}, {0.0, 0.50, 0.75, 0.25}, {0.0, 0.5, 0.5, 0.0}};
    double swing_lengths[3] = {0.0, 0.25, 0.5};
};