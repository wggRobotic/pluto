#pragma once

#include "common.hpp"

#include <queue>

Eigen::Vector4d swing_offsets[3] = {{0.0, 0.0, 0.0, 0.0}, {0.0, 0.25, 0.5, 0.75}, {0.0, 0.5, 0.0, 0.5}};
double swing_lengths[3] = {0.0, 0.25, 0.5};

class GaitScheduler : public Logger, ParameterSpace
{
public:
    GaitScheduler(std::shared_ptr<ParameterManager>& pm) : Logger("gait_schdeuler"), ParameterSpace(pm) {}

    void create()
    {
        gait = GaitType::STAND;
        last_time = 0;
        set_gait_duration(1.0);
        for (auto& leg : legs)
        {
            while (!leg.future_phases.empty()) leg.future_phases.pop();
            leg.phase.duration = 1.0;
            leg.phase.stance = true;
            leg.phase_start_time = 0;
        }
    }

    void set_gait_duration(double duration) {gait_duration = duration; swing_time = swing_lengths[gait] * duration; stance_time = duration - swing_time;}

    void frame(double time)
    {
        double last_time = time;

        for (auto& leg : legs)
        {
            while (time - leg.phase_start_time > leg.phase.duration)
            {
                leg.phase_start_time += leg.phase.duration;

                if (leg.future_phases.size()) {
                    leg.phase = leg.future_phases.front();
                    leg.future_phases.pop();
                } else {
                    leg.phase.stance = !leg.phase.stance;
                    leg.phase.duration = (leg.phase.stance ? stance_time : swing_time);
                }
            }
        }
    }

    void set_gait(GaitType target_gait)
    {
        gait = target_gait; set_gait_duration(gait_duration);

        double all_swing_over = last_time;

        for (auto& leg : legs)
        {
            if (!leg.phase.stance) all_swing_over = std::max(all_swing_over, leg.phase.duration + leg.phase_start_time);
            while (!leg.future_phases.empty()) leg.future_phases.pop();
        }

        for (uint32_t i = 0; i < 4; i++)
        {
            double next_stance_time;
            if (legs[i].phase.stance)
                legs[i].phase.duration = all_swing_over - legs[i].phase_start_time + stance_time * swing_offsets[gait][i];
            else
                legs[i].future_phases.push({
                    .duration = all_swing_over - (legs[i].phase_start_time + legs[i].phase.duration) + stance_time * swing_offsets[gait][i],
                    .stance = true
                });
        }
        
    }

    struct gait_phase
    {
        double duration;
        bool stance;
    };

    struct
    {
        std::queue<gait_phase> future_phases;

        gait_phase phase;
        double phase_start_time;
    } legs[4];

    double stance_time, swing_time, gait_duration, last_time;
    GaitType gait;
};