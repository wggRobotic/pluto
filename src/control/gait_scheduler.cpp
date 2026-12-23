#include "gait_scheduler.hpp"

void GaitScheduler::create()
{
    gait = GAIT_STAND;
    gait_name = "stand";
    last_time = 0;
    set_gait_duration(1.0);
    for (auto& leg : legs)
    {
        while (!leg.future_phases.empty()) leg.future_phases.pop();
        leg.phase.duration = 100000.0;
        leg.phase.stance = true;
        leg.phase_start_time = 0;
        leg.phase_switch = false;
    }

    auto gait_def_vec = parameterSpaceArray("gaits");
    gait_defs.reserve(gait_def_vec.size());
    gait_types_string = "stand"; gait_types_string.reserve(100);

    for (auto& space : gait_def_vec)
    {
        gait_definition def;
        auto name = space.parameter("name").asString().getStrict();
        auto swing_duration = space.parameter("swing_duration").asDouble().getStrict(0.0, 1.0);
        auto swing_offsets = space.parameter("swing_offsets").asDoubleArray().getStrict(4, 0, 0.0, 1.0);
        
        if (!name || !swing_duration || !swing_offsets) continue;
        if (name->empty()) {Log("ERROR: Provided empty string as gait name"); continue;}

        def.name = *name;
        def.swing_duration = *swing_duration;
        std::memcpy(def.swing_offsets, swing_offsets->data(), 4*sizeof(double));

        gait_types_string.append(":"); gait_types_string.append(def.name);

        gait_defs.emplace_back(std::move(def));
    }
}

void GaitScheduler::set_gait_duration(double duration) {
    gait_duration = duration;

    if (gait == GAIT_STAND)
    {
        swing_time = 0.0;
        stance_time = 100000.0;
    }
    else
    {
        swing_time = gait_defs[gait].swing_duration * duration;
        stance_time = duration - swing_time;
    }
}

void GaitScheduler::frame(double time)
{
    double last_time = time;

    for (auto& leg : legs)
    {
        bool phase_start = leg.phase.stance;

        while (time - leg.phase_start_time >= leg.phase.duration)
        {
            leg.phase_start_time += leg.phase.duration;

            if (leg.future_phases.size()) {
                leg.phase = leg.future_phases.front();
                leg.future_phases.pop();
            } else {
                leg.phase.stance = false;
                leg.phase.duration = swing_time;
                leg.future_phases.push({.duration = stance_time, .stance = true});
            }
        }

        leg.phase_switch = (phase_start != leg.phase.stance);
    }
}

void GaitScheduler::plan_robot_trajectory(uint32_t length, double dt, RobotCommand& cmd, TrajectoryPoint& current_rel)
{
    planned_trajectory.resize(length+1);

    planned_trajectory[0].pose.translation() = Eigen::Vector3d(0, 0, cmd.height);
    planned_trajectory[0].lin_vel = Eigen::Vector3d(cmd.lin_x, cmd.lin_y, 0);
    
    for (uint32_t i = 1; i <= length; i++)
    {
        double yaw = cmd.ang_z*dt*i;

        planned_trajectory[i].pose.so3() = Sophus::SO3d(
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            (Eigen::AngleAxisd(cmd.pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(cmd.roll, Eigen::Vector3d::UnitX()))
        );

        planned_trajectory[i].pose.translation() = planned_trajectory[i-1].pose.translation() + dt * planned_trajectory[i-1].lin_vel;
        
        planned_trajectory[i].ang_vel = Eigen::Vector3d(0, 0, cmd.ang_z);
        planned_trajectory[i].lin_vel = Sophus::SO3d::rotZ(yaw) * planned_trajectory[0].lin_vel;
    }

    planned_trajectory[0] = current_rel;
}

void GaitScheduler::set_gait(std::string name)
{
    if (name == "stand") gait = GAIT_STAND;
    else for (uint32_t i = 0; ; i++)
    {
        if (i == gait_defs.size()) return;
        if (gait_defs[i].name == name) {gait = i; break;}
    }

    gait_name = name;
    set_gait_duration(gait_duration);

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
            legs[i].phase.duration = all_swing_over - legs[i].phase_start_time + gait_duration * gait_defs[gait].swing_offsets[i];
        else
            legs[i].future_phases.push({
                .duration = all_swing_over - (legs[i].phase_start_time + legs[i].phase.duration) + gait_duration * gait_defs[gait].swing_offsets[i],
                .stance = true
            });
    }
    
}