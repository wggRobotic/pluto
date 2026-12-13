#include "gait_scheduler.hpp"

void GaitScheduler::create()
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

void GaitScheduler::set_gait_duration(double duration) {gait_duration = duration; swing_time = swing_lengths[gait] * duration; stance_time = duration - swing_time;}

void GaitScheduler::frame(double time)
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
                leg.phase.stance = false;
                leg.phase.duration = swing_time;
                leg.future_phases.push({.duration = stance_time, .stance = true});
            }
        }
    }
}

void GaitScheduler::plan_robot_trajectory(uint32_t length, double dt, TrajectoryPoint& cmd, TrajectoryPoint& current)
{
    planned_trajectory.resize(length+1);

    Eigen::Matrix3d R = cmd.pose.so3().matrix();
    Eigen::Vector2d cmd_rp(
        std::atan2(R(2, 1), R(2, 2)),
        std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2)))
    );

    planned_trajectory[0].pose = cmd.pose;
    planned_trajectory[0].lin_vel = cmd.lin_vel;
    
    for (uint32_t i = 1; i <= length; i++)
    {
        double yaw = cmd.ang_vel[2]*dt*i;

        planned_trajectory[i].pose.so3() = Sophus::SO3d(
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            (Eigen::AngleAxisd(cmd_rp[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(cmd_rp[0], Eigen::Vector3d::UnitX()))
        );

        planned_trajectory[i].pose.translation() = planned_trajectory[i-1].pose.translation() + dt * planned_trajectory[i-1].lin_vel;
        
        planned_trajectory[i].ang_vel = cmd.ang_vel;
        planned_trajectory[i].lin_vel = Sophus::SO3d::rotZ(yaw) * cmd.lin_vel;
    }

    planned_trajectory[0] = current;
}

void GaitScheduler::set_gait(GaitType target_gait)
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