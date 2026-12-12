#include "basic_walk_system.hpp"

bool BasicWalkSystem::create()
{
    std::string description;

    if (parameter("load_description_from_file").asBool().get(true))
    {
        auto path = parameter("description_path").asString().get("error");
        std::ifstream file(path); if (!file.is_open()) LOG_RETURN_FALSE("ERROR: Could not open file '%s'", path.c_str());

        std::ostringstream buffer; buffer << file.rdbuf();
        if (file.bad()) LOG_RETURN_FALSE("ERROR: Could not read file '%s' as string", path.c_str());

        description = buffer.str();
    }
    else description = com->get_description();

    if (description.empty()) LOG_RETURN_FALSE("ERROR: description is empty");

    if (!cfg.load_from_urdf(description)) LOG_RETURN_FALSE("ERROR: Failed to load urdf");

    gait_scheduler.create();
    for (uint32_t i = 0; i < 4; i++)
    {
        phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        phase_targets[i].stance = true;
    }

    swing.height   = parameter("swing.height")  .asDouble().get(0.04);
    swing.T_0_rel  = parameter("swing.T_0_rel") .asDouble().get(0.2);
    swing.T_1_rel  = parameter("swing.T_1_rel") .asDouble().get(0.8);
    swing.jerk_rel = parameter("swing.jerk_rel").asDouble().get(150);

    return true;
}

std::array<Eigen::Vector3d, 4> BasicWalkSystem::step(JointStates& js, double time)
{
    com->pub_joint_state(cfg, js, time);

    TrajectoryPoint cmd = com->get_cmd();
    {
        double gait_duration = com->get_gait_duration();
        GaitType gait_type = com->get_gait_type();

        if (gait_duration >= 0.1 && gait_duration <= 4.0 && gait_scheduler.gait_duration != gait_duration) gait_scheduler.set_gait_duration(gait_duration);
        if (gait_scheduler.gait != gait_type) gait_scheduler.set_gait(gait_type);
    }
    
    gait_scheduler.frame(time);
    std::array<Eigen::Vector3d, 4> torques;

    for (uint32_t i = 0; i < 4; i++)
    {
        phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        
        if (phase_targets[i].stance && !gait_scheduler.legs[i].phase.stance)
        {
            swing_trajectories[i].plan_swing(
                gait_scheduler.legs[i].phase_start_time, Eigen::Vector3d &start,
                phase_targets[i].end_time, Eigen::Vector3d &end,
                swing.height, swing.T_0_rel, swing.T_1_rel, swing.jerk_rel
            );
        }
        
        Eigen::Vector3d ground_force;
        TrajectoryPoint leg_ref;

        if (phase_targets[i].stance = gait_scheduler.legs[i].phase.stance);
        else leg_ref = swing_trajectories[i].get_state(time);

        torques[i] = leg_controller.calculate_leg_torques(i, phase_targets[i].stance, leg_ref, ground_force, js.legs[i].pos, js.legs[i].vel, imu.pose.so3());

    }

    torques;
}