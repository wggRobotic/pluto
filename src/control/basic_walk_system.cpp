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

    joint_acc_filter_alpha = parameter("joint_acc_filter_alpha").asDouble().get(0.25);
    
    for (uint32_t i = 0; i < 4; i++) filtered_joint_accelerations[i].setZero();
    last_joint_states = JointStates();

    if (!trajectory_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create foot_trajectory_controller");

    return true;
}

std::array<Eigen::Vector3d, 4> BasicWalkSystem::step(JointStates& js)
{
    TrajectoryPoint current_foot_states[4], ref_foot_states[4];

    com->pub_joint_state(cfg, js);
    
    for (uint32_t i = 0; i < 4; i++)
    {
        // kinematics / dynamics
        leg_controller.calculate_leg_mechanics(i, js.legs[i].pos, js.legs[i].vel, imu.pose.so3().inverse() * Eigen::Vector3d(0.0, 0.0, -9.81));

        filtered_joint_accelerations[i] =
                     joint_acc_filter_alpha  * (js.legs[i].vel-last_joint_states.legs[i].vel) / (js.time-last_joint_states.time)
            + (1.0 - joint_acc_filter_alpha) * filtered_joint_accelerations[i];

        current_foot_states[i].pose.translation() = imu.pose.so3() * leg_controller.mechanics[i].p_foot;
        current_foot_states[i].lin_vel            = imu.pose.so3() * leg_controller.mechanics[i].v_foot;
        current_foot_states[i].lin_acc            = imu.pose.so3() * (
            leg_controller.mechanics[i].jacobian_dot * js.legs[i].vel +
            leg_controller.mechanics[i].jacobian     * filtered_joint_accelerations[i]
        );
    }

    TrajectoryPoint cmd = com->get_cmd();
    {
        double gait_duration = com->get_gait_duration();
        GaitType gait_type = com->get_gait_type();

        if (gait_duration >= 0.1 && gait_duration <= 4.0 && gait_scheduler.gait_duration != gait_duration) gait_scheduler.set_gait_duration(gait_duration);
        if (gait_scheduler.gait != gait_type) gait_scheduler.set_gait(gait_type);
    }
    
    gait_scheduler.frame(js.time);
    std::array<Eigen::Vector3d, 4> torques;
    

    for (uint32_t i = 0; i < 4; i++)
    {
        // gait

        phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        
        if (phase_targets[i].stance && !gait_scheduler.legs[i].phase.stance)
        {
            phase_targets[i].swing_target = trajectory_controller.plan_swing(
                gait_scheduler.legs[i].phase_start_time, current_foot_states[i].pose.translation(),
                phase_targets[i].end_time, gait_scheduler.legs[i].future_phases.front().duration,
                i, Eigen::Vector3d(cmd.lin_vel[0], cmd.lin_vel[1], cmd.ang_vel[2])
            );
        }
        
        
        Eigen::Vector3d ground_force; TrajectoryPoint ref_foot_state_robot;

        if (phase_targets[i].stance = gait_scheduler.legs[i].phase.stance);
        else
        {
            ref_foot_states[i] = trajectory_controller.get_state(js.time, i);
            ref_foot_state_robot.pose.translation() = imu.pose.so3().inverse() * ref_foot_states[i].pose.translation();
            ref_foot_state_robot.lin_vel = imu.pose.so3().inverse() * ref_foot_states[i].lin_vel;
            ref_foot_state_robot.lin_acc = imu.pose.so3().inverse() * ref_foot_states[i].lin_acc;
        }

        torques[i] = leg_controller.calculate_leg_torques(i, phase_targets[i].stance, ref_foot_state_robot, ground_force);
    }

    com->pub_target_joint_torques(torques, js.time);
    com->pub_trajectories(ref_foot_states, current_foot_states, js.time);
    last_joint_states = js;

    return torques;
}