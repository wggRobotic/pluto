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
        frame.phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        frame.phase_targets[i].stance = true;
    }

    joint_acc_filter_alpha  = parameter("joint_acc_filter_alpha").asDouble().get(0.25);
    robot_trajectory_dt     = parameter("planned_robot_trajectory.dt").asDouble().get(0.03);
    robot_trajectory_length = parameter("planned_robot_trajectory.length").asInt().get(12);

    for (uint32_t i = 0; i < 4; i++)
    {
        frame.joint_acc_lpf[i].setZero();
        frame.ground_forces[i].setZero();
    }
    frame.last_js = JointStates();

    if (!trajectory_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create foot_trajectory_controller");
    if (!mpc_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create mpc_controller");
    if (!state_estimator.create()) LOG_RETURN_FALSE("ERROR: Failed to create state_estimator");

    return true;
}

void BasicWalkSystem::copy_to_mpc()
{
    mpc_frame.time = frame.time;
    mpc_frame.phase_targets = frame.phase_targets;
    for (uint32_t i = 0; i < 4; i++) mpc_frame.foot_positions[i] = frame.current_foot_states[i].pose.translation();
    mpc_frame.planned_robot_trajectory = gait_scheduler.planned_trajectory;
}

void BasicWalkSystem::copy_from_mpc()
{
    frame.ground_forces = mpc_frame.ground_forces;
}

void BasicWalkSystem::run_mpc()
{
    mpc_frame.ground_forces = mpc_controller.calculate_ground_forces(
        mpc_frame.foot_positions, mpc_frame.phase_targets,
        mpc_frame.planned_robot_trajectory, robot_trajectory_dt, mpc_frame.time
    );
}

std::array<Eigen::Vector3d, 4> BasicWalkSystem::step(JointStates& js)
{
    com->pub_joint_state(cfg, js);

    for (uint32_t i = 0; i < 4; i++)
    {
        // kinematics / dynamics
        leg_controller.calculate_leg_mechanics(i, js.legs[i].pos, js.legs[i].vel, imu.pose.so3().inverse() * Eigen::Vector3d(0.0, 0.0, -9.81));

        frame.joint_acc_lpf[i] =
                     joint_acc_filter_alpha  * (js.legs[i].vel-frame.last_js.legs[i].vel) / (js.time-frame.last_js.time)
            + (1.0 - joint_acc_filter_alpha) * frame.joint_acc_lpf[i];

        frame.current_foot_states[i].pose.translation() = imu.pose.so3() * leg_controller.mechanics[i].p_foot;
        frame.current_foot_states[i].lin_vel            = imu.pose.so3() * leg_controller.mechanics[i].v_foot;
        frame.current_foot_states[i].lin_acc            = imu.pose.so3() * (
            leg_controller.mechanics[i].jacobian_dot * js.legs[i].vel +
            leg_controller.mechanics[i].jacobian     * frame.joint_acc_lpf[i]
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

    // basic contact estimates based on scheduler
    std::array<double, 4> contact_trusts;
    for (uint32_t i = 0; i < 4; i++)
    {
        if (!gait_scheduler.legs[i].phase.stance) contact_trusts[i] = 0.0;
        else
        {
            contact_trusts[i] = 1.0;

            double progress = (js.time - gait_scheduler.legs[i].phase_start_time) / gait_scheduler.legs[i].phase.duration;
            
            double trust_window = 0.2;

            if      (progress <        trust_window ) contact_trusts[i] =        progress  / trust_window;
            else if (progress > (1.0 - trust_window)) contact_trusts[i] = (1.0 - progress) / trust_window;
        }
    }
    TrajectoryPoint estimated_state = state_estimator.estimate_state(imu, leg_controller.mechanics, contact_trusts, js.time);
    
    {
        TrajectoryPoint aligned_state;
        aligned_state.pose.translation().z() = estimated_state.pose.translation().z();

        Eigen::Matrix3d R = estimated_state.pose.so3().matrix();
        Eigen::Vector2d rp(
            std::atan2(R(2, 1), R(2, 2)),
            std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2)))
        );

        aligned_state.pose.so3() = Sophus::SO3d(
            Eigen::AngleAxisd(0, Eigen::Vector3d::UnitZ()) *
            (Eigen::AngleAxisd(rp[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rp[0], Eigen::Vector3d::UnitX()))
        );

        aligned_state.lin_vel = aligned_state.pose.so3() * (estimated_state.pose.so3().inverse() * estimated_state.lin_vel);
        aligned_state.ang_vel = aligned_state.pose.so3() * (estimated_state.pose.so3().inverse() * estimated_state.ang_vel);
    
        gait_scheduler.plan_robot_trajectory(robot_trajectory_length, robot_trajectory_dt, cmd, aligned_state);
    }
    
    std::array<Eigen::Vector3d, 4> torques;

    for (uint32_t i = 0; i < 4; i++)
    {
        frame.phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        
        if (frame.phase_targets[i].stance && !gait_scheduler.legs[i].phase.stance)
        {
            frame.phase_targets[i].swing_target = trajectory_controller.plan_swing(
                gait_scheduler.legs[i].phase_start_time, frame.current_foot_states[i].pose.translation(),
                frame.phase_targets[i].end_time, gait_scheduler.legs[i].future_phases.front().duration,
                i, Eigen::Vector3d(cmd.lin_vel[0], cmd.lin_vel[1], cmd.ang_vel[2])
            );
        }
        
        TrajectoryPoint ref_foot_state_robot;

        if (frame.phase_targets[i].stance = gait_scheduler.legs[i].phase.stance);
        else
        {
            frame.ref_foot_states[i] = trajectory_controller.get_state(js.time, i);

            ref_foot_state_robot.pose.translation() = imu.pose.so3().inverse() * frame.ref_foot_states[i].pose.translation();
            ref_foot_state_robot.lin_vel = imu.pose.so3().inverse() * frame.ref_foot_states[i].lin_vel;
            ref_foot_state_robot.lin_acc = imu.pose.so3().inverse() * frame.ref_foot_states[i].lin_acc;
        }

        torques[i] = leg_controller.calculate_leg_torques(i, frame.phase_targets[i].stance, ref_foot_state_robot, frame.ground_forces[i]);
    }

    com->pub_target_joint_torques(torques, js.time);
    com->pub_trajectories(frame.ref_foot_states, frame.current_foot_states, js.time);
    com->pub_estimated_state(estimated_state.pose, "world_estimate", "base_link");
    frame.last_js = js;

    return torques;
}