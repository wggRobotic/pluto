#include "static_walk_system.hpp"

bool StaticWalkSystem::create()
{
    std::string description = com->get_description();
    if (description.empty()) LOG_RETURN_FALSE("ERROR: description is empty");
    if (!cfg.load_from_urdf(description)) LOG_RETURN_FALSE("ERROR: Failed to load urdf");

    std::array<std::string, 12> joint_names_for_com;
    for (uint32_t i = 0; i < 12; i++) joint_names_for_com[i] = cfg.legs[i/3].segments[i%3].joint.name;
    com->set_joint_names(joint_names_for_com);

    always_stance_pd = parameter("static_walk.always_stance_pd").asBool().get(false);

    cmd_filter.create();
    gait_scheduler.create();

    if (!trajectory_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create foot_trajectory_controller");
    if (!state_estimator.create()) LOG_RETURN_FALSE("ERROR: Failed to create state_estimator");
    if (!leg_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create leg_controller");

    com->pub_gait_types(gait_scheduler.gait_types_string);
    return true;
}

bool StaticWalkSystem::step(JointStates& js, ImuData& imu_data, std::array<joint_pd_values, 4>& pd_values_out)
{
    com->pub_joint_state(js);

    std::array<leg_joint_frame, 4> leg_joint_frames;

    for (uint32_t i = 0; i < 4; i++)
    {
        leg_joint_frames[i].q        = js.legs[i].pos;
        leg_joint_frames[i].q_dot    = js.legs[i].vel;
    }

    leg_controller.update_mechanics(leg_joint_frames, imu_data.orientation.inverse() * Eigen::Vector3d(0.0, 0.0, -9.81));

    RobotCommand cmd = cmd_filter.filter_cmd(com->get_cmd());
    Sophus::SO3d cmd_orientation = Sophus::SO3d::rotY(cmd.pitch) * Sophus::SO3d::rotX(cmd.roll);
    
    {
        double gait_duration = com->get_gait_duration();
        std::string gait_type = com->get_gait_type();

        if (gait_duration >= 0.1 && gait_duration <= 4.0 && gait_scheduler.gait_duration != gait_duration) gait_scheduler.set_gait_duration(gait_duration);
        if (gait_scheduler.gait_name != gait_type) gait_scheduler.set_gait(gait_type);
    }

    if (gait_scheduler.gait != GAIT_STAND) trajectory_controller.plan(
        gait_scheduler.stance_time,
        gait_scheduler.swing_time,
        Eigen::Vector3d(cmd.lin_x, cmd.lin_y, cmd.ang_z)
    );


    std::array<double, 4> gait_times; std::array<double, 4> contact_trusts; std::array<double, 4> is_stance;
    std::array<joint_pd_values, 4> pd_values;
    std::array<LinearTrajectoryPoint, 4> ref_foot_states, current_foot_states;

    for (uint32_t leg_i = 0; leg_i < 4; leg_i++)
    {
        if (gait_scheduler.gait == GAIT_STAND)
        {
            gait_times[leg_i] = 0.0;
            is_stance[leg_i] = true;
        }
        else
        {
            gait_times[leg_i] = std::fmod(
                js.time +
                gait_scheduler.stance_time -
                gait_scheduler.gait_defs[gait_scheduler.gait].swing_offsets[leg_i] * gait_scheduler.gait_duration,
                gait_scheduler.gait_duration
            );
            
            is_stance[leg_i] = (gait_times[leg_i] < gait_scheduler.stance_time);
        }
        
        contact_trusts[leg_i] = (is_stance[leg_i] ? 1.0 : 0.0);

        current_foot_states[leg_i].pos = leg_controller.mechanics[leg_i].foot.pos;
        current_foot_states[leg_i].vel = leg_controller.mechanics[leg_i].foot.vel;

        if (gait_scheduler.gait != GAIT_STAND) ref_foot_states[leg_i] = trajectory_controller.eval(gait_times[leg_i], leg_i);
        else ref_foot_states[leg_i].pos = trajectory_controller.base_positions[leg_i];

        ref_foot_states[leg_i].pos = cmd_orientation.inverse() * (ref_foot_states[leg_i].pos - Eigen::Vector3d(0,0, -cfg.legs[leg_i].foot_radius + cmd.height));
        ref_foot_states[leg_i].vel = cmd_orientation.inverse() * ref_foot_states[leg_i].vel;
        ref_foot_states[leg_i].acc = cmd_orientation.inverse() * ref_foot_states[leg_i].acc;

        leg_joint_frame jf_ref = leg_controller.inverse_kinematics_bounded(leg_i, ref_foot_states[leg_i]);

        if (is_stance[leg_i] || always_stance_pd) pd_values[leg_i] = leg_controller.calc_for_stance_joint_pd(leg_i, jf_ref);
        else pd_values[leg_i] = leg_controller.calc_for_swing_joint_pd(leg_i, jf_ref);
    }

    TrajectoryPoint estimated_state = state_estimator.estimate_state(imu_data, leg_controller.mechanics, contact_trusts, js.time);

    {
        TrajectoryPoint aligned_state; Sophus::SE3d estimate_to_aligned_pose;
        aligned_state.pose.translation().z() = estimated_state.pose.translation().z();
        estimate_to_aligned_pose.translation().x() = estimated_state.pose.translation().x();
        estimate_to_aligned_pose.translation().y() = estimated_state.pose.translation().y();

        Eigen::Matrix3d R = estimated_state.pose.so3().matrix();
        Eigen::Vector3d rpy(
            std::atan2(R(2, 1), R(2, 2)),
            std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2))),
            std::atan2(R(1, 0), R(0, 0))
        );

        aligned_state.pose.so3() = Sophus::SO3d::rotY(rpy[1]) * Sophus::SO3d::rotX(rpy[0]);
        estimate_to_aligned_pose.so3() = Sophus::SO3d::rotZ(rpy[2]);
        aligned_state.lin_vel = estimate_to_aligned_pose.so3().inverse() * estimated_state.lin_vel;
        aligned_state.ang_vel = estimate_to_aligned_pose.so3().inverse() * estimated_state.ang_vel;

        com->pub_tf(aligned_state.pose, "base_link", "chassis");
        com->pub_tf(estimate_to_aligned_pose, "world_estimate", "base_link");
    }

    com->pub_gait_times( gait_times);
    com->pub_pd_values(pd_values, js.time);
    com->pub_trajectories(ref_foot_states, current_foot_states, js.time);

    pd_values_out = pd_values;

    return true;
}