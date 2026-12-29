#include "dynamic_walk_system.hpp"

bool DynamicWalkSystem::create()
{
    std::string description;

    if (parameter("load_description_from_file").asBool().get(false))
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

    std::array<std::string, 12> joint_names_for_com;
    for (uint32_t i = 0; i < 12; i++) joint_names_for_com[i] = cfg.legs[i/3].segments[i%3].joint.name;
    com->set_joint_names(joint_names_for_com);

    gait_scheduler.create();
    for (uint32_t i = 0; i < 4; i++)
    {
        frame.phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        frame.phase_targets[i].stance = true;
    }

    joint_acc_filter_alpha  = parameter("joint_acc_filter_alpha").asDouble().get(0.25);
    robot_trajectory_dt     = parameter("planned_robot_trajectory.dt").asDouble().get(0.03);
    robot_trajectory_length = parameter("planned_robot_trajectory.length").asInt().get(12);
    mpc_rate                = parameter("mpc_rate").asDouble().get(30.0, 10.0, 1000.0);

    for (uint32_t i = 0; i < 4; i++)
    {
        frame.joint_acc_lpf[i].setZero();
        frame.ground_forces[i].setZero();
    }
    frame.last_js = JointStates();

    if (!swing_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create swing_trajectory_controller");
    if (!mpc_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create mpc_controller");
    if (!state_estimator.create()) LOG_RETURN_FALSE("ERROR: Failed to create state_estimator");
    if (!leg_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create leg_controller");
    if (!contact_estimator.create()) LOG_RETURN_FALSE("ERROR: Failed to create contact_estimator");

    cmd_filter.create();

    com->pub_gait_types(gait_scheduler.gait_types_string);
    return true;
}

void DynamicWalkSystem::copy_to_mpc()
{
    mpc_frame.time = frame.last_js.time;
    mpc_frame.phase_targets = frame.phase_targets;
    for (uint32_t i = 0; i < 4; i++) mpc_frame.foot_positions[i] = frame.current_foot_states[i].pos;
    mpc_frame.planned_robot_trajectory = gait_scheduler.planned_trajectory;
    mpc_frame.mass_state = leg_controller.robot;
}

void DynamicWalkSystem::copy_from_mpc()
{
    frame.ground_forces = mpc_frame.ground_forces;
}

uint32_t DynamicWalkSystem::run_mpc()
{
    double start_time = common::get_monotonic_time();
    uint32_t iterations_took = 0;

    mpc_frame.ground_forces = mpc_controller.calculate_ground_forces(
        mpc_frame.foot_positions, mpc_frame.mass_state,
        mpc_frame.phase_targets, mpc_frame.planned_robot_trajectory, robot_trajectory_dt,
        mpc_frame.time, iterations_took
    );

    com->pub_mpc_data(mpc_frame.ground_forces, iterations_took, common::get_monotonic_time() - start_time, mpc_frame.time);

    return iterations_took;
}

bool DynamicWalkSystem::step(JointStates& js, ImuData& imu_data, std::array<joint_pd_values, 4>& pd_values_out)
{
    com->pub_walk_system_time(js.time);
    com->pub_joint_state(js);

    std::array<leg_joint_frame, 4> leg_joint_frames;

    for (uint32_t i = 0; i < 4; i++)
    {
        // simple low pass filter, estimated acc isn't actually used for any meaningful calculation later on, only robot state inspection 
        frame.joint_acc_lpf[i] =
            joint_acc_filter_alpha  * (js.legs[i].vel-frame.last_js.legs[i].vel) / (js.time-frame.last_js.time) +
            (1.0 - joint_acc_filter_alpha) * frame.joint_acc_lpf[i];

        leg_joint_frames[i].q        = js.legs[i].pos;
        leg_joint_frames[i].q_dot    = js.legs[i].vel;
        leg_joint_frames[i].q_dotdot = frame.joint_acc_lpf[i];
    }

    leg_controller.update_mechanics(leg_joint_frames, imu_data.orientation.inverse() * Eigen::Vector3d(0.0, 0.0, -9.81));

    RobotCommand cmd = cmd_filter.filter_cmd(com->get_cmd());
    {
        double gait_duration = com->get_gait_duration();
        std::string gait_type = com->get_gait_type();

        if (gait_duration >= 0.1 && gait_duration <= 4.0 && gait_scheduler.gait_duration != gait_duration) gait_scheduler.set_gait_duration(gait_duration);
        if (gait_scheduler.gait_name != gait_type) gait_scheduler.set_gait(gait_type);
    }
    
    gait_scheduler.frame(js.time);

    // basic contact estimates based on scheduler
    std::array<double, 4> contact_trusts;
    for (uint32_t i = 0; i < 4; i++) contact_trusts[i] = (gait_scheduler.legs[i].phase.stance ? 1.0 : 0.0);

    TrajectoryPoint estimated_state = state_estimator.estimate_state(imu_data, leg_controller.mechanics, contact_trusts, js.time);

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

    double stance_foot_count = 0; Eigen::Vector3d stance_foot_sum(0, 0,0);
    for (uint32_t i = 0; i < 4; i++)
    {
        frame.current_foot_states[i].pos = aligned_state.pose.so3() * leg_controller.mechanics[i].foot.pos + Eigen::Vector3d(0,0, -cfg.legs[i].foot_radius + estimated_state.pose.translation().z());
        frame.current_foot_states[i].vel = aligned_state.pose.so3() * leg_controller.mechanics[i].foot.vel;
        frame.current_foot_states[i].acc = aligned_state.pose.so3() * leg_controller.mechanics[i].foot.acc;

        if (gait_scheduler.legs[i].phase.stance)
        {
            stance_foot_count += 1.0;
            stance_foot_sum += frame.current_foot_states[i].pos;
        }
    }

    TrajectoryPoint rel_current_state = aligned_state;
    rel_current_state.pose.translation().x() = -stance_foot_sum.x() / stance_foot_count;
    rel_current_state.pose.translation().y() = -stance_foot_sum.y() / stance_foot_count;

    gait_scheduler.plan_robot_trajectory(robot_trajectory_length, robot_trajectory_dt, cmd, gait_scheduler.gait == GAIT_STAND ? rel_current_state : aligned_state);
    std::array<joint_pd_values, 4> pd_values;

    for (uint32_t i = 0; i < 4; i++)
    {
        frame.phase_targets[i].end_time = gait_scheduler.legs[i].phase_start_time + gait_scheduler.legs[i].phase.duration;
        
        if (frame.phase_targets[i].stance && !gait_scheduler.legs[i].phase.stance)
        {
            frame.phase_targets[i].swing_target = swing_controller.plan(
                gait_scheduler.legs[i].phase_start_time, frame.current_foot_states[i].pos,
                frame.phase_targets[i].end_time, gait_scheduler.legs[i].future_phases.front().duration,
                i, Eigen::Vector3d(cmd.lin_x, cmd.lin_y, cmd.ang_z),
                Eigen::Vector3d(aligned_state.lin_vel.x(), aligned_state.lin_vel.y(), aligned_state.lin_vel.z())
            );
        }

        if (frame.phase_targets[i].stance = gait_scheduler.legs[i].phase.stance)
        {
            pd_values[i] = leg_controller.calc_from_ground_force(i, aligned_state.pose.so3().inverse() * frame.ground_forces[i]);
        }
        else
        {
            frame.ref_foot_states[i] = swing_controller.eval(js.time, i);

            LinearTrajectoryPoint ref_foot_state_robot;
            ref_foot_state_robot.pos = aligned_state.pose.so3().inverse() * (frame.ref_foot_states[i].pos - Eigen::Vector3d(0,0, -cfg.legs[i].foot_radius + estimated_state.pose.translation().z()));
            ref_foot_state_robot.vel = aligned_state.pose.so3().inverse() * frame.ref_foot_states[i].vel;
            ref_foot_state_robot.acc = aligned_state.pose.so3().inverse() * frame.ref_foot_states[i].acc;

            leg_joint_frame jf_ref = leg_controller.inverse_kinematics_bounded(i, ref_foot_state_robot);
            pd_values[i] = leg_controller.calc_for_swing_joint_pd(i,jf_ref);
        }

    }

    com->pub_pd_values(pd_values, js.time);
    com->pub_trajectories(frame.ref_foot_states, frame.current_foot_states, js.time);

    com->pub_tf(aligned_state.pose, "base_link", "chassis");
    com->pub_tf(estimate_to_aligned_pose, "world_estimate", "base_link");
    
    frame.last_js = js;

    pd_values_out = pd_values;

    return true;
}