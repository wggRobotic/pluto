#include "static_walk_system.hpp"

bool StaticWalkSystem::create()
{
    std::string description = com->get_description();
    if (description.empty()) LOG_RETURN_FALSE("ERROR: description is empty");
    if (!cfg.load_from_urdf(description)) LOG_RETURN_FALSE("ERROR: Failed to load urdf");

    cmd_filter.create();

    if (!trajectory_controller.create()) LOG_RETURN_FALSE("ERROR: Failed to create foot_trajectory_controller");

    gait_type = GaitType::STAND;
    gait_duration = 1.0;

    return true;
}

std::array<std::array<Eigen::Vector3d, 4>, 2> StaticWalkSystem::step(JointStates& js)
{
    com->pub_joint_state(cfg, js);

    RobotCommand cmd = cmd_filter.filter_cmd(com->get_cmd());
    
    double gait_duration_new = com->get_gait_duration();
    GaitType gait_type_new = com->get_gait_type();
    bool change;

    if (gait_duration_new >= 0.1 && gait_duration_new <= 4.0 && gait_duration_new != gait_duration) { change=true; gait_duration = gait_duration_new; };
    if (gait_type_new != gait_type) { change=true; gait_type = gait_type_new; }

    Eigen::Vector4d swing_offsets[3] = {{0.0, 0.0, 0.0, 0.0}, {0.0, 0.50, 0.75, 0.25}, {0.0, 0.5, 0.5, 0.0}};
    double swing_lengths[3] = {0.0, 0.25, 0.5};

    if (change && gait_type != GaitType::STAND) trajectory_controller.plan(
        (1.0 - swing_lengths[gait_type_new]) * gait_duration,
        swing_lengths[gait_type_new] * gait_duration,
        Eigen::Vector3d(cmd.lin_x, cmd.lin_y, cmd.ang_z)
    );

    std::array<std::array<Eigen::Vector3d, 4>, 2> joint_positions_and_velocities;

    for (uint32_t leg_i = 0; leg_i < 4; leg_i++)
    {   


        TrajectoryPoint leg_ref = trajectory_controller.eval(std::fmod(js.time + (1.0 - swing_offsets[gait_type][leg_i] - swing_lengths[gait_type])*gait_duration, gait_duration), leg_i);

        
        joint_positions_and_velocities[0][leg_i] = angles;
    }

    com->pub_target_joint_positions(joint_positions_and_velocities[0], js.time);

    return joint_positions_and_velocities;
}