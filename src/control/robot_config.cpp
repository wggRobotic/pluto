#include "robot_config.hpp"

#include <urdf_model/model.hpp>
#include <urdf_parser/urdf_parser.hpp>

static Sophus::SE3d to_se3d(const urdf::Pose& pose)
{
    return Sophus::SE3d(
        Eigen::Quaterniond(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z),
        Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z)
    );
}

bool RobotConfig::load_from_urdf(const std::string& urdf)
{
    auto joint_names = parameter("joint_names").asStringArray().getStrict();
    if (!joint_names) LOG_RETURN_FALSE("ERROR: joint_names not set");
    if (joint_names->size() < 12) LOG_RETURN_FALSE("ERROR: joint_names.size (%d) < 12", joint_names->size());
    auto foot_link_names = parameter("foot_link_names").asStringArray().getStrict();
    if (!foot_link_names) LOG_RETURN_FALSE("ERROR: foot_link_names not set");
    if (foot_link_names->size() < 4) LOG_RETURN_FALSE("ERROR: foot_link_names.size (%d) < 4", foot_link_names->size());
    auto imu_link_name = parameter("imu_link_name").asString().get("imu");

    urdf::ModelInterfaceSharedPtr model;

    if (!(model = urdf::parseURDF(urdf))) LOG_RETURN_FALSE("ERROR: Failed to parse urdf model");

    body.root_link_name = model->getRoot()->name;

    auto root_interial = model->getRoot()->inertial;
    if (!root_interial) LOG_RETURN_FALSE("ERROR: Link %s does not have inertial values", model->getRoot()->name.c_str());

    body.mass = root_interial->mass;
    body.com = to_se3d(root_interial->origin);
    body.inertia <<
        root_interial->ixx, root_interial->ixy, root_interial->ixz,
        root_interial->ixy, root_interial->iyy, root_interial->iyz,
        root_interial->ixz, root_interial->iyz, root_interial->izz;

    auto imu = model->links_.find(imu_link_name);

    if (imu == model->links_.end()) LOG_RETURN_FALSE("ERROR: Could not find link %s in urdf", imu_link_name.c_str());
    imu_pose = to_se3d(imu->second->parent_joint->parent_to_joint_origin_transform);

    for (uint32_t leg_i = 0; leg_i < 4; leg_i++)
    {
        auto link = model->links_.find(foot_link_names.value()[leg_i]);
        if (link == model->links_.end()) LOG_RETURN_FALSE("ERROR: Could not find link %s in urdf", foot_link_names.value()[leg_i].c_str());
        urdf::LinkSharedPtr foot_link = link->second;

        if (foot_link->child_links.size() == 0) LOG_RETURN_FALSE("ERROR: Foot link %s has no radius child", foot_link_names.value()[leg_i].c_str());

        std::array<urdf::JointSharedPtr, 3> joints;
        for (uint32_t i = 0; i < 3; i++)
        {
            auto joint = model->joints_.find(joint_names.value()[3*leg_i+i]);

            if (joint == model->joints_.end()) LOG_RETURN_FALSE("ERROR: Could not find joint %s in urdf", joint_names.value()[3*leg_i+i].c_str());
            joints[i] = joint->second;

            auto& seg = legs[leg_i].segments[i];
            seg.joint.name = joint_names.value()[3*leg_i+i];

            if (!joints[i]->limits) LOG_RETURN_FALSE("ERROR: Joint %s does not have limits", seg.joint.name.c_str());
            seg.joint.pos_min = joints[i]->limits->lower;
            seg.joint.pos_max = joints[i]->limits->upper;
            seg.joint.vel_max = std::abs(joints[i]->limits->velocity);
            seg.joint.acc_max = std::abs(joints[i]->limits->acceleration);
            seg.joint.dec_max = std::abs(joints[i]->limits->deceleration);
            seg.joint.jerk_max = std::abs(joints[i]->limits->jerk);
            seg.joint.torque_max = std::abs(joints[i]->limits->effort);

            auto inertial = model->links_.find(joints[i]->child_link_name)->second->inertial;
            if (!inertial) LOG_RETURN_FALSE("ERROR: Link %s does not have inertial values", joints[i]->child_link_name.c_str());
            seg.mass = inertial->mass;
            seg.com = to_se3d(inertial->origin);
            seg.inertia <<
                inertial->ixx, inertial->ixy, inertial->ixz,
                inertial->ixy, inertial->iyy, inertial->iyz,
                inertial->ixz, inertial->iyz, inertial->izz;

        }

        legs[leg_i].segments[0].length = std::abs(joints[1]->parent_to_joint_origin_transform.position.y);
        legs[leg_i].segments[1].length = std::abs(joints[2]->parent_to_joint_origin_transform.position.z);
        legs[leg_i].segments[2].length = std::abs(foot_link->parent_joint->parent_to_joint_origin_transform.position.z);
        
        legs[leg_i].foot_radius = std::abs(foot_link->child_links[0]->parent_joint->parent_to_joint_origin_transform.position.z);
        
        legs[leg_i].origin_pos = to_se3d(joints[0]->parent_to_joint_origin_transform).translation();
    }

    return true;
}