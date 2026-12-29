#pragma once

#include <pluto_common.hpp>

namespace rclcpp { class Node; }
namespace rclcpp_lifecycle { class LifecycleNode; }

namespace ROSCommunicator
{
    std::shared_ptr<Communicator> construct(const std::shared_ptr<ParameterSpaceManager> &pm);
    std::shared_ptr<Communicator> construct_from_node(const std::shared_ptr<ParameterSpaceManager> &pm, const std::shared_ptr<rclcpp::Node>& node);
    std::shared_ptr<Communicator> construct_from_lifecycle_node(const std::shared_ptr<ParameterSpaceManager> &pm, const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node);
}