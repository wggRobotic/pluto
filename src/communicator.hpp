#pragma once

#include "common.hpp"
#include "control/robot_config.hpp"

class Communicator
{
public:
    virtual std::string get_description() {return "";}
    virtual void pub_joint_state(RobotConfig& cfg, JointStates& js, double time) {};

    virtual ~Communicator() {}

    static std::shared_ptr<Communicator> create_communicator(std::shared_ptr<ParameterManager>& pm);
};