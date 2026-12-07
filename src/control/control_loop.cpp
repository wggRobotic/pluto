#include "control_loop.hpp"

bool ControlLoop::create()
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

    return true;
}

void ControlLoop::iteration(TrajectoryPoint& imu_data, JointStates& js, double time)
{
    com->pub_joint_state(cfg, js, time);
}